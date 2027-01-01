#!/usr/bin/env python3
"""讀一般的 USB（UVC）相機，發成 ROS topic。compose.yaml 的兩個服務用它：

- bottom_camera：底部相機，topic 改名成 /bottom_camera/image_raw、/bottom_camera/camera_info
- camera：前視改用 USB 相機時，代替 realsense2_camera，發一樣的 topic。要在這台的 .env 設 FRONT_CAMERA=uvc
  （見 docs/jetson.md 的「前視相機換成 USB 相機」）。參數的預設值、下面的 topic 是這台的

    /camera/camera/color/image_raw             sensor_msgs/Image（rgb8）
    /camera/camera/color/image_raw/compressed  sensor_msgs/CompressedImage（JPEG，有人訂閱才壓）
    /camera/camera/color/camera_info           sensor_msgs/CameraInfo

不用 usb_cam：它不能旋轉影像，而且 0.8.1 的影像時間會隨機偏早 0～1 秒（任務只收 0.5 秒內拍的偵測）。

- 前視是 SPCA2650 雙鏡頭（左右並排）。640x480 時它只送一個鏡頭的畫面，不用自己裁。
- 兩台相機都只有 30 fps，離上一張不到 min_interval 秒就不發，等於每兩張發一張，得到 15 fps（理由見
  docs/architecture.md 的「幀率」）。不用「固定每兩張」：底部相機光線暗時自己降到約 14 fps，會只剩 7 fps。
- 拔掉、沒有影像時會一直重開相機，不用重開容器。
- hfov 沒給（0）時 camera_info 的內參是 0＝沒校正：畫面、偵測都正常，但用到前視的任務不會開始。
"""
import math
import subprocess
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

DEVICE = '/dev/v4l/by-id/usb-SunplusIT_Inc_SPCA2650_PC_Camera_J20260313V0-video-index0'


class UvcCamera(Node):
    def __init__(self):
        super().__init__('camera', namespace='camera')
        p = lambda name, default: self.declare_parameter(name, default).value   # noqa: E731
        self.device = p('device', DEVICE)
        self.width, self.height = p('width', 640), p('height', 480)
        self.min_interval = p('min_interval', 0.05)     # 兩張至少隔幾秒，0 = 全部都發
        self.rotate_180 = p('rotate_180', False)        # 相機上下顛倒裝
        self.white_balance = p('white_balance', 0)      # 色溫，0 = 相機自己調
        self.controls = p('controls', '')               # 其他 v4l2 設定，例如 brightness=50,hue=-2000
        self.hfov = p('hfov', 0.0)                      # 水平視角 [deg]，0 = 沒校正
        self.frame_id = p('frame_id', 'camera_color_optical_frame')

        self.pub_img = self.create_publisher(Image, '~/color/image_raw', 1)
        self.pub_jpeg = self.create_publisher(CompressedImage, '~/color/image_raw/compressed', 1)
        self.pub_info = self.create_publisher(CameraInfo, '~/color/camera_info', 1)
        self.info = self.make_info()

    def make_info(self):
        m = CameraInfo()
        m.header.frame_id = self.frame_id
        m.width, m.height = self.width, self.height
        if self.hfov > 0:
            f = (self.width / 2) / math.tan(math.radians(self.hfov / 2))
            cx, cy = self.width / 2, self.height / 2
            m.distortion_model = 'plumb_bob'
            m.d = [0.0] * 5
            m.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
            m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            m.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return m

    def set_control(self, name, value):
        r = subprocess.run(['v4l2-ctl', '-d', self.device, f'--set-ctrl={name}={value}'],
                           capture_output=True, text=True, timeout=5)
        if r.returncode or r.stderr.strip():
            self.get_logger().warn(f'{name}={value} 沒設定成功：{(r.stderr or r.stdout).strip()}')

    def open(self):
        """打開相機。打不開、格式不對時 None。"""
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        size = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if not cap.isOpened() or size != (self.width, self.height):
            self.get_logger().warn(f'打不開 {self.device}（{size[0]}x{size[1]}），1 秒後再試')
            cap.release()
            return None
        self.set_control('power_line_frequency', 2)     # 台灣 60 Hz，室內燈才不會有橫紋
        self.set_control('white_balance_automatic', int(self.white_balance == 0))
        if self.white_balance:
            self.set_control('white_balance_temperature', self.white_balance)
        for control in filter(None, self.controls.split(',')):
            self.set_control(*control.split('='))
        self.get_logger().info(f'{self.device} {size[0]}x{size[1]}')
        return cap

    def run(self):
        while rclpy.ok():
            cap = self.open()
            if cap is None:
                time.sleep(1.0)
                continue
            last = 0.0
            while rclpy.ok():
                if not cap.grab():      # 拔掉、或 OpenCV 等了 10 秒沒有影像
                    self.get_logger().error('沒有影像，重開相機')
                    break
                taken = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000       # 驅動給的是拍攝時的 monotonic 時間
                if taken - last < self.min_interval:
                    continue
                last = taken
                stamp = time.time() - (time.monotonic() - taken)    # 換成系統時間
                ok, bgr = cap.retrieve()
                if ok and bgr is not None:      # 壞掉的 JPEG 跳過
                    self.publish(bgr, stamp)
            cap.release()
            time.sleep(0.5)

    def publish(self, bgr, stamp):
        if self.rotate_180:
            bgr = cv2.rotate(bgr, cv2.ROTATE_180)
        msg = Image()
        msg.header.stamp = self.info.header.stamp = Time(seconds=stamp).to_msg()
        msg.header.frame_id = self.frame_id
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = 'rgb8'
        msg.step = msg.width * 3
        msg.data.frombytes(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).tobytes())     # 直接塞 bytes，避免逐元素檢查
        self.pub_img.publish(msg)
        self.pub_info.publish(self.info)
        if self.pub_jpeg.get_subscription_count():
            jpeg = CompressedImage()
            jpeg.header = msg.header
            jpeg.format = 'rgb8; jpeg compressed bgr8'      # image_transport 的寫法
            jpeg.data.frombytes(cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes())
            self.pub_jpeg.publish(jpeg)


def main():
    rclpy.init()
    node = UvcCamera()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():      # 關掉時（SIGTERM）正好在發影像也會丟例外，那個不用印
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
