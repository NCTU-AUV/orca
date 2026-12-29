#!/usr/bin/env python3
"""DVL（Nortek DVL1000）：連 DVL 的 TCP 資料埠，把底部追蹤資料（DF21）的壓力換算成深度發布出來。

- 只收不送：連上資料埠（預設 192.168.50.2:9002）之後不對 DVL 下任何指令，量測的啟動、停止、設定都不歸這裡管。
  Jetson 的有線網路要有同網段的位址（192.168.50.x）。
- 發布（DVL 有在量測時約 8 Hz，跟著 DVL 的取樣率）：
    /dvl/depth        std_msgs/Float64          深度 [m]，往下為正。零點是 DVL 裡存的壓力偏移，不是水面：
                                                跟 /mavros/global_position/rel_alt 一樣，使用端要在水面自己歸零
    /dvl/pressure     sensor_msgs/FluidPressure 壓力 [Pa]（已扣掉 DVL 的壓力偏移）
    /dvl/temperature  sensor_msgs/Temperature   水溫 [°C]
    /dvl/df21         std_msgs/UInt8MultiArray  DF21 的資料區原封不動（212 bytes），錄進 bag 之後可以再解速度、
                                                離底距離（欄位見 df21.py）
    /dvl/ok           std_msgs/Bool             最近 STALE_S 秒內有收到 DF21。2 Hz，狀態改變時立刻發
- 水面的讀值不是 0（約 0.6～0.8 m，隨氣壓變）。DVL 的壓力偏移被設得比大氣壓大時，水面附近的讀值會被截在 0，
  深度在那一段不會動（見 df21.py 檔頭、README 的「已知的問題」）。
- 連不上、斷線、超過 RECONNECT_S 秒沒收到任何東西：關掉重連，每 RETRY_S 秒試一次。
- DVL 收到中斷指令會印 CONFIRM 然後停止量測；沒有人確認的話約 60 秒後自己恢復。這裡只記 log。

參數：host、port、serial（預期的序號，對不上的資料不發布；0 = 不檢查）、
     water_density（kg/m³，淡水 997、海水約 1025）、gravity（m/s²）
用法：deploy/jetson/compose.yaml 的 dvl 服務；手動跑 ros2 run orca_dvl dvl_node --ros-args -p host:=127.0.0.1
"""
import math
import socket
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure, Temperature
from std_msgs.msg import Bool, Float64, UInt8MultiArray

from orca_dvl.df21 import ID_DF21, Stream, depth_m, parse_df21

POLL_HZ = 50
CONNECT_TIMEOUT_S = 1.0
RETRY_S = 2.0           # 連不上、斷線之後隔多久再連
RECONNECT_S = 10.0      # 連著但這麼久沒收到任何東西就重連（線被拔掉、DVL 重開機時 TCP 不一定會斷）
STALE_S = 0.5           # 這麼久沒收到 DF21 就當作 DVL 沒在量測（8 Hz 時是連掉 4 筆）
OK_PUBLISH_S = 0.5


class Dvl(Node):
    def __init__(self):
        super().__init__('dvl')
        self.host = self.declare_parameter('host', '192.168.50.2').value
        self.port = self.declare_parameter('port', 9002).value
        self.serial = self.declare_parameter('serial', 101345).value
        self.density = self.declare_parameter('water_density', 997.0).value
        self.gravity = self.declare_parameter('gravity', 9.80665).value

        self.sock = None
        self.stream = None
        self.last_try = -math.inf       # 上一次嘗試連線
        self.last_rx = -math.inf        # 上一次收到任何位元組
        self.last_data = -math.inf      # 上一次收到 DF21
        self.ok = False
        self.last_ok_publish = -math.inf

        self.depth_pub = self.create_publisher(Float64, '/dvl/depth', 10)
        self.pressure_pub = self.create_publisher(FluidPressure, '/dvl/pressure', 10)
        self.temperature_pub = self.create_publisher(Temperature, '/dvl/temperature', 10)
        self.raw_pub = self.create_publisher(UInt8MultiArray, '/dvl/df21', 10)
        self.ok_pub = self.create_publisher(Bool, '/dvl/ok', 10)
        self.create_timer(1.0 / POLL_HZ, self.on_timer)

    # ---------- 連線 ----------

    def connect(self):
        self.last_try = time.monotonic()
        try:
            sock = socket.create_connection((self.host, self.port), timeout=CONNECT_TIMEOUT_S)
        except OSError as e:
            self.get_logger().warn(f'連不上 DVL {self.host}:{self.port}：{e}，{RETRY_S:.0f} 秒後重試',
                                   throttle_duration_sec=30.0)
            return
        sock.setblocking(False)
        self.sock, self.stream = sock, Stream()
        self.last_rx = time.monotonic()
        self.get_logger().info(f'已連上 DVL {self.host}:{self.port}', throttle_duration_sec=60.0)

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = self.stream = None

    def read(self):
        """把 socket 裡現有的資料讀完（不等）。"""
        while self.sock is not None:
            try:
                chunk = self.sock.recv(4096)
            except BlockingIOError:
                return
            except OSError as e:
                self.get_logger().warn(f'DVL 連線出錯：{e}，重連')
                self.close()
                return
            if not chunk:
                self.get_logger().warn('DVL 關閉了連線，重連')
                self.close()
                return
            self.last_rx = time.monotonic()
            for kind, value in self.stream.feed(chunk):
                if kind == 'text':
                    self.on_text(value)
                elif value[0] == ID_DF21:
                    self.on_df21(value[1])

    # ---------- 資料 ----------

    def on_text(self, line):
        if line == 'CONFIRM':
            self.get_logger().warn('DVL 收到中斷指令（CONFIRM）、停止量測；沒有人確認的話約 60 秒後自己恢復',
                                   throttle_duration_sec=300.0)
        elif line != 'OK':
            self.get_logger().info(f'DVL：{line}', throttle_duration_sec=60.0)

    def on_df21(self, payload):
        msg = parse_df21(payload)
        if msg is None:
            return
        if self.serial and msg.serial != self.serial:
            self.get_logger().error(f'DVL 的序號是 {msg.serial}，預期 {self.serial}，資料不發布',
                                    throttle_duration_sec=10.0)
            return
        if not math.isfinite(msg.pressure):
            return
        self.last_data = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        self.depth_pub.publish(Float64(data=depth_m(msg.pressure, self.density, self.gravity)))
        pressure = FluidPressure(fluid_pressure=msg.pressure * 1e5)
        pressure.header.stamp, pressure.header.frame_id = stamp, 'dvl'
        self.pressure_pub.publish(pressure)
        temperature = Temperature(temperature=float(msg.temperature))
        temperature.header.stamp, temperature.header.frame_id = stamp, 'dvl'
        self.temperature_pub.publish(temperature)
        self.raw_pub.publish(UInt8MultiArray(data=payload))

    # ---------- 主迴圈 ----------

    def on_timer(self):
        now = time.monotonic()
        if self.sock is None:
            if now - self.last_try >= RETRY_S:
                self.connect()
        else:
            self.read()
            if self.sock is not None and now - self.last_rx > RECONNECT_S:
                self.get_logger().warn(f'連著 DVL 但 {RECONNECT_S:.0f} 秒沒收到任何東西，重連',
                                       throttle_duration_sec=300.0)
                self.close()
        ok = now - self.last_data < STALE_S
        if ok != self.ok:
            self.ok = ok
            if ok:
                self.get_logger().info('DVL 有資料了（DF21）')
            else:
                self.get_logger().warn('DVL 沒有資料：/dvl/depth 停止更新')
            self.publish_ok(now)
        elif now - self.last_ok_publish >= OK_PUBLISH_S:
            self.publish_ok(now)

    def publish_ok(self, now):
        self.last_ok_publish = now
        self.ok_pub.publish(Bool(data=self.ok))


def main():
    rclpy.init()
    node = Dvl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C、docker stop
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
