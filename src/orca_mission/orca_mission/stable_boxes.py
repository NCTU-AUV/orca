"""穩定的偵測框：模型漏看一兩幀、或分數掉一下，框不要跟著閃。只看畫面和航向，不管船在哪、東西在哪。

    ros2 run orca_mission stable_boxes                  跟著船跑，結果發在 /detections/stable。
                                                        recorder 會錄全部的 topic，所以也在 rosbag 裡
    ros2 run orca_mission stable_boxes --bag <rosbag 資料夾> [--out 結果.jsonl]
                                                        從錄好的 rosbag 重算，跟在船上跑是同一段程式

目前只記錄：任務程式讀的還是 /detections，不受影響。只做前視相機。

做法（StableBoxes），每一則 /detections 做一次：
1. ≥ START 的框照樣輸出，不多等。
2. 同一個東西（同名、方向差不多）0.5 秒內看到兩次 ≥ START 才算數。算數之後，分數掉到 KEEP 也收。
3. 算數的東西這一幀沒有框：用上一個框補，照航向的變化左右移，最多補 HOLD 秒。框的中心出了畫面就不補。
   不知道航向或相機內參時也不補：不知道該補在哪。

輸出（vision_msgs/Detection2DArray）跟 /detections 一樣，header 是這一幀的，差別在每個框：
    id              編號，同一個東西一直是同一個
    header.stamp    最後一次真的看到的拍攝時間。比外面那個 header 舊，就是補的
    score           這個東西到目前為止的最高分（這一幀的分數看 /detections）

用真船（2026-12-29，水下）和模擬的錄影試過、不值得所以沒放進來的：用框的移動速度預測、分數收到更低。數字在 README。
"""
import argparse
import glob
import json
import math
import os
import sys
import traceback
from dataclasses import dataclass, replace

from .perception import Intrinsics
from .vehicle import VehicleState, wrap

FRAME = 'camera_color_optical_frame'              # 前視相機，同 config/orca.yaml 的 cameras.front。船上、模擬都一樣
INFO = '/camera/camera/color/camera_info'
START = 0.5             # 這個分數以上才開始跟；任務程式平常也用這個門檻
KEEP = 0.4              # 跟著的東西，分數掉到這裡還收（/detections 最低就到這裡）
HOLD = 0.5              # 沒有框時最多補多久 [s]
REACH = 32              # 預期的位置差這麼多像素、再加框的四分之一以內，算同一個（畫面寬 640）


@dataclass(frozen=True)
class Box:
    id: int
    label: str
    score: float        # 到目前為止的最高分
    u: float            # 中心 [px]
    v: float
    w: float
    h: float
    seen: float         # 最後一次真的看到的拍攝時間 [s]


@dataclass
class _Track:
    box: Box
    heading: float      # 看到那一刻的航向 [deg]
    looks: int = 1      # 幾次 ≥ START


def turned(u, degrees, lens):
    """船往右轉 degrees 度之後，原本在 u 的東西在哪 [px]。不知道航向或相機內參時 NaN。"""
    if lens is None or not math.isfinite(degrees):
        return math.nan
    angle = math.atan((u - lens.cx) / lens.fx) - math.radians(degrees)
    return lens.cx + lens.fx * math.tan(angle) if abs(angle) < 1.5 else math.copysign(math.inf, angle)


class StableBoxes:
    """不 import ROS，可以單獨測。"""

    def __init__(self):
        self.tracks = []
        self.stamp = -math.inf
        self.last_id = 0

    def update(self, stamp, boxes, heading=math.nan, lens=None):
        """boxes：[(label, score, 中心 u, 中心 v, 寬, 高)]；heading：拍攝當下的航向 [deg]；lens：Intrinsics。→ [Box]"""
        if stamp < self.stamp:                          # 時鐘往回調、重播從頭開始
            self.tracks = []
        self.stamp = stamp
        self.tracks = [t for t in self.tracks if stamp - t.box.seen <= HOLD]
        due = [turned(t.box.u, wrap(heading - t.heading), lens) for t in self.tracks]
        pairs = []
        for i, t in enumerate(self.tracks):
            for j, (label, score, u, v, w, h) in enumerate(boxes):
                du, dv = abs(u - (due[i] if math.isfinite(due[i]) else t.box.u)), abs(v - t.box.v)
                if (label == t.box.label and score >= (KEEP if t.looks > 1 else START)
                        and du <= REACH + t.box.w / 4 and dv <= REACH + t.box.h / 4):
                    pairs.append((du + dv, i, j))
        match = {}
        for _, i, j in sorted(pairs):                   # 最近的先配
            if i not in match and j not in match.values():
                match[i] = j

        out = []
        for i, t in enumerate(self.tracks):
            if i in match:
                _, score, *where = boxes[match[i]]
                t.box = Box(t.box.id, t.box.label, max(t.box.score, score), *where, seen=stamp)
                t.heading, t.looks = heading, t.looks + (score >= START)
                out.append(t.box)
            elif t.looks > 1 and math.isfinite(due[i]) and 0 <= due[i] <= lens.width:
                left, right = max(0.0, due[i] - t.box.w / 2), min(float(lens.width), due[i] + t.box.w / 2)
                out.append(replace(t.box, u=(left + right) / 2, w=right - left))
        for j, (label, score, *where) in enumerate(boxes):
            if score >= START and j not in match.values():
                self.last_id += 1
                self.tracks.append(_Track(Box(self.last_id, label, score, *where, seen=stamp), heading))
                out.append(self.tracks[-1].box)
        return out


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Feed:
    """ROS 訊息 → StableBoxes。線上和從 rosbag 重算用同一份。時間都看訊息的 stamp，不看收到的時間：回放錄影時也對得上。"""

    def __init__(self, water=1.0):
        self.water = water
        self.stable = StableBoxes()
        self.vehicle = VehicleState()                   # 只拿來記航向
        self.lens = None

    def on_imu(self, m):
        t = seconds(m.header.stamp)
        if t < self.vehicle.yaw_t:                      # 時鐘往回調：以前的航向時間都在未來
            self.vehicle.history.clear()
        q = m.orientation
        self.vehicle.on_orientation(t, q.x, q.y, q.z, q.w)
        if self.vehicle.yaw0 is None:
            self.vehicle.zero_here()

    def on_camera_info(self, m):
        if m.width and m.height and m.k[0] > 0:
            self.lens = Intrinsics(m.width, m.height, m.k[0] * self.water, m.k[4] * self.water, m.k[2], m.k[5])

    def on_detections(self, m):
        """→ (拍攝時間, [Box])；不是前視相機的回傳 None。"""
        if m.header.frame_id != FRAME:
            return None
        stamp = seconds(m.header.stamp)
        boxes = [(d.results[0].hypothesis.class_id, d.results[0].hypothesis.score, d.bbox.center.position.x,
                  d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y) for d in m.detections if d.results]
        return stamp, self.stable.update(stamp, boxes, self.vehicle.heading_at(stamp), self.lens)

    def topics(self):
        """topic → (訊息種類, 處理的函式)。"""
        from sensor_msgs.msg import CameraInfo, Imu
        from vision_msgs.msg import Detection2DArray
        return {'/mavros/imu/data': (Imu, self.on_imu),
                INFO: (CameraInfo, self.on_camera_info),
                '/detections': (Detection2DArray, self.on_detections)}


def to_message(header, boxes):
    from rclpy.time import Time
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

    out = Detection2DArray(header=header)
    now = seconds(header.stamp)
    for b in boxes:
        d = Detection2D(id=str(b.id), results=[ObjectHypothesisWithPose()])
        d.header.frame_id = header.frame_id
        d.header.stamp = header.stamp if b.seen == now else Time(nanoseconds=round(b.seen * 1e9)).to_msg()
        d.results[0].hypothesis.class_id, d.results[0].hypothesis.score = b.label, float(b.score)
        d.bbox.center.position.x, d.bbox.center.position.y = float(b.u), float(b.v)
        d.bbox.size_x, d.bbox.size_y = float(b.w), float(b.h)
        out.detections.append(d)
    return out


# ---------- 從 rosbag 重算 ----------

def bag_files(bag):
    """rosbag 資料夾 → 裡面的檔案，照錄的順序。還在錄、或沒正常收尾的資料夾沒有 metadata.yaml。"""
    import yaml

    if not os.path.isdir(bag):
        return [bag]
    try:
        with open(os.path.join(bag, 'metadata.yaml'), encoding='utf-8') as f:
            names = list(yaml.safe_load(f)['rosbag2_bagfile_information']['relative_file_paths'])
    except Exception:                           # 沒有，或沒寫完
        names = sorted((os.path.basename(f) for f in glob.glob(os.path.join(bag, '*.mcap'))),
                       key=lambda f: (len(f), f))               # …_9 在 …_10 前面
    return [os.path.join(bag, name) for name in names]


def replay(bag, feed):
    """rosbag 資料夾（或一個 .mcap）→ 一則一則的 (拍攝時間, [Box])。
    一個檔一個檔讀：有檔案不見或壞掉時印出來，從下一個繼續。"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message

    table = feed.topics()
    for path in bag_files(bag):
        reader = rosbag2_py.SequentialReader()
        try:
            reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
            reader.set_filter(rosbag2_py.StorageFilter(topics=list(table)))
            while reader.has_next():
                topic, data, _ = reader.read_next()
                kind, handle = table[topic]
                try:
                    result = handle(deserialize_message(data, kind))
                except Exception as e:                  # 同 run_node：一則壞的跳過，後面照樣算
                    print(f'注意：{path} 有一則 {topic} 壞了，跳過：{e}', file=sys.stderr)
                    continue
                if result:
                    yield result
        except RuntimeError as e:
            print(f'注意：{path} 讀不到（或只讀到一部分），結果不完整：{e}', file=sys.stderr)


def run_node(feed):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from vision_msgs.msg import Detection2DArray

    class StableBoxesNode(Node):
        def __init__(self):
            super().__init__('stable_boxes')
            self.pub = self.create_publisher(Detection2DArray, '/detections/stable', 10)
            for topic, (kind, handle) in feed.topics().items():
                self.create_subscription(kind, topic, lambda m, handle=handle: self.on(handle, m),
                                         qos_profile_sensor_data)

        def on(self, handle, m):
            try:
                result = handle(m)
                if result:
                    self.pub.publish(to_message(m.header, result[1]))
            except Exception:                   # 一則訊息有問題，不要讓後面整趟都沒有
                self.get_logger().error(traceback.format_exc(), throttle_duration_sec=10)

    rclpy.init()
    node = StableBoxesNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    import rclpy.utilities

    ap = argparse.ArgumentParser(description='穩定的偵測框：只聽、只發 /detections/stable，不控制船')
    ap.add_argument('--bag', help='從這個 rosbag 資料夾重算，不起節點')
    ap.add_argument('--out', help='--bag 的結果寫到這個檔案，一行一幀的 JSON')
    ap.add_argument('--water', type=float, default=1.0, metavar='倍',
                    help='焦距乘上這麼多。相機內參是在空氣中校正的話，實船在水裡給 1.33（模擬不用）')
    args = ap.parse_args(argv if argv is not None else rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if args.out and not args.bag:
        ap.error('--out 要跟 --bag 一起用')
    feed = Feed(args.water)
    if not args.bag:
        return run_node(feed)
    frames = boxes = filled = 0
    with open(args.out or os.devnull, 'w', encoding='utf-8') as out:
        for stamp, found in replay(args.bag, feed):
            frames, boxes = frames + 1, boxes + len(found)
            filled += sum(b.seen < stamp for b in found)
            out.write(json.dumps({'stamp': stamp, 'boxes': [vars(b) for b in found]}, ensure_ascii=False) + '\n')
    if not frames:
        sys.exit(f'沒有可以用的偵測：rosbag 裡要有 /detections（{FRAME}）')
    print(f'{frames} 幀，輸出 {boxes} 個框，其中 {filled} 個是補的，{feed.stable.last_id} 個編號')


if __name__ == '__main__':
    main()
