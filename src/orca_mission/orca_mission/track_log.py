"""地標（桿子、門、桶子）追蹤的記錄節點：只聽、只記，不發任何控制，任務程式也不讀它的輸出。

    ros2 run orca_mission track_log                     跟著船跑，結果發在 /tracks（std_msgs/String，JSON）。
                                                        recorder 會錄全部的 topic，所以也在 rosbag 裡
    ros2 run orca_mission track_log --bag <rosbag 資料夾> [--out 結果.jsonl]
                                                        從錄好的 rosbag 重算，跟在船上跑是同一段程式

輸入：偵測節點的 /detections/raw（低分的框和量到的顏色；舊的 rosbag 沒有，就用 /detections，名字只能靠模型）、mavros 的
航向和深度、相機內參；推算位置用 /auv_control 送出去的推力（localizer.py）。

座標（zero 框）的原點是解鎖那一刻的位置；水面、方位 0 跟 adapter 歸零的一樣：adapter 送給飛控的目標（/mavros/setpoint_raw/*）
減掉 /auv_control 的目標就是。定深、定航向時每秒至少送一次，所以解鎖後一兩秒內就知道。在那之前（或一直沒有定深），
第一次解鎖、或解鎖時在水面，就當作剛歸零（mission 是這樣）；開始時船已經解鎖、或又解鎖一次而且比上次的水面深，
就是不知道水面在哪，深度不能用，距離只能用框高估。

每一則偵測（前視相機）輸出一筆 JSON：
    t        拍攝時間                 heading   航向 [deg]
    run      第幾段，見下面           armed     是不是解鎖著
    depth    深度 [m]，不知道時 null   odom      false：沒有 /auv_control，不知道船怎麼動（位置很不準）
    pose     船的推算位置 [x, y]      fix       看地標修正了多少 [x, y]：船的位置是 pose + fix
    boxes    這一幀看到幾個           tracks    每一個，欄位見 tracker.TrackInfo，差別是 bearing 相對船頭（和 dist
                                                一樣從相機算）、last_t 換成 age（幾秒沒看到）
解鎖、換了方位 0、時鐘往回調時從頭開始，算新的一段：座標、地標都是新的，不能跟前一段比。
"""
import argparse
import dataclasses
import glob
import json
import math
import os
import sys
import traceback
from collections import deque

import yaml

from .localizer import Localizer
from .perception import Perception
from .tracker import ORANGE, Tracker, observations
from .vehicle import Command, VehicleState, clamp, wrap

CONTROL_STALE_S = 0.5       # 這麼久沒收到 /auv_control 當作沒有推力
UNDER_WATER_M = 0.15        # 再次解鎖時比上次的水面深這麼多：不是浮在水面
CAM_FORWARD_M = 0.225       # 前視相機在船的轉動中心前面多少（sim/models/orca_cam/model.sdf；實機還沒量）
POSE_HISTORY_S = 5.0
TARGET_STEADY_S = 0.3       # adapter 送出目標的前、後這麼久，/auv_control 的目標都沒變，才拿來回推零點（見 on_setpoint）
YAW0_OFF_DEG = 1.0          # 回推的方位 0 差這麼多才換：換了之後，之前記的位置都不能用


def _r(v, n=3):
    """JSON 沒有 NaN。"""
    return round(v, n) if math.isfinite(v) else None


class TrackLog:
    """訊息 → 追蹤結果。不 import ROS：線上（節點）和離線（rosbag）用同一份。時間都是秒，跟影像的 stamp 同一個時鐘。"""

    def __init__(self, cameras, odom=None, cfg=None, water=1.0):
        self.water = water
        self.perception = Perception(cameras)
        self.vehicle = VehicleState()
        self.odom = odom
        self.tracker = Tracker(cfg)
        self.armed = None
        self.dived = False          # 解鎖過：之後上鎖的地方可能在水裡，不能當作水面
        self.control = (-math.inf, None)
        self.targets = {}           # 'depth'／'yaw' → (/auv_control 的目標, 從什麼時候開始是這個數字)
        self.setpoints = {}         # 'depth'／'yaw' → (adapter 送給飛控的目標, 收到的時間)，等著確認
        self.raw = False            # 收過 /detections/raw：之後不看 /detections，那是同一次推論的一部分
        self.run = -1
        self.problem = ''           # 這一則偵測為什麼不能用
        self._start()

    def _start(self):
        """現在的位置當作原點，地標全部重來。"""
        self.run += 1
        self.loc = Localizer(self.odom)
        self.poses = deque([(-math.inf, 0.0, 0.0)])
        self.tracker.reset()

    # ---------- 輸入 ----------

    def on_state(self, t, connected, armed, mode):
        self.vehicle.on_state(t, connected, armed, mode)
        if not connected:                       # 斷線時 mavros 送的 armed 一律是 false，不是真的上鎖
            return
        if armed and self.armed is False:
            self._start()
            if not self.dived or self.vehicle.depth(t) <= UNDER_WATER_M:
                self.vehicle.zero_here()
            else:                               # 可能還在水裡，也可能上次是在岸上解鎖：等 adapter 的目標才知道
                self.vehicle.surface = None
        self.armed = armed
        self.dived = self.dived or armed

    def on_rel_alt(self, t, rel_alt):
        self.vehicle.on_rel_alt(t, rel_alt)
        if self.vehicle.surface is None and self.armed is False and not self.dived:
            self.vehicle.surface = self.vehicle.fc_depth

    def on_orientation(self, t, x, y, z, w):
        if t < self.vehicle.yaw_t - 1.0:        # 時鐘被往回調（校時）：以前的紀錄時間都在未來，全部不能用
            self.vehicle.history.clear()
            self.control = (-math.inf, None)
            self.targets.clear()
            self._start()
        self.vehicle.on_orientation(t, x, y, z, w)
        if self.vehicle.yaw0 is None:
            self.vehicle.zero_here()
            if self.armed is not False or self.dived:   # 可能已經在水裡：不知道水面在哪
                self.vehicle.surface = None
        self._move(t)

    def on_control(self, t, surge, sway):
        """推力，跟 adapter 送出去的一樣限制在 [-1, 1]、NaN 當 0。"""
        self.control = (t, Command(surge=clamp(surge, 1.0), sway=clamp(sway, 1.0)))

    def on_target(self, t, key, value):
        """/auv_control 的目標：key 是 'depth' [m] 或 'yaw' [deg]。"""
        if value != self.targets.get(key, (None,))[0]:
            self.targets[key] = (value, t)
            self.setpoints.pop(key, None)
        elif key in self.setpoints and t - self.setpoints[key][1] >= TARGET_STEADY_S:
            self._zero(key, self.setpoints.pop(key)[0], value)

    def on_setpoint(self, t, sent, key, value):
        """adapter 在 sent 送給飛控的目標（飛控座標：深度 [m] 往下為正、yaw_enu [rad]），t 收到。

        跟它對應的 /auv_control 可能還沒收到（卡住一下，兩個 topic 的先後就會顛倒），配錯的話零點會差一整步，地標也全部
        重來。所以先記著，之後的 /auv_control 也一直沒變才用。"""
        steady = sent - self.targets.get(key, (0.0, math.inf))[1] >= TARGET_STEADY_S
        if steady and value != self.setpoints.get(key, (None,))[0]:
            self.setpoints[key] = (value, t)

    def _zero(self, key, setpoint, target):
        """adapter 歸零時的深度、方位。"""
        v = self.vehicle
        if key == 'depth':
            v.surface = setpoint - target
            return
        yaw0 = setpoint + math.radians(target)
        off = wrap(math.degrees(yaw0 - v.yaw0)) if v.yaw0 is not None else 0.0
        if abs(off) > YAW0_OFF_DEG:
            v.yaw0 = yaw0
            v.history = deque((when, wrap(h + off)) for when, h in v.history)
            self._start()

    def odom_ok(self, t):
        return t - self.control[0] <= CONTROL_STALE_S

    def _move(self, t):
        """跟著航向的頻率（20 Hz）推算位置。"""
        thrust = self.control[1] if self.armed and self.odom_ok(t) else None
        if thrust and self.vehicle.mode not in ('STABILIZE', 'ALT_HOLD'):
            thrust = Command()                  # 飛控在別的模式時 adapter 送中位
        self.loc.update(t, self.vehicle.heading(t), thrust)
        self.poses.append((t, *self.loc.pose))
        while len(self.poses) > 1 and t - self.poses[0][0] > POSE_HISTORY_S:
            self.poses.popleft()

    def pose_at(self, t):
        """影像拍攝那一刻的推算位置（最近的一筆，20 Hz 的間隔內船走不到 3 公分）。"""
        for when, x, y in reversed(self.poses):
            if when <= t:
                return x, y
        return self.poses[0][1:]

    def on_camera_info(self, camera, width, height, k):
        """內參是在空氣中校正的話，水裡看到的東西會放大約 1.33 倍，焦距要乘上 water。"""
        k = list(k)
        k[0], k[4] = k[0] * self.water, k[4] * self.water
        self.perception.on_camera_info(camera, width, height, k)

    def on_raw(self, record):
        """/detections/raw 的內容（JSON 解開的 dict，格式見 orca_perception/detector.py）。"""
        boxes, colours = [tuple(b[:6]) for b in record['boxes']], [b[6] for b in record['boxes']]
        self.raw = True
        return self._on_frame(record['stamp'], record['frame_id'], boxes, colours)

    def on_detections(self, stamp, frame_id, detections):
        """/detections：[(label, score, 中心 u, 中心 v, 寬, 高)]。有 /detections/raw 就不用它。"""
        return None if self.raw else self._on_frame(stamp, frame_id, detections, [None] * len(detections))

    def _on_frame(self, stamp, frame_id, detections, colours):
        """→ 這一幀的紀錄（dict）。不是前視相機、或還不能用時 None（不能用的原因在 self.problem）。"""
        self.problem = ''
        cam = self.perception.by_frame_id.get(frame_id)
        if cam is None:
            self.problem = f'偵測的 frame_id「{frame_id}」不在 config 的相機裡'
            return None
        if not cam.forward_looking:
            return None
        if cam.name not in self.perception.intrinsics:
            self.problem = f'還沒收到相機 {cam.name} 的 camera_info'
            return None
        v = self.vehicle
        heading = v.heading_at(stamp)
        if not math.isfinite(heading):
            self.problem = '拍攝那一刻沒有航向：收不到 /mavros/imu/data，或影像的時間跟這台的時間差太多'
            return None
        sightings = self.perception.on_detections(stamp, frame_id, detections, v.heading_at)
        odom = self.loc.cfg
        colour = {d[:4]: rgb for d, rgb in zip(detections, colours)}    # sightings 照分數排過，順序不一樣
        obs = observations(sightings, v.depth(stamp) + odom.cam_offset, odom.floor, odom.pole_max,
                           self.tracker.cfg, [colour[s.label, s.score, s.u, s.v] for s in sightings])
        pose = self.pose_at(stamp)
        odom_ok = self.odom_ok(stamp)
        a = math.radians(heading)               # 地標的位置是從相機量的，船原地轉的時候相機也會移動
        cam = (CAM_FORWARD_M * math.cos(a), CAM_FORWARD_M * math.sin(a))
        self.tracker.update(stamp, pose, obs, lost=not odom_ok, cam=cam)
        tracks = []
        for tr in self.tracker.tracks():
            d = {key: _r(value) if isinstance(value, float) else value
                 for key, value in dataclasses.asdict(tr).items() if key not in ('probs', 'colour', 'last_t')}
            d['probs'] = {label: _r(p) for label, p in tr.probs.items()}
            d['colour'] = tr.colour and [_r(v, 2) for v in tr.colour]
            d.update(bearing=_r(wrap(tr.bearing - heading), 1), age=_r(stamp - tr.last_t, 2))
            tracks.append(d)
        return {'t': _r(stamp), 'run': self.run, 'armed': self.armed, 'depth': _r(v.depth(stamp), 2), 'odom': odom_ok,
                'pose': [_r(p, 2) for p in pose], 'fix': [_r(p, 2) for p in self.tracker.x[:2]],
                'heading': _r(heading, 1), 'boxes': len(obs), 'tracks': tracks}


# ---------- ROS 訊息 ----------

def topics(cameras):
    """→ {topic: (訊息類別, 把訊息交給 TrackLog 的函式)}。節點和 rosbag 共用。函式的參數是（log, 收到的時間, 訊息）。"""
    from mavros_msgs.msg import AttitudeTarget, GlobalPositionTarget, State
    from sensor_msgs.msg import CameraInfo, Imu
    from std_msgs.msg import Float64, String
    from vision_msgs.msg import Detection2DArray

    from orca_msgs.msg import AuvControl

    def sent(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_imu(log, t, m):
        q = m.orientation
        log.on_orientation(t, q.x, q.y, q.z, q.w)

    def on_control(log, t, m):
        push = m.mode != AuvControl.MODE_MANUAL         # MANUAL 時 adapter 送中位，推進器不出力
        log.on_control(t, m.surge if push else 0.0, m.sway if push else 0.0)
        log.on_target(t, 'depth', m.target_depth)
        log.on_target(t, 'yaw', m.target_yaw)

    def on_attitude(log, t, m):
        log.on_setpoint(t, sent(m), 'yaw', 2 * math.atan2(m.orientation.z, m.orientation.w))

    def on_detections(log, t, m):
        dets = [(d.results[0].hypothesis.class_id, d.results[0].hypothesis.score, d.bbox.center.position.x,
                 d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y) for d in m.detections if d.results]
        return log.on_detections(sent(m), m.header.frame_id, dets)

    table = {
        '/mavros/state': (State, lambda log, t, m: log.on_state(t, m.connected, m.armed, m.mode)),
        '/mavros/global_position/rel_alt': (Float64, lambda log, t, m: log.on_rel_alt(t, m.data)),
        '/mavros/imu/data': (Imu, on_imu),
        '/auv_control': (AuvControl, on_control),
        '/mavros/setpoint_raw/global': (GlobalPositionTarget,
                                        lambda log, t, m: log.on_setpoint(t, sent(m), 'depth', -m.altitude)),
        '/mavros/setpoint_raw/attitude': (AttitudeTarget, on_attitude),
        '/detections': (Detection2DArray, on_detections),
        '/detections/raw': (String, lambda log, t, m: log.on_raw(json.loads(m.data))),
    }
    for cam in cameras:
        if cam.forward_looking:
            table[cam.info_topic] = (CameraInfo, lambda log, t, m, name=cam.name:
                                     log.on_camera_info(name, m.width, m.height, m.k))
    return table


def bag_files(bag):
    """rosbag 資料夾 → 裡面的檔案，照錄的順序。還在錄、或沒正常收尾的資料夾沒有 metadata.yaml。"""
    if not os.path.isdir(bag):
        return [bag]
    try:
        with open(os.path.join(bag, 'metadata.yaml'), encoding='utf-8') as f:
            names = list(yaml.safe_load(f)['rosbag2_bagfile_information']['relative_file_paths'])
    except Exception:                           # 沒有，或沒寫完
        names = sorted((os.path.basename(f) for f in glob.glob(os.path.join(bag, '*.mcap'))),
                       key=lambda f: (len(f), f))               # …_9 在 …_10 前面
    return [os.path.join(bag, name) for name in names]


def messages(bag, names):
    """→ (topic, 內容, 時間 [ns])。一個檔一個檔讀：有檔案不見或壞掉時印出來，從下一個繼續。"""
    import rosbag2_py

    for path in bag_files(bag):
        reader = rosbag2_py.SequentialReader()
        try:
            reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
            reader.set_filter(rosbag2_py.StorageFilter(topics=names))
            while reader.has_next():
                yield reader.read_next()
        except RuntimeError as e:
            print(f'注意：{path} 讀不到（或只讀到一部分），結果不完整：{e}', file=sys.stderr)


def replay(bag, cameras, odom=None, cfg=None, water=1.0):
    """rosbag 資料夾（或一個 .mcap）→ 一筆一筆的紀錄。"""
    from rclpy.serialization import deserialize_message

    table = topics(cameras)
    log = TrackLog(cameras, odom, cfg, water)
    bad = 0
    for topic, data, nanosec in messages(bag, list(table)):
        kind, handle = table[topic]
        try:
            record = handle(log, nanosec * 1e-9, deserialize_message(data, kind))
        except Exception:                       # 跟線上一樣：一則訊息有問題，不要讓後面整趟都沒算到
            if not bad:
                traceback.print_exc()
            bad += 1
            continue
        if record:
            yield record
    if bad:
        print(f'注意：有 {bad} 則訊息處理不了，跳過了（上面是第一則的錯誤）', file=sys.stderr)


def summary(record):
    """一筆紀錄裡承認的地標，給人看的一行一個。"""
    lines = []
    for k in record['tracks']:
        if not k['confirmed']:
            continue
        like = f'，最像 {max(k["probs"], key=k["probs"].get)}' if k['prob'] else ''
        name = k['label'] or f'不知道（{k["kind"]}{like}）'
        how = ('' if k['kind'] != 'flare' else '，看高度' if k['label'] == ORANGE and k['tall']
               else '，比過顏色' if k['compared'] else '，只聽模型的')
        lines.append(f'  {k["id"]:3d} 號  {name}（{k["prob"]:.0%}{how}）  在 ({k["x"]:+.1f}, {k["y"]:+.1f}) ± {k["sigma"]:.1f} m'
                     f'，看到 {k["hits"]} 次，{k["age"]:.0f} 秒前')
    return '\n'.join(lines) or '  沒有'


def count(runs, record):
    """runs：第幾段 → [第一筆, 最後一筆, 幾筆]，只算解鎖著的：上鎖之後位置越來越不準。都沒解鎖的那段全部算。"""
    run = runs.get(record['run'])
    if not run or record['armed'] and not run[0]['armed']:
        runs[record['run']] = [record, record, 1]
    elif record['armed'] or not run[0]['armed']:
        run[1:] = record, run[2] + 1


def report(runs):
    lines = []
    for i, (first, last, n) in runs.items():
        name = f'第 {i} 段' if i else '開始錄時已經解鎖' if last['armed'] else '解鎖之前'
        depth = '，不知道深度' if last['armed'] and last['depth'] is None else ''
        lines.append(f'{name}（{last["t"] - first["t"]:.0f} 秒，{n} 幀{depth}），最後承認的地標：\n{summary(last)}')
    return '\n'.join(lines)


def run_node(cameras, odom, water):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    class TrackLogNode(Node):
        def __init__(self):
            super().__init__('track_log')
            self.log = TrackLog(cameras, odom, water=water)
            self.pub = self.create_publisher(String, '/tracks', 10)
            for topic, (kind, handle) in topics(cameras).items():
                self.create_subscription(kind, topic, lambda m, handle=handle: self.on(handle, m),
                                         qos_profile_sensor_data)

        def on(self, handle, m):
            self.log.problem = ''
            try:
                record = handle(self.log, self.get_clock().now().nanoseconds * 1e-9, m)
            except Exception:               # 一則訊息有問題，不要讓後面整趟都沒記到
                self.get_logger().error(traceback.format_exc(), throttle_duration_sec=10)
                return
            if self.log.problem:
                self.get_logger().warn(self.log.problem, throttle_duration_sec=10)
            if record:
                self.pub.publish(String(data=json.dumps(record, ensure_ascii=False)))

    rclpy.init()
    node = TrackLogNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    import rclpy.utilities

    from .node import find_config, load_config
    ap = argparse.ArgumentParser(description='地標追蹤的記錄：只聽、只記，不控制船')
    ap.add_argument('--bag', help='從這個 rosbag 資料夾重算，不起節點')
    ap.add_argument('--out', help='--bag 的結果寫到這個檔案，一行一筆 JSON')
    ap.add_argument('--config', help='config/orca.yaml 的路徑')
    ap.add_argument('--water', type=float, default=1.0, metavar='倍',
                    help='焦距乘上這麼多。相機內參是在空氣中校正的話，實船的資料給 1.33（模擬不用）')
    args = ap.parse_args(argv if argv is not None else rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if args.out and not args.bag:
        ap.error('--out 要跟 --bag 一起用')
    cameras, _, _, odom = load_config(find_config(args.config))
    if not args.bag:
        return run_node(cameras, odom, args.water)
    runs = {}
    with open(args.out or os.devnull, 'w', encoding='utf-8') as out:
        for record in replay(args.bag, cameras, odom, water=args.water):
            count(runs, record)
            if args.out:
                out.write(json.dumps(record, ensure_ascii=False) + '\n')
    if not runs:
        sys.exit('沒有可以用的偵測：rosbag 裡要有 /detections、/mavros/imu/data 和前視相機的 camera_info')
    print(report(runs))


if __name__ == '__main__':
    main()
