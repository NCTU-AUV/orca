#!/usr/bin/env python3
"""mission：載入一棵行為樹（trees/*.yaml）並執行。

    ros2 run orca_mission mission gate_pass                      # 實機：開始前列檢查清單、等 Enter
    ros2 run orca_mission mission gate_pass --no-checklist       # 模擬
    ros2 run orca_mission mission gate_pass --start-delay 60     # AUV 獨自跑：不等 Enter，倒數 60 秒才開始
    ros2 run orca_mission mission gate_pass --print-checklist    # 只印出檢查清單（啟動前先在岸上確認）
    ros2 run orca_mission mission gate_pass -p depth=0.5 -p pass_s=20

一個節點、一條執行緒（SingleThreadedExecutor），資料流：

  /mavros/state、rel_alt、imu/data ─> VehicleState ─┐
  /detections ＋ 各相機 camera_info ─> Perception ──┤
  /kill_switch ─────────────────────────────────────┴─> Snapshot（每次 tick 一份，唯讀）
                                                          │
           行為樹 10 Hz（任務層：順序、重試、逾時、就緒檢查、歸零、解鎖）
                                                          │ start／status／cancel
           TaskRunner 20 Hz（執行器、限幅、限制轉速）──> /auv_control（唯一發布者）

- 控制只經 /auv_control；mavros 的 topic 只讀。adapter（orca_bridge）不改。
- kill switch（環境變數 ORCA_KILL_SWITCH=1，deploy/jetson 有設）：開始前要收到 /kill_switch 而且磁鐵在
  （WaitReady），kill 中不解鎖（Arm）。流程中 kill 由 orca_safety 的 kill_switch 直接讓飛控上鎖，
  這裡跟一般的「流程中被上鎖」一樣收尾。
- 收尾一定要做：樹結束（成功或失敗）、飛控在流程中上鎖、程式出錯、Ctrl-C、Ctrl-Z、Ctrl-\\、SIGHUP、
  SIGTERM → MANUAL、全 0、DISARM，等飛控上鎖。adapter 的看門狗在 0.5 秒沒收到指令時只送中位，
  船停在水裡維持深度，5 秒還沒恢復而且解鎖著才上鎖；5 秒太晚，所以這裡還是要自己上鎖。
- 終端機（stdout）可能比 mission 早消失，CSV 的磁碟可能滿：寫不出去都不能讓任務或收尾中斷（say、log_row）。
- 訊號的 handler 只記旗標，由迴圈在兩次 spin_once 之間檢查（見 on_signal），不在 handler 裡丟例外。
- 上鎖之後等船浮上水面（深度 ≤ SURFACE_DEPTH 持續 SURFACE_HOLD_S 秒，最多 SURFACE_TIMEOUT 秒，
  再按一次 Ctrl-C 跳過）才結束：CSV 和 rosbag 都錄到上浮的過程。
- 狀態：/mission/status（std_msgs/String，JSON，2 Hz）；py_trees_ros 的樹快照
  （py-trees-tree-watcher 可以即時看）；CSV 記錄到 <樹>_<日期_時間>.csv（20 Hz）：實機在目前場次的
  mission/（deploy/laptop/logs/session/<場次>/mission/），模擬在容器的 /logs（deploy/sim/logs/mission/）。
- 標記（/session/marker）：開始時一筆（帶程式版本），每換一個步驟一筆（「<run> → 下潛」），結束（上浮後）一筆，
  內容都有 run 的名稱，實機用 deploy/slice.sh --match <名稱> 從場次的 rosbag 切出這次任務。
"""
import argparse
import csv
import json
import math
import os
import signal
import sys
import time
import traceback
from dataclasses import replace

import py_trees
import py_trees_ros
import rclpy
import yaml
from mavros_msgs.msg import ManualControl, State
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Imu
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool, Trigger
from vision_msgs.msg import Detection2DArray

from orca_msgs.msg import AuvControl
from orca_session.session import Marker, git_version
from orca_session.session import log_dir as session_log_dir

from .bt.behaviours import Context
from .bt.loader import TreeError, build, find_tree, read
from .localizer import Localizer, OdomConfig, describe_flares
from .perception import BUCKET_SOURCE, FILL_LABEL, MAT_SOURCE, CameraConfig, Perception
from .snapshot import Snapshot
from .task_runner import Mode, TaskRunner
from .vehicle import Limits, Shaper, SurfaceWatch, VehicleState

CONTROL_HZ = 20
TICK_HZ = 10
SURFACE_DEPTH = 0.05    # 收尾等上浮：深度（相對歸零時的水面）≤ 這個值、
SURFACE_HOLD_S = 1.0    # 持續這麼久算浮上來了
SURFACE_TIMEOUT = 30.0  # 最多等幾秒
FINISH_MIN_S = 0.5      # 收尾：至少送這麼久的 MANUAL，這之後收到的飛控狀態才算數
NEXT_STATE_S = 1.5      # /mavros/state 跟著飛控心跳，1 Hz：最多等這麼久會有下一筆
KILL_SWITCH_STALE_S = 1.0   # /kill_switch 是 10 Hz，超過這麼久沒收到當成不知道
CONTROL_TOPIC = '/auv_control'
MODES = {'MANUAL': AuvControl.MODE_MANUAL, 'STABILIZE': AuvControl.MODE_STABILIZE,
         'DEPTH_HOLD': AuvControl.MODE_DEPTH_HOLD}
ARMS = {'': AuvControl.ARM_NO_CHANGE, 'ARM': AuvControl.ARM, 'DISARM': AuvControl.DISARM}


def say(*args, **kw):
    """print，但寫不出去（終端機關了、接的 tee 結束了）不丟例外：收尾的 DISARM 不能因為印不出一行字就沒送。"""
    try:
        print(*args, flush=True, **kw)
    except OSError:
        pass


def say_traceback():
    say(traceback.format_exc(), end='', file=sys.stderr)


class ServiceCall:
    """非同步呼叫一個服務（Trigger、SetBool 這類有 success、message 的），給行為樹的節點輪詢。
    用在 Zero（/auv_adapter/zero）、DropBall（/ball_dropper/set_hold）。"""

    def __init__(self, client, request, who):
        self.client, self.request, self.who = client, request, who
        self.future, self.error = None, None
        self.t0 = time.monotonic()

    def done(self):
        if self.error:
            return True
        if self.future is None:
            if self.client.service_is_ready():
                self.future = self.client.call_async(self.request)
            elif time.monotonic() - self.t0 > 3.0:
                self.error = f'找不到 {self.client.srv_name}，{self.who} 有在跑嗎？'
                return True
            return False
        if not self.future.done() and time.monotonic() - self.t0 > 8.0:
            self.error = f'{self.client.srv_name} 沒有回覆'
            return True
        return self.future.done()

    def result(self):
        if self.error:
            return False, self.error
        res = self.future.result()
        return (res.success, res.message) if res else (False, '沒有回覆')


def load_config(path):
    """→ (相機列表, Limits, comms 設定 dict, OdomConfig)。"""
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f) or {}
    cams = [CameraConfig(name=name, **c) for name, c in (cfg.get('cameras') or {}).items()]
    yaw = os.environ.get('ORCA_BOTTOM_IMAGE_YAW')       # 實機底部相機裝的方向（deploy/jetson/compose.yaml）
    if yaw:
        cams = [replace(c, image_yaw=float(yaw)) if c.name == 'bottom' else c for c in cams]
    comms = {'flare_order_topic': '/comms/flare_order', **(cfg.get('comms') or {})}
    return cams, Limits(**(cfg.get('limits') or {})), comms, OdomConfig(**(cfg.get('odometry') or {}))


def find_config(path):
    if path:
        return path
    for d in (os.environ.get('ORCA_MISSION_CONFIG_DIR', ''),
              os.path.join(os.path.dirname(__file__), '..', 'config')):
        p = os.path.join(d, 'orca.yaml')
        if d and os.path.isfile(p):
            return p
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('orca_mission'), 'config', 'orca.yaml')


class MissionNode(Node):
    def __init__(self, spec, cameras, limits, interactive, run_name, log_path, comms=None, odom=None,
                 start_delay=0.0, kill_switch=False):
        super().__init__('mission')
        self.tree_name = spec.get('name', 'mission')
        self.run_name = run_name
        self.mark = Marker(self, 'mission')
        self.step = None                # 最後一筆步驟標記是哪個節點（見 mark_step）
        self.vehicle = VehicleState()
        self.perception = Perception(cameras)
        self.runner = TaskRunner(Shaper(limits), log=self.say, localizer=Localizer(odom))
        self.detections_t = -math.inf
        self.kill = (None, -math.inf)    # (/kill_switch 的值, 收到的時間)
        self.dropper_holding = None     # /ball_dropper/holding
        self.flare_order = ''           # 水下通訊收到的 flare 順序（config 的 comms.flare_order_topic）
        self.snap = self.snapshot()
        self.was_armed = False
        self.state_seen = -math.inf     # 最後一次收到 /mavros/state（time.monotonic()）
        self.done = None                # (成功與否, 訊息)，樹結束或中止後才有
        self.last_tip = None

        self.pub = self.create_publisher(AuvControl, CONTROL_TOPIC, 10)
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.zero_client = self.create_client(Trigger, '/auv_adapter/zero')
        self.dropper_client = self.create_client(SetBool, '/ball_dropper/set_hold')
        # 放球指令（DropBall confirm: false）：false 放開、true 吸住；volatile，晚起來的節點收不到舊的放開
        self.dropper_cmd_pub = self.create_publisher(Bool, '/ball_dropper/command', 10)
        self.create_subscription(Bool, '/ball_dropper/holding', self.on_dropper, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        order_topic = (comms or {}).get('flare_order_topic', '/comms/flare_order')
        self.create_subscription(String, order_topic, self.on_flare_order, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # 收尾要用的（送 DISARM 的 timer、上鎖狀態、深度）不放在預設的 callback group：rclpy 取訊息時出錯的話，
        # 那個 MutuallyExclusiveCallbackGroup 會一直算在忙，裡面的 timer、訂閱都不再執行，DISARM 就送不出去。
        # Reentrant 沒有「忙」的狀態；只有一條執行緒，callback 還是一次跑一個
        finishing = ReentrantCallbackGroup()
        self.create_subscription(State, '/mavros/state', self.on_state, qos_profile_sensor_data,
                                 callback_group=finishing)
        self.create_subscription(Float64, '/mavros/global_position/rel_alt',
                                 lambda m: self.vehicle.on_rel_alt(self.now(), m.data),
                                 qos_profile_sensor_data, callback_group=finishing)
        self.create_subscription(Imu, '/mavros/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(ManualControl, '/mavros/manual_control/send',
                                 lambda m: self.vehicle.on_adapter(self.now()), 10)
        self.create_subscription(Detection2DArray, '/detections', self.on_detections, 10)
        # 綠墊、底部的藍色比例（傳統 CV，tools/cv/drum_cv.py --mat-only）。要不要一定收得到由樹決定（WaitReady 的 fill_min）
        self.create_subscription(Detection2DArray, '/detections/mat',
                                 lambda m: self.on_detections(m, MAT_SOURCE), 10)
        # 底部相機的桶子模型（bucket_detector 服務）。要不要一定收得到由樹決定（WaitReady 的 bucket）
        self.create_subscription(Detection2DArray, '/detections/bucket',
                                 lambda m: self.on_detections(m, BUCKET_SOURCE), 10)
        self.create_subscription(Bool, '/kill_switch', lambda m: setattr(self, 'kill', (m.data, self.now())), 10)
        for cam in cameras:
            self.create_subscription(
                CameraInfo, cam.info_topic, lambda m, cam=cam: self.on_camera_info(cam, m),
                qos_profile_sensor_data)

        ctx = Context(runner=self.runner, snapshot=lambda: self.snap,
                      zero=lambda: ServiceCall(self.zero_client, Trigger.Request(), 'fc_adapter'),
                      zero_here=self.vehicle.zero_here,
                      dropper=lambda hold: ServiceCall(self.dropper_client, SetBool.Request(data=hold),
                                                       '放球機構（實機 ball_dropper、模擬 sim_dropper）'),
                      dropper_cmd=lambda hold: self.dropper_cmd_pub.publish(Bool(data=hold)),
                      interactive=interactive, start_delay=start_delay, kill_switch=kill_switch,
                      log=self.say, control_publishers=lambda: self.count_publishers(CONTROL_TOPIC))
        self.tree = py_trees_ros.trees.BehaviourTree(build(spec, ctx))
        self.tree.setup(node=self, timeout=5.0)

        self.f = open(log_path, 'w', newline='')
        self.csv = csv.writer(self.f)
        self.csv.writerow(['unix_time', 'node', 'feedback', 'fc_mode', 'armed', 'depth_m', 'heading_deg',
                           'target_depth', 'target_yaw', 'surge', 'sway', 'sightings', 'ball_holding'])
        self.create_timer(1.0 / CONTROL_HZ, self.on_control, callback_group=finishing)
        self.tick_timer = self.create_timer(1.0 / TICK_HZ, self.on_tick)
        self.create_timer(0.5, self.on_status)

    # ---------- 輸入 ----------

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, m):
        self.state_seen = time.monotonic()
        self.vehicle.on_state(self.now(), m.connected, m.armed, m.mode)

    def on_imu(self, m):
        q = m.orientation
        self.vehicle.on_orientation(self.now(), q.x, q.y, q.z, q.w)

    def on_camera_info(self, cam, m):
        if self.perception.on_camera_info(cam.name, m.width, m.height, m.k):
            self.say(f'--- 相機 {cam.name} 沒校正（camera_info 沒有內參），用標稱視角 {cam.hfov:g}°')

    def on_dropper(self, m):
        self.dropper_holding = m.data

    def on_flare_order(self, m):
        if m.data != self.flare_order:
            self.say(f'--- 收到 flare 順序：「{m.data}」')
        self.flare_order = m.data

    def on_detections(self, msg, source=''):
        if not source:                  # WaitReady 等的是主要的偵測
            self.detections_t = self.now()
        dets = []
        for d in msg.detections:
            for r in d.results[:1]:
                dets.append((r.hypothesis.class_id, r.hypothesis.score, d.bbox.center.position.x,
                             d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.perception.on_detections(stamp, msg.header.frame_id, dets, self.vehicle.heading_at, source) is None:
            self.get_logger().warn(f'/detections 的 frame_id「{msg.header.frame_id}」不在 config 的相機裡',
                                   throttle_duration_sec=10.0)

    def snapshot(self):
        now, v = self.now(), self.vehicle
        return Snapshot(
            now=now, connected=v.connected, armed=v.armed, mode=v.mode, zeroed=v.zeroed,
            depth=v.depth(now), heading=v.heading(now), adapter_alive=v.adapter_alive(now),
            telemetry_ok=v.fresh(now),
            killed=self.kill[0] if now - self.kill[1] < KILL_SWITCH_STALE_S else None,
            cameras_ready=frozenset(self.perception.intrinsics),
            cameras_uncalibrated=frozenset(self.perception.uncalibrated), detections_t=self.detections_t,
            frames=self.perception.snapshot(), last_seen=dict(self.perception.last_seen),
            plumb_at=v.plumb_at, dropper_holding=self.dropper_holding, flare_order=self.flare_order,
            pose=self.runner.loc.pose, flare_map=self.runner.loc.flare_map())

    # ---------- 行為樹 10 Hz ----------

    def on_tick(self):
        if self.done is not None:
            return
        self.snap = self.snapshot()
        if self.runner.mode == Mode.ACTIVE:
            if self.snap.armed:
                self.was_armed = True
            elif self.was_armed:
                return self.end(False, 'kill switch 觸發（磁鐵移開），飛控被上鎖' if self.snap.killed
                                else '飛控在流程中上鎖了（failsafe？）')
        self.tree.tick()
        self.mark_step()
        status = self.tree.root.status
        if status in (py_trees.common.Status.SUCCESS, py_trees.common.Status.FAILURE):
            tip = self.tree.root.tip()
            why = '' if status == py_trees.common.Status.SUCCESS else \
                f'（{tip.name}：{tip.feedback_message}）' if tip else ''
            self.end(status == py_trees.common.Status.SUCCESS, f'行為樹 {status.value}{why}')

    def mark_step(self):
        """樹換到另一個節點時插一筆標記。一次 tick 之內就跑完的節點（例如馬上成立的條件）不算。
        比的是節點、不是名稱：同一段子樹用好幾次（flare_hit）時名稱一樣，換了還是要標。"""
        tip = self.tree.root.tip()
        if tip is not None and tip is not self.step:
            self.step = tip
            self.mark(f'{self.run_name} → {tip.name}')

    def end(self, ok, message):
        """收尾：已經開始送指令就 MANUAL、全 0、DISARM。"""
        if self.done is not None:
            return
        self.done = (ok, message)
        self.tick_timer.cancel()
        # 先排好 DISARM 再停樹：停樹會呼叫到每個節點，那裡出錯也一定會上鎖（end() 只會做一次）
        if self.runner.mode != Mode.IDLE:
            self.runner.finish()
        if self.tree.root.status == py_trees.common.Status.RUNNING:
            self.tree.root.stop(py_trees.common.Status.INVALID)     # 正在跑的節點收到 terminate(INVALID)
        self.say(('完成：' if ok else '中止：') + message)
        seen = describe_flares(self.runner.loc.flare_map())
        if seen:
            self.say(f'路上看過的 flare（推算的大概位置，從歸零時的船頭看）：{seen}')

    # ---------- /auv_control 20 Hz ----------

    def on_control(self):
        snap = self.snapshot()
        out = self.runner.step(snap)
        if out is None:
            return
        c = out.cmd
        self.pub.publish(AuvControl(
            control_source=AuvControl.SW_AUTO, mode=MODES[out.mode], arm_command=ARMS[out.arm],
            surge=float(c.surge), sway=float(c.sway),
            target_depth=float(c.target_depth), use_depth_target=out.mode == 'DEPTH_HOLD',
            target_yaw=float(c.target_yaw), use_yaw_target=out.mode == 'DEPTH_HOLD'))
        tip = self.tree.root.tip()
        num = lambda v, n: '' if not math.isfinite(v) else round(v, n)
        seen = ' '.join(f'{s.camera}:{s.label}:{s.score:.2f}:{s.offset_x:+.2f}:{s.width:.2f}'
                        for _, (_, t, ss) in snap.frames.items() if snap.now - t < 0.5 for s in ss if s.label != FILL_LABEL)
        self.log_row([round(time.time(), 3), tip.name if tip else '', tip.feedback_message if tip else '',
                      snap.mode, snap.armed, num(snap.depth, 4), num(snap.heading, 2),
                      round(c.target_depth, 3), round(c.target_yaw, 2), round(c.surge, 3),
                      round(c.sway, 3), seen,
                      '' if snap.dropper_holding is None else int(snap.dropper_holding)])

    def log_row(self, row):
        try:
            self.csv.writerow(row)
        except OSError as e:
            self.drop_csv(e)

    def flush_csv(self):
        try:
            self.f.flush()
        except OSError as e:
            self.drop_csv(e)

    def drop_csv(self, error):
        """CSV 寫不進去（多半是磁碟滿了，rosbag 也錄在同一顆）：說一次，之後寫到 /dev/null，任務照跑。"""
        try:
            self.f.close()
        except OSError:
            pass
        self.f = open(os.devnull, 'w')
        self.csv = csv.writer(self.f)
        self.say(f'CSV 寫不進去，之後不記了：{error}')

    # ---------- 狀態 ----------

    def on_status(self):
        snap, c = self.snapshot(), self.runner.cmd      # 不用 self.snap：收尾時樹已經不 tick，它停在上鎖之前
        tip = self.tree.root.tip()
        status = {
            'tree': self.tree_name, 'status': self.tree.root.status.value,
            'node': tip.name if tip else '', 'feedback': tip.feedback_message if tip else '',
            'fc_mode': snap.mode, 'armed': snap.armed, 'runner': self.runner.mode.value,
            'depth': snap.depth if math.isfinite(snap.depth) else None,
            'heading': snap.heading if math.isfinite(snap.heading) else None,
            'ball_holding': snap.dropper_holding, 'flare_order': snap.flare_order,
            'pose': [round(v, 2) for v in snap.pose],
            'flare_map': {k: [round(v[0], 2), round(v[1], 2), v[2]] for k, v in snap.flare_map.items()},
            'cmd': {'surge': c.surge, 'sway': c.sway, 'target_depth': c.target_depth, 'target_yaw': c.target_yaw},
            'seen': {lbl: {'camera': s.camera, 'age': round(snap.now - s.t, 2), 'abs_bearing': s.abs_bearing
                           if math.isfinite(s.abs_bearing) else None} for lbl, s in snap.last_seen.items()},
        }
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))
        if self.done is None and self.runner.mode != Mode.IDLE:
            say(f'  {status["node"][:14]:14s} 深度 {snap.depth:5.2f} m  航向 {snap.heading:+6.1f}°'
                f'（目標 {c.target_yaw:+6.1f}）  surge {c.surge:+.2f} sway {c.sway:+.2f}  '
                f'{status["feedback"]}')
        elif self.done is None and tip is not None and tip.name != self.last_tip:
            self.last_tip = tip.name
            say(f'  {tip.name}：{tip.feedback_message}')

    def say(self, text):
        say(text)


def parse_overrides(items):
    out = {}
    for item in items:
        k, sep, v = item.partition('=')
        if not sep:
            raise TreeError(f'-p 的格式是 名稱=值，拿到 {item!r}')
        out[k.strip()] = yaml.safe_load(v)
    return out


def wait_surface(node, executor):
    """上鎖之後等船浮上水面。沒歸零（深度不明）、被 SIGTERM 停掉（docker stop 只給 10 秒）就不等；
    等的時候 Ctrl-C 跳過。"""
    node.flush_csv()
    if TERMINATED or not math.isfinite(node.vehicle.depth(node.now())):
        return
    say(f'等船浮上水面（深度 ≤ {SURFACE_DEPTH:.2f} m，最多 {SURFACE_TIMEOUT:.0f} 秒；'
        f'再按 Ctrl-C 跳過）')
    watch = SurfaceWatch(SURFACE_DEPTH, SURFACE_HOLD_S)
    deadline = time.monotonic() + SURFACE_TIMEOUT
    while time.monotonic() < deadline:
        if interrupted():
            say('\n不等上浮了')
            return
        try:
            executor.spin_once(timeout_sec=0.05)
        except Exception:
            say_traceback()
        now = node.now()
        if watch.update(now, node.vehicle.depth(now)):
            say(f'已浮上水面（深度 {node.vehicle.depth(now):.2f} m）')
            return
    say(f'{SURFACE_TIMEOUT:.0f} 秒內沒浮上水面（深度 {node.vehicle.depth(node.now()):.2f} m），不等了')


def checklist_items(node):
    """樹（YAML 的 dict）裡所有 Confirm 節點的檢查清單，照出現順序。"""
    items = []
    if isinstance(node, dict):
        if node.get('type') == 'Confirm':
            items += [str(i) for i in node.get('checklist', [])]
        for child in node.get('children', []):
            items += checklist_items(child)
    return items


TERMINATED = False      # 收到 SIGTERM（docker stop）：收尾不等上浮
INTERRUPTED = False     # 收到 Ctrl-C、Ctrl-Z、Ctrl-\、SIGHUP、SIGTERM，迴圈還沒處理


def on_signal(signum, frame):
    # Ctrl-Z 預設會把程式暫停在背景；Ctrl-\（SIGQUIT，就在 Ctrl-C、Ctrl-Z 旁邊）、SIGHUP（直接在終端機裡跑、
    # 終端機關了；docker compose run 收不到）、SIGTERM（docker stop）預設直接結束。都不會自己上鎖，
    # 要等 adapter 的看門狗 5 秒。改成跟 Ctrl-C 一樣走收尾。
    # 只記旗標，不能 raise KeyboardInterrupt：handler 可能在 rclpy 取訊息的途中執行，例外從那裡丟出來會變成
    # RuntimeError，node 的 callback group 從此卡住，收尾的 DISARM 送不出去（2026-12-25 模擬，4 次遇到 1 次）
    global TERMINATED, INTERRUPTED
    if signum == signal.SIGTERM:
        TERMINATED = True
    INTERRUPTED = True


def interrupted():
    """上次檢查之後有沒有收到中斷。看過就清掉：再按一次 Ctrl-C 才會又是 True。"""
    global INTERRUPTED
    if not INTERRUPTED:
        return False
    INTERRUPTED = False
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description='執行一棵行為樹（trees/*.yaml）')
    ap.add_argument('tree', help='樹的名稱（trees/ 底下，例如 gate_pass）或 YAML 路徑')
    ap.add_argument('-p', '--param', action='append', default=[], metavar='名稱=值',
                    help='覆寫樹的 vars，可以重複')
    ap.add_argument('--no-checklist', action='store_true', help='不列檢查清單、不等 Enter（只在模擬用）')
    ap.add_argument('--config', help='相機與限幅設定（預設 config/orca.yaml）')
    ap.add_argument('--log-dir', help='CSV 的資料夾，預設：環境變數 ORCA_LOG_DIR → 目前場次的 mission/ → /logs')
    ap.add_argument('--run-name', help='CSV 的檔名（不含 .csv）與標記裡的名稱，預設 <樹>_<時間>；'
                                       'deploy/*/mission.sh 用它讓 CSV、rosbag、標記同名')
    ap.add_argument('--start-delay', type=float, default=0.0, metavar='秒',
                    help='不列檢查清單、不等 Enter，改成倒數這麼多秒才開始（AUV 獨自跑：拔線、放船下水的時間）')
    ap.add_argument('--print-tree', action='store_true', help='只印出樹的結構，不執行')
    ap.add_argument('--print-checklist', action='store_true',
                    help='只印出樹裡的檢查清單（每行一項），不執行；deploy/mission.sh 啟動前在岸上列出來')
    args = ap.parse_args(argv if argv is not None else rclpy.utilities.remove_ros_args(sys.argv)[1:])

    try:
        path = find_tree(args.tree)
        spec = read(path, parse_overrides(args.param))
        cameras, limits, comms, odom = load_config(find_config(args.config))
    except (TreeError, OSError, yaml.YAMLError) as e:
        print(f'載入失敗：{e}', file=sys.stderr)
        return 2
    if args.print_tree:
        print(py_trees.display.unicode_tree(build(spec, None)))
        return 0
    if args.print_checklist:
        for item in checklist_items(spec['root']):
            print(item)
        return 0
    if args.start_delay < 0:
        print('--start-delay 不能是負的', file=sys.stderr)
        return 2

    for sig in (signal.SIGINT, signal.SIGTSTP, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT):
        if sig == signal.SIGHUP and signal.getsignal(sig) == signal.SIG_IGN:
            continue        # nohup：就是要終端機關了還繼續跑
        signal.signal(sig, on_signal)
    # 不讓 rclpy 處理 Ctrl-C：它預設會先關掉 ROS，收尾的 DISARM 就送不出去
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    folder = args.log_dir or session_log_dir('mission')
    os.makedirs(folder, exist_ok=True)
    run_name = args.run_name or time.strftime(f'{spec.get("name", "mission")}_%Y%m%d_%H%M%S')
    log_path = os.path.join(folder, f'{run_name}.csv')
    interactive = not (args.no_checklist or args.start_delay > 0)
    kill_switch = os.environ.get('ORCA_KILL_SWITCH', '') == '1'
    node = MissionNode(spec, cameras, limits, interactive, run_name, log_path, comms, odom, args.start_delay,
                       kill_switch)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    say(f'行為樹 {path}\n{py_trees.display.unicode_tree(node.tree.root)}\n記錄到 {log_path}')
    node.mark(f'{run_name} 開始（{git_version()}）', first=True)

    try:
        while node.done is None:
            if interrupted():
                say()
                node.end(False, 'SIGTERM（./stop.sh、docker stop）' if TERMINATED else 'Ctrl-C')
                break
            executor.spin_once(timeout_sec=0.1)
    except Exception as e:
        say_traceback()
        node.end(False, f'程式出錯：{type(e).__name__}: {e}')
    finally:
        # 收尾：TaskRunner 繼續送 MANUAL＋DISARM，等飛控上鎖（最多 5 秒）。
        # 上鎖沒有只看收尾開始 FINISH_MIN_S 之後收到的狀態：之前的可能是舊的（剛解鎖、還沒更新），
        # 沒連線時的 armed=false 也不算（mavros 跟飛控斷線時會發一筆）。
        # 再按 Ctrl-C 就不等上鎖，只等到下一筆狀態。至少送 FINISH_MIN_S：連按兩次時 DISARM 也一定送得出去
        if node.done is None:
            node.end(False, '結束')
        finishing = node.runner.mode == Mode.FINISH
        deadline = time.monotonic() + 5.0
        settle = time.monotonic() + FINISH_MIN_S
        skip = disarmed = False
        while finishing and time.monotonic() < deadline:
            try:
                executor.spin_once(timeout_sec=0.05)
            except Exception:
                say_traceback()
            skip = interrupted() or skip
            fresh = node.state_seen > settle
            disarmed = fresh and node.vehicle.connected and not node.vehicle.armed
            if disarmed or skip and (fresh or time.monotonic() > settle + NEXT_STATE_S):
                break
        if finishing:
            say('飛控已上鎖，船會浮上來' if disarmed
                else '飛控沒有上鎖！用 QGC 或 kill switch 處理')
            if disarmed:
                wait_surface(node, executor)
        say(f'記錄在 {log_path}')
        ok = node.done[0]
        node.mark(f'{run_name} 結束：{"完成" if ok else "中止"}，{node.done[1]}')
        time.sleep(0.3)     # 讓結束的標記送出去
        node.flush_csv()
        node.f.close()
        node.tree.shutdown()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
