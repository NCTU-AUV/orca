"""vehicle、perception、TaskRunner、YAML 載入與流程圖的單元測試。"""
import glob
import math
import os

import pytest
import yaml
from py_trees.common import Status as BtStatus

from orca_mission.bt.behaviours import Context
from orca_mission.bt.loader import TreeError, build, find_tree, read
from orca_mission.bt.render import main as render_main
from orca_mission.bt.render import mermaid
from orca_mission.perception import CameraConfig, Perception
from orca_mission.snapshot import Snapshot
from orca_mission.task_runner import Mode, TaskRunner
from orca_mission.tasks import Status
from orca_mission.tasks.basic import Hold
from orca_mission.vehicle import Command, Limits, Shaper, SurfaceWatch, VehicleState

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'orca.yaml')


# ---------- vehicle ----------

def test_shaper_limits_and_slew():
    s = Shaper(Limits(max_surge=0.5, max_sway=0.3, max_depth=2.0, yaw_rate=30.0))
    s.reset(0.0)
    c = s(Command(surge=2.0, sway=-1.0, target_depth=5.0, target_yaw=90.0), 0.1)
    assert (c.surge, c.sway, c.target_depth) == (0.5, -0.3, 2.0)
    assert c.target_yaw == pytest.approx(3.0)
    c = s(Command(surge=math.nan, target_depth=-1.0, target_yaw=90.0), 0.1)
    assert c.surge == 0.0 and c.target_depth == 0.0 and c.target_yaw == pytest.approx(6.0)


def test_shaper_takes_short_way_across_180():
    s = Shaper(Limits(yaw_rate=30.0))
    s.reset(170.0)
    c = s(Command(target_yaw=-170.0), 0.2)          # 最短是 +20°：170 → 176
    assert c.target_yaw == pytest.approx(176.0)
    for _ in range(5):
        c = s(Command(target_yaw=-170.0), 0.2)
    assert c.target_yaw == pytest.approx(-170.0)


def quat(yaw_enu):
    return 0.0, 0.0, math.sin(yaw_enu / 2), math.cos(yaw_enu / 2)


def test_vehicle_zero_and_heading_history():
    v = VehicleState()
    v.on_rel_alt(0.0, -0.2)
    v.on_orientation(0.0, *quat(math.radians(30)))
    v.zero_here()
    assert v.depth(0.0) == pytest.approx(0.0) and v.heading(0.0) == pytest.approx(0.0)
    v.on_rel_alt(1.0, -0.7)                          # 往下 0.5 m
    v.on_orientation(1.0, *quat(math.radians(10)))  # ENU 逆時針少了 20° → 往右轉 20°
    assert v.depth(1.0) == pytest.approx(0.5)
    assert v.heading(1.0) == pytest.approx(20.0)
    assert v.heading_at(0.5) == pytest.approx(10.0)
    assert v.heading_at(1.3) == pytest.approx(20.0)  # 比最新一筆新：用最新的
    assert math.isnan(v.heading_at(-1.0))
    assert math.isnan(v.depth(2.5))                  # 超過 1 秒沒更新


def test_vehicle_fresh_needs_both_depth_and_heading():
    v = VehicleState()
    assert not v.fresh(0.0)
    v.on_rel_alt(0.0, -0.2)
    assert not v.fresh(0.0)                          # 還沒有航向
    v.on_orientation(0.0, *quat(0.0))
    assert v.fresh(0.5) and not v.zeroed             # 歸零前就看得出來
    v.on_orientation(1.5, *quat(0.0))
    assert not v.fresh(1.6)                          # 深度停了


def test_surface_watch_needs_shallow_for_hold_time():
    w = SurfaceWatch(depth=0.05, hold_s=1.0)
    assert not w.update(0.0, 0.30)                   # 還在水下
    assert not w.update(1.0, 0.04)                   # 剛浮上來，開始計時
    assert not w.update(1.5, 0.08)                   # 浪打下去：重新計時
    assert not w.update(2.0, 0.02)
    assert not w.update(2.5, math.nan)               # 深度不明：重新計時
    assert not w.update(3.0, -0.01)
    assert w.update(4.0, 0.0)                        # ≤ 0.05 m 持續 1 秒


# ---------- perception ----------

def test_perception_bearing_and_cameras():
    front = CameraConfig('front', 'f', '/f/info')
    bottom = CameraConfig('bottom', 'b', '/b/info', mount_pitch=-90)
    p = Perception([front, bottom])
    p.on_camera_info('front', 640, 480, [400, 0, 320, 0, 400, 240, 0, 0, 1])
    p.on_camera_info('bottom', 640, 480, [400, 0, 320, 0, 400, 240, 0, 0, 1])
    out = p.on_detections(10.0, 'f', [('gate', 0.8, 720, 240, 320, 200), ('gate', 0.9, 320, 40, 64, 48)],
                          lambda t: 5.0)
    assert [s.score for s in out] == [0.9, 0.8]     # 分數高的在前
    right = out[1]
    assert right.bearing == pytest.approx(45.0) and right.offset_x == pytest.approx(1.25)
    assert right.abs_bearing == pytest.approx(50.0) and right.width == pytest.approx(0.5)
    assert out[0].elevation == pytest.approx(math.degrees(math.atan2(200, 400)))
    down = p.on_detections(10.1, 'b', [('red_drum', 0.7, 320, 120, 50, 50)], lambda t: 5.0)
    assert math.isnan(down[0].abs_bearing) and down[0].offset_y == pytest.approx(-0.5)
    assert p.on_detections(10.2, 'unknown', [], lambda t: 0.0) is None
    snap = Snapshot(now=10.3, frames=p.snapshot())
    assert snap.best('gate').score == 0.9
    assert snap.best('red_drum', camera='front') is None
    assert snap.best('red_drum').camera == 'bottom'
    assert Snapshot(now=11.0, frames=p.snapshot()).best('gate') is None     # 太舊
    assert p.last_seen['red_drum'].camera == 'bottom'


def test_uncalibrated_camera_uses_nominal_hfov():
    """Jetson 的底部相機還沒校正，camera_info 的內參全是 0：用 config/orca.yaml 的標稱視角，不然投球開始不了。
    前視沒給標稱視角（航向、flare 距離不能用猜的內參算），沒校正就是不能用。"""
    with open(CONFIG, encoding='utf-8') as f:
        cams = [CameraConfig(name=k, **c) for k, c in yaml.safe_load(f)['cameras'].items()]
    p = Perception(cams)
    assert p.on_camera_info('bottom', 0, 0, [0.0] * 9)              # 沒有大小：用 config 的 640x480
    assert not p.on_camera_info('bottom', 640, 480, [0.0] * 9)      # 只有第一次說
    k = p.intrinsics['bottom']
    assert (k.width, k.height, k.cx, k.cy) == (640, 480, 320, 240)
    assert k.fx == k.fy == pytest.approx(184.75, abs=0.01)          # 320 / tan(60°)
    center, edge = p.on_detections(1.0, 'bottom_camera_optical_frame',
                                   [('blue_drum', 0.9, 320, 240, 100, 100), ('blue_drum', 0.8, 640, 240, 100, 100)],
                                   lambda t: 0.0)
    assert center.offset_x == 0 and center.offset_y == 0 and edge.bearing == pytest.approx(60.0)

    real = [200.0, 0, 310, 0, 201.0, 250, 0, 0, 1]
    assert not p.on_camera_info('bottom', 640, 480, real) and p.intrinsics['bottom'].fx == 200.0
    p.on_camera_info('bottom', 640, 480, [0.0] * 9)
    assert p.intrinsics['bottom'].fx == 200.0                       # 有校正的不會被標稱的蓋掉

    assert not p.on_camera_info('front', 640, 480, [0.0] * 9)
    assert 'front' not in p.intrinsics and p.uncalibrated == {'front'}
    p.on_camera_info('front', 640, 480, real)
    assert 'front' in p.intrinsics and not p.uncalibrated


def test_wait_ready_tells_uncalibrated_from_missing_camera():
    snap = Snapshot(now=0.0, connected=True, adapter_alive=True, cameras_uncalibrated=frozenset(['front']))
    root = build(read(bad({'type': 'WaitReady', 'cameras': ['front', 'bottom']})), Context(snapshot=lambda: snap))
    root.tick_once()
    assert root.feedback_message == '相機 front 的 camera_info 沒有內參（沒校正）、收不到相機 bottom 的 camera_info'


# ---------- TaskRunner ----------

def test_runner_idle_active_finish():
    r = TaskRunner(log=lambda s: None)
    snap = Snapshot(now=0.0, depth=0.0, heading=0.0)
    assert r.step(snap) is None
    with pytest.raises(RuntimeError):
        r.start(Hold(seconds=1), snap)
    r.activate(Command(target_depth=0.3, target_yaw=10.0))
    r.arm()
    out = r.step(snap)
    assert out.mode == 'DEPTH_HOLD' and out.arm == 'ARM' and out.cmd.target_depth == 0.3
    assert r.step(snap).arm == ''                    # ARM 是事件，只送一次
    h = r.start(Hold(seconds=1.0), snap)
    assert r.status(h)[0] == Status.RUNNING
    t = 0.0
    while r.status(h)[0] == Status.RUNNING:
        t += 0.05
        r.step(Snapshot(now=t, depth=0.3, heading=10.0))
    assert r.status(h)[0] == Status.SUCCEEDED and t == pytest.approx(1.0, abs=0.06)
    h2 = r.start(Hold(seconds=5.0), snap)
    r.cancel(h2)
    assert r.status(h2)[0] == Status.CANCELED
    r.finish()
    out = r.step(snap)
    assert (out.mode, out.arm, out.cmd) == ('MANUAL', 'DISARM', Command())
    assert r.step(snap).arm == '' and r.mode == Mode.FINISH


def test_finish_disarms_even_if_logging_fails():
    """取消執行器時會寫 log；stdout 不見了（OSError）也要排好 DISARM。"""
    def log(text):
        if 'CANCELED' in text:
            raise BrokenPipeError(text)
    r = TaskRunner(log=log)
    snap = Snapshot(now=0.0, depth=0.0, heading=0.0)
    r.activate(Command())
    r.start(Hold(seconds=5.0), snap)
    with pytest.raises(BrokenPipeError):
        r.finish()
    out = r.step(snap)
    assert (out.mode, out.arm) == ('MANUAL', 'DISARM')


# ---------- YAML ----------

@pytest.mark.parametrize('path', sorted(glob.glob(os.path.join(TREES, '*.yaml'))), ids=os.path.basename)
def test_trees_load(path):
    spec = read(path)
    root = build(spec, Context())
    assert root.name and spec['name'] == os.path.splitext(os.path.basename(path))[0]


def bad(root, **kw):
    return {'root': root, **kw}


@pytest.mark.parametrize('spec, message', [
    (bad({'type': 'Dvie', 'depth': 1}), '沒有 Dvie'),
    (bad({'type': 'Dive'}), '缺少參數 depth'),
    (bad({'type': 'Dive', 'depth': 1, 'speed': 2}), '不認得的參數 speed'),
    (bad({'type': 'Dive', 'depth': 'deep'}), 'depth 要是數字'),
    (bad({'type': 'Sequence', 'children': []}), 'children 要是非空的列表'),
    (bad({'type': 'Sequence', 'children': [{'type': 'Hold', 'timeout': -1}]}), 'root.children[0]'),
    (bad({'type': 'Dive', 'depth': '$d'}), '沒有變數 $d'),
    (bad({'type': 'Retry', 'child': {'type': 'Hold'}}), 'times 要是正數'),
])
def test_tree_errors(spec, message):
    with pytest.raises(TreeError, match=message.replace('[', r'\[').replace('$', r'\$')):
        read(spec)


@pytest.mark.parametrize('root, message', [
    ({'type': 'Dive', 'depth': math.nan}, 'depth 要是數字'),
    ({'type': 'Dive', 'depth': math.inf}, 'depth 要是數字'),
    ({'type': 'DropBall', 'confirm': 'flase'}, 'confirm 要是 true 或 false'),
    ({'type': 'TurnTo', 'yaw': 0, 'relative': 1}, 'relative 要是 true 或 false'),
    ({'type': 'AlignTo', 'labels': 3}, 'labels 要是列表'),
    ({'type': 'Seen', 'labels': 3}, 'labels 要是列表'),
    ({'type': 'WaitReady', 'cameras': 'front'}, 'cameras 要是列表'),
    ({'type': 'Search', 'legs': '180,12'}, 'legs 要是列表'),
    ({'type': 'Search', 'legs': [[180, 12], [90]]}, 'legs 的每一段'),
    ({'type': 'Search', 'legs': [[180, '12s']]}, 'legs 的每一段'),
    ({'type': 'Search', 'origin': '28.1,22.9'}, 'origin 要是列表'),
    ({'type': 'Search', 'origin': [28.1]}, 'origin 要是'),
    ({'type': 'Search', 'bounds': [22.5, 48.0, 13.0]}, 'bounds 要是'),
    ({'type': 'Search', 'bounds': [48.0, 22.5, 13.0, 23.0]}, 'bounds 要是'),
])
def test_bad_params_are_rejected_at_load(root, message):
    """這些到水裡才會出錯（例如 origin 打錯，下潛完開始找 flare 時才丟例外），要在岸上載入時就擋下來。"""
    with pytest.raises(TreeError, match=message) as e:
        read(bad({'type': 'Sequence', 'children': [root]}))
    assert 'root.children[0]' in str(e.value)       # 說出在樹裡的哪裡


def test_valid_params_still_load():
    for root in ({'type': 'AlignTo', 'labels': 'red_drum', 'track_skip': 'yellow_flare'},     # 一個 label 不用列表
                 {'type': 'Search', 'labels': '@flare_target', 'ignore': '@flares_hit'},      # 執行時才有值
                 {'type': 'Search', 'legs': '@legs', 'origin': [], 'bounds': []},
                 {'type': 'Search', 'legs': [[180, 12]], 'origin': [0, 0], 'bounds': [-5, 5, 0, 10.5]}):
        read(bad(root))


def test_override_unknown_var():
    with pytest.raises(TreeError, match='沒有這個變數'):
        read(os.path.join(TREES, 'gate_pass.yaml'), {'dept': 1})


def test_find_tree():
    assert find_tree('a/b.yaml') == 'a/b.yaml'
    assert os.path.isfile(find_tree('gate_pass'))


def test_mermaid_and_generated_docs_up_to_date():
    text = mermaid(read(os.path.join(TREES, 'gate_pass.yaml')))
    assert text.startswith('flowchart TD') and '對準門' in text and '⏱ 240 s' in text
    assert render_main(['--check']) == 0, '重新產生 trees/*.md：指令在 src/orca_mission/README.md 的「寫一棵樹」'


def test_timeout_uses_snapshot_clock():
    """Timeout 用 Snapshot.now，不是牆上時間。"""
    now = [0.0]
    r = TaskRunner(log=lambda s: None)
    r.activate(Command())
    ctx = Context(runner=r, snapshot=lambda: Snapshot(now=now[0], depth=0.0, heading=0.0), log=lambda s: None)
    root = build(read(bad({'type': 'Hold', 'seconds': 100, 'timeout': 2})), ctx)
    root.tick_once()
    assert root.status == BtStatus.RUNNING
    now[0] = 2.5
    root.tick_once()
    assert root.status == BtStatus.FAILURE and r.running() is None     # 逾時 → 執行器被取消


def test_confirm_countdown():
    """--start-delay：檢查清單改成倒數，倒數完才成功；不要人確認又沒倒數時直接成功。"""
    now = [0.0]
    said = []
    snap = lambda: Snapshot(now=now[0], depth=0.0, heading=0.0)     # noqa: E731
    ctx = Context(snapshot=snap, start_delay=12, log=said.append)
    root = build(read(bad({'type': 'Confirm', 'checklist': ['a']})), ctx)
    root.tick_once()
    assert root.status == BtStatus.RUNNING and root.feedback_message == '倒數 12 秒'
    for t in (2.0, 7.5, 11.2):
        now[0] = t
        root.tick_once()
        assert root.status == BtStatus.RUNNING
    now[0] = 12.0
    root.tick_once()
    assert root.status == BtStatus.SUCCESS
    assert said == ['12 秒後開始（歸零、解鎖、下潛）', '倒數 10 秒', '倒數 5 秒', '倒數 1 秒', '倒數結束，開始']

    root = build(read(bad({'type': 'Confirm', 'checklist': ['a']})), Context(snapshot=snap, log=said.append))
    root.tick_once()
    assert root.status == BtStatus.SUCCESS


def test_kill_switch_wait_ready_and_arm():
    """有 kill switch 時：WaitReady 等到磁鐵在才成功，Arm 在 kill 中不解鎖；沒有 kill switch 時都不看。"""
    killed = [None]
    snap = lambda: Snapshot(now=0.0, connected=True, adapter_alive=True, mode='ALT_HOLD',   # noqa: E731
                            depth=0.0, heading=0.0, killed=killed[0])
    r = TaskRunner(log=lambda s: None)
    ctx = Context(runner=r, snapshot=snap, kill_switch=True, log=lambda s: None)
    root = build(read(bad({'type': 'WaitReady'})), ctx)
    for value, status, text in ((None, BtStatus.RUNNING, '收不到 /kill_switch'),
                                (True, BtStatus.RUNNING, '磁鐵沒放上'),
                                (False, BtStatus.SUCCESS, '就緒')):
        killed[0] = value
        root.tick_once()
        assert root.status == status and text in root.feedback_message

    killed[0] = True
    root = build(read(bad({'type': 'Arm'})), ctx)
    root.tick_once()
    assert root.status == BtStatus.FAILURE and r.arm_event == ''      # 沒送 ARM

    killed[0] = None
    r = TaskRunner(log=lambda s: None)
    root = build(read(bad({'type': 'Arm'})), Context(runner=r, snapshot=snap, log=lambda s: None))
    root.tick_once()
    assert root.status == BtStatus.RUNNING and r.arm_event == 'ARM'


def test_arm_refuses_when_another_program_controls():
    """檢查清單等 Enter 的時候有人開了遙控：WaitReady 已經過了，Arm 自己也要擋。"""
    said = []
    r = TaskRunner(log=lambda s: None)
    ctx = Context(runner=r, log=said.append, control_publishers=lambda: 2,
                  snapshot=lambda: Snapshot(now=0.0, mode='ALT_HOLD', depth=0.0, heading=0.0))
    root = build(read(bad({'type': 'Arm'})), ctx)
    root.tick_once()
    assert root.status == BtStatus.FAILURE and r.arm_event == ''
    assert '還有別的程式在送 /auv_control' in said[0]
