"""投球的行為樹（trees/drop_ball.yaml、drop_test.yaml）在平面模型裡跑。

drop_ball：下潛 → 前視轉向對準 drum → 接近到底部相機看到 → 停在正上方 → 放球 → 停。
其餘情境：沒對準不放球、放球機構沒就緒、放球失敗。

    cd src/orca_mission && python3 -m pytest test/
"""
import copy
import dataclasses
import math
import os

import pytest
from py_trees.common import Status

from harness import BOTTOM, FRONT, FXB, Done, DrumWorld, Harness, World
from orca_mission.bt.loader import read
from orca_mission.perception import Sighting
from orca_mission.snapshot import Snapshot
from orca_mission.task_runner import Mode
from orca_mission.tasks.drum import ApproachTarget
from orca_mission.vehicle import Command

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
DROP_BALL = os.path.join(TREES, 'drop_ball.yaml')
DROP_BALL_MAT = os.path.join(TREES, 'drop_ball_mat.yaml')
DROP_TEST = os.path.join(TREES, 'drop_test.yaml')


def run(world, spec=DROP_BALL, **over):
    h = Harness(world, read(spec, over) if isinstance(spec, str) else spec)
    h.run()
    return h


def test_drop_ball_over_drum():
    """drum 在右前方：轉向、接近、平移到正上方才放，放的位置離 drum 中心 6 cm 內。"""
    w = DrumWorld(drum_xy=(6.0, 1.0))
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'AlignTo', 'ApproachTarget', 'CenterOver', 'Hold'], h.task_order()
    assert h.drop_xy is not None and not h.dropper_holding
    miss = math.dist(h.drop_xy, w.drum_xy)
    assert miss < 0.06, f'放球位置離 drum 中心 {miss:.2f} m'     # center_tol 0.08 直徑 ≈ 5 cm
    # 對準完才放：放球那段（沒有執行器在跑）推力都是 0，深度維持
    assert all(c.surge == 0 and c.sway == 0 for t, name, c in h.trace if name == '' and h.armed)
    assert all(abs(c.target_depth - 0.5) < 1e-9 for t in ('AlignTo', 'ApproachTarget', 'CenterOver')
               for c in h.cmds(t))
    assert h.runner.mode == Mode.FINISH and not h.armed


def test_aim_offset_moves_drop_point():
    """aim_y = -0.3（電磁鐵在相機前方）：drum 停在畫面偏上的位置，船停得比 drum 後面一點。"""
    w = DrumWorld(drum_xy=(6.0, 0.0))
    h = run(w, aim_y=-0.3)
    assert h.status == Status.SUCCESS, h.logs
    h_cam = w.floor - 0.3 - 0.5                     # 相機到 drum 口（投球深度 0.5 m）
    expect_ahead = 0.3 * 240 / FXB * h_cam          # drum 在船前方這麼遠
    assert w.drum_xy[0] - h.drop_xy[0] == pytest.approx(expect_ahead, abs=0.06)


class NoBottomWorld(DrumWorld):
    """底部相機看不到 drum（例如偵測在俯視畫面認不出來）。"""

    def detect(self):
        out = super().detect()
        out[BOTTOM.frame_id] = []
        return out


def test_no_bottom_detection_does_not_drop():
    h = run(NoBottomWorld(drum_xy=(6.0, 0.0)))
    assert h.status == Status.FAILURE
    assert h.drop_xy is None and h.dropper_holding, '沒對準不能放球'
    assert 'CenterOver' not in h.task_order()
    assert any('還是沒看到' in line for line in h.logs), h.logs
    assert h.runner.mode == Mode.FINISH and not h.armed


def test_lost_in_bottom_camera_does_not_drop():
    """對準到一半底部相機跟丟：CenterOver 失敗，不放球。"""
    w = DrumWorld(drum_xy=(6.0, 0.0))
    h = Harness(w, read(DROP_BALL))
    detect = w.detect

    def flaky():
        out = detect()
        if h.runner.running() is not None and h.runner.running().name == 'CenterOver':
            out[BOTTOM.frame_id] = []
        return out
    w.detect = flaky
    h.run()
    assert h.status == Status.FAILURE
    assert h.drop_xy is None and h.dropper_holding
    assert any('跟丟目標' in line for line in h.logs), h.logs


def test_waits_for_dropper_ready():
    """沒收到 /ball_dropper/holding（None）：等就緒逾時，不解鎖。"""
    h = Harness(World(has_gate=False), read(DROP_TEST, {'ready_timeout': 3, 'confirm_drop': True}))
    h.dropper_holding = None
    h.run(max_s=20)
    assert h.status == Status.FAILURE
    assert not h.armed and h.runner.mode == Mode.IDLE
    assert any('放球機構沒回報吸住' in line for line in h.logs), h.logs


def test_drop_test_tree():
    h = run(World(has_gate=False), DROP_TEST)
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'Hold'], h.task_order()     # 兩個 Hold 中間是 DropBall（沒有執行器）
    assert not h.dropper_holding and h.drop_xy is not None
    assert h.world.depth > 0.4                                     # 在水裡放的


def test_drop_failure_fails_tree():
    """confirm_drop: true，放球服務回覆失敗：DropBall 失敗，樹失敗、上鎖。"""
    h = Harness(World(has_gate=False), read(DROP_TEST, {'confirm_drop': True}))
    calls = []

    def refuse(hold):
        calls.append(hold)
        return Done((False, 'GPIO 寫不進去'))
    # Context 在 Harness 建構時就綁好 dropper；直接換掉 DropBall 節點的 ctx.dropper
    for node in h.root.iterate():
        if type(node).__name__ == 'DropBall':
            node.ctx.dropper = refuse
    h.run()
    assert calls == [False]
    assert h.status == Status.FAILURE
    assert any('放球失敗：GPIO 寫不進去' in line for line in h.logs), h.logs
    assert h.runner.mode == Mode.FINISH and not h.armed


def test_drop_without_dropper_feedback():
    """預設 confirm_drop: false：沒有 ball_dropper（沒回報、服務不在）也照跑，發了放開就當成放了。"""
    h = Harness(World(has_gate=False), read(DROP_TEST))
    h.dropper_holding = None                                       # 沒有 /ball_dropper/holding
    for node in h.root.iterate():
        if type(node).__name__ == 'DropBall':
            node.ctx.dropper = lambda hold: Done((False, '找不到 /ball_dropper/set_hold'))
    h.run()
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'Hold'], h.task_order()
    assert h.dropper_cmds and set(h.dropper_cmds) == {False}       # 只發放開，而且停的期間一直發
    assert any('不等回報' in line for line in h.logs), h.logs
    assert any('不影響任務' in line for line in h.logs), h.logs
    assert h.world.depth > 0.4 and h.runner.mode == Mode.FINISH and not h.armed


def test_drop_ball_confirmed():
    """confirm_drop: true：照舊等吸住、確認放開，放的位置一樣準。"""
    w = DrumWorld(drum_xy=(6.0, 1.0))
    h = run(w, confirm_drop=True)
    assert h.status == Status.SUCCESS, h.logs
    assert h.drop_xy is not None and not h.dropper_holding and not h.dropper_cmds
    assert math.dist(h.drop_xy, w.drum_xy) < 0.06


def test_trees_load_with_overrides():
    spec = read(DROP_BALL, {'labels': ['red_drum'], 'depth': 1.2})
    found = []

    def walk(node):
        if node['type'] in ('AlignTo', 'ApproachTarget', 'CenterOver'):
            found.append(node['labels'])
        for c in node.get('children', []):
            walk(c)
        if 'child' in node:
            walk(node['child'])
    walk(copy.deepcopy(spec)['root'])
    assert found == [['red_drum']] * 3


class EdgeBlindWorld(DrumWorld):
    """底部相機在畫面邊緣只偵測到第一幀，之後要到畫面中央附近（|offset| < 0.5）才又看得到。

    2026-11-26 模擬實測的情形：俯視的 drum 在邊緣分數 0.4～0.7、常常掉，正下方 0.9 以上。
    """

    def __init__(self, **kw):
        super().__init__(**kw)
        self.edge_seen = False

    def detect(self):
        out = super().detect()
        kept = []
        for d in out[BOTTOM.frame_id]:
            r = max(abs(d[2] - 320) / 320, abs(d[3] - 240) / 240)
            if r < 0.5:
                kept.append(d)
            elif not self.edge_seen:
                kept.append(d)
                self.edge_seen = True       # 船不會馬上停住：實機放開推力後還會滑行（2026-12-12 的 DVL，時間常數約 1.3 秒）
        out[BOTTOM.frame_id] = kept
        return out


@pytest.mark.xfail(strict=True, reason='照實機的船速（harness.SPEED）會跟丟：CenterOver 的 seek_effort 0.08 在 T200 死區邊緣，'
                                       'lost_timeout 8 秒內走不回看得到的範圍。要改 seek_effort 或 lost_timeout')
def test_edge_detection_then_lost_still_centers():
    """邊緣看到一下就掉：CenterOver 往最後看到的方向移，回到看得到的範圍再對準（不會停在原地逾時）。"""
    w = EdgeBlindWorld(drum_xy=(6.0, 0.0))
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert math.dist(h.drop_xy, w.drum_xy) < 0.06
    assert any(c.surge > 0 for c in h.cmds('CenterOver')), '看不到時要往前移'


class DeadzoneWorld(DrumWorld):
    """T200 的死區：|surge|、|sway| < 0.075 推力為 0（docs/sim/notes.md 的表，16 V）。"""

    def step(self, cmd):
        dz = lambda v: 0.0 if abs(v) < 0.075 else v
        super().step(dataclasses.replace(cmd, surge=dz(cmd.surge), sway=dz(cmd.sway)))


def test_center_over_pushes_past_thruster_deadzone():
    """誤差小的時候推力不能掉進死區：min_effort 讓船還推得動，最後對準到 5 cm 內才放。"""
    w = DeadzoneWorld(drum_xy=(6.0, 0.3))
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert math.dist(h.drop_xy, w.drum_xy) < 0.06
    moving = [c for c in h.cmds('CenterOver') if c.surge or c.sway]
    assert moving and all(abs(c.surge) >= 0.1 or c.surge == 0 for c in moving)
    assert all(abs(c.sway) >= 0.1 or c.sway == 0 for c in moving)


class YawKickWorld(DrumWorld):
    """surge 一開始，船頭被推偏 3.5°（2026-11-26 模擬看到的情形），之後飛控再慢慢拉回來。"""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.kicked = False

    def step(self, cmd):
        if cmd.surge > 0 and not self.kicked:
            self.kicked = True
            self.yaw += 3.5
        super().step(cmd)


def test_yaw_kick_on_surge_does_not_cause_sway():
    """drum 正前方：往前的瞬間船頭被推歪，畫面上 drum 會跑掉，但它的絕對方位沒變，不該左右修。"""
    w = YawKickWorld(drum_xy=(6.0, 0.0))
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert w.kicked
    assert all(c.sway == 0 for c in h.cmds('ApproachTarget')), \
        [round(c.sway, 2) for c in h.cmds('ApproachTarget') if c.sway]


def test_approach_ramps_surge_and_sways_hard_enough():
    """surge 慢慢加上去；drum 偏右時 sway 至少 0.1（推得動），而且往右。"""
    w = DrumWorld(drum_xy=(6.0, 0.6))
    spec = read(DROP_BALL)
    # 拿掉轉向對準，讓接近時 drum 一直偏右（只測 ApproachTarget 的左右修正）
    spec['root']['children'][-1]['children'] = [c for c in spec['root']['children'][-1]['children']
                                                if c['type'] != 'AlignTo']
    h = Harness(w, read(spec))
    h.run()
    cmds = h.cmds('ApproachTarget')
    assert cmds[0].surge < 0.05 and max(c.surge for c in cmds) == pytest.approx(0.15)
    swaying = [c.sway for c in cmds if c.sway]
    assert swaying and swaying[0] >= 0.1, swaying[:5]                 # 先往右
    assert all(abs(v) >= 0.1 for v in swaying), swaying               # 不會小到落在死區


def test_approach_ramps_from_first_forward_step():
    """drum 等了 3 秒才看到：surge 還是從 0 慢慢加，不能因為等的時間超過 surge_ramp_s 就一步跳到全速。
    方位差太大只平移的那段也一樣。"""
    def sighting(t, bearing):
        return Sighting(label='blue_drum', score=0.9, camera='front', t=t, frame=1, u=0, v=0, offset_x=0, offset_y=0,
                        bearing=bearing, elevation=0, width=0.1, height=0.1, heading=0, abs_bearing=bearing)

    def surges(bearing_at):
        """bearing_at(t) → 這時 drum 的方位，看不到時 None。回傳 [(t, surge)]。"""
        task, out = ApproachTarget(surge=0.2, surge_ramp_s=2.0), []
        for i in range(160):
            t = i * 0.05
            b = bearing_at(t)
            snap = Snapshot(now=t, depth=0.5, heading=0.0,
                            frames={'front': (i, t, () if b is None else (sighting(t, b),))})
            if i == 0:
                task.start(snap, Command())
            out.append((t, task.tick(snap).surge))
        return out

    for bearing_at in (lambda t: None if t < 3.0 else 0.0,         # 3 秒後才看到
                       lambda t: 20.0 if t < 3.0 else 0.0):        # 一開始偏太多，先平移 3 秒
        got = surges(bearing_at)
        assert all(s == 0.0 for t, s in got if t < 3.0 - 1e-6)
        first = next(s for _, s in got if s > 0)
        assert first < 0.02, first
        assert next(t for t, s in got if s >= 0.2 - 1e-9) == pytest.approx(5.0, abs=0.11)

    # 走到一半偏太多、停下來平移 0.5 秒：再往前時重新慢慢加
    got = surges(lambda t: 20.0 if 2.5 <= t < 3.0 else 0.0)
    assert max(s for t, s in got if t < 2.5 - 1e-6) == pytest.approx(0.2)
    assert next(s for t, s in got if t >= 3.0 - 1e-6 and s > 0) < 0.02


class MatDrumWorld(DrumWorld):
    """8×2 m 綠墊橫放在船前方（x ∈ [mat_x-1, mat_x+1], y ∈ [-4, +4]），前視只看得到 target_mat。

    模擬傳統 CV 的「前視只追綠墊 → 底部沿綠墊掃出 blue_drum → 正上方放球」。
    """

    def __init__(self, mat_xy=(5.0, 0.0), drum_xy=(5.0, -3.0), has_drum=True, **kw):
        super().__init__(drum_xy=drum_xy, **kw)
        self.mat_xy = mat_xy
        self.has_drum = has_drum

    def _project_mat(self, cam_fn):
        mx, my = self.mat_xy
        pts = [cam_fn(mx + dx, my + dy) for dx in (-1.0, 1.0) for dy in (-4.0, 4.0)]
        pts = [p for p in pts if p is not None]
        if len(pts) < 2:
            return None
        u1 = max(0.0, min(p[0] for p in pts))
        u2 = min(640.0, max(p[0] for p in pts))
        v1 = max(0.0, min(p[1] for p in pts))
        v2 = min(480.0, max(p[1] for p in pts))
        if u2 - u1 < 15.0 or v2 - v1 < 10.0:
            return None
        return ('target_mat', 0.85, (u1 + u2) / 2.0, (v1 + v2) / 2.0, u2 - u1, v2 - v1)

    def detect(self):
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        out = {FRONT.frame_id: [], BOTTOM.frame_id: []}

        def proj_front(px, py):
            dx, dy = px - self.x, py - self.y
            fwd, right = dx * c + dy * s, -dx * s + dy * c
            if fwd <= 0.3:
                return None
            down = self.floor - self.depth
            return 320.0 + 462.0 * right / fwd, 240.0 + 462.0 * down / fwd

        def proj_bottom(px, py):
            h = self.floor - self.depth
            if h <= 0.1:
                return None
            dx, dy = px - self.x, py - self.y
            fwd, right = dx * c + dy * s, -dx * s + dy * c
            return 320.0 + FXB * right / h, 240.0 - FXB * fwd / h

        mat_front = self._project_mat(proj_front)
        if mat_front is not None:
            out[FRONT.frame_id].append(mat_front)
        mat_bot = self._project_mat(proj_bottom)
        if mat_bot is not None:
            out[BOTTOM.frame_id].append(mat_bot)

        if self.has_drum:
            dx, dy = self.drum_xy[0] - self.x, self.drum_xy[1] - self.y
            fwd, right = dx * c + dy * s, -dx * s + dy * c
            h = self.floor - 0.3 - self.depth
            if h > 0.1:
                u, v, w = 320.0 + FXB * right / h, 240.0 - FXB * fwd / h, FXB * 0.6 / h
                if 0 <= u <= 640 and 0 <= v <= 480:
                    out[BOTTOM.frame_id].append((self.label, 0.9, u, v, w, w))
        return out


def test_drop_ball_mat_sweeps_left_and_drops():
    """前視只看 target_mat 接近，到底部後往左掃出偏左 3 m 的藍桶並準確放球。"""
    w = MatDrumWorld(mat_xy=(5.0, 0.0), drum_xy=(5.0, -3.0))
    h = Harness(w, read(DROP_BALL_MAT))
    h.run(max_s=150)
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'AlignTo', 'ApproachTarget', 'SweepMat', 'CenterOver', 'Hold'], h.task_order()
    assert h.drop_xy is not None and not h.dropper_holding
    miss = math.dist(h.drop_xy, w.drum_xy)
    assert miss < 0.06, f'放球位置離 drum 中心 {miss:.2f} m'


def test_drop_ball_mat_reverses_at_edge_to_find_right_drum():
    """藍桶在右側 3 m：先往左掃到地毯盡頭後折返往右找到並投球。"""
    w = MatDrumWorld(mat_xy=(5.0, 0.0), drum_xy=(5.0, 3.0))
    h = Harness(w, read(DROP_BALL_MAT, {'sweep_sway': 0.3}))
    h.run(max_s=180)
    assert h.status == Status.SUCCESS, h.logs
    assert h.drop_xy is not None and not h.dropper_holding
    assert math.dist(h.drop_xy, w.drum_xy) < 0.06
    sweep_sways = [c.sway for c in h.cmds('SweepMat')]
    assert min(sweep_sways) < 0 and max(sweep_sways) > 0, '應先往左再折返往右'


def test_drop_ball_mat_no_drum_fails_without_drop():
    """綠墊上完全沒有目標藍桶：折返掃完後安全失敗，不放球。"""
    w = MatDrumWorld(mat_xy=(5.0, 0.0), has_drum=False)
    h = Harness(w, read(DROP_BALL_MAT, {'sweep_sway': 0.35}))
    h.run(max_s=200)
    assert h.status == Status.FAILURE, h.logs
    assert h.drop_xy is None and h.dropper_holding, '沒找到目標不能放球'
    assert 'CenterOver' not in h.task_order()
    assert h.runner.mode == Mode.FINISH and not h.armed
