"""投球的行為樹（trees/drop_ball.yaml、drop_test.yaml）在平面模型裡跑。

drop_ball：下潛 → 找 drum（轉頭、靠綠墊帶路、往前走再找）→ 前視轉向對準 drum → 直接開過去到底部相機看到 → 停在正上方 → 放球 → 停。
其餘情境：沒對準不放球、放球機構沒就緒、放球失敗。

    cd src/orca_mission && python3 -m pytest test/
"""
import copy
import dataclasses
import math
import os

import pytest
from py_trees.common import Status

from harness import BOTTOM, FRONT, FXB, Done, DrumWorld, FlareWorld, Harness, World, blue_fills
from orca_mission.bt.loader import read
from orca_mission.perception import MAT_SOURCE, Perception, Sighting
from orca_mission.snapshot import Snapshot
from orca_mission.task_runner import Mode
from orca_mission.tasks.drum import ApproachTarget
from orca_mission.vehicle import Command, wrap

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
DROP_BALL = os.path.join(TREES, 'drop_ball.yaml')
DROP_BALL_MAT = os.path.join(TREES, 'drop_ball_mat.yaml')
DROP_TEST = os.path.join(TREES, 'drop_test.yaml')


def run(world, spec=DROP_BALL, **over):
    h = Harness(world, read(spec, over) if isinstance(spec, str) else spec)
    h.approach = []                 # ApproachTarget 每一步的 (目標航向, feedback)
    step = h.runner.step

    def spy(snap):
        task = h.runner.running()
        out = step(snap)
        if task is not None and task.name == 'ApproachTarget':
            h.approach.append((out.cmd.target_yaw, task.feedback))
        return out
    h.runner.step = spy
    h.run()
    return h


def test_drop_ball_over_drum():
    """drum 在右前方：轉向、開過去、停到正上方才放，放的位置離 drum 中心 6 cm 內。"""
    w = DrumWorld(drum_xy=(6.0, 1.0))
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'FindDrum', 'AlignTo', 'ApproachTarget', 'CenterOver', 'Hold'], h.task_order()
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
        if node['type'] in ('FindDrum', 'AlignTo', 'ApproachTarget', 'CenterOver'):
            found.append(node['labels'])
        for c in node.get('children', []):
            walk(c)
        if 'child' in node:
            walk(node['child'])
    walk(copy.deepcopy(spec)['root'])
    assert found == [['red_drum']] * 4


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
    spec = read(DROP_BALL, {'surge_far': 0, 'track_yaw': False})
    # 拿掉找 drum 和轉向對準（兩個都會轉），讓接近時 drum 一直偏右（只測 ApproachTarget 的左右修正）
    spec['root']['children'][-1]['children'] = [c for c in spec['root']['children'][-1]['children']
                                                if c['type'] not in ('FindDrum', 'AlignTo')]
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
            return 320.0 + self.fxb * right / h, 240.0 - self.fxb * fwd / h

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
                u, v, w = 320.0 + self.fxb * right / h, 240.0 - self.fxb * fwd / h, self.fxb * 0.6 / h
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


# ---------- 找 drum（FindDrum） ----------

class FieldWorld(MatDrumWorld):
    """drum 和綠墊分兩個來源（RF-DETR 的 /detections、傳統 CV 的 /detections/mat），各有看得到的距離。

    flares、orange_xy：另外立著的 flare（FlareWorld 的投影），只在主要來源看得到。
    """

    def __init__(self, drum_range=5.0, mat_range=7.0, mat=True, flares=None, orange_xy=None, **kw):
        super().__init__(**kw)
        self.drum_range, self.mat_range, self.mat = drum_range, mat_range, mat
        self.poles = FlareWorld(flares or {}, orange_xy=orange_xy, floor=self.floor)
        self.near_orange = math.inf
        self.track = []

    def detect(self):
        boxes = super().detect()                        # 綠墊（兩台）、底部的 drum
        out = {k: [d for d in v if d[0] != 'target_mat'] for k, v in boxes.items()}
        if self.has_drum and math.dist((self.x, self.y), self.drum_xy) <= self.drum_range:
            out[FRONT.frame_id] += DrumWorld.detect(self)[FRONT.frame_id]
        for k in ('x', 'y', 'yaw', 'depth'):
            setattr(self.poles, k, getattr(self, k))
        out[FRONT.frame_id] += self.poles.detect()[FRONT.frame_id]
        if self.mat:
            near = abs(self.mat_xy[0] - 1.0 - self.x) <= self.mat_range
            for k, v in boxes.items():
                out[(k, MAT_SOURCE)] = [d for d in v if d[0] == 'target_mat' and near]
        fills = DrumWorld.detect(self)[(BOTTOM.frame_id, MAT_SOURCE)] if self.has_drum else blue_fills(math.inf, 1.0)
        out[(BOTTOM.frame_id, MAT_SOURCE)] = out.get((BOTTOM.frame_id, MAT_SOURCE), []) + fills
        return out

    def step(self, cmd):
        super().step(cmd)
        self.track.append((self.x, self.y))
        if self.poles.orange_xy:
            self.near_orange = min(self.near_orange, math.dist((self.x, self.y), self.poles.orange_xy))


def assert_dropped(h, w):
    assert h.status == Status.SUCCESS, h.logs
    assert math.dist(h.drop_xy, w.drum_xy) < 0.06, h.logs
    # 前視看不到 drum 之後航向鎖住：直走、停到正上方都是同一個目標航向
    blind = [yaw for yaw, fb in h.approach if '看不到' in fb]
    after = blind[1:] + [c.target_yaw for c in h.cmds('CenterOver')]
    assert max(after) - min(after) < 1e-9, (min(after), max(after))


@pytest.mark.parametrize('deg, dist, mat', [(-60, 5.0, True), (-40, 4.0, True), (20, 8.0, True), (45, 4.0, True),
                                            (70, 6.0, True), (-85, 4.0, False), (20, 8.0, False), (100, 4.0, False)])
def test_sees_drum_turns_and_drives_straight_to_it(deg, dist, mat):
    """看到藍 drum（一開始可能在畫面外）：原地轉頭對準再直接開過去，不會先去綠墊、也不先橫移一大段。"""
    a = math.radians(deg)
    xy = (dist * math.cos(a), dist * math.sin(a))
    w = FieldWorld(drum_xy=xy, mat_xy=(xy[0], 0.0), mat=mat, drum_range=9.0)
    h = run(w)
    assert_dropped(h, w)
    assert h.task_order() == ['Dive', 'FindDrum', 'AlignTo', 'ApproachTarget', 'CenterOver', 'Hold'], h.task_order()
    assert all(c.surge == 0 for name in ('FindDrum', 'AlignTo') for c in h.cmds(name)), '還沒對準就往前了'
    assert all(abs(wrap(y - deg)) < 6 for y, _ in h.approach), deg
    assert all(c.sway == 0 for c in h.cmds('ApproachTarget'))
    off = max(abs(x * math.sin(a) - y * math.cos(a)) for x, y in w.track)      # 離起點到 drum 那條直線多遠
    assert off < 0.5, off


class CurrentWorld(FieldWorld):
    """有側向水流：船一直被推往 +y（右），推力、推算位置都不知道。"""

    def step(self, cmd):
        super().step(cmd)
        self.y += 0.05 * 0.05


def test_yaw_follows_drum_until_front_camera_loses_it():
    """開過去時前視看得到就用航向跟著 drum（被水流推歪也會轉回去），看不到才鎖住，之後不再轉。"""
    kw = dict(drum_xy=(9.0, 1.0), mat_xy=(9.0, 0.0), drum_range=12.0)
    w = CurrentWorld(**kw)
    h = run(w)
    assert_dropped(h, w)
    seen = [yaw for yaw, fb in h.approach if '方位差' in fb]
    blind = [yaw for yaw, fb in h.approach if '看不到' in fb]
    assert seen[0] - seen[-1] > 3, (seen[0], seen[-1])              # 船被推往右，drum 相對往左：船頭往左跟
    assert len(blind) > 40 and set(blind[1:]) == {blind[-1]}
    assert blind[-1] == pytest.approx(seen[-1], abs=0.5)
    # track_yaw=false：對準之後整段都是同一個航向，左右用 sway 修
    old = run(CurrentWorld(**kw), track_yaw=False)
    assert old.status == Status.SUCCESS and len({yaw for yaw, _ in old.approach}) == 1
    assert any(c.sway for c in old.cmds('ApproachTarget'))


def track(bearing_at, seconds):
    """只跑 ApproachTarget（track_yaw）。bearing_at(t) → drum 的絕對方位，看不到時 None。回傳每一步的 Command。"""
    task = ApproachTarget(surge=0.15, surge_far=0.25, track_yaw=True, blind_s=60.0)
    out = []
    for i in range(int(seconds / 0.05)):
        t, b = i * 0.05, bearing_at(i * 0.05)
        s = () if b is None else (Sighting(
            label='blue_drum', score=0.9, camera='front', t=t, frame=i, u=0, v=0, offset_x=0, offset_y=0, bearing=b,
            elevation=0, width=0.1, height=0.1, heading=0, abs_bearing=b),)
        snap = Snapshot(now=t, depth=0.5, heading=0.0, frames={'front': (i, t, s)})
        if i == 0:
            task.start(snap, Command())
        out.append(task.tick(snap))
    return out


def test_locks_yaw_and_slows_once_front_loses_drum():
    """前視看不到超過 1 秒就鎖死、放慢：之後又冒出一個偏 8° 的藍 drum，船頭不轉過去、也不加速。
    只掉幀 0.4 秒：先放慢，看到了就恢復（加速、繼續跟）。"""
    def lost(gap):
        return lambda t: 0.0 if t < 3 else None if t < 3 + gap else 8.0
    gone, blink = track(lost(1.6), 8), track(lost(0.4), 8)
    assert gone[59].surge == pytest.approx(0.25)
    assert gone[70].surge == gone[-1].surge == pytest.approx(0.15)
    assert gone[-1].target_yaw == 0.0
    assert blink[64].surge == pytest.approx(0.15)
    assert blink[-1].surge == pytest.approx(0.25)
    assert blink[-1].target_yaw == pytest.approx(8.0, abs=0.1)


def test_drives_fast_while_front_sees_drum():
    """前視看得到時推力 0.25，看不到就 0.15、不再加速；surge_far=0 全程 0.15，比較慢。"""
    kw = dict(mat_xy=(9.0, 0.0), drum_xy=(9.0, 1.0), drum_range=12.0)
    w = FieldWorld(**kw)
    h = run(w)
    assert_dropped(h, w)
    surge = [c.surge for c in h.cmds('ApproachTarget')]
    assert max(surge) == pytest.approx(0.25)
    last_fast = max(i for i, v in enumerate(surge) if v > 0.151)
    assert '方位差' in h.approach[last_fast][1] and '看不到' in h.approach[last_fast + 1][1]
    assert all(v <= 0.151 for v in surge[last_fast + 1:]) and len(surge) - last_fast > 40
    slow = run(FieldWorld(**kw), surge_far=0)
    assert max(c.surge for c in slow.cmds('ApproachTarget')) == pytest.approx(0.15)
    assert h.t < slow.t - 5


@pytest.mark.parametrize('gap', [0.6, pytest.param(1.5, marks=pytest.mark.xfail(
    strict=True, reason='照實機的船速（harness.SPEED），CenterOver 抵不掉側向水流：誤差停在約 5 cm，門檻 4.8 cm，60 秒逾時。'
                        '要改 CenterOver 的增益或 center_tol')), 3.0])
def test_far_detection_dropout_still_reaches_drum(gap):
    """還很遠時前視斷了一陣子（有側向水流）：看不到超過 1 秒會鎖住航向、放慢，看到後改用 sway 修，照樣投進。"""
    w = CurrentWorld(mat_xy=(9.0, 0.0), drum_xy=(9.0, 1.0), drum_range=12.0)
    h = Harness(w, read(DROP_BALL))
    detect, start = w.detect, []

    def cut():
        out = detect()
        if h.trace and h.trace[-1][1] == 'ApproachTarget':
            start.append(h.t)
            if 2.0 < h.t - start[0] < 2.0 + gap:
                out[FRONT.frame_id] = []
        return out
    w.detect = cut
    h.run()
    assert h.status == Status.SUCCESS, h.logs
    assert math.dist(h.drop_xy, w.drum_xy) < 0.06


@pytest.mark.parametrize('floor', [1.5, 3.0])
def test_approach_does_not_depend_on_floor_setting(floor):
    """池深設錯不影響投球：送出去的指令一模一樣。"""
    def go(f):
        h = Harness(FieldWorld(mat_xy=(9.0, 0.0), drum_xy=(9.0, 1.0), drum_range=12.0), read(DROP_BALL))
        h.runner.loc.cfg.floor = f
        h.run()
        assert h.status == Status.SUCCESS, h.logs
        return [c for _, _, c in h.trace]
    assert go(floor) == go(2.0)


def test_find_drum_guided_by_mat():
    """只看得到綠墊：先開去綠墊，路上看到 drum 就改成對準 drum、直接開過去。"""
    w = FieldWorld(mat_xy=(8.0, 0.0), drum_xy=(8.0, -2.0))
    h = run(w)
    assert_dropped(h, w)
    assert any('開去綠墊時 front 看到 blue_drum' in line for line in h.logs), h.logs


@pytest.mark.parametrize('side', [-3.0, 3.0])
def test_find_drum_sweeps_mat(side):
    """前視一直沒認出 drum：開到綠墊上方左右掃，底部看到後不再轉，直接停到正上方。"""
    w = FieldWorld(mat_xy=(6.0, 0.0), drum_xy=(6.0, side), drum_range=0.0)
    h = run(w)
    assert_dropped(h, w)
    assert any('bottom 掃到 blue_drum' in line for line in h.logs), h.logs
    assert any('不用轉' in line for line in h.logs), h.logs


def test_find_drum_advances_when_nothing_seen():
    """過門後太遠，drum 和綠墊都看不到：往前走再找。"""
    w = FieldWorld(mat_xy=(11.0, 0.0), drum_xy=(11.0, 2.5))
    h = run(w)
    assert_dropped(h, w)
    assert w.surged_blind


def test_find_drum_without_mat_detector():
    """沒有人發綠墊：靠轉頭和往前走照樣找到。"""
    w = FieldWorld(mat_xy=(9.0, 0.0), drum_xy=(9.0, 1.5), mat=False)
    assert_dropped(run(w), w)


@pytest.mark.parametrize('kw', [dict(mat_xy=(6.0, 0.0)), dict(mat_xy=(6.0, 0.0), mat=False)])
def test_no_drum_gives_up_without_drop(kw):
    """綠墊上沒有 drum（掃完就失敗），或什麼都沒有（找完幾輪失敗）：不放球、上鎖。"""
    h = run(FieldWorld(has_drum=False, **kw))
    assert h.status == Status.FAILURE and h.drop_xy is None and h.dropper_holding
    assert 'CenterOver' not in h.task_order()
    assert h.runner.mode == Mode.FINISH and not h.armed


def test_does_not_dodge_orange_flare():
    """往前走找的時候前方有橘色 flare：不繞，送出去的指令跟沒有它時一模一樣。"""
    kw = dict(mat_xy=(11.0, 0.0), drum_xy=(11.0, 1.0))
    plain, seen = run(FieldWorld(**kw)), run(FieldWorld(orange_xy=(4.0, 0.0), **kw))
    assert_dropped(seen, seen.world)
    assert 'Dodge' not in seen.task_order(), seen.task_order()
    assert [c for _, _, c in seen.trace] == [c for _, _, c in plain.trace]


def test_flares_on_the_way_are_mapped_without_changing_course():
    """往 drum 走的時候旁邊有 flare：記下大概位置，送出去的指令跟沒有 flare 時一模一樣。"""
    flares = {'red_flare': (4.5, 1.8), 'yellow_flare': (5.5, -2.2)}
    kw = dict(mat_xy=(9.0, 0.0), drum_xy=(9.0, 0.5))
    plain, seen = run(FieldWorld(**kw)), run(FieldWorld(flares=flares, **kw))
    assert_dropped(seen, seen.world)
    assert plain.trace == seen.trace
    got = seen.snap.flare_map
    assert set(got) == set(flares) and not plain.snap.flare_map
    for label, xy in flares.items():
        assert math.dist(got[label][:2], xy) < 0.6, (label, got[label], xy)


def test_mat_source_does_not_overwrite_or_supply_drums():
    """兩個來源各留最新一次，不互相蓋掉；綠墊那邊發的 drum 不收（桶子只認 RF-DETR）。"""
    p = Perception([FRONT, BOTTOM])
    p.on_camera_info('front', 640, 480, [462, 0, 320, 0, 462, 240, 0, 0, 1])
    drum, mat = ('blue_drum', 0.9, 320, 240, 50, 25), ('target_mat', 0.8, 300, 400, 300, 80)
    p.on_detections(1.0, FRONT.frame_id, [drum], lambda t: 0.0)
    p.on_detections(1.01, FRONT.frame_id, [mat, ('blue_fill', 0.7, 320, 240, 60, 60), ('red_drum', 0.9, 100, 240, 50, 25)], lambda t: 0.0, MAT_SOURCE)
    snap = Snapshot(now=1.1, frames=p.snapshot())
    assert snap.best(['blue_drum'], 'front') and snap.best(['target_mat'], 'front')
    assert snap.best(['blue_fill']).score == 0.7
    assert snap.best(['red_drum']) is None and snap.best(['target_mat'], 'bottom') is None
    p.on_detections(1.05, FRONT.frame_id, [], lambda t: 0.0)       # drum 不見了，綠墊還在
    snap = Snapshot(now=1.1, frames=p.snapshot())
    assert snap.best(['blue_drum']) is None and snap.best(['target_mat']) is not None


@pytest.mark.parametrize('mat_y, drum_y', [(4.0, 7.0), (-4.0, -7.0), (4.0, 1.0)])
def test_sweep_follows_mat_after_oblique_approach(mat_y, drum_y):
    """綠墊在斜前方：斜著開過去之後轉回開始時的航向再掃，才會沿著長邊掃完整張。"""
    w = FieldWorld(mat_xy=(6.0, mat_y), drum_xy=(6.0, drum_y), drum_range=0.0)
    h = run(w)
    assert_dropped(h, w)
    assert {round(c.target_yaw) for c in h.cmds('CenterOver')} == {0}


# ---------- 顏色確認（CenterOver 的 fill_min） ----------

class FakeDrumWorld(DrumWorld):
    """模型說底部有藍 drum，但畫面中央不夠藍（認錯，或框不準）。fill：中央的藍色比例，None = 沒有人發。"""

    def __init__(self, fill, **kw):
        super().__init__(drum_xy=(6.0, 0.5), **kw)
        self.fill = fill

    def detect(self):
        out = super().detect()
        key = (BOTTOM.frame_id, MAT_SOURCE)
        out[key] = [('blue_fill', self.fill, *d[2:]) for d in out[key]]
        if self.fill is None or self.fill < 0:
            del out[key]
        return out


def test_center_not_blue_does_not_drop():
    """框對準了但中央圓圈只有 50% 藍：不放球。"""
    h = run(FakeDrumWorld(0.5), fill_min=0.8)
    assert h.status == Status.FAILURE and h.drop_xy is None and h.dropper_holding
    assert any('中央藍色 50%' in line for line in h.logs), h.logs


def test_blue_fill_confirms_drop():
    w = DrumWorld(drum_xy=(6.0, 0.5))
    h = run(w, fill_min=0.8)
    assert h.status == Status.SUCCESS
    assert any('對準 blue_drum' in line and '中央藍色 100%' in line for line in h.logs), h.logs


def test_no_blue_fill_does_not_start_when_enabled():
    """打開顏色確認但沒有人發藍色比例：不開始（還沒解鎖）；投紅的不看藍色比例。"""
    h = run(FakeDrumWorld(-1), ready_timeout=3, fill_min=0.8)
    assert h.status == Status.FAILURE and h.runner.mode == Mode.IDLE
    assert any('收不到底部的藍色比例' in line for line in h.logs), h.logs
    assert run(FakeDrumWorld(-1, label='red_drum'), labels=['red_drum'], fill_min=0.8).status == Status.SUCCESS


@pytest.mark.parametrize('fill', [-1, 0.5])
def test_blue_fill_is_off_by_default(fill):
    """預設只看框：沒有人發藍色比例（實機現在這樣）、比例不夠都照樣放球。"""
    h = run(FakeDrumWorld(fill))
    assert h.status == Status.SUCCESS and h.drop_xy is not None, h.logs
    assert not any('藍色' in line for line in h.logs), h.logs


def test_blue_fill_lost_while_centering_does_not_drop():
    """對準到一半藍色比例斷了：不當成確認過，不放球。"""
    w = DrumWorld(drum_xy=(6.0, 0.0))
    h = Harness(w, read(DROP_BALL, {'fill_min': 0.8}))
    detect = w.detect

    def cut():
        out = detect()
        task = h.runner.running()
        if task is not None and task.name == 'CenterOver':
            del out[(BOTTOM.frame_id, MAT_SOURCE)]
        return out
    w.detect = cut
    h.run()
    assert h.status == Status.FAILURE and h.drop_xy is None
    assert any('收不到藍色比例' in line for line in h.logs), h.logs
