"""過門時閃橘色 flare（trees/gate_pass_yaw.yaml 的 AvoidObstacle、tasks/avoid.py 的 Dodge）在平面模型裡跑。

下潛 → 轉頭找門（FindGate）→ 轉回歸零航向 → 平移到門前 → 開始往前時，前面立著橘色 flare 擋路，就往旁邊讓開、直走過去
（航向不動，只看畫面比例），flare 離開畫面後再直走 PASS_S 秒，就從「平移對準門」重來（回到門中線靠視覺）→ 過門。不擋路的不繞。

    cd src/orca_mission && python3 -m pytest test/test_avoid_flow.py
"""
import dataclasses
import math
import os

import pytest
from py_trees.common import Status

from harness import CY, DT, GATE_W, FlareWorld, Harness, World
from orca_mission.bt.loader import TreeError, read

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
GATE_PASS = os.path.join(TREES, 'gate_pass_yaw.yaml')
# 固定秒數要照船速、視角訂。這個平面模型的視角比水下寬（flare 在前方約 2.2 m 才離開畫面，水下約 3.3 m），
# 樹裡的 15 秒會走到門邊。這裡用 (2.2 + 1.4) m ÷ 0.3 m/s（繞的時候 surge 0.3），
# 再扣停下來的滑行（10～11.5 秒都過，12 秒會停得離門太近）；樹的預設值用 sweep_avoid.py 照水下視角、實機船速掃
PASS_S = 11.0


class GateOrangeWorld(FlareWorld):
    """門（World）加上池底的橘色 flare（FlareWorld）。記下船中心離橘色 flare 最近的距離。"""

    def __init__(self, gate_xy, orange_xy, **kw):
        super().__init__({}, orange_xy=orange_xy, **kw)
        self.has_gate, self.gate_xy = True, gate_xy
        self.closest = math.inf
        self.min_y, self.max_y = math.inf, -math.inf
        self.x_at_dodge = None

    def detect(self):
        out = super().detect()
        seen = World.see(self)
        if seen is not None:
            out[next(iter(out))].append(('gate', 0.9, seen[0], CY, seen[1], seen[1] * 0.6))
        return out

    def step(self, cmd):
        super().step(cmd)
        self.min_y, self.max_y = min(self.min_y, self.y), max(self.max_y, self.y)
        if self.orange_xy is not None:
            self.closest = min(self.closest, math.hypot(self.orange_xy[0] - self.x, self.orange_xy[1] - self.y))


def run(orange_xy, orange_as='orange_flare', gate_xy=(10.0, 0.0), overrides=None):
    w = GateOrangeWorld(gate_xy, orange_xy, orange_as=orange_as)
    h = Harness(w, read(GATE_PASS, {'avoid_pass_s': PASS_S, **(overrides or {})}))
    h.run(max_s=300)
    return h, w


def assert_dodged(h, w, side):
    assert h.status == Status.SUCCESS, h.logs
    assert not w.orange_hit, h.logs
    assert w.closest > 0.9, f'離橘色 flare 最近 {w.closest:.2f} m'
    assert any('往' + ('左' if side < 0 else '右') + '繞' in line for line in h.logs), h.logs
    # 航向鎖在歸零時的航向，繞的時候不轉；有往前走過它（回到門中線交給 CenterGate）
    cmds = h.cmds('Dodge')
    assert cmds and {round(c.target_yaw, 6) for c in cmds} == {0.0}
    assert any(c.surge > 0 for c in cmds)
    i = h.task_order().index('Dodge')
    assert h.task_order()[i + 1] == 'CenterGate'
    assert w.cross_y is not None and abs(w.cross_y) < GATE_W / 2 - 0.3, w.cross_y   # 相對門中心


@pytest.mark.parametrize('orange_y, side', [(0.2, -1), (-0.2, 1)])
def test_dodges_when_moving_forward_then_passes_gate(orange_y, side):
    """橘色 flare 在門中線右邊一點（+0.2 m）就往左繞，左邊一點就往右繞；先對準門，
    一開始往前就繞（不等到接近 flare）；繞完照樣過門。"""
    h, w = run((5.0, orange_y))
    assert_dodged(h, w, side)
    order = h.task_order()
    assert order[:6] == ['Dive', 'FindGate', 'TurnTo', 'CenterGate', 'ApproachGate', 'Dodge'], order
    assert order.count('Dodge') == 1
    assert order[6:8] == ['CenterGate', 'ApproachGate'], order       # 繞完從對準門重來
    # 繞的時候離門中線最遠約 clearance − 0.2（flare 本來就偏 0.2 m）
    far = w.min_y if side < 0 else w.max_y
    assert 1.2 - abs(orange_y) - 0.1 < abs(far) < 1.9


def test_gate_off_to_side_centers_first_then_dodges_shorter_side():
    """門中線偏右 1.5 m、flare 在門中線左邊 0.1 m：先平移到門前，從門中線看往右繞比較近。"""
    h, w = run((5.0, 1.4), gate_xy=(10.0, 1.5))
    assert_dodged(h, w, 1)


def test_flare_at_edge_of_view_dodges_early():
    """flare 一開始在畫面右邊（6 m 外、偏右 1 m），門在正前方：直直往門走會離它 1 m（< 1.2），一往前就往左繞。"""
    h, w = run((6.0, 1.0))
    assert_dodged(h, w, -1)
    assert h.task_order()[:6] == ['Dive', 'FindGate', 'TurnTo', 'CenterGate', 'ApproachGate', 'Dodge']


def test_ignores_orange_flare_off_path():
    """橘色 flare 離門中線 2 m（> clearance）：不繞，照原本的順序過門。"""
    h, w = run((5.0, 2.0))
    assert h.status == Status.SUCCESS, h.logs
    assert 'Dodge' not in h.task_order()
    assert not w.orange_hit


def test_orange_mislabelled_as_yellow_is_not_an_obstacle():
    """只看模型給的 label：橘色被認成 yellow_flare 時不當障礙物（不用框的幾何量高度猜顏色）。"""
    h, w = run((5.0, 0.2), orange_as='yellow_flare')
    assert 'Dodge' not in h.task_order()


def test_without_avoidance_it_hits():
    """對照：框寬門檻設成 1（等於不繞），一樣的佈局會撞到橘色 flare。"""
    h, w = run((5.0, 0.2), overrides={'avoid_see_width': 1.0})
    assert 'Dodge' not in h.task_order()
    assert w.orange_hit


def test_lane_geometry():
    from orca_mission.tasks.avoid import in_the_way, lane_of, pick_side
    for z in (2.0, 4.0, 8.0):               # 同樣偏 1.2 m：遠近、焦距都不影響
        for f in (462.0, 606.0, 806.0):
            assert lane_of(f * 1.2 / z / 320, f * 0.15 / z / 640) == pytest.approx(8.0)
    assert in_the_way(1.3, 0.0, 8.0) and not in_the_way(13.3, 0.0, 8.0)
    assert in_the_way(13.3, 10.0, 8.0)      # 門中線在右邊 10 個寬：平移過去會經過
    assert pick_side(1.3, 0.0, 8.0) == -1 and pick_side(-1.3, 0.0, 8.0) == 1
    assert pick_side(0.0, 0.0, 8.0, prefer=-1.0) == -1


def test_gate_side_after_dodge():
    """繞完看不到門時往哪邊找：最後看到的門中線，加上之後 flare 的 lane 變化（船又橫移了多少）。"""
    from orca_mission.tasks.avoid import Dodge
    d = Dodge(lane=0.0, width=0.03)
    d.last_lane, d.gate_ref = 8.0, 0.0      # 開始時看到門，之後往左移了 8 個 flare 寬
    d.gate = 1.0
    assert d.gate_now() == 9.0              # 門原本差不多在正前方：現在在右邊
    d.gate = -20.0
    assert d.gate_now() == -12.0            # 門原本就在左邊很遠：往左繞完還是在左邊
    d.gate = None
    assert d.gate_now() is None


def test_loader_checks_avoid_params():
    spec = read(GATE_PASS)
    node = spec['root']['children'][-1]['children'][3]
    assert node['type'] == 'AvoidObstacle'
    for bad in ({'prefer': 'up'}, {'lane_min': -1.0}, {'labels': 3}, {'bogus': 1}):
        broken = {**node, **bad}
        with pytest.raises(TreeError):
            read({'root': broken})


def test_gazebo_like_layout_with_odometry_mismatch():
    """照 2026-12-29 Gazebo 撞到的情形：門在左前方 4.3 m、flare 就在門中線上（門前 5 m），
    推算位置以為推力 ≤ 0.09 不會動（死區），實際的船（這個平面模型）沒有死區；surge 0.2、sway 0.3 推算得準。
    以前：接手時沒算 CenterGate 往左的慣性、小推力（sway 0.092）把船推向 flare，撞到。"""
    from orca_mission.localizer import OdomConfig
    from harness import SPEED
    w = GateOrangeWorld((10.8, -4.3), (5.8, -4.3))
    # 比例照 surge 0.2、sway 0.3 推算得準（跟 Gazebo 一樣），只有接近死區的小推力推算以為不動
    k = (1.0 - 0.09)
    odom = OdomConfig(speed_surge=SPEED * 0.2 * k / 0.11, speed_sway=SPEED * 0.3 * k / 0.21, deadband=0.09, tau=1.5)
    h = Harness(w, read(GATE_PASS, {'avoid_pass_s': PASS_S}), odom=odom)
    h.run(max_s=300)
    assert h.status == Status.SUCCESS, h.logs
    assert 'Dodge' in h.task_order()
    assert not w.orange_hit, h.logs
    assert w.closest > 0.8, f'離橘色 flare 最近 {w.closest:.2f} m'
    assert w.cross_y is not None and abs(w.cross_y) < GATE_W / 2 - 0.3, w.cross_y


def test_flare_close_to_gate_recenters():
    """flare 離門 3.5 m：繞完時門已經很近，照樣重跑平移對準、接近門，對齊完才盲衝
    （以前門很近時會直接接近、盲走，沒對準）。"""
    h, w = run((6.5, 0.2), gate_xy=(10.0, 0.0))
    assert h.status == Status.SUCCESS, h.logs
    order = h.task_order()
    assert order[:8] == ['Dive', 'FindGate', 'TurnTo', 'CenterGate', 'ApproachGate', 'Dodge',
                         'CenterGate', 'ApproachGate'], order
    assert not w.orange_hit and w.closest > 1.0
    assert w.cross_y is not None and abs(w.cross_y) < GATE_W / 2 - 0.3, w.cross_y


@pytest.mark.parametrize('gate_xy, orange_xy, min_clear', [
    ((10.0, 3.0), (4.5, 3.0), 0.9),     # 船在 flare 左邊很遠：看不到 flare 時也要能往繞行的那條線靠
    ((8.0, 3.0), (2.5, 2.1), 0.4),      # 平移到門中線時 flare 才從畫面邊緣進來、已經在前面 2.5 m
    ((10.0, 1.5), (7.0, 1.1), 0.9),
], ids=['far-left-of-flare', 'appears-late', 'right'])
def test_layouts_from_sweep(gate_xy, orange_xy, min_clear):
    """2026-12-29 平面模型掃 315 組（門 3 種距離 × 7 種橫向、flare 在門前 2.5／4／5.5 m、離門中線 5 種橫向）
    之後留下的代表：每組都要過門、不撞，繞完看不到門時不能平移找門找到超時。"""
    h, w = run(orange_xy, gate_xy=gate_xy)
    assert h.status == Status.SUCCESS, h.logs
    assert not w.orange_hit and w.closest > min_clear, (w.closest, h.logs)
    assert w.cross_y is not None and abs(w.cross_y) < GATE_W / 2 - 0.3, w.cross_y
    assert not any('CenterGate FAILED' in line for line in h.logs), h.logs


@pytest.mark.parametrize('gate_xy, orange_xy', [
    ((8.0, 0.0), (6.0, 0.0)),           # flare 在門中線上、離門 2 m
    ((12.0, -5.0), (10.0, -5.0)),       # 門在左前方 5 m（視野外）、flare 在門前 2 m
    ((10.0, 1.5), (8.0, 1.1)),          # flare 離門 2 m、偏門中線 0.4 m
    ((8.0, 3.0), (5.5, 3.9)),           # 離門 2.5 m
], ids=['on-centerline', 'gate-out-of-view', 'off-centerline', 'gap-2.5'])
def test_flare_too_close_to_gate_fails_safely(gate_xy, orange_xy):
    """flare 離門太近（2 m）：繞完已經近到看不到門。CenterGate 不後退（船後面沒有相機，
    Gazebo 裡斜著退回去擦到剛繞過的 flare），往門那邊平移找不到就失敗：不撞、不盲衝。"""
    h, w = run(orange_xy, gate_xy=gate_xy)
    assert h.status == Status.FAILURE, h.logs
    assert not w.orange_hit and w.closest > 0.9, (w.closest, h.logs)
    assert any('CenterGate FAILED' in line for line in h.logs), h.logs


@pytest.mark.parametrize('gate_xy, orange_xy', [
    ((10.8, 9.0), (3.8, 1.35)),         # 門在右前方很遠
    ((10.8, -9.0), (3.8, -1.35)),       # 門在左前方很遠
], ids=['right', 'left'])
def test_flare_beside_sway_path_is_not_dodged(gate_xy, orange_xy):
    """平移去門前的路上看到 flare，但它離門中線很遠：平移時船不往前，不用繞，先平移到門前再直直過去
    （以前平移到一半就繞，把門繞出畫面；2026-12-29 Gazebo K、L）。"""
    h, w = run(orange_xy, gate_xy=gate_xy)
    assert h.status == Status.SUCCESS, h.logs
    assert 'Dodge' not in h.task_order(), h.logs
    assert w.closest > 2.0
    assert w.cross_y is not None and abs(w.cross_y) < GATE_W / 2 - 0.3, w.cross_y


@pytest.mark.parametrize('gate_y, expected', [
    (9.0, 10.0),            # 整段都看不到門：Dodge 不知道門在哪，不能蓋掉 FindGate 找到的方位
    (0.0, -45.0),           # 看得到門（往右繞完，門中線在左邊）：換成從繞完的位置看過去的那邊
], ids=['gate-out-of-view', 'gate-in-view'])
def test_dodge_only_overwrites_bearing_when_gate_seen(gate_y, expected):
    spec = read({'root': {'type': 'Sequence', 'children': [
        {'type': 'Zero'}, {'type': 'Arm', 'depth': 1.0}, {'type': 'Dive', 'depth': 1.0},
        {'type': 'AvoidObstacle', 'child': {'type': 'Cruise', 'surge': 0.2, 'seconds': 3.0}}]}})
    w = GateOrangeWorld((12.0, gate_y), (4.0, -0.2))
    h = Harness(w, spec)
    h.ctx.memory['gate_bearing'] = 10.0
    h.run(max_s=100)
    assert 'Dodge' in h.task_order() and not w.orange_hit, h.logs
    assert h.ctx.memory['gate_bearing'] == pytest.approx(expected), h.logs


class HeldWorld(GateOrangeWorld):
    """開始避障後 hold_s 秒內船前進不了（例如被水流頂住），橫移照常。"""

    def __init__(self, *args, hold_s=math.inf, **kw):
        super().__init__(*args, **kw)
        self.hold_s, self.held, self.dodging = hold_s, 0.0, lambda: False

    def step(self, cmd):
        if self.held > 0 or self.dodging():
            self.held += DT
            if self.held <= self.hold_s:
                cmd, self.u = dataclasses.replace(cmd, surge=0.0), 0.0
        super().step(cmd)


def run_held(w, **overrides):
    h = Harness(w, read(GATE_PASS, {'avoid_pass_s': PASS_S, **overrides}))

    def dodging():
        t = h.runner.running()
        return t is not None and t.name == 'Dodge'
    w.dodging = dodging
    h.run(max_s=400)
    return h


def test_dodge_timeout_continues_mission():
    """避障逾時、flare 還看得到（還在前面）：不失敗，從對準門重來；往前時還擋路就再避一次，照樣過門。"""
    w = HeldWorld((10.0, 0.0), (5.0, 0.2), hold_s=25.0)
    h = run_held(w, avoid_timeout=20.0)
    assert h.status == Status.SUCCESS, h.logs
    order = h.task_order()
    assert order[5:10] == ['Dodge', 'CenterGate', 'ApproachGate', 'Dodge', 'CenterGate'], order
    assert not w.orange_hit and w.closest > 0.9, (w.closest, h.logs)
    assert w.cross_y is not None and abs(w.cross_y) < GATE_W / 2 - 0.3, w.cross_y


def test_dodge_timeout_stuck_forever_still_ends():
    """一直前進不了：避 max_dodges（2）次後失敗、上鎖，不會一直推下去。"""
    w = HeldWorld((10.0, 0.0), (5.0, 0.2))
    h = run_held(w, avoid_timeout=20.0)
    assert h.status == Status.FAILURE, h.logs
    assert h.task_order().count('Dodge') == 2, h.logs
    assert not w.orange_hit and not h.armed


@pytest.mark.parametrize('timeout', [8.0, 12.0, 16.0, 20.0, 24.0, 28.0])
@pytest.mark.parametrize('orange_y', [0.0, 0.5, -0.5])
def test_dodge_timeout_beside_flare_finishes_passing(timeout, orange_y):
    """逾時的時候 flare 已經離開畫面（可能就在船旁邊）：先走完再回去對準門，不能往門平移撞上它。
    不管在哪一刻逾時都不撞。"""
    h, w = run((5.0, orange_y), overrides={'avoid_timeout': timeout})
    assert not w.orange_hit and w.closest > 0.8, (w.closest, h.logs)


def test_dodge_failure_while_finding_gate_searches_again():
    """找不到門、往前走時避障一直過不去：這一輪算沒找到，回去轉頭找門，不能當成找到門去對準。"""
    w = HeldWorld((10.0, 0.0), (5.0, 0.2))
    w.has_gate = False
    h = run_held(w, avoid_timeout=10.0)
    order = h.task_order()
    assert h.status == Status.FAILURE, h.logs
    assert 'Dodge' in order and 'CenterGate' not in order, order
    assert order.count('FindGate') == 3, order
    assert not w.orange_hit
