"""過門時閃橘色 flare（trees/gate_pass.yaml 的 AvoidObstacle、tasks/avoid.py 的 Dodge）在平面模型裡跑。

起點和門之間的前進線上立著橘色 flare：接近門時看到它擋路 → 停 → 左右平移 1.2 m → 往前走過它 →
平移回前進線 → 從「平移對準門」重來 → 過門。不在前進線上的不閃。

    cd src/orca_mission && python3 -m pytest test/test_avoid_flow.py
"""
import math
import os

import pytest
from py_trees.common import Status

from harness import CY, GATE_W, FlareWorld, Harness, World
from orca_mission.bt.loader import TreeError, read

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
GATE_PASS = os.path.join(TREES, 'gate_pass.yaml')


class GateOrangeWorld(FlareWorld):
    """門（World）加上池底的橘色 flare（FlareWorld）。記下船中心離橘色 flare 最近的距離。"""

    def __init__(self, gate_xy, orange_xy, **kw):
        super().__init__({}, orange_xy=orange_xy, **kw)
        self.has_gate, self.gate_xy = True, gate_xy
        self.closest = math.inf
        self.min_y = math.inf

    def detect(self):
        out = super().detect()
        seen = World.see(self)
        if seen is not None:
            out[next(iter(out))].append(('gate', 0.9, seen[0], CY, seen[1], seen[1] * 0.6))
        return out

    def step(self, cmd):
        super().step(cmd)
        self.min_y = min(self.min_y, self.y)
        if self.orange_xy is not None:
            self.closest = min(self.closest, math.hypot(self.orange_xy[0] - self.x, self.orange_xy[1] - self.y))


def run(orange_xy, orange_as='orange_flare', gate_xy=(10.0, 0.0), overrides=None):
    w = GateOrangeWorld(gate_xy, orange_xy, orange_as=orange_as)
    h = Harness(w, read(GATE_PASS, overrides))
    h.run(max_s=300)
    return h, w


def dodge_sways(h):
    return [c.sway for c in h.cmds('Dodge') if c.sway != 0]


@pytest.mark.parametrize('orange_y, side', [(0.2, -1), (-0.2, 1)])
def test_dodges_orange_flare_in_path_then_passes_gate(orange_y, side):
    """橘色 flare 在前進線右邊一點（+0.2 m）就往左閃，左邊一點就往右閃；閃完照樣過門。"""
    h, w = run((5.0, orange_y))
    assert h.status == Status.SUCCESS, h.logs
    assert not w.orange_hit, h.logs
    assert w.closest > 1.0, f'離橘色 flare 最近 {w.closest:.2f} m'
    order = h.task_order()
    assert order[:4] == ['Dive', 'CenterGate', 'ApproachGate', 'Dodge'], order
    assert order.count('Dodge') == 1
    assert order[4:6] == ['CenterGate', 'ApproachGate'], order       # 閃完從對準門重來
    sways = dodge_sways(h)
    assert sways[0] == pytest.approx(side * 0.3) and sways[-1] == pytest.approx(-side * 0.3)
    # 航向全程鎖住；Dodge 平移時不往前、往前時不平移
    assert {round(c.target_yaw, 6) for c in h.cmds('Dodge')} == {0.0}
    assert all(c.surge == 0 or c.sway == 0 for c in h.cmds('Dodge'))
    assert any('往' + ('左' if side < 0 else '右') + '閃' in line for line in h.logs), h.logs
    assert w.cross_y is not None and abs(w.cross_y) < GATE_W / 2 - 0.3, w.cross_y


def test_dodge_shift_distance():
    """平移的距離照 avoid_shift：最遠的橫向位移約 1.2 m（flare 本來就偏右 0.2 m，間距約 1.4 m）。"""
    h, w = run((5.0, 0.2))
    assert h.status == Status.SUCCESS, h.logs
    assert w.min_y == pytest.approx(-1.2, abs=0.15)


def test_ignores_orange_flare_off_path():
    """橘色 flare 離前進線 2 m（> half_width）：不閃，照原本的順序過門。"""
    h, w = run((5.0, 2.0))
    assert h.status == Status.SUCCESS, h.logs
    assert 'Dodge' not in h.task_order()
    assert not w.orange_hit


def test_dodges_orange_mislabelled_as_yellow():
    """橘色被認成 yellow_flare（模擬裡常見）：估出來的實際高度 > pole_max，一樣當障礙物閃。"""
    h, w = run((5.0, 0.2), orange_as='yellow_flare')
    assert h.status == Status.SUCCESS, h.logs
    assert 'Dodge' in h.task_order()
    assert not w.orange_hit and w.closest > 1.0


def test_without_avoidance_it_hits():
    """對照：把觸發距離設成 0（等於不閃），一樣的佈局會撞到橘色 flare。"""
    h, w = run((5.0, 0.2), overrides={'avoid_dist': 0.0})
    assert 'Dodge' not in h.task_order()
    assert w.orange_hit


def test_loader_checks_avoid_params():
    spec = read(GATE_PASS)
    node = spec['root']['children'][-1]['children'][1]
    assert node['type'] == 'AvoidObstacle'
    for bad in ({'prefer': 'up'}, {'shift': -1.0}, {'labels': 3}, {'bogus': 1}):
        broken = {**node, **bad}
        with pytest.raises(TreeError):
            read({'root': broken})
