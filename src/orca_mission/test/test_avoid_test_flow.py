"""只測避障的行為樹（trees/avoid_test.yaml）在平面模型裡跑：下潛 → 直走 → 繞紅色柱子 → 接續直走 → 上浮，沒有門。

    cd src/orca_mission && python3 -m pytest test/test_avoid_test_flow.py
"""
import dataclasses
import os

import pytest
from py_trees.common import Status

import harness
from harness import FlareWorld, Harness
from orca_mission.bt.loader import read
from test_avoid_flow import PASS_S, GateOrangeWorld, HeldWorld

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
TREE = os.path.join(TREES, 'avoid_test.yaml')
CRUISE_S = 8.0      # 測接續直走用：預設 3 秒太短，還沒走到開始繞的地方就結束


def run(w, **overrides):
    h = Harness(w, read(TREE, {'avoid_pass_s': PASS_S, **overrides}))
    if isinstance(w, HeldWorld):
        w.dodging = lambda: (t := h.runner.running()) is not None and t.name == 'Dodge'
    h.run(max_s=400)
    return h


def world(orange_xy, cls=GateOrangeWorld, label='red_flare', **kw):
    """平面模型裡擋路的那支柱子（orange_xy），被認成 label。"""
    w = cls((10.0, 0.0), orange_xy, orange_as=label, **kw)
    w.has_gate = False
    return w


def nodes(node, kind):
    """樹裡所有 type 是 kind 的節點。"""
    found = [node] if node['type'] == kind else []
    for c in [*node.get('children', []), *([node['child']] if 'child' in node else [])]:
        found += nodes(c, kind)
    return found


def test_same_avoidance_as_gate_pass_yaw():
    """避障的參數、預設值跟 gate_pass_yaw 一樣，只差在閃紅色柱子、不看門、固定直走比較短。"""
    full, single = read(os.path.join(TREES, 'gate_pass_yaw.yaml')), read(TREE)
    (mine,) = nodes(single['root'], 'AvoidObstacle')
    theirs = nodes(full['root'], 'AvoidObstacle')
    assert theirs and mine['gate_labels'] == [] and mine['labels'] == ['red_flare']

    def params(n):
        return {k: v for k, v in n.items() if k not in ('name', 'child', 'labels', 'gate_labels', 'pass_s')}
    for other in theirs:
        assert params(mine) == params(other)
    assert single['vars']['depth'] == full['vars']['depth'] and single['vars']['surge'] == full['vars']['surge']


@pytest.mark.parametrize('x', [3.0, 4.0, 5.0, 6.0])
@pytest.mark.parametrize('y, side', [(0.0, 1), (0.3, -1), (-0.3, 1), (0.8, -1), (-0.8, 1)])
def test_dodges_then_continues(x, y, side):
    """擋路就往近的那邊繞（正前方往右），航向不動，走過 flare 之後再直走一段、上浮。"""
    w = world((x, y))
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'Cruise', 'Dodge', 'Cruise', 'Hold'], h.task_order()
    assert not w.orange_hit and w.closest > 0.9, (w.closest, h.logs)
    assert (w.y > 0) == (side > 0), w.y
    assert w.x > x + 0.3                # 有走過去
    assert {round(c.target_yaw, 6) for _, name, c in h.trace if name} == {0.0}
    assert not h.armed


def test_total_forward_about_4_m(monkeypatch):
    """預設值、從 flare 前方 3 m 出發：整趟往前約 4 m，而且有走過 flare。
    鏡頭要跟水下差不多窄（806 是 D435i 水下）：視角越廣，flare 越晚離開畫面，走得越遠（fx 320 約 6 m）。"""
    monkeypatch.setattr(harness, 'FX', 806.0)
    w = world((3.0, 0.1))
    h = Harness(w, read(TREE))
    h.run(max_s=400)
    assert h.status == Status.SUCCESS and 'Dodge' in h.task_order() and not w.orange_hit, h.logs
    assert 3.5 < w.x < 4.6, w.x


def test_goes_straight_when_not_in_the_way():
    """flare 在旁邊 2 m（> 1.2 m）：不繞，直走完上浮。"""
    w = world((5.0, 2.0))
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'Cruise', 'Hold']
    assert abs(w.y) < 0.05 and not w.orange_hit


def test_orange_is_not_dodged():
    """只閃紅色柱子：正前方是橘色的就照樣直走。"""
    h = run(world((5.0, 0.2), label='orange_flare'))
    assert h.task_order() == ['Dive', 'Cruise', 'Hold'], h.logs


def test_no_flare_goes_straight_and_surfaces():
    w = FlareWorld({})
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'Cruise', 'Hold'] and not h.armed


def test_gate_in_view_does_not_change_side():
    """池子裡剛好有門：不看它。flare 偏右就往左繞（gate_pass_yaw 會因為門在右邊很遠改往右）。"""
    w = GateOrangeWorld((10.0, 4.0), (5.0, 0.3), orange_as='red_flare')
    h = run(w)
    assert h.status == Status.SUCCESS and w.y < 0 and not w.orange_hit, h.logs


def test_timeout_goes_straight_beside_flare():
    """避障逾時、flare 還在前面：不失敗，重新直走。這時已經橫移到旁邊，又沒有門要對回去，所以不用再繞。"""
    w = world((5.0, 0.2), HeldWorld, hold_s=25.0)
    h = run(w, avoid_timeout=20.0)
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'Cruise', 'Dodge', 'Cruise', 'Hold'], h.task_order()
    assert w.y < -1.0 and not w.orange_hit


class StuckWorld(HeldWorld):
    """開始避障後完全動不了（前進、橫移都沒用）。"""

    def step(self, cmd):
        if self.held > 0 or self.dodging():
            cmd, self.v = dataclasses.replace(cmd, sway=0.0), 0.0
        super().step(cmd)


def test_stuck_fails_and_disarms():
    """繞 2 次 flare 還擋在前面：失敗、上鎖。"""
    w = world((5.0, 0.0), StuckWorld)
    h = run(w, avoid_timeout=10.0)
    assert h.status == Status.FAILURE, h.logs
    assert h.task_order().count('Dodge') == 2 and not w.orange_hit and not h.armed, h.logs


def cruise_times(h):
    return [seg[-1][0] - seg[0][0] for name, seg in h.segments() if name == 'Cruise']


@pytest.mark.parametrize('see_width', [0.018, 0.03])       # 0.03：靠近一點（約 3.6 m）才開始繞，繞之前走得比較久
def test_cruise_resumes_after_dodge(see_width):
    """繞完接續直走：前後兩段加起來是 cruise_s，不從頭算。"""
    w = world((4.4, 0.2))
    h = run(w, avoid_see_width=see_width, cruise_s=CRUISE_S)
    assert h.status == Status.SUCCESS and not w.orange_hit, h.logs
    times = cruise_times(h)
    assert len(times) == 2 and sum(times) == pytest.approx(CRUISE_S, abs=0.4), times
    if see_width == 0.03:
        assert times[0] > 3.0 and times[1] < CRUISE_S - 3.0, times


def test_cruise_restarts_without_resume():
    """沒寫 resume（gate_pass_yaw 找門途中的往前走）：照舊從頭走。"""
    spec = read(TREE, {'avoid_pass_s': PASS_S, 'avoid_see_width': 0.03, 'cruise_s': CRUISE_S})
    (cruise,) = nodes(spec['root'], 'Cruise')
    del cruise['resume']
    h = Harness(world((4.4, 0.2)), spec)
    h.run(max_s=400)
    times = cruise_times(h)
    assert len(times) == 2 and times[0] > 3.0 and times[1] == pytest.approx(CRUISE_S, abs=0.3), times
    assert not any('resume' in n for n in nodes(read(os.path.join(TREES, 'gate_pass_yaw.yaml'))['root'], 'Cruise'))
