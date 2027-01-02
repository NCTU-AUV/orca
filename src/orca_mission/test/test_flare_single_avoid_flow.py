"""只撞一支、途中會避障的行為樹（trees/flare_single_avoid.yaml）在平面模型裡跑。

    cd src/orca_mission && python3 -m pytest test/test_flare_single_avoid_flow.py
"""
import math
import os

import pytest
from py_trees.common import Status

import harness
from harness import FRONT, FlareWorld, Harness
from orca_mission.bt.loader import read
from orca_mission.task_runner import Mode
from orca_mission.tasks.flare import ScanFor

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
TREE = os.path.join(TREES, 'flare_single_avoid.yaml')


class HidingWorld(FlareWorld):
    """黃色柱子會擋住它後面的柱子；記下船離黃色最近多遠。"""
    closest = math.inf

    def step(self, cmd):
        super().step(cmd)
        if 'yellow_flare' in self.flares:
            self.closest = min(self.closest, math.dist(self.flares['yellow_flare'], (self.x, self.y)))

    def detect(self):
        dets = super().detect()[FRONT.frame_id]
        yellow = [d for d in dets if d[0] == 'yellow_flare']
        if not yellow:
            return {FRONT.frame_id: dets}
        (_, _, u, _, w, _), = yellow
        far = math.dist(self.flares['yellow_flare'], (self.x, self.y))
        return {FRONT.frame_id: [d for d in dets if d in yellow or abs(d[2] - u) > w / 2
                                 or math.dist(self.flares[d[0]], (self.x, self.y)) < far]}


def world(blue, yellow=None, cls=None):
    flares = {'blue_flare': blue, **({} if yellow is None else {'yellow_flare': yellow})}
    return (cls or HidingWorld)(flares, near=0.6)


def run(w, **over):
    h = Harness(w, read(TREE, over))
    h.run(max_s=500.0)
    assert h.runner.mode == Mode.FINISH and not h.armed     # 成功或失敗都上鎖、浮上來
    return h


def nodes(node, kind):
    found = [node] if node['type'] == kind else []
    for c in [*node.get('children', []), *([node['child']] if 'child' in node else [])]:
        found += nodes(c, kind)
    return found


@pytest.fixture(params=[462.0, 806.0], ids=['69deg', '43deg'])
def lens(request, monkeypatch):
    """前視的水平視角：69°，和 D435i 在水下的約 43°。"""
    monkeypatch.setattr(harness, 'FX', request.param)


def test_same_ram_as_flare_single_and_same_dodge_as_avoid_test():
    mine, single, avoid = (read(os.path.join(TREES, f'{n}.yaml'))
                           for n in ('flare_single_avoid', 'flare_single', 'avoid_test'))

    def only(spec, kind, *skip):
        (n,) = nodes(spec['root'], kind)
        return {k: v for k, v in n.items() if k not in skip}
    assert only(mine, 'ChaseFlare', 'labels', 'scan_step') == only(single, 'ChaseFlare', 'labels')
    assert only(mine, 'ScanFor', 'labels', 'step', 'away_from') == only(single, 'ScanFor', 'labels')
    skip = ('name', 'child', 'labels', 'pass_s')
    assert only(mine, 'AvoidObstacle', *skip) == only(avoid, 'AvoidObstacle', *skip)
    assert mine['vars']['flare'] == ['blue_flare'] and mine['vars']['avoid'] == ['yellow_flare']
    assert only(mine, 'AvoidObstacle')['labels'] == ['yellow_flare']
    assert only(mine, 'ChaseFlare')['labels'] == only(mine, 'ScanFor')['labels'] == ['blue_flare']


@pytest.mark.parametrize('blue, yellow', [
    ((4.5, 0.5), (2.5, 0.1)), ((4.5, -0.5), (2.5, -0.1)), ((5.0, -0.6), (3.0, -0.1)),
    ((0.5, 4.5), (0.0, 2.5)), ((-4.5, 0.5), (-2.5, 0.0))])
def test_dodges_then_finds_it_again_and_hits(lens, blue, yellow):
    """黃色在船和藍色中間（前、右、後）：繞過去、重新轉 yaw 找、從那裡走過去撞到藍色，沒碰到黃色。"""
    w = world(blue, yellow)
    h = run(w)
    assert h.status == Status.SUCCESS and w.drops == ['blue_flare'], h.logs
    assert h.task_order()[:6] == ['Dive', 'ScanFor', 'ChaseFlare', 'Dodge', 'ScanFor', 'ChaseFlare'], h.task_order()


def first_turn(h):
    """繞完之後重新找的時候，一開始往哪邊轉（+1 右、−1 左）；不用轉是 0。"""
    scan = [cmds for name, cmds in h.segments() if name == 'ScanFor'][1]
    yaw = [c.target_yaw for _, c in scan]
    return next((math.copysign(1.0, y - yaw[0]) for y in yaw if abs(y - yaw[0]) > 0.5), 0.0)


@pytest.mark.parametrize('offset', [0.1, -0.1])
def test_scans_back_towards_the_side_it_came_from(offset):
    """往右繞就先往左找，往左繞就先往右找：不用轉大半圈。讓開遠一點、直走 6 秒，藍色才會在畫面外、要轉頭找。"""
    w = world((3.8, 0.0), (2.0, offset))
    h = run(w, avoid_lane_min=14.0, avoid_pass_s=6.0)
    assert h.status == Status.SUCCESS and h.task_order().count('Dodge') == 1, h.logs
    side = math.copysign(1.0, next(c.sway for c in h.cmds('Dodge') if c.sway))
    assert side == -math.copysign(1.0, offset)
    assert first_turn(h) == -side
    second = [cmds for name, cmds in h.segments() if name == 'ScanFor'][1]
    assert second[-1][0] - second[0][0] < 15.0


@pytest.mark.parametrize('blue, yellow', [
    ((2.5, 0.0), (4.5, 0.3)), ((3.0, 0.0), (4.2, 0.2)), ((3.5, 0.0), (5.0, -0.2)),     # 在藍色後面
    ((4.0, 0.0), (3.0, 2.0)),                                                          # 在旁邊 2 m
    ((2.7, 2.2), (3.0, -0.1))])                                                        # 轉向藍色之前的正前方
def test_does_not_dodge_when_not_in_the_way(lens, blue, yellow):
    w = world(blue, yellow)
    h = run(w)
    assert h.status == Status.SUCCESS and w.drops[0] == 'blue_flare', h.logs
    assert h.task_order() == ['Dive', 'ScanFor', 'ChaseFlare'], h.task_order()


def test_without_obstacle_same_as_flare_single():
    w = world((3.0, 0.5))
    h = run(w)
    assert h.status == Status.SUCCESS and w.drops == ['blue_flare'], h.logs
    assert h.task_order() == ['Dive', 'ScanFor', 'ChaseFlare']


def test_only_hits_blue():
    """場上只有黃的、紅的：不撞，轉一圈後上浮。"""
    w = HidingWorld({'yellow_flare': (2.5, 0.0), 'red_flare': (2.0, 1.5)}, near=0.6)
    h = run(w)
    assert h.status == Status.FAILURE and h.task_order() == ['Dive', 'ScanFor'] and not w.drops


def test_target_hidden_on_the_way_still_dodges():
    """走到一半藍色被黃色擋住、看不見了：照樣閃，不會照最後的航向撞上黃色。"""
    w = world((5.0, 0.3), (2.8, 0.05))
    detect = w.detect

    def hide():
        out = detect()
        if w.x > 0.1:
            out[FRONT.frame_id] = [d for d in out[FRONT.frame_id] if d[0] != 'blue_flare' or w.x > 2.5]
        return out
    w.detect = hide
    h = run(w)
    assert 'Dodge' in h.task_order() and 'yellow_flare' not in w.drops, h.logs


def test_yellow_right_in_front_hides_the_target():
    """藍色整支被黃色擋住：找不到就上浮，不往前走。"""
    w = world((4.5, 0.0), (2.5, 0.0))
    h = run(w)
    assert h.status == Status.FAILURE and h.task_order() == ['Dive', 'ScanFor'] and not w.drops


def test_stuck_fails_and_disarms():
    """推不動：繞 2 次黃色還擋在前面，失敗、上鎖。"""
    class Stuck(HidingWorld):
        def step(self, cmd):
            xy = self.x, self.y
            super().step(cmd)
            self.x, self.y = xy
    w = world((4.0, 0.3), (1.5, 0.05), Stuck)
    h = run(w, avoid_timeout=10.0)
    assert h.status == Status.FAILURE and h.task_order().count('Dodge') == 2 and not w.drops, h.logs


def test_labels_are_adjustable():
    """-p flare=yellow_flare -p avoid=red_flare：閃紅的、撞黃的。"""
    w = FlareWorld({'yellow_flare': (4.0, 0.3), 'red_flare': (2.0, 0.05)}, near=0.6)
    h = run(w, flare='yellow_flare', avoid='red_flare')
    assert h.status == Status.SUCCESS and w.drops == ['yellow_flare'], h.logs
    assert 'Dodge' in h.task_order()


@pytest.mark.parametrize('yellow', [(1.8, 0.15), (2.0, -0.3), (2.4, 0.3)])
@pytest.mark.parametrize('blue', [3.2, 4.5])
def test_default_pass_does_not_overshoot(monkeypatch, yellow, blue):
    """實機相機的視角：閃一次就過，直走 2 秒不會超過藍柱子。"""
    monkeypatch.setattr(harness, 'FX', 602.0)
    w = world((blue, 0.0), yellow)
    h = run(w)
    assert h.status == Status.SUCCESS and w.drops == ['blue_flare'], h.logs
    assert h.task_order().count('Dodge') == 1, h.task_order()


def test_away_from_is_checked():
    for ok in (0.0, 1, -1.0, '@dodge_side'):
        ScanFor.check({'away_from': ok})
    with pytest.raises(ValueError, match='away_from'):
        ScanFor.check({'away_from': 2})
