"""只撞一支柱子的行為樹（trees/flare_single.yaml）在平面模型裡跑。

    cd src/orca_mission && python3 -m pytest test/test_flare_single_flow.py
"""
import os

import pytest
from py_trees.common import Status

from harness import FlareWorld, Harness
from orca_mission.bt.loader import read
from orca_mission.task_runner import Mode

TREE = os.path.join(os.path.dirname(__file__), '..', 'trees', 'flare_single.yaml')


def run(world, **over):
    h = Harness(world, read(TREE, over))
    h.run(max_s=400.0)
    assert h.runner.mode == Mode.FINISH and not h.armed     # 成功或失敗都上鎖、浮上來
    return h


@pytest.mark.parametrize('label', ['red_flare', 'yellow_flare', 'blue_flare'])
@pytest.mark.parametrize('xy', [(3.5, 0.3), (0.5, 3.4), (-3.4, -0.5)])
def test_finds_and_hits_one(label, xy):
    """flare 在前面、右邊、後面：轉 yaw 找到、對準、接近到看不見（1 m 內偵測不到）、盲衝撞到，然後上鎖。"""
    w = FlareWorld({label: xy}, near=1.0)
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert w.drops == [label], h.logs
    assert h.task_order() == ['Dive', 'ScanFor', 'AlignTo', 'ApproachFlare', 'Cruise'], h.task_order()
    assert any('看不見了' in line for line in h.logs), h.logs
    assert any(f'撞過：{label}' in line for line in h.logs), h.logs


def test_stops_scanning_at_first_flare_seen():
    """預設紅黃藍都找：正前方就看到了，不會再轉一圈。"""
    w = FlareWorld({'yellow_flare': (3.5, 0.0)}, near=1.0)
    h = run(w)
    assert all(abs(c.target_yaw) < 10 for c in h.cmds('ScanFor'))
    assert w.drops == ['yellow_flare'], h.logs


def test_only_the_chosen_flare():
    """-p flare=red_flare：黃的比較近、先看到，也只撞紅的。"""
    w = FlareWorld({'yellow_flare': (2.5, 0.0), 'red_flare': (0.0, 3.5)}, near=1.0)
    run(w, flare='red_flare')
    assert w.drops == ['red_flare']


def test_nothing_there_surfaces_without_moving_forward():
    """轉一圈沒看到：失敗、上浮，沒有往前走過。"""
    w = FlareWorld({})
    h = run(w)
    assert h.status == Status.FAILURE
    assert h.task_order() == ['Dive', 'ScanFor']


def test_lost_far_away_does_not_ram():
    """離 3 m 以上就再也看不見（偵測不穩）：不盲衝，上浮。"""
    w = FlareWorld({'blue_flare': (5.0, 0.0)}, near=3.7)
    h = run(w)
    assert h.status == Status.FAILURE and 'Cruise' not in h.task_order(), h.logs
    assert w.drops == []


def test_orange_is_not_rammed():
    """橘色 flare 被認成黃的：高度不對，不當成目標。"""
    w = FlareWorld({}, orange_xy=(3.5, 0.0), orange_as='yellow_flare', near=1.0)
    h = run(w)
    assert h.status == Status.FAILURE and not w.orange_hit
