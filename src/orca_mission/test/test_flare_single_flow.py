"""只撞一支柱子的行為樹（trees/flare_single.yaml）在平面模型裡跑。

    cd src/orca_mission && python3 -m pytest test/test_flare_single_flow.py
"""
import math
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


def chase(h):
    """ChaseFlare 那一段：[(t, Command)]，不含結束時推力歸 0 的那一筆。"""
    part, = [cmds for name, cmds in h.segments() if name == 'ChaseFlare']
    return part


@pytest.mark.parametrize('label', ['red_flare', 'yellow_flare', 'blue_flare'])
@pytest.mark.parametrize('xy', [(3.5, 0.3), (0.5, 3.4), (-3.4, -0.5)])
def test_finds_and_hits_one(label, xy):
    """flare 在前面、右邊、後面：轉 yaw 找到、往前走並轉頭對準、看不見（1 m 內偵測不到）後再往前 6 秒撞到，然後上鎖。"""
    w = FlareWorld({label: xy}, near=1.0)
    h = run(w)
    assert h.status == Status.SUCCESS, h.logs
    assert w.drops == [label], h.logs
    assert h.task_order() == ['Dive', 'ScanFor', 'ChaseFlare'], h.task_order()
    assert any(f'撞過：{label}' in line for line in h.logs), h.logs


def test_keeps_going_forward_and_only_steers_with_yaw():
    """柱子一開始偏右 20°：不停下來對準，推力只增不減，只轉 yaw、不平移。"""
    w = FlareWorld({'blue_flare': (3.4, 1.24)}, near=1.0)
    h = run(w)
    cmds = [c for _, c in chase(h)]
    surge = [c.surge for c in cmds]
    assert surge == sorted(surge) and surge[-1] == pytest.approx(0.2)
    assert all(c.sway == 0.0 for c in cmds)
    assert w.drops == ['blue_flare'], h.logs


@pytest.mark.parametrize('ram_s', [1.0, 3.0, 6.0])
def test_forward_time_after_unseen_is_adjustable(ram_s):
    """-p ram_s=…：柱子最後一次入鏡之後再往前這麼多秒。"""
    w = FlareWorld({'blue_flare': (3.5, 0.0)}, near=1.0)
    seen = []
    detect = w.detect

    def spy():
        out = detect()
        if any(out.values()):
            seen.append(h.t)
        return out
    w.detect = spy
    h = Harness(w, read(TREE, {'ram_s': ram_s}))
    h.run(max_s=400.0)
    assert h.status == Status.SUCCESS, h.logs
    assert chase(h)[-1][0] - seen[-1] == pytest.approx(ram_s, abs=0.15)


def test_stops_scanning_at_first_flare_seen():
    """預設什麼顏色都找：正前方就看到了，不會再轉一圈。"""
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


def test_lost_far_away_looks_again_and_is_not_a_hit():
    """離 3.7 m 就再也看不見：還很遠，不算撞過。重新轉一圈找，找不到就失敗、上浮。"""
    w = FlareWorld({'blue_flare': (5.0, 0.0)}, near=3.7)
    h = run(w)
    assert h.status == Status.FAILURE and w.drops == []
    assert not any('撞過' in line for line in h.logs), h.logs
    assert 1.3 < w.x < 3.0


def test_unseen_after_scan_looks_around_again():
    """掃到之後柱子就看不見 8 秒：不往前，自己重新轉頭找，再看到就接著撞到。"""
    w = FlareWorld({'blue_flare': (0.5, 3.4)}, near=1.0)
    detect, t0 = w.detect, []

    def blackout():
        if not t0 and h.runner.running() is not None and h.runner.running().name == 'ChaseFlare':
            t0.append(h.t)
            h.frames.clear()          # 還在路上的也丟掉：只剩掃描時已經收到的舊畫面
        return {} if t0 and h.t - t0[0] < 8.0 else detect()
    w.detect = blackout
    h = Harness(w, read(TREE, {}))
    h.run(max_s=400.0)
    assert t0 and h.status == Status.SUCCESS and w.drops == ['blue_flare'], h.logs
    assert h.task_order() == ['Dive', 'ScanFor', 'ChaseFlare'], h.task_order()
    assert all(c.surge == 0.0 for t, c in chase(h) if t - t0[0] < 8.0)


def test_works_without_distance(monkeypatch):
    """估不出距離（一律 NaN）也照樣撞到。"""
    monkeypatch.setattr('orca_mission.tasks.flare.flare_distance', lambda *a, **k: math.nan)
    w = FlareWorld({'red_flare': (0.5, 3.4)}, near=1.0)
    h = run(w)
    assert h.status == Status.SUCCESS and w.drops == ['red_flare'], h.logs


@pytest.mark.parametrize('label', ['orange_flare', 'yellow_flare'])
def test_orange_is_rammed_too(label):
    """不判斷顏色：橘色 flare（不管認成橘色還是黃色）也撞。"""
    w = FlareWorld({}, orange_xy=(3.0, 0.3), orange_as=label, near=1.0)
    h = run(w)
    assert h.status == Status.SUCCESS and w.orange_hit, h.logs


def test_orange_in_the_way_does_not_stop():
    """目標前面有橘色 flare：不會停下來上浮，先碰到哪支就撞哪支。"""
    w = FlareWorld({'blue_flare': (5.0, 0.0)}, orange_xy=(2.5, 0.2), near=1.0)
    h = run(w)
    assert h.status == Status.SUCCESS and (w.orange_hit or w.drops), h.logs


def test_label_flickering_between_colours():
    """同一支柱子每一幀認成不同顏色：照樣跟到底、撞到。"""
    w = FlareWorld({'yellow_flare': (3.0, 0.5)}, near=1.0)
    detect, n = w.detect, [0]

    def flicker():
        n[0] += 1
        name = ['yellow_flare', 'orange_flare', 'red_flare'][n[0] % 3]
        return {k: [(name, *d[1:]) for d in v] for k, v in detect().items()}
    w.detect = flicker
    h = run(w)
    assert h.status == Status.SUCCESS and w.drops == ['yellow_flare'], h.logs


@pytest.mark.parametrize('xy', [(2.0, 0.2), (2.8, 0.3)])
def test_shallow_pool_only_needs_depth(xy):
    """0.84 m 的池子：只要改 depth，池深設定（2 m）不用改。"""
    # 淺池的柱子要更近，底部才出畫面（這裡約 0.75 m）。實機的紀錄是貼上去才看不見
    w = FlareWorld({'red_flare': xy}, floor=0.84, near=0.4)
    h = run(w, depth=0.25)
    assert h.status == Status.SUCCESS and w.drops == ['red_flare'], h.logs
