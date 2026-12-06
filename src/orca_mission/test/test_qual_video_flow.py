"""資格影片的行為樹（trees/qual_video.yaml）在平面模型裡跑。

流程：下潛 → 直走 out_m（5 m）→ 停 → 順時針轉 180°（兩次 +90°）→ 往回走 back_m → 停在水下等 kill switch → 上鎖。
另外測 CruiseDistance（走到推算距離就停）。

    cd src/orca_mission && python3 -m pytest test/
"""
import math
import os

import pytest
from py_trees.common import Status

from harness import Harness, World
from orca_mission.bt.loader import read
from orca_mission.snapshot import Snapshot
from orca_mission.task_runner import Mode
from orca_mission.tasks.base import Status as TaskStatus
from orca_mission.tasks.basic import CruiseDistance
from orca_mission.vehicle import Command, wrap

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
QUAL_VIDEO = os.path.join(TREES, 'qual_video.yaml')
ORDER = ['Dive', 'CruiseDistance', 'Hold', 'TurnTo', 'CruiseDistance', 'Hold']


class LogWorld(World):
    """沒有門；每一步記下 (時間, x, y, yaw)。"""

    def __init__(self, **kw):
        super().__init__(has_gate=False, **kw)
        self.log = []
        self.clock = None

    def step(self, cmd):
        super().step(cmd)
        self.log.append((self.clock(), self.x, self.y, self.yaw))


def run(**over):
    w = LogWorld()
    h = Harness(w, read(QUAL_VIDEO, {'wait_s': 5, **over}))
    w.clock = lambda: h.t
    h.run()
    return h


def test_qual_video_flow():
    h = run()
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ORDER
    w = h.world
    segs = h.segments()

    def x_at(t):
        return next(x for tt, x, _, _ in w.log if tt >= t)

    out_end, back_start, back_end = segs[1][1][-1][0], segs[4][1][0][0], segs[4][1][-1][0]
    assert x_at(out_end) == pytest.approx(5.0, abs=0.3)          # 去程走到推算 5 m 就停
    far = max(x for _, x, _, _ in w.log)
    assert 5.0 <= far <= 6.0                                    # 停下來還會滑一點
    assert x_at(back_start) - x_at(back_end) == pytest.approx(2.0, abs=0.3)   # 回程約 2 m
    assert abs(w.y) < 1.0                                       # 原地轉，沒有偏太多
    assert abs(wrap(w.yaw - 180.0)) < 8.0                       # 最後船頭朝回來的方向
    assert all(abs(c.target_depth - 0.5) < 1e-9 for c in h.cmds('CruiseDistance'))
    assert h.runner.mode == Mode.FINISH and not h.armed


def test_uturn_is_clockwise():
    """規則要順時針轉 180°：轉向的過程中船的航向只往右（順時針為正）變。"""
    h = run()
    turn = h.segments()[3]                                      # 兩個 TurnTo 連在一起（同名，併成一段）
    assert turn[0] == 'TurnTo'
    t0, t1 = turn[1][0][0], turn[1][-1][0]
    targets = [c.target_yaw for _, c in turn[1]]
    assert all(wrap(b - a) >= -1e-6 for a, b in zip(targets, targets[1:]))
    # 船實際的航向：從 0° 一路往右到 180°，沒有往左轉超過 1°
    log = [(t, yaw) for t, _, _, yaw in h.world.log if t0 <= t <= t1]
    steps = [wrap(b - a) for (_, a), (_, b) in zip(log, log[1:])]
    assert all(d > -1.0 for d in steps)
    assert sum(steps) == pytest.approx(180.0, abs=10.0)
    # 兩次 90° 中間不停：從 20° 轉到 160° 的時間跟一口氣轉（30°/s）差不多
    acc, at = 0.0, {}
    for (t, _), d in zip(log[1:], steps):
        acc += d
        for mark in (20.0, 160.0):
            if acc >= mark and mark not in at:
                at[mark] = t
    assert at[160.0] - at[20.0] <= 140.0 / 30.0 + 1.0


def test_waits_underwater_with_depth_hold():
    """停在水下等 kill switch：推力 0、深度和航向維持，等 wait_s 秒才上鎖。"""
    h = run(wait_s=8)
    last = h.segments()[-1]
    assert last[0] == 'Hold'
    assert last[1][-1][0] - last[1][0][0] == pytest.approx(8.0, abs=0.15)
    assert all(c.surge == 0 and c.sway == 0 and abs(c.target_depth - 0.5) < 1e-9 for _, c in last[1])
    assert h.world.depth > 0.4                                  # 等的時候船在水下


def test_out_max_s_caps_distance():
    """推算距離走不到（例如推力太小）：out_max_s 到了就停，不會一直走。"""
    h = run(out_m=50.0, out_max_s=5)
    assert h.status == Status.SUCCESS, h.logs
    assert h.segments()[1][0] == 'CruiseDistance'
    seg = h.segments()[1][1]
    assert seg[-1][0] - seg[0][0] == pytest.approx(5.0, abs=0.15)


def _snap(t, pose):
    return Snapshot(now=t, depth=0.5, heading=0.0, pose=pose)


def test_cruise_distance_unit():
    c = CruiseDistance(distance=2.0, surge=0.3)
    c.start(_snap(0.0, (1.0, 1.0)), Command(0.0, 0.0, 0.5, 0.0))
    assert c.tick(_snap(1.0, (2.0, 1.0))).surge == 0.3
    assert c.status == TaskStatus.RUNNING
    out = c.tick(_snap(2.0, (3.0, 1.0)))
    assert c.status == TaskStatus.SUCCEEDED and out.surge == 0.0


def test_cruise_distance_max_s():
    c = CruiseDistance(distance=2.0, max_s=3.0, surge=0.3)
    c.start(_snap(0.0, (0.0, 0.0)), Command(0.0, 0.0, 0.5, 0.0))
    c.tick(_snap(2.9, (0.5, 0.0)))
    assert c.status == TaskStatus.RUNNING
    c.tick(_snap(3.0, (0.5, 0.0)))
    assert c.status == TaskStatus.SUCCEEDED and '0.5 m' in c.message
