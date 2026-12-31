"""閃橘色 flare 的佈局掃描（不是 pytest，手動跑）：315 組佈局，印過門數、離 flare 最近的距離。

    cd src/orca_mission && python3 test/sweep_avoid.py --fx 806 --speed 0.85 --pass-s 15 --jobs 8

門在船前 10.8 m，flare 在船前 2.8～6.8 m（離門至少 4 m，規則範圍）。推力 0.3 → 0.30 m/s × speed（2026-12-12 實機水下的 DVL）。
--fx：606 是 D435i 空氣中，806 是水下（× 1.33）。有 1 px 框邊雜訊、10% 掉幀，框會被畫面邊緣切掉。
"""
import argparse
import math
import multiprocessing
import os
import random
import sys

sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')]
import harness  # noqa: E402
import numpy as np  # noqa: E402
from harness import FRONT, FlareWorld, Harness, World  # noqa: E402
from orca_mission.bt.loader import read  # noqa: E402
from orca_mission.localizer import OdomConfig  # noqa: E402
from py_trees.common import Status  # noqa: E402

TREE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'trees', 'gate_pass_yaw.yaml')


class SweepWorld(FlareWorld):
    def __init__(self, gate_xy, orange_xy, rng, a):
        super().__init__({}, orange_xy=orange_xy)
        self.has_gate, self.gate_xy, self.rng, self.a = True, gate_xy, rng, a
        self.closest, self.hide_gate = math.inf, False

    def detect(self):
        a, rng, out = self.a, self.rng, []
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        dx, dy = self.orange_xy[0] - self.x, self.orange_xy[1] - self.y
        fwd, right = dx * c + dy * s, -dx * s + dy * c
        if 0.3 < fwd < 8 and rng.random() >= a.drop:
            u, w, cam = 320 + a.fx * right / fwd, a.fx * 0.15 * a.flare_box / fwd, self.depth + 0.2
            x0, x1 = max(0, u - w / 2 + rng.gauss(0, 1)), min(640, u + w / 2 + rng.gauss(0, 1))
            y0, y1 = max(0, 240 + a.fx * (0.5 - cam) / fwd), min(480, 240 + a.fx * (2 - cam) / fwd)
            if x1 - x0 > 4 and y1 - y0 > 5:
                out.append(('orange_flare', 0.9, (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0))
        g = World.see(self)
        if g and not self.hide_gate and rng.random() >= a.drop:
            w = min(640, max(9, g[1] * a.gate_box * (1 + rng.gauss(0, a.gate_noise))))
            out.append(('gate', 0.9, g[0], 240, w, g[1] * 0.6))
        return {FRONT.frame_id: out}

    def step(self, cmd):
        super().step(cmd)
        self.closest = min(self.closest, math.hypot(self.orange_xy[0] - self.x, self.orange_xy[1] - self.y))


def setup(a):
    global ARGS, SPEC
    ARGS = a
    harness.FX, harness.SPEED = a.fx, 1.0 * a.speed
    SPEC = read(TREE, {'avoid_pass_s': a.pass_s} if a.pass_s else None)


def run(layout):
    """一組佈局 → (過門了嗎, 離 flare 最近幾公尺, 花幾秒, 繞幾次)。亂數種子跟著佈局，每次跑結果一樣。"""
    a, (gy, ox, rel) = ARGS, layout
    w = SweepWorld((10.8, gy), (ox, gy + rel), random.Random(f'{gy},{ox},{rel}'), a)
    h = Harness(w, SPEC, odom=OdomConfig(speed_surge=1.0, speed_sway=1.0, deadband=0.0, tau=1.5))
    h.perception.on_camera_info('front', 640, 480, np.array([606, 0, 320, 0, 606, 240, 0, 0, 1.0]))
    if a.hide_gate:
        step = w.step

        def hidden(cmd):
            t = h.runner.running()
            w.hide_gate = t is not None and t.name == 'Dodge'
            step(cmd)
        w.step = hidden
    h.run(max_s=400)
    ok = h.status == Status.SUCCESS and w.cross_y is not None and abs(w.cross_y) < 0.45
    return bool(ok), w.closest, h.t, h.task_order().count('Dodge')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fx', type=float, default=806)
    ap.add_argument('--speed', type=float, default=1.0)
    ap.add_argument('--drop', type=float, default=0.1)
    ap.add_argument('--flare-box', type=float, default=1.0)
    ap.add_argument('--gate-box', type=float, default=1.0)
    ap.add_argument('--gate-noise', type=float, default=0.0)
    ap.add_argument('--hide-gate', action='store_true', help='Dodge 時完全看不到門：測只靠秒數')
    ap.add_argument('--pass-s', type=float, help='覆寫 avoid_pass_s（flare 離開畫面後直走幾秒）')
    ap.add_argument('--jobs', type=int, default=4)
    a = ap.parse_args()
    layouts = [(gy, ox, rel) for gy in (0, 1.5, -1.5, 3, -3, 5, -5) for ox in (2.8, 3.8, 4.8, 5.8, 6.8)
               for rel in (0, 0.2, -0.2, 0.5, -0.5, 0.9, -0.9, 1.3, -1.3)]
    with multiprocessing.Pool(a.jobs, setup, (a,)) as pool:
        res = pool.map(run, layouts, chunksize=5)
    d = sorted(r[1] for r in res)
    dodged = [r[3] for r in res if r[3]]
    print(f'{" ".join(sys.argv[1:]) or "預設"}：{len(res)} 組，過門 {sum(r[0] for r in res)}，離 flare < 0.45 m {sum(x < 0.45 for x in d)}，'
          f'最近 {d[0]:.2f}、5% {d[len(d) // 20]:.2f}、中位 {d[len(d) // 2]:.2f} m，有繞 {len(dodged)}（兩次以上 {sum(n > 1 for n in dodged)}），'
          f'平均 {sum(r[2] for r in res) / len(res):.0f} 秒')
    for r, lay in zip(res, layouts):
        if not r[0] or r[1] < 0.45:
            print(f'  門 y {lay[0]:+.1f}、flare x {lay[1]:.1f} 偏 {lay[2]:+.1f}：{"過門" if r[0] else "沒過"}，最近 {r[1]:.2f} m，繞 {r[3]} 次')


if __name__ == '__main__':
    main()
