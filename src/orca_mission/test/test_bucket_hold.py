"""維持在盆子正上方（tasks/bucket_hold.py、trees/bucket_hold_test.yaml）：換水深、盆寬，同一組控制參數都要回得來。"""
import glob
import math
import os
import random
import re

import pytest
import yaml
from py_trees.common import Status

from harness import CX, CY, H, W, Harness
from test_drop_bucket_flow import BucketWorld
from orca_mission.bt.loader import read
from orca_mission.perception import BUCKET_SOURCE, CameraConfig, Perception
from orca_mission.snapshot import Snapshot
from orca_mission.tasks.bucket_hold import HoldBucket
from orca_mission.vehicle import Command, VehicleState

TREE = os.path.join(os.path.dirname(__file__), '..', 'trees', 'bucket_hold_test.yaml')
BIG = TREE.replace('.yaml', '_big.yaml')
DT, DEPTH, LENS = 0.05, 0.1, 0.34
RIM = 0.2       # 盆緣至少要有這麼多比例在畫面裡才認得到。鏡頭太近、整個畫面都在盆子裡面時算不出圓心
MAGNET = (-0.05, 0.0)


def quaternion(pitch_down, roll_right):
    """船頭朝下、右舷朝下幾度 → (x, y, z, w)，mavros 的座標（前、左、上）。"""
    p, r = math.radians(pitch_down) / 2, math.radians(roll_right) / 2
    return math.sin(r) * math.cos(p), math.cos(r) * math.sin(p), -math.sin(r) * math.sin(p), math.cos(r) * math.cos(p)


class Tank:
    """水槽：推力有死區、船慢慢跟上，影像晚 0.2 秒、有雜訊，船身一直搖，磁鐵不在鏡頭下面。"""

    def __init__(self, water, width, tall=0.3, hfov=38.0, image_yaw=0.0, sway_deg=5.0, seed=1, **params):
        self.h, self.width = water - DEPTH - LENS - tall, width
        self.f = W / 2 / math.tan(math.radians(hfov / 2))
        self.image_yaw = image_yaw
        self.sway_deg, self.rand = sway_deg, random.Random(seed)
        self.pos, self.vel, self.t = [0.0, 0.0], [0.0, 0.0], 0.0      # 鏡頭相對盆子中心（往前, 往右舷）
        self.vehicle = VehicleState()
        self.cam = Perception([CameraConfig('bottom', 'b', '/b', mount_pitch=-90.0, image_yaw=image_yaw)])
        self.cam.on_camera_info('bottom', W, H, [self.f, 0, CX, 0, self.f, CY, 0, 0, 1])
        self.late = []
        self.task = HoldBucket(water_depth=water, bucket_width=width, bucket_height=tall, lens_depth=LENS,
                               magnet_ahead=MAGNET[0], magnet_right=MAGNET[1], **params)
        self.task.start(self.snap(), Command(0.0, 0.0, DEPTH, 0.0))

    def snap(self):
        return Snapshot(now=self.t, depth=DEPTH, heading=0.0, frames=self.cam.snapshot(), plumb_at=self.vehicle.plumb_at)

    def off(self):
        """磁鐵離盆子中心多遠。"""
        return math.hypot(self.pos[0] + MAGNET[0], self.pos[1] + MAGNET[1])

    def look(self, down, right):
        """盆口圓心經過傾斜的鏡頭投影到畫面。"""
        x, y, z = -self.pos[0], -self.pos[1], self.h            # 世界：前、右、下
        p, r = math.radians(down), math.radians(right)
        x, z = x * math.cos(p) + z * math.sin(p), -x * math.sin(p) + z * math.cos(p)
        y, z = y * math.cos(r) + z * math.sin(r), -y * math.sin(r) + z * math.cos(r)
        a, k = math.radians(self.image_yaw), self.f / z
        noise = lambda: self.rand.gauss(0, 0.015 * self.width * k)
        u = CX + k * (x * math.sin(a) + y * math.cos(a)) + noise()
        v = CY + k * (-x * math.cos(a) + y * math.sin(a)) + noise()
        d = self.width * k * self.rand.uniform(0.94, 1.0)
        rim = [(u + d / 2 * math.cos(i * math.pi / 30), v + d / 2 * math.sin(i * math.pi / 30)) for i in range(60)]
        seen = sum(0 <= x <= W and 0 <= y <= H for x, y in rim) / 60
        return [('blue_drum', 0.9, u, v, d, d)] if seen >= RIM else []

    def run(self, seconds, push=(0.0, 0.0)):
        """push：這段時間手推著船，速度固定 [m/s]。"""
        for _ in range(round(seconds / DT)):
            down, right = self.sway_deg * math.sin(2.1 * self.t), self.sway_deg * math.cos(1.7 * self.t)
            self.vehicle.on_orientation(self.t, *quaternion(down, right))
            if round(self.t / DT) % 2 == 0:
                self.late.append((self.t, self.look(down, right)))
            while self.late and self.late[0][0] <= self.t - 0.2:
                t, dets = self.late.pop(0)
                self.cam.on_detections(t, 'b', dets, lambda _: 0.0, BUCKET_SOURCE)
            cmd = self.task.tick(self.snap())
            for i, u in enumerate((cmd.surge, cmd.sway)):
                want = math.copysign(1.2 * max(0.0, abs(u) - 0.08), u)
                self.vel[i] = push[i] if any(push) else self.vel[i] + (want - self.vel[i]) * DT / 1.3
                self.pos[i] += self.vel[i] * DT
            self.t += DT


# 推開多遠（2027-01-02 在這個模型裡量的，八個方向都回得來的最遠距離：依序 80、70、50、60、50、35、25 cm）
@pytest.mark.parametrize('water, width, tall, away', [
    (2.5, 0.6, 0.3, 0.6), (2.0, 0.6, 0.3, 0.5), (1.6, 0.6, 0.3, 0.35), (2.0, 0.4, 0.3, 0.4), (1.6, 0.4, 0.3, 0.3),
    (1.3, 0.3, 0.3, 0.25), (0.93, 0.17, 0.13, 0.18)])
@pytest.mark.parametrize('angle', [0, 135, 250])
def test_comes_back(water, width, tall, away, angle):
    """慢慢推開、停住再放手。推太快、整個盆子滑出畫面的話，回不來是正常的。"""
    w = Tank(water, width, tall)
    w.run(15)
    assert w.task.count == 1, w.task.feedback
    a = math.radians(angle)
    w.run(away / 0.2, (0.2 * math.cos(a), 0.2 * math.sin(a)))
    w.vel = [0.0, 0.0]
    w.run(20)
    assert w.task.count >= 2 and w.off() < w.task.leave + 0.01, (w.task.feedback, w.off())


def test_tilt_is_removed():
    """船歪著不動、就在正上方：算出來的位置還是 0。"""
    for tilt in ((8.0, 0.0), (0.0, 8.0), (-6.0, 5.0)):
        w = Tank(2.0, 0.6, image_yaw=45.0)
        w.pos = [-MAGNET[0], -MAGNET[1]]
        w.rand.gauss, w.rand.uniform = (lambda *_: 0.0), (lambda *_: 1.0)
        w.vehicle.on_orientation(0.0, *quaternion(*tilt))
        w.cam.on_detections(0.0, 'b', w.look(*tilt), lambda _: 0.0, BUCKET_SOURCE)
        w.task.tick(w.snap())
        assert math.hypot(*w.task.pos) < 0.01, (tilt, w.task.pos)


def test_stops_when_lost():
    w = Tank(2.0, 0.6)
    w.run(10)
    w.look = lambda *_: []
    w.run(5)
    assert (w.task.last.surge, w.task.last.sway) == (0.0, 0.0) and '看不到盆子' in w.task.feedback


def test_wrong_numbers_do_not_move():
    """水深寫錯，圓的大小對不上：不動，印出兩個高度。"""
    w = Tank(3.0, 0.6)
    w.task.p.water_depth = 1.5
    w.run(5)
    assert (w.task.last.surge, w.task.last.sway) == (0.0, 0.0) and '大小不對' in w.task.feedback


@pytest.mark.parametrize('tree, mode, depth', [(TREE, 'ALT_HOLD', 0.1), (BIG, 'STABILIZE', 0.0)])
def test_tree_holds_then_stops(tree, mode, depth):
    w = BucketWorld(drum_xy=(0.25, -0.2), mat_xy=(0.0, 0.0))
    h = Harness(w, read(tree, {'lens_depth': 0.0, 'water_depth': 2.0, 'bucket_width': 0.6, 'bucket_height': 0.3}))     # 這個模型的鏡頭就在深度讀數的位置
    assert h.run(max_s=170) is None, h.logs
    assert h.task_order() == ['HoldBucket'] and abs(w.depth - depth) < 0.02 and h.mode == mode
    assert math.dist((w.x - 0.05, w.y), w.drum_xy) < 0.09       # 對準的是磁鐵，在鏡頭後方 5 cm
    assert h.run(max_s=200) == Status.SUCCESS and h.t < 190 and not h.armed, h.logs


def test_two_trees_differ_only_in_width_and_depth():
    small, big = (yaml.safe_load(open(p, encoding='utf-8')) for p in (TREE, BIG))
    assert small['vars'].pop('depth') == 0.1
    assert (small['vars'].pop('bucket_width'), big['vars'].pop('bucket_width')) == (0.17, 0.38)
    assert small['vars'] == big['vars']
    for t in (small, big):
        t['root']['children'] = [c for c in t['root']['children'] if c['type'] != 'Arm']
    assert small['root'] == big['root']


def test_scripts_start_the_bucket_detector():
    """mission.sh 用 grep 找自己一行的 `bucket: true` 來決定要不要啟動桶子偵測；寫在 {} 裡就找不到，任務會等到逾時。"""
    def needs_bucket(node):
        if isinstance(node, dict):
            return node.get('bucket') is True or any(map(needs_bucket, node.values()))
        return isinstance(node, list) and any(map(needs_bucket, node))

    for path in glob.glob(os.path.join(os.path.dirname(TREE), '*.yaml')):
        with open(path, encoding='utf-8') as f:
            text = f.read()
        assert needs_bucket(yaml.safe_load(text)) == bool(re.search('^ *bucket: true', text, re.M)), path
