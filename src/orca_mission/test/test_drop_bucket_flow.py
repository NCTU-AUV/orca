"""用桶子模型對準圓心的投球（trees/drop_ball_bucket.yaml）在平面模型裡跑。

底部的藍桶只從 /detections/bucket 來：圓心可以在畫面外，只要桶子有一部分在畫面裡。
"""
import math
import os

import pytest
from py_trees.common import Status

import harness
from harness import BOTTOM, CX, CY, DRUM_D, DRUM_H, FRONT, H, W, Harness
from test_drop_flow import FieldWorld
from orca_mission.bt.loader import read
from orca_mission.perception import BUCKET_SOURCE, MAT_SOURCE, CameraConfig, Perception
from orca_mission.snapshot import Snapshot
from orca_mission.task_runner import Mode
from orca_mission.tasks.base import just_seen
from orca_mission.tasks.drum import ApproachTarget, CenterBucket
from orca_mission.vehicle import Command

TREE = os.path.join(os.path.dirname(__file__), '..', 'trees', 'drop_ball_bucket.yaml')
BUCKET = (BOTTOM.frame_id, BUCKET_SOURCE)


class BucketWorld(FieldWorld):
    """底部的藍桶只有桶子模型看得到。hfov、image_yaw：底部相機的視角、船頭在畫面的哪個方向。"""

    def __init__(self, hfov=40.0, image_yaw=0.0, wrong=None, **kw):
        super().__init__(**kw)
        self.fxb = (W / 2) / math.tan(math.radians(hfov / 2))
        self.image_yaw = math.radians(image_yaw)
        self.wrong = wrong              # 畫面裡多一個這種東西的框（誤報），每 10 幀一次
        self.n = 0

    def pixel(self, x, y, height):
        """池底上方 height 的點 → 畫面上的位置、每公尺幾個像素。"""
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        dx, dy = x - self.x, y - self.y
        fwd, right = dx * c + dy * s, -dx * s + dy * c
        k = self.fxb / (self.floor - height - self.depth)
        a = self.image_yaw              # 船頭在畫面的 (sin a, -cos a)
        return CX + k * (fwd * math.sin(a) + right * math.cos(a)), CY + k * (-fwd * math.cos(a) + right * math.sin(a)), k

    def mat_box(self):
        """綠墊在底部畫面裡的那一塊的外框（四邊形切到畫面範圍，再取外框）。"""
        mx, my = self.mat_xy
        poly = [self.pixel(mx + dx, my + dy, 0.0)[:2] for dx, dy in ((-1, -4), (1, -4), (1, 4), (-1, 4))]
        for i, sign, edge in ((0, 1, 0), (0, -1, W), (1, 1, 0), (1, -1, H)):
            out = []
            for a, b in zip(poly, poly[1:] + poly[:1]):
                da, db = sign * (a[i] - edge), sign * (b[i] - edge)
                if da >= 0:
                    out.append(a)
                if da * db < 0:
                    out.append(tuple(p + da / (da - db) * (q - p) for p, q in zip(a, b)))
            poly = out
            if not poly:
                return None
        us, vs = zip(*poly)
        w, h = max(us) - min(us), max(vs) - min(vs)
        return ('target_mat', 0.85, min(us) + w / 2, min(vs) + h / 2, w, h) if w > 15 and h > 15 else None

    def circle(self):
        u, v, k = self.pixel(*self.drum_xy, DRUM_H)
        r = k * DRUM_D / 2
        seen = math.hypot(u - min(max(u, 0), W), v - min(max(v, 0), H)) < 0.7 * r
        return ('blue_drum', 0.9, u, v, 2 * r, 2 * r) if seen else None

    def detect(self):
        out = super().detect()
        out[BOTTOM.frame_id] = []
        mat = self.mat_box() if self.mat else None
        out[(BOTTOM.frame_id, MAT_SOURCE)] = [mat] if mat else []
        self.n += 1
        out[BUCKET] = [c for c in [self.has_drum and self.circle()] if c]
        if self.wrong and self.n % 10 == 0:
            out[BUCKET].append(self.wrong)
        return out


def run(w, monkeypatch=None, image_yaw=0.0, **over):
    if image_yaw:
        monkeypatch.setattr(harness, 'BOTTOM', CameraConfig('bottom', BOTTOM.frame_id, '/b', mount_pitch=-90.0, image_yaw=image_yaw))
    h = Harness(w, read(TREE, over))
    h.run(max_s=400)
    return h


def assert_dropped(h, w):
    assert h.status == Status.SUCCESS, h.logs
    assert math.dist(h.drop_xy, w.drum_xy) < 0.06, h.logs
    assert h.task_order()[-2:] == ['CenterBucket', 'Hold'], h.task_order()
    assert h.runner.mode == Mode.FINISH and not h.armed


@pytest.mark.parametrize('xy', [(5.0, 0.0), (4.0, 3.0), (3.0, -4.0)])
def test_turns_and_drives_to_drum(xy):
    w = BucketWorld(drum_xy=xy, mat_xy=(xy[0], 0.0), drum_range=9.0)
    h = run(w)
    assert_dropped(h, w)
    assert h.task_order() == ['Dive', 'FindDrum', 'AlignTo', 'ApproachTarget', 'CenterBucket', 'Hold'], h.task_order()
    assert all(c.surge == 0 for name in ('FindDrum', 'AlignTo') for c in h.cmds(name))


@pytest.mark.parametrize('image_yaw, hfov', [(45.0, 38.0), (-90.0, 70.0), (180.0, 38.0)])
def test_rotated_bottom_camera(image_yaw, hfov, monkeypatch):
    """底部相機轉著裝、視角窄（實機約 38 度、轉 45 度）：照樣對準。"""
    w = BucketWorld(hfov=hfov, image_yaw=image_yaw, drum_xy=(5.0, 1.0), mat_xy=(5.0, 0.0), drum_range=9.0)
    assert_dropped(run(w, monkeypatch, image_yaw), w)


def test_goes_to_mat_then_sees_drum_on_the_way():
    w = BucketWorld(mat_xy=(8.0, 0.0), drum_xy=(8.0, -2.0))
    h = run(w)
    assert_dropped(h, w)
    assert any('開去綠墊時 front 看到 blue_drum' in line for line in h.logs), h.logs


@pytest.mark.parametrize('image_yaw', [0.0, 45.0])
@pytest.mark.parametrize('ahead', [-0.3, 0.0, 0.3])
@pytest.mark.parametrize('side', [-3.0, 1.5, 3.0])
def test_sweeps_mat(side, ahead, image_yaw, monkeypatch):
    """前視一直沒認出藍桶：開到綠墊左右平移，底部的桶子模型看到就對準。藍桶前後偏離中線一點也要掃得到。"""
    w = BucketWorld(image_yaw=image_yaw, mat_xy=(6.0, 0.0), drum_xy=(6.0 + ahead, side), drum_range=0.0)
    h = run(w, monkeypatch, image_yaw)
    assert_dropped(h, w)
    assert any('bottom:bucket 掃到 blue_drum' in line for line in h.logs), h.logs


class SeenWhileSweeping(BucketWorld):
    """藍桶在綠墊的遠端外面：平移到它前方附近，前視才認得出來。"""

    def detect(self):
        self.drum_range = 9.0 if abs(self.y - self.drum_xy[1]) < 1.0 else 0.0
        return super().detect()


def test_front_sees_drum_while_sweeping():
    w = SeenWhileSweeping(mat_xy=(5.0, 0.0), drum_xy=(8.0, -2.5))
    h = run(w)
    assert_dropped(h, w)
    assert any('在綠墊上掃時 front 看到 blue_drum' in line for line in h.logs), h.logs


@pytest.mark.parametrize('kw', [dict(has_drum=False), dict(has_drum=False, mat=False),
                                dict(has_drum=False, wrong=('blue_drum', 0.3, 500, 100, 200, 200)),
                                dict(drum_xy=(6.0, 3.0), drum_range=0.0, wrong=('red_drum', 0.9, 320, 240, 300, 300),
                                     has_drum=False)])
def test_no_drum_no_drop(kw):
    """沒有藍桶，或只有零星的誤報、紅桶：不放球。"""
    h = run(BucketWorld(**{'mat_xy': (6.0, 0.0), **kw}))
    assert h.status == Status.FAILURE and h.drop_xy is None and h.dropper_holding
    assert h.runner.mode == Mode.FINISH and not h.armed


def test_lost_while_centering_does_not_drop():
    w = BucketWorld(drum_xy=(5.0, 0.0), mat_xy=(5.0, 0.0), drum_range=9.0)
    h = Harness(w, read(TREE))
    detect = w.detect

    def cut():
        out = detect()
        if h.runner.running() is not None and h.runner.running().name == 'CenterBucket':
            out[BUCKET] = []
        return out
    w.detect = cut
    h.run()
    assert h.status == Status.FAILURE and h.drop_xy is None
    assert any('跟丟目標' in line for line in h.logs), h.logs


def test_needs_bucket_detector():
    """沒有人發 /detections/bucket：不開始，還沒解鎖。"""
    w = BucketWorld(drum_xy=(5.0, 0.0), mat_xy=(5.0, 0.0))
    detect = w.detect
    w.detect = lambda: {k: v for k, v in detect().items() if k != BUCKET}
    h = run(w, ready_timeout=3)
    assert h.status == Status.FAILURE and h.runner.mode == Mode.IDLE
    assert any('收不到底部的桶子模型' in line for line in h.logs), h.logs


def perception(image_yaw=0.0):
    p = Perception([FRONT, CameraConfig('bottom', BOTTOM.frame_id, '/b', mount_pitch=-90.0, image_yaw=image_yaw)])
    p.on_camera_info('front', W, H, [462, 0, CX, 0, 462, CY, 0, 0, 1])
    p.on_camera_info('bottom', W, H, [462, 0, CX, 0, 462, CY, 0, 0, 1])
    return p


def test_bottom_ignored_until_front_loses_drum():
    """前視還看得到：底部看到也不理；前視消失超過 1 秒、底部連續看到 3 幀才算到了。"""
    p, task, done = perception(), ApproachTarget(stop_camera='bottom:bucket', stop_min_score=0.21, track_yaw=True,
                                                 front_first=True, stop_hits=3), None
    drum = [('blue_drum', 0.9, CX, CY, 100, 50)]
    for i in range(200):
        t = i * 0.05
        if i % 2 == 0:
            p.on_detections(t, FRONT.frame_id, drum if t < 4 else [], lambda t: 0.0)
            p.on_detections(t, BOTTOM.frame_id, drum, lambda t: 0.0, BUCKET_SOURCE)
        snap = Snapshot(now=t, depth=0.5, heading=0.0, frames=p.snapshot(), last_seen=dict(p.last_seen))
        if i == 0:
            task.start(snap, Command())
        task.tick(snap)
        if task.status.value != 'RUNNING':
            done = t
            break
    assert task.status.value == 'SUCCEEDED' and 5.0 < done < 6.0, done


def test_bucket_source_is_separate():
    """桶子模型的結果要指名 'bottom:bucket' 才找得到，不影響其他任務；圓心可以在畫面外；只收桶子。"""
    p = perception()
    p.on_detections(1.0, BOTTOM.frame_id, [('blue_drum', 0.5, 300, 200, 90, 90)], lambda t: 0.0)
    p.on_detections(1.0, BOTTOM.frame_id, [('blue_drum', 0.9, 700, -50, 400, 400), ('ball', 0.9, 1, 1, 9, 9)],
                    lambda t: 0.0, BUCKET_SOURCE)
    p.on_detections(1.0, BOTTOM.frame_id, [('target_mat', 0.9, 300, 200, 90, 90)], lambda t: 0.0, MAT_SOURCE)
    snap = Snapshot(now=1.1, frames=p.snapshot(), last_seen=dict(p.last_seen))
    assert snap.best(['blue_drum'], 'bottom').score == snap.best(['blue_drum']).score == 0.5
    s = snap.best(['blue_drum'], 'bottom:bucket')
    assert s.score == 0.9 and s.offset_x > 1 and s.offset_y < -1
    assert not snap.sightings(['ball', 'target_mat'], 'bottom:bucket') and snap.best(['target_mat'], 'bottom')
    assert just_seen(snap, ['blue_drum'], 'bottom:bucket', 0.2) is s
    assert just_seen(snap, ['blue_drum'], 'bottom', 0.2).score == 0.5


@pytest.mark.parametrize('score, u, v, d, seen', [
    (0.22, 217, 1282, 2015, False), (0.24, -93, 1031, 1665, False), (0.31, -105, 505, 265, False),  # Gazebo 的誤報：綠墊的邊
    (0.96, 230, -115, 445, True),                                                   # Gazebo 平移掃到的桶子，只露出下緣
    (0.33, -167, -85, 1026, True), (0.95, 321, 185, 731, True)])                    # 實拍的桶子
def test_sliver_of_circle_is_not_a_bucket(score, u, v, d, seen):
    """分數低、又只有一小角在畫面裡的圓不算看到。"""
    p = perception()
    p.on_detections(1.0, BOTTOM.frame_id, [('blue_drum', score, u, v, d, d)], lambda t: 0.0, BUCKET_SOURCE)
    assert bool(Snapshot(now=1.1, frames=p.snapshot()).best(['blue_drum'], 'bottom:bucket')) == seen


@pytest.mark.parametrize('image_yaw, u, v, want', [
    (0, CX, CY - 200, (1, 0)), (0, CX + 200, CY, (0, 1)),
    (45, CX + 141.4, CY - 141.4, (1, 0)), (45, CX + 141.4, CY + 141.4, (0, 1)), (90, CX + 200, CY, (1, 0))])
def test_offset_is_in_diameters_on_deck(image_yaw, u, v, want):
    """船頭在畫面右上角（45 度）時，畫面右上的桶子在船的前方。直徑 200 px、偏 200 px = 1 個直徑。"""
    p = perception(image_yaw)
    s, = p.on_detections(1.0, BOTTOM.frame_id, [('blue_drum', 0.9, u, v, 200, 200)], lambda t: 0.0, BUCKET_SOURCE)
    assert CenterBucket().offset(s) == pytest.approx(want, abs=1e-3)
