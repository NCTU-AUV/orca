"""投球、底部只認藍色的行為樹（trees/drop_ball_color.yaml）在平面模型裡跑。

重點：前視看得到桶子時不理底部；看不到了才換底部作主；船停住才放球；認錯桶、跟丟時沿綠墊掃。

    cd src/orca_mission && python3 -m pytest test/test_drop_color_flow.py
"""
import math
import os

import pytest
from py_trees.common import Status

import harness
from harness import BOTTOM, CX, CY, DRUM_D, DRUM_H, FRONT, H, W, Harness, blue_fills
from orca_mission.bt.loader import TreeError, read
from orca_mission.perception import MAT_SOURCE
from orca_mission.task_runner import Mode
from orca_mission.vehicle import wrap
from test_drop_flow import FieldWorld

TREE = os.path.join(os.path.dirname(__file__), '..', 'trees', 'drop_ball_color.yaml')
NORMAL = ['Dive', 'FindDrum', 'AlignTo', 'ApproachDrum', 'CenterBlue', 'Hold']


def clip(u, v, w, h):
    """外接框切到畫面裡：(中心 u, 中心 v, 寬, 高)；完全在外面是 None。"""
    x1, x2, y1, y2 = max(0, u - w / 2), min(W, u + w / 2), max(0, v - h / 2), min(H, v + h / 2)
    return ((x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1) if x2 > x1 and y2 > y1 else None


class ColorWorld(FieldWorld):
    """綠墊上一個藍桶（drum_xy）、幾個紅桶（reds）。底部的藍色塊同 drum_cv.py：只有藍桶、切到畫面裡、太細的一條不算。

    fakes：前視把這些位置的紅桶認成藍桶。RF-DETR 在底部把每個桶子都說成 blue_drum：這棵樹不可以理它。
    front_sees：False 時前視看不到真的藍桶。current：水流 [m/s]，往 +y。
    船照模擬擬合的樣子動（config/orca.yaml 的 odometry）：推力 0.08 以下不動，左右方向停得很慢。
    """
    TAU = (1.5, 5.0)        # 前後、左右的時間常數 [s]

    def __init__(self, drum_xy=(6.0, 0.0), reds=(), fakes=(), front_sees=True, current=0.0, aim=(0.0, 0.0), **kw):
        kw.setdefault('mat_xy', (drum_xy[0], 0.0))
        kw.setdefault('drum_range', 9.0)
        super().__init__(drum_xy=drum_xy, **kw)
        self.reds, self.fakes, self.front_sees, self.current, self.aim = reds, fakes, front_sees, current, aim
        self.front_on = self.blob_on = True

    def below(self, x, y, h):
        """(x, y) 在底部畫面的位置 [px]；h：離相機多深。"""
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        dx, dy, k = x - self.x, y - self.y, harness.FXB / h
        return CX + k * (-dx * s + dy * c), CY - k * (dx * c + dy * s)

    def mat_below(self):
        """底部畫面裡看得到的那塊綠墊的外接框（四邊形跟畫面的交集）。"""
        mx, my = self.mat_xy
        poly = [self.below(mx + a, my + b, self.floor - self.depth) for a, b in ((-1, -4), (1, -4), (1, 4), (-1, 4))]
        for axis, limit, sign in ((0, 0.0, 1), (0, W, -1), (1, 0.0, 1), (1, H, -1)):
            out = []
            for a, b in zip(poly, poly[1:] + poly[:1]):
                da, db = sign * (a[axis] - limit), sign * (b[axis] - limit)
                if da >= 0:
                    out.append(a)
                if da * db < 0:
                    out.append(tuple(p + (q - p) * da / (da - db) for p, q in zip(a, b)))
            poly = out
            if not poly:
                return []
        us, vs = zip(*poly)
        w, h = max(us) - min(us), max(vs) - min(vs)
        return [('target_mat', 0.85, (max(us) + min(us)) / 2, (max(vs) + min(vs)) / 2, w, h)] if min(w, h) > 15 else []

    def detect(self):
        real, front = self.drum_xy, []
        for xy in ((real,) if self.front_sees else ()) + tuple(self.fakes):
            self.drum_xy = xy
            front += [d for d in super().detect()[FRONT.frame_id] if self.front_on]
        self.drum_xy = real
        out = {FRONT.frame_id: front, BOTTOM.frame_id: [],
               (FRONT.frame_id, MAT_SOURCE): super().detect().get((FRONT.frame_id, MAT_SOURCE), [])}
        h = self.floor - DRUM_H - self.depth
        d = harness.FXB * DRUM_D / h
        mat = self.mat_below()
        for xy in (real,) + tuple(self.reds) + tuple(self.fakes):
            box = clip(*self.below(*xy, h), d, d)
            if box:
                out[BOTTOM.frame_id].append(('blue_drum', 0.95, *box))
        u, v = self.below(*real, h)
        box = clip(u, v, d, d)
        fills = blue_fills(math.inf, 1.0)
        if self.has_drum and self.blob_on and box and 0.2 <= box[2] / box[3] <= 5.0 and min(box[2:]) > 20:
            mat = mat + [('blue_blob', 0.9, *box)]
            fills = [('blue_fill', a, CX * (1 + self.aim[0]), CY * (1 + self.aim[1]), w, hh) for _, a, _, _, w, hh
                     in blue_fills(math.hypot(u - CX * (1 + self.aim[0]), v - CY * (1 + self.aim[1])), d / 2)]
        out[(BOTTOM.frame_id, MAT_SOURCE)] = mat + fills
        return out

    def step(self, cmd):
        rate = max(-60.0, min(60.0, 2.0 * wrap(cmd.target_yaw - self.yaw)))
        self.yaw = wrap(self.yaw + rate * harness.DT)
        self.depth += (cmd.target_depth - self.depth) * harness.DT / 3.0
        want = [math.copysign(max(0.0, 1.2 * (abs(e) - 0.08)), e) for e in (cmd.surge, cmd.sway)]
        self.u += (want[0] - self.u) * harness.DT / self.TAU[0]
        self.v += (want[1] - self.v) * harness.DT / self.TAU[1]
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        self.x += (self.u * c - self.v * s) * harness.DT
        self.y += (self.u * s + self.v * c + self.current) * harness.DT
        self.track.append((self.x, self.y))


def run(w, hook=None, **over):
    """hook(執行器, h)：TaskRunner 每一步之前呼叫，用來在中途弄壞東西。h.log 是每一步的 (執行器, x, 前視看得到嗎)。"""
    h = Harness(w, read(TREE, over))
    h.drop_v = None
    set_hold, step = h.set_hold, h.runner.step

    def drop(hold):
        if not hold and h.dropper_holding:
            c, s = math.cos(math.radians(w.yaw)), math.sin(math.radians(w.yaw))
            h.drop_v = math.hypot(w.u * c - w.v * s, w.u * s + w.v * c + w.current)
        return set_hold(hold)
    h.ctx.dropper = drop
    h.ends = []

    def spy(snap):
        task = h.runner.running()
        if hook and task:
            hook(task, h)
        out = step(snap)
        if task is not None and task.status.name != 'RUNNING':
            h.ends.append((task.name, task.status.name, task.message, snap))
        return out
    h.runner.step = spy
    h.run(max_s=520)
    return h


def assert_dropped(h, w, miss=0.08, slow=0.007):
    """slow：放球時船速上限 [m/s]。模擬裁判要球速低於約 0.67 cm/s 才算停住。"""
    assert h.status == Status.SUCCESS, h.logs
    assert math.dist(h.drop_xy, w.drum_xy) < miss, (math.dist(h.drop_xy, w.drum_xy), h.logs)
    assert h.drop_v <= slow, f'放球時船還有 {h.drop_v * 100:.1f} cm/s'


def assert_kept(h):
    assert h.status == Status.FAILURE
    assert h.drop_xy is None and h.dropper_holding, '不能放球'
    assert h.runner.mode == Mode.FINISH and not h.armed


@pytest.mark.parametrize('xy', [(6.0, 0.0), (5.0, 2.0), (4.0, -3.0), (8.0, 1.5)])
def test_front_then_bottom_then_drop(xy):
    """正常：前視跟到看不到，才換底部，停好才放。"""
    w = ColorWorld(drum_xy=xy)
    h = run(w)
    assert_dropped(h, w)
    assert h.task_order() == NORMAL, h.task_order()
    yaws = [c.target_yaw for c in h.cmds('CenterBlue')]
    assert max(yaws) - min(yaws) < 1e-9, '對準時不轉頭'


def test_bottom_is_ignored_while_front_sees_drum():
    """前視還看得到桶子時，底部冒出藍色塊（別的東西）：不停，繼續開到前視看不到，再停在真的桶子上。"""
    w = ColorWorld(drum_xy=(7.0, 0.0))
    detect, seen = w.detect, []

    def ghost():
        out = detect()
        if 1.0 < w.x < 3.0:
            out[(BOTTOM.frame_id, MAT_SOURCE)] = [('blue_blob', 0.99, CX, CY, 200, 200)] + blue_fills(0.0, 100.0)
            seen.append(bool(out[FRONT.frame_id]))
        return out
    w.detect = ghost
    h = run(w)
    assert len(seen) > 20 and all(seen)
    assert_dropped(h, w)
    end = next(e for e in h.ends if e[0] == 'ApproachDrum')
    assert end[3].best(['blue_drum'], 'front', 0.9) is None, '前視還看得到就換底部了'


def test_neighbour_drum_does_not_steal_heading():
    """藍桶從前視下緣出去之後，前視把旁邊 2 m 的紅桶認成藍桶：不轉過去，照樣投進藍桶。"""
    w = ColorWorld(drum_xy=(6.0, 0.0), reds=[(6.0, 2.0), (6.0, -2.0)])
    detect = w.detect

    def late():
        w.fakes = [(6.6, 2.0)] if w.x > 3.2 else []
        return detect()
    w.detect = late
    h = run(w)
    assert_dropped(h, w)
    assert h.task_order() == NORMAL, h.task_order()


@pytest.mark.parametrize('gap', [0.6, 3.0, 6.0])
def test_front_dropout_far_away_goes_back_to_front(gap):
    """還很遠、桶子在畫面中間時前視斷了：慢慢直走，看到後回去跟著它，照樣投進。"""
    w = ColorWorld(drum_xy=(9.0, 1.0), mat_xy=(9.0, 0.0), drum_range=12.0)
    start = []

    def cut(task, h):
        if task.name == 'ApproachDrum' and w.x > 1.0 and not start:
            start.append(h.t)
        w.front_on = not (start and h.t - start[0] < gap)
    h = run(w, cut)
    assert start
    assert_dropped(h, w)
    fast = [c.surge for c in h.cmds('ApproachDrum')]
    low = min(i for i, v in enumerate(fast) if v == pytest.approx(0.2)) if gap > 1 else 0
    assert max(fast[low:]) > 0.24, '看到之後要恢復成跟著前視的速度'


@pytest.mark.parametrize('fake_y, drum_y, mat_y', [(-1.0, 1.0, 0.0), (3.0, 1.0, 2.0), (-2.0, 2.0, 0.0)])
def test_front_mistakes_red_for_blue_then_sweeps(fake_y, drum_y, mat_y):
    """前視說的藍桶其實是紅的：開過綠墊、底部沒有藍色 → 轉回原航向沿綠墊掃到真的藍桶。底部的 RF-DETR 說是藍的也不理。"""
    w = ColorWorld(drum_xy=(6.0, drum_y), fakes=[(6.0, fake_y)], front_sees=False, mat_xy=(6.0, mat_y))
    h = run(w, surge=0.25)
    assert any('認錯桶' in line for line in h.logs), h.logs
    assert 'SweepMat' in h.task_order()
    assert_dropped(h, w)


@pytest.mark.parametrize('drum_y', [3.0, -3.0, 1.0])
def test_only_mat_visible_is_guided_by_mat(drum_y):
    """前視一直看不到桶子：靠綠墊帶路，到綠墊上改用底部掃。"""
    w = ColorWorld(drum_xy=(6.0, drum_y), front_sees=False)
    h = run(w)
    assert_dropped(h, w)
    assert 'SweepMat' not in h.task_order()         # 掃的那段在 FindDrum 裡面
    assert not any(c.surge or c.sway for c in h.cmds('AlignTo'))


def test_lost_while_centering_sweeps_once_more():
    """對準時藍色塊不見了一陣子：再沿綠墊掃一次，找回來照樣投進。"""
    w = ColorWorld(drum_xy=(6.0, 0.0))
    start = []

    def cut(task, h):
        if task.name == 'CenterBlue' and not start:
            start.append(h.t)
        w.blob_on = not (start and h.t - start[0] < 9.0)
    h = run(w, cut)
    assert h.task_order() == [*NORMAL[:-1], 'SweepMat', 'CenterBlue', 'Hold'], h.task_order()
    assert_dropped(h, w)


def test_no_blue_anywhere_keeps_ball():
    """真的藍桶不在綠墊上、前視把紅的認成藍的：掃完就結束，不放球。"""
    w = ColorWorld(drum_xy=(6.0, 30.0), front_sees=False, fakes=[(6.0, 0.0)], mat_xy=(6.0, 0.0))
    h = run(w)
    assert_kept(h)
    assert h.task_order().count('SweepMat') == 1 and 'CenterBlue' not in h.task_order()


@pytest.mark.parametrize('current', [-0.04, 0.02, 0.04])
def test_side_current(current):
    """有側向水流：停得住才放，落點還在桶子裡（離中心 12 cm 內）。"""
    w = ColorWorld(drum_xy=(6.0, 0.0), current=current)
    assert_dropped(run(w), w, miss=0.12, slow=0.015)


def test_does_not_drop_while_drifting():
    """藍色比例一直夠、但船一直在動（來回晃，推力沒有用）：不放。"""
    class Swing(ColorWorld):
        t = 0.0

        def step(self, cmd):
            super().step(cmd)
            if math.dist((self.x, self.y), self.drum_xy) < 0.15 or self.t:
                self.t += harness.DT
                self.x, self.y = 6.0, 0.06 * math.sin(self.t)       # 最快 6 cm/s，最遠偏 6 cm
    assert_kept(run(Swing(drum_xy=(6.0, 0.0))))


def test_aim_moves_drop_point_and_must_match_fill_circle():
    """aim_y = -0.3：桶子停在畫面偏上的位置。drum_cv.py 的 --aim-y 忘了改時不放球。"""
    w = ColorWorld(drum_xy=(6.0, 0.0), aim=(0.0, -0.3))
    h = run(w, aim_y=-0.3)
    ahead = 0.3 * CY / harness.FXB * (w.floor - DRUM_H - 0.5)
    assert h.status == Status.SUCCESS and 6.0 - h.drop_xy[0] == pytest.approx(ahead, abs=0.08), h.logs
    h = run(ColorWorld(drum_xy=(6.0, 0.0)), aim_y=-0.3)
    assert_kept(h)
    assert any('--aim-y' in line for line in h.logs), h.logs


@pytest.mark.parametrize('fx', [184.75, 624.0])
def test_other_bottom_lenses(monkeypatch, fx):
    """底部鏡頭 120°，或 70° 在水中（桶子佔畫面寬一半多、常被切到）：照樣投進。"""
    monkeypatch.setattr(harness, 'FXB', fx)
    w = ColorWorld(drum_xy=(6.0, 1.0))
    assert_dropped(run(w), w)


def test_without_mat_detector_does_not_start():
    w = ColorWorld()
    detect = w.detect
    w.detect = lambda: {k: v for k, v in detect().items() if not isinstance(k, tuple)}
    h = run(w, ready_timeout=3)
    assert h.status == Status.FAILURE and h.runner.mode == Mode.IDLE
    assert any('收不到底部的藍色比例' in line for line in h.logs), h.logs


def test_fill_min_cannot_be_turned_off():
    with pytest.raises(TreeError):
        read(TREE, {'fill_min': 0.0})
