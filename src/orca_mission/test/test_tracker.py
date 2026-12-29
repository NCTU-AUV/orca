"""tracker.py、track_log.py（地標追蹤，只記錄）的測試，不需要 ROS。"""
import collections
import dataclasses
import itertools
import json
import math
import os
import random

import pytest

from harness import CX, CY, FRONT, FX, H, W, FlareWorld, Harness
from orca_mission.localizer import OdomConfig
from orca_mission.perception import Perception
from orca_mission.track_log import CAM_FORWARD_M, TrackLog, bag_files, count, report, summary
from orca_mission.tracker import KIND_OF, SCALE, Look, Observation, Tracker, TrackerConfig, assign, name, observations
from orca_mission.vehicle import wrap

FLARE_HIT = os.path.join(os.path.dirname(__file__), '..', 'trees', 'flare_hit.yaml')
R, Y, B, O = 'red_flare', 'yellow_flare', 'blue_flare', 'orange_flare'
RD, BD, G = 'red_drum', 'blue_drum', 'gate'
CFG = TrackerConfig()
FLARES = {R: 1, Y: 1, B: 1, O: 1}
# (log 紅/藍, log 綠/藍)，照真實影片統計的差距：紅比藍高 1.4，黃的綠/藍比紅高 0.5，同一種顏色抖動 0.33
COLOUR = {R: (-0.5, -0.4), Y: (-0.7, 0.1), B: (-1.9, -0.3), O: (-0.2, -0.2), RD: (0.2, -0.6), BD: (-2.2, -0.4)}


def ob(bearing, dist=math.nan, label=R, score=0.9, tall=False, colour=None, within=math.inf, **scores):
    """一個觀測；scores 用 red_flare=0.9 這種寫法，不給就是 label。"""
    scores = scores or {label: score}
    kind = KIND_OF[max(scores, key=scores.get)]
    return Observation(kind=kind, bearing=bearing, dist=dist, below=0.8, scores=scores, within=within,
                       tall=tall if kind == 'flare' else None, colour=colour)


def at(x, y, label=R, pose=(0.0, 0.0), rng=None, **more):
    """站在 pose 看 (x, y) 的東西。給 rng 的話加上量測誤差。"""
    dx, dy = x - pose[0], y - pose[1]
    bearing, dist = math.degrees(math.atan2(dy, dx)), math.hypot(dx, dy)
    if rng:
        bearing, dist = bearing + rng.gauss(0, 1.0), dist * (1 + rng.gauss(0, 0.05))
    return ob(bearing, dist, label, **more)


def feed(tracker, frames, t0=0.0, dt=0.1, pose=(0.0, 0.0)):
    """連續餵好幾幀，回傳最後的時間。"""
    t = t0
    for obs in frames:
        t += dt
        tracker.update(t, pose, obs)
    return t


def only(tracker):
    tracks = tracker.tracks()
    assert len(tracks) == 1, tracks
    return tracks[0]


# ---------- 匈牙利法 ----------

def test_assign_is_optimal():
    """跟窮舉比：總代價一樣、不配不能配的。"""
    rng = random.Random(1)
    for _ in range(300):
        n, m, miss = rng.randint(1, 4), rng.randint(1, 4), 5.0
        cost = [[None if rng.random() < 0.3 else rng.uniform(0, 8) for _ in range(m)] for _ in range(n)]
        got = assign(cost, miss)
        assert len(set(got.values())) == len(got)
        assert all(cost[i][j] is not None for i, j in got.items())
        total = sum(cost[i][got[i]] if i in got else miss for i in range(n))
        best = math.inf
        for pick in itertools.product(range(-1, m), repeat=n):
            used = [j for j in pick if j >= 0]
            if len(set(used)) < len(used) or any(j >= 0 and cost[i][j] is None for i, j in enumerate(pick)):
                continue
            best = min(best, sum(miss if j < 0 else cost[i][j] for i, j in enumerate(pick)))
        assert total == pytest.approx(best)


def test_assign_empty():
    assert assign([], 5.0) == {} and assign([[]], 5.0) == {}


# ---------- 位置 ----------

def test_noisy_pole_converges_and_stays_one():
    """每一幀各自亂抖 1.5°，10 秒：還是一根。偶爾會拆成兩根（約 5%），調 gate 時看這個數字有沒有變多。"""
    down, split = math.degrees(math.atan2(0.8, 3.0)), 0         # 底在水平線下幾度：距離是用它算的
    for seed in range(200):
        rng, tr = random.Random(seed), Tracker()
        feed(tr, [[ob(30 + rng.gauss(0, 1.5), 0.8 / math.tan(math.radians(down + rng.gauss(0, 1.5))))]
                  for _ in range(100)])
        known = [k for k in tr.tracks() if k.confirmed]
        if len(known) > 1:
            split += 1
            continue
        k, = known
        assert k.hits >= 9          # 10 秒，一秒算一次
        assert math.hypot(k.x - 3 * math.cos(math.radians(30)), k.y - 3 * math.sin(math.radians(30))) < 0.4
    assert split <= 20


def test_gap_while_moving():
    """漏掉 2 秒，期間船往前又往旁邊走：回來時還是同一根，中間預測的方位也對。"""
    tr = Tracker()
    t = feed(tr, [[at(4, 1, Y)] for _ in range(20)])
    first = only(tr).id
    for i in range(20):
        t += 0.1
        pose = (0.05 * i, 0.03 * i)
        tr.update(t, pose, [])
    k = only(tr)
    assert k.bearing == pytest.approx(math.degrees(math.atan2(1 - pose[1], 4 - pose[0])), abs=3)
    assert k.dist == pytest.approx(math.hypot(4 - pose[0], 1 - pose[1]), abs=0.4)
    tr.update(t + 0.1, pose, [at(4, 1, Y, pose)])
    assert only(tr).id == first


def test_bearing_only_finds_position_by_moving():
    """估不出距離時，從兩個不同的地方看就交會出位置。"""
    tr, t = Tracker(), 0.0
    for i in range(80):
        t += 0.1
        pose = (0.0, 0.04 * i)
        tr.update(t, pose, [ob(math.degrees(math.atan2(-pose[1], 3.0)))])
    k = only(tr)
    assert math.hypot(k.x - 3.0, k.y) < 0.6 and not k.ranged


def test_bearing_only_does_not_slide_when_still():
    """船停著、估不出距離：不管看多久，方位的雜訊都不能被當成「比較近」。"""
    for seed in range(5):
        rng, tr = random.Random(seed), Tracker()
        feed(tr, [[ob(20 + rng.gauss(0, 1.5))] for _ in range(300)])
        assert only(tr).dist > 2.5 and only(tr).sigma > 1.0


@pytest.mark.parametrize('first,other', [(R, Y), (G, R), (BD, G)])
def test_seeing_one_landmark_fixes_the_others(first, other):
    """推算的位置多算了 25%：回頭看到第一個時，還沒看到的第二個也跟著修正。桿子、門、桶子都一樣。"""
    tr = Tracker()
    t = feed(tr, [[at(4, -1.5, first), at(4, 1.5, other)] for _ in range(20)])
    ids = [k.id for k in tr.tracks()]
    for i in range(1, 61):                              # 真的走了 6 m（往左），推算成 7.5 m；這段什麼都沒看到
        t += 0.2
        tr.update(t, (0.0, -0.125 * i), [])
    real, thought = (0.0, -6.0), (0.0, -7.5)
    wrong = abs(tr.tracks()[1].dist - math.hypot(4, 7.5))
    for i in range(20):
        t += 0.1
        tr.update(t, thought, [at(4, -1.5, first, real)])
    assert [k.id for k in tr.tracks()] == ids
    assert wrong > 1.0 and abs(tr.tracks()[1].dist - math.hypot(4, 7.5)) < 0.5
    assert tr.x[1] == pytest.approx(1.5, abs=0.4)       # 船的位置修正回來了
    assert tr.x[SCALE] == pytest.approx(-0.2, abs=0.08)         # 也知道推算的速度多算了：實際是 0.8 倍
    tr.update(t + 1, (0.0, -12.5), [])                  # 再走一段（實際 4 m、推算 5 m）：不用看到東西就會扣掉
    assert tr.pose[1] + tr.x[1] == pytest.approx(-10.0, abs=0.5)


def test_row_of_drums_does_not_shift():
    """一排桶子隔 2 m，三個紅的長得一樣。走了 5 m 位置差了 0.6 m，回來先看到之前沒看過的藍桶：
    它離記住的紅桶不遠，但模型不會把桶子的紅藍認錯，所以是新的一個，整排不能錯開。"""
    for seed in range(20):
        rng, tr = random.Random(seed), Tracker()
        t = feed(tr, [[at(0, 4, RD, rng=rng), at(0, 2, RD, rng=rng)] for _ in range(30)])
        for i in range(50):
            t += 0.2
            tr.update(t, (-0.1 * i, 0.0), [])
        real, thought = (-5.0, -0.6), (-5.0, 0.0)
        t = feed(tr, [[at(0, 0, BD, real, rng)] for _ in range(10)], t, pose=thought)
        feed(tr, [[at(0, 2 * i, BD if i == 0 else RD, real, rng) for i in range(3)] for _ in range(20)], t, pose=thought)
        got = {k.id: k for k in tr.tracks() if k.confirmed}
        assert len(got) == 3 and [k.label for k in got.values()] == [RD, RD, BD], seed
        assert got[2].y - got[3].y == pytest.approx(2, abs=0.5) and got[1].y - got[2].y == pytest.approx(2, abs=0.5), seed


def test_colour_of_a_pole_does_not_decide_which_one_it_is():
    """模型把紅桿說成藍的、旁邊兩公尺真的有一根藍的：看位置，不看它說什麼顏色。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -1, R), at(3, 1, B)] for _ in range(20)])
    feed(tr, [[at(3, -1, B)] for _ in range(20)], t)
    assert [k.hits for k in tr.tracks()] == [4, 2]


def test_what_is_behind_is_not_what_is_seen():
    """底被畫面切到、量不出距離，只知道在前面 2 m 內：方位跟船後面那個剛好在一條線上，也不能配給它。"""
    tr = Tracker()
    t = feed(tr, [[at(0, 2, RD)] for _ in range(20)])
    feed(tr, [[ob(-90, label=RD, within=2.0)] for _ in range(20)], t)
    a, b = tr.tracks()
    assert (a.hits, b.hits) == (2, 2) and a.y > 0 > b.y


def test_cut_off_box_only_limits_the_distance():
    """底被切到只說明比 within 近：記得的位置本來就在範圍內就不要動它，太遠才拉近。"""
    for remembered, expect in ((1.2, 1.2), (3.0, 2.0)):
        tr = Tracker()
        t = feed(tr, [[ob(0, remembered)] for _ in range(10)])
        feed(tr, [[ob(0, within=2.0)] for _ in range(50)], t)
        assert only(tr).dist == pytest.approx(expect, abs=0.25)


@pytest.mark.parametrize('dist', [6.0, 10.0])
def test_rocking_does_not_pull_things_closer(dist):
    """船身前後晃：量到的距離忽遠忽近。誤差照「記住的距離」算，太近、太遠的份量才一樣，不會越看越近。"""
    tr, down = Tracker(), math.degrees(math.atan2(0.8, dist))
    feed(tr, [[ob(0, 0.8 / math.tan(math.radians(down + 2.0 * math.sin(2 * math.pi * i / 30))))] for i in range(300)])
    assert only(tr).dist == pytest.approx(dist, rel=0.08)


def test_far_thing_is_not_a_near_one():
    """記住 3 m 外有一個紅桶，之後看到 20 m 外、或正後方的另一個紅桶：很遠的距離再怎麼不準，也不會是 3 m。"""
    for bearing in (0, 180):
        tr = Tracker()
        t = feed(tr, [[ob(0, 3.0, RD)] for _ in range(30)])
        feed(tr, [[ob(bearing, 20.0, RD)] for _ in range(30)], t)
        near, far = tr.tracks()
        assert near.dist == pytest.approx(3.0, abs=0.2) and near.last_t == pytest.approx(t) and far.dist > 15


def test_turning_says_nothing_about_the_speed():
    """原地轉的時候相機在動、船沒有走：不能拿來判斷推算的速度準不準。"""
    tr, things = Tracker(), [(4, 0, R), (0, 5, Y), (-4, 1, B), (0, -5, G)]
    for i in range(600):
        a = math.radians(3.0 * i)
        cam = (0.225 * math.cos(a), 0.225 * math.sin(a))
        tr.update(0.1 * i, (0.0, 0.0), [q for q in (at(x, y, n, cam) for x, y, n in things)
                                        if abs(wrap(q.bearing - 3.0 * i)) < 28], cam=cam)
    assert math.sqrt(tr.p[SCALE][SCALE]) == pytest.approx(CFG.scale) and abs(tr.x[SCALE]) < 1e-6
    assert sorted((round(k.x), round(k.y)) for k in tr.tracks()) == sorted((x, y) for x, y, _ in things)


def test_dropping_one_keeps_the_errors_of_the_others():
    """中間的假框刪掉之後，後面的不能拿到它的誤差：跟從來沒有看到它一樣。"""
    got = []
    for ghosts in ([], [at(12, 5, B)]):
        tr = Tracker()
        t = feed(tr, [[at(3, 0, R), *ghosts, at(3, 3, Y)] for _ in range(3)])
        feed(tr, [[at(3, 0, R), at(3, 3, Y)] for _ in range(60)], t)
        assert len(tr.tracks()) == 2
        got.append([k.sigma for k in tr.tracks()])
    assert got[0] == pytest.approx(got[1], rel=0.02)


def test_covariance_stays_valid():
    """亂走、亂看很久：共變異數還是對稱、對角線是正的，也沒有越來越多東西。"""
    rng = random.Random(5)
    tr, things = Tracker(), [(4, -2, R), (5, 1, Y), (3, 4, RD), (6, 0, G)]
    x = y = t = 0.0
    for step in range(1500):
        t += 0.1
        x, y = max(-1, min(1.5, x + rng.gauss(0, 0.05))), max(-1, min(1, y + rng.gauss(0, 0.05)))
        tr.update(t, (x, y), [at(px, py, n, (x, y)) for px, py, n in things if rng.random() < 0.6])
        n = range(len(tr.x))
        assert all(tr.p[i][i] > 0 for i in n if i > 1 or step)
        assert all(abs(tr.p[i][j] - tr.p[j][i]) < 1e-6 for i in n for j in n)
        assert all(tr.p[i][j] ** 2 <= tr.p[i][i] * tr.p[j][j] * 1.000001 + 1e-9 for i in n for j in n)
    assert len(tr.tracks()) == 4


def test_uncertainty_grows_when_unseen():
    tr = Tracker()
    t = feed(tr, [[at(3, 0)] for _ in range(20)])
    before = only(tr).sigma
    tr.update(t + 0.1, (2.0, 2.0), [])
    assert only(tr).sigma > before + 0.2


def test_time_going_back_is_ignored():
    tr = Tracker()
    t = feed(tr, [[at(3, 0)] for _ in range(10)])
    tr.update(t - 0.5, (0.0, 0.0), [at(3, 0)])
    assert only(tr).last_t == pytest.approx(t)


def test_position_does_not_depend_on_frame_rate():
    got = []
    for fps in (5, 15, 30):
        tr = Tracker()
        feed(tr, [[at(3, 0)] for _ in range(int(3 * fps))], dt=1 / fps)
        got.append((only(tr).label, only(tr).sigma))
    assert {g[0] for g in got} == {R}
    assert max(g[1] for g in got) < 1.1 * min(g[1] for g in got)


# ---------- 承認、刪除 ----------

def test_flash_is_never_confirmed():
    tr = Tracker()
    t = feed(tr, [[at(3, 0)] for _ in range(3)])
    assert not only(tr).confirmed and only(tr).probs == {}
    feed(tr, [[]] * 25, t)
    assert tr.tracks() == []


@pytest.mark.parametrize('fps', [5, 60])
def test_one_burst_of_frames_is_not_enough(fps):
    """一秒內連續幾幀等於只看到一次，不管相機多快；隔一秒又看到才承認。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0)] for _ in range(int(0.9 * fps))], dt=1 / fps)
    assert not only(tr).confirmed
    feed(tr, [[at(3, 0)] for _ in range(int(0.4 * fps))], t, dt=1 / fps)
    assert only(tr).confirmed


@pytest.mark.parametrize('first', [G, O, None])
@pytest.mark.parametrize('dist', [3.0, 7.0])
def test_gate_posts_are_not_poles(first, dist):
    """門柱跟橘桿一樣高：在門的位置上的不算桿子，不管先看到門、先看到門柱還是同時。別的地方的橘桿照樣算。"""
    rng, tr = random.Random(1), Tracker()
    gate, post = [at(dist, 0, G, rng=rng) for _ in range(60)], [at(dist, 0.75, O, tall=True, rng=rng) for _ in range(60)]
    t = feed(tr, [[a] if first == G else [b] if first == O else [a, b] for a, b in zip(gate[:30], post)])
    t = feed(tr, [[a, b] for a, b in zip(gate[30:], post[30:])], t)
    assert [k.label for k in tr.tracks() if k.confirmed] == [G]
    feed(tr, [[at(dist, 3, O, tall=True)] for _ in range(20)], t)
    assert sorted(k.label for k in tr.tracks() if k.confirmed) == [G, O]


def test_short_pole_near_the_gate_is_a_pole():
    """沒量過高度的先當成門柱。"""
    tr = Tracker()
    feed(tr, [[at(5, 0, G), at(5, 0.8, O, tall=None)] for _ in range(20)])
    assert [k.label for k in tr.tracks() if k.confirmed] == [G]
    tr = Tracker()
    feed(tr, [[at(5, 0, G), at(5, 0.8, R)] for _ in range(20)])
    assert sorted(k.label for k in tr.tracks()) == [G, R]


@pytest.mark.parametrize('seed', range(5))
def test_only_as_many_as_on_the_field(seed):
    """假框各黏在同一個地方兩三秒，也看到兩次以上：但每一種只承認場上那麼多個，看得最久的真桿子不會一直被擠掉，
    擠不進去的假桿子慢慢刪掉。真的四根每次只看到兩秒。"""
    real = [(3, -2, R), (4, 0, Y), (3, 2, B), (6, 1, O)]
    rng, tr, t = random.Random(seed), Tracker(), 0.0
    for _ in range(12):
        x, y, label = rng.uniform(2, 8), rng.choice((-1, 1)) * rng.uniform(4, 7), rng.choice((R, Y, B))
        t = feed(tr, [[at(a, b, n, tall=n == O, rng=rng) for a, b, n in real] for _ in range(20)], t)
        t = feed(tr, [[at(x, y, label, rng=rng)] for _ in range(25)], t)
    t = feed(tr, [[at(a, b, n, tall=n == O, rng=rng) for a, b, n in real] for _ in range(25)], t)
    known = [k for k in tr.tracks() if k.confirmed]
    assert [k.label for k in known] == [R, Y, B, O] and len(tr.tracks()) < 8
    assert all(math.hypot(k.x - a, k.y - b) < 0.5 for k, (a, b, _) in zip(known, real))


def test_long_seen_poles_are_not_pushed_out():
    """真的四根看了 10 秒，之後 2 秒只看到一根假的：留看最多次的，不是最近看到的。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -2, R), at(4, 0, Y), at(3, 2, B), at(6, 1, O, tall=True)] for _ in range(100)])
    feed(tr, [[at(5, -5, R)] for _ in range(20)], t)
    assert [k.confirmed for k in tr.tracks()] == [True] * 4 + [False]


def test_different_kinds_are_different_things():
    """同一個地方先看到桿子、再看到桶子：是兩個東西。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, R)] for _ in range(20)])
    feed(tr, [[at(3, 0, RD)] for _ in range(20)], t)
    assert sorted((k.kind, k.hits) for k in tr.tracks()) == [('drum', 2), ('flare', 2)]


def test_new_landmark_shares_the_error_of_the_boat():
    """船漂了多少不知道，但新看到的東西跟船差多遠是剛剛量的：一樣準。"""
    got = []
    for lost in (False, True):
        tr = Tracker()
        for i in range(300):
            tr.update(0.1 * i, (0.0, 0.0), [], lost=lost)
        tr.update(30.0, (0.0, 0.0), [at(3, 0)])
        got.append(only(tr).sigma)
    assert got[0] == pytest.approx(got[1], rel=0.01) and got[0] < 0.5


@pytest.mark.parametrize('flip', [False, True])
def test_colour_and_height_are_averages(flip):
    """顏色、高度是全部看過的平均，不是第一次或最後一次的。"""
    tr = Tracker()
    parts = [[[at(3, 0, colour=(-1.0, 0.5), tall=True)]] * 30, [[at(3, 0, colour=(1.0, -0.5), tall=False)]] * 70]
    feed(tr, sum(parts[::-1] if flip else parts, []))
    k = only(tr)
    assert k.colour == (pytest.approx(0.4, abs=0.02), pytest.approx(-0.2, abs=0.02)) and k.tall is False


def test_seen_together_are_never_merged():
    """兩根只隔 1 m，常常只看到其中一根。"""
    tr = Tracker()
    feed(tr, [[at(3, 0, R), at(3, 1, B)] if i < 10 or i % 7 == 0 else [at(3, i % 2)] for i in range(100)])
    assert len(tr.tracks()) == 2


def test_everything_is_recognised_after_a_while():
    """20 秒不知道船怎麼動，位置差了 0.6 m：回來時三根都還是原本的。"""
    poles = [(3, -1.2, R), (4.2, 0.3, Y), (3.4, 1.6, B)]
    for seed in range(20):
        rng, tr = random.Random(seed), Tracker()
        t = feed(tr, [[at(x, y, n, rng=rng) for x, y, n in poles] for _ in range(40)])
        for _ in range(200):
            t += 0.1
            tr.update(t, (0.0, 0.0), [], lost=True)
        way = rng.uniform(0, 2 * math.pi)
        for _ in range(30):
            t += 0.1
            tr.update(t, (0.0, 0.0), [at(x + 0.6 * math.cos(way), y + 0.6 * math.sin(way), n, rng=rng) for x, y, n in poles])
        assert [(k.id, k.label) for k in tr.tracks()] == [(1, R), (2, Y), (3, B)], seed


def test_two_seen_together_do_not_both_join_an_old_one():
    """記住一根，位置變得很不準之後同時看到兩根：最多只有一根是它。"""
    for seed in range(20):
        rng, tr = random.Random(seed), Tracker()
        t = feed(tr, [[at(4, 0, rng=rng)] for _ in range(20)])
        for _ in range(300):
            t += 0.1
            tr.update(t, (0.0, 0.0), [], lost=True)
        tr.update(t + 0.1, (0.0, 0.0), [at(4, 0.3, rng=rng), at(5, 0.3, rng=rng)])
        assert len(tr.tracks()) >= 2, seed


def test_most_seen_ones_win_not_the_first_ones():
    """假的先出現、看到兩次，之後一直只看到真的四根：名額要讓給看得比較久的。"""
    ghosts = [(x, y, n) for (x, y), n in zip(((8, -6), (8, 6), (9, -2), (9, 2)), (R, Y, B, O))]
    real = [(3, -2, R), (4, 0, Y), (3, 2, B), (6, 1, O)]
    tr = Tracker()
    t = feed(tr, [[at(x, y, n, tall=n == O) for x, y, n in ghosts] for _ in range(20)])
    feed(tr, [[at(x, y, n, tall=n == O) for x, y, n in real] for _ in range(100)], t)
    assert sorted((round(k.x), round(k.y), k.label) for k in tr.tracks()) == sorted(real)


def test_ids_are_not_reused():
    tr = Tracker()
    feed(tr, [[at(3, 0)]])
    tr.reset()
    feed(tr, [[at(3, 0)]])
    assert only(tr).id == 2


def test_near_and_far_pole_in_one_line():
    """近的紅桿、遠的橘桿幾乎在同一個方向，先後只看得到其中一根：一根矮、一根高，不能當成同一根。
    只有一兩幀的紅桿距離還很不準。這是模擬裡遇到的那一次；位置稍微不一樣時，約四次有一次還是會當成同一根。"""
    tr = Tracker()
    short = at(11 * math.cos(0.35), 11 * math.sin(0.35), yellow_flare=0.3, blue_flare=0.2)
    tall = at(23 * math.cos(0.43), 23 * math.sin(0.43), tall=True, yellow_flare=0.35, orange_flare=0.15)
    t = feed(tr, [[short]] * 2, dt=0.2)
    feed(tr, [[tall]] * 15, t, dt=0.2)
    k, = (k for k in tr.tracks() if k.confirmed)
    assert k.label == O and k.dist == pytest.approx(23, abs=3)


# ---------- 取名字 ----------

def look(label, says=None, score=0.9, colour=True, shift=(0.0, 0.0)):
    """真的是 label、模型說是 says 的桿子。shift：水把所有東西的顏色一起偏掉多少。"""
    c = tuple(a + b for a, b in zip(COLOUR[label], shift)) if colour else None
    return Look({says or label: score}, c, 1.0 if label == O else 0.0)


def best(looks, counts=FLARES):
    return [max(p, key=p.get) for p in name(looks, counts)]


def test_probabilities_add_up():
    for p in name([look(R), look(Y), look(B), look(O)], FLARES):
        assert sum(p.values()) == pytest.approx(1.0) and set(p) == {R, Y, B, O, ''}


@pytest.mark.parametrize('shift', [(0.0, 0.0), (-3.0, -0.5), (1.0, 0.3)])
def test_three_poles_side_by_side(shift):
    """模型全部說是藍的（沒看過的深藍泳池），不管水把顏色偏掉多少，比一比就知道。"""
    for order in itertools.permutations((R, Y, B)):
        assert best([look(n, says=B, shift=shift) for n in order]) == list(order)


def test_two_poles_side_by_side():
    assert best([look(R, says=B), look(B)]) == [R, B]
    assert best([look(Y, says=B), look(B)]) == [Y, B]


def test_red_and_yellow_without_blue():
    """只看到紅、黃兩根：黃的比較綠，但「比較不紅的那根」也可能是藍的，所以還要模型至少有一點覺得是黃的。"""
    yellow = dataclasses.replace(look(Y), scores={R: 0.6, Y: 0.3})
    assert best([yellow, look(R)]) == [Y, R]


def test_model_decides_when_there_is_nothing_to_compare():
    assert best([look(Y)]) == [Y]
    assert best([look(R, colour=False), look(B, colour=False)]) == [R, B]
    p, = name([look(R, says=B)], FLARES)
    assert p[B] < 0.9                               # 只有模型的話，不能太有把握


def test_alike_colours_leave_it_to_the_model():
    """兩根的顏色量起來一樣（太遠、太暗）：不能硬說誰比較紅。"""
    same = dataclasses.replace(look(R), colour=COLOUR[B])
    assert best([same, look(B)]) == [R, B]


def test_name_comes_from_all_the_looks():
    """看了 20 秒都說是紅的，最後兩秒（或一開始兩秒）改口說藍的：還是紅的。"""
    for order in ((R, 200, B, 20), (B, 20, R, 200)):
        tr = Tracker()
        a, n, b, m = order
        feed(tr, [[at(4, 0, a)]] * n + [[at(4, 0, b)]] * m)
        k = max(tr.tracks(), key=lambda k: k.hits)
        assert k.label == R, order


@pytest.mark.parametrize('chance', [0.1, 0.3])
def test_model_changing_its_mind_does_not_split_a_pole(chance):
    """模型有幾成的幀把紅藍叫反：還是只有兩根，名字也對。"""
    for seed in range(5):
        tr, rng, other = Tracker(), random.Random(seed), {R: B, B: R}
        frames = [[at(4, y, other[n] if rng.random() < chance else n, rng=rng) for y, n in ((0, R), (2, B))]
                  for _ in range(300)]
        feed(tr, frames)
        found = sorted((round(k.y), k.label) for k in tr.tracks() if k.confirmed)
        assert found == [(0, R), (2, B)], seed


def test_drums_do_not_change_the_name_of_a_pole():
    """桶子不當基準：三個紅桶都比紅桿紅，不能因此把紅桿叫成藍的。"""
    tr = Tracker()
    drums = [at(6, 2 * i - 3, BD if i == 3 else RD, colour=COLOUR[BD if i == 3 else RD]) for i in range(4)]
    feed(tr, [[at(3, 0, colour=COLOUR[R], red_flare=0.56, blue_flare=0.11), *drums] for _ in range(20)])
    pole, = (k for k in tr.tracks() if k.kind == 'flare')
    assert pole.label == R and not pole.compared


def test_deep_blue_water():
    """真實影片（沒看過的深藍泳池）量到的顏色，模型三根都說是藍的。紅色只剩雜訊，紅桿的 R 反而比藍桿低。"""
    pixels = {R: (11, 48, 95), Y: (22, 68, 111), B: (16, 53, 111)}
    boxes = sight([pole_box(B, 3.0, right=0.8 * i - 0.8) for i in range(3)])
    tr = Tracker()
    rgb = {s.abs_bearing: [(v / 255) ** 2.2 for v in p] for s, p in zip(sorted(boxes, key=lambda s: s.abs_bearing), pixels.values())}
    feed(tr, [observations(boxes, 1.2, 2.0, 1.15, colours=[rgb[s.abs_bearing] for s in boxes]) for _ in range(20)])
    assert [k.label for k in sorted(tr.tracks(), key=lambda k: k.bearing)] == [R, Y, B]


def test_many_poles_do_not_take_forever():
    """一堆假的桿子：只承認看到最多次的四根，只替它們取名字，其他的還是列出來。"""
    tr, c = Tracker(), COLOUR[R]
    spots = [(3 + 2 * (i % 4), 3 * (i // 4) - 4) for i in range(12)]
    t = feed(tr, [[at(x, y, R, colour=c) for x, y in spots] for _ in range(20)])
    feed(tr, [[at(x, y, R, colour=c) for x, y in spots[:4]] for _ in range(11)], t)
    tracks = tr.tracks()
    assert len(tracks) == 12 and [k.confirmed for k in tracks] == [True] * 4 + [False] * 8
    assert all(set(k.probs) == {R, Y, B, O} and k.compared for k in tracks[:4])
    assert all(k.probs == {} and not k.compared for k in tracks[4:])


def test_height_decides_orange():
    assert best([look(O, says=Y), look(Y)]) == [O, Y]
    assert best([look(Y, says=O)]) != [O]
    unknown = dataclasses.replace(look(O), tall=None)
    assert best([unknown]) == [O]


def test_each_name_only_once():
    """第四根矮的（誤認、重複的）不能再叫同一個名字。"""
    looks = name([look(R), look(Y), look(B), look(R, score=0.45)], FLARES)
    assert [next((n for n, p in q.items() if p > 0.5), '') for q in looks] == [R, Y, B, '']


def test_three_red_drums_and_one_blue():
    counts = {RD: 3, BD: 1}
    assert best([look(RD), look(RD), look(BD), look(RD)], counts=counts) == [RD, RD, BD, RD]
    assert best([look(RD), look(RD), look(BD, says=RD), look(RD)], counts=counts) == [RD, RD, BD, RD]


def test_compared_needs_something_to_compare_with():
    def seen(*labels):
        tr = Tracker()
        feed(tr, [[at(4, 2 * i, n, colour=COLOUR[n], tall=n == O) for i, n in enumerate(labels)] for _ in range(20)])
        return {k.label: k.compared for k in tr.tracks()}
    assert seen(R) == {R: False} and seen(R, O) == {R: False, O: False}
    assert seen(R, B) == {R: True, B: True} and seen(R, RD) == {R: False, RD: False}


def test_nothing_is_named_twice():
    """兩根矮的都說是紅的、分數一樣、沒有顏色可以比：不能兩根都叫紅的。"""
    tr = Tracker()
    feed(tr, [[at(3, -1, R), at(3, 1, R)] for _ in range(20)])
    assert [k.label for k in tr.tracks()].count(R) <= 1


# ---------- 框 → 觀測 ----------

def sight(boxes, heading=0.0):
    p = Perception([FRONT])
    p.on_camera_info('front', W, H, [FX, 0, CX, 0, FX, CY, 0, 0, 1])
    return p.on_detections(1.0, FRONT.frame_id, boxes, lambda t: heading)


def pole_box(label, dist, right=0.0, size=0.8, cam=1.2, floor=2.0, score=0.9):
    """距離 dist、偏右 right 的桿子在畫面上的框。"""
    top, bottom = CY + FX * (floor - size - cam) / dist, CY + FX * (floor - cam) / dist
    top, bottom = max(0.0, top), min(float(H), bottom)
    return label, score, CX + FX * right / dist, (top + bottom) / 2, 5.0, bottom - top


def test_top_cut_off_means_unknown_height():
    """頂端在畫面外：量不出高度，也不能用框高估距離。底還在畫面裡，距離照樣知道。"""
    box = pole_box(O, 2.0, size=1.5, cam=1.5)
    o, = observations(sight([box]), 1.5, 2.0, 1.15)
    assert o.tall is None and o.dist == pytest.approx(2.0, abs=0.05)
    assert math.isnan(observations(sight([box]), math.nan, 2.0, 1.15)[0].dist)


def test_distance_of_a_pole_at_the_side():
    """池底的角度算出來的是沿光軸的距離，畫面旁邊的桿子要再除以 cos。"""
    o, = observations(sight([pole_box(R, 3.0, right=1.4)]), 1.2, 2.0, 1.15)
    assert o.dist == pytest.approx(math.hypot(3.0, 1.4), abs=0.02)


def test_far_distances_are_less_certain():
    """同樣的角度誤差，越遠差越多公尺：4 m 差不到兩成，10 m 就差三成以上。"""
    near, far = (observations(sight([pole_box(R, d)]), 1.2, 2.0, 1.15)[0] for d in (4.0, 10.0))
    tr = Tracker()
    assert tr._dist_sigma(4.0, near) < 0.2 * 4 and tr._dist_sigma(10.0, far) > 0.3 * 10


def test_boxes_on_one_pole_are_added_up():
    """模型把分數分給三種顏色，每一種都不到 0.4：加起來就看得到，位置用分數最高的框。"""
    boxes = [pole_box(R, 4.0, score=0.3), pole_box(B, 4.0, right=0.01, score=0.25), pole_box(Y, 4.0, score=0.1)]
    o, = observations(sight(boxes), 1.2, 2.0, 1.15)
    assert o.kind == 'flare' and o.scores == {R: 0.3, B: 0.25, Y: 0.1} and o.score == pytest.approx(0.65)
    assert o.dist == pytest.approx(4.0, abs=0.05)
    assert observations(sight(boxes[1:]), 1.2, 2.0, 1.15) == []


def test_poles_one_behind_the_other_stay_two():
    obs = observations(sight([pole_box(R, 2.6), pole_box(B, 6.0)]), 1.2, 2.0, 1.15)
    assert len(obs) == 2


def test_distance_from_box_height_when_the_floor_is_unknown():
    """不知道深度：整根都在畫面裡就用框高估，比較不準。"""
    o, = observations(sight([pole_box(R, 3.0)]), math.nan, 2.0, 1.15)
    assert o.dist == pytest.approx(3.0, abs=0.2) and Tracker()._dist_sigma(3.0, o) == pytest.approx(CFG.size_frac * 3)
    cut = (R, 0.9, 320, H - 100, 30, 200)                   # 下緣被切到，深度又不知道：真的估不出來
    assert math.isnan(observations(sight([cut]), math.nan, 2.0, 1.15)[0].dist)


def test_hanging_things_are_not_poles():
    """資格賽的門柱掛在水面下，常被認成黃色 flare：底在水平線以上，不是立在池底。這個框是模擬裡真的出現過的。"""
    box = (Y, 0.55, 418, 213, 4, 30)
    assert observations(sight([box]), 1.2, 2.0, 1.15) == []
    assert len(observations(sight([box]), math.nan, 2.0, 1.15)) == 1            # 深度不明就無法判斷


def test_pole_cut_off_at_the_bottom():
    """很近，框的下緣被畫面切到：只知道比「底剛好在畫面邊緣」近，高度量不出來。"""
    o, = observations(sight([pole_box(B, 0.8)]), 1.2, 2.0, 1.15)
    assert math.isnan(o.dist) and 0.8 < o.within < 2.5 and o.tall is None


def test_height_is_reported():
    short, tall = (observations(sight([pole_box(Y, 4.0, size=h)]), 1.2, 2.0, 1.15)[0].tall for h in (0.8, 1.5))
    assert short is False and tall is True


def test_box_almost_at_the_edge_counts_as_cut_off():
    """0.8 m 遠，底在畫面外，但模型的框只畫到離邊緣 8 px：不能當作底就在那裡（會算成 1.5 m）。"""
    label, score, u, _, w, _ = pole_box(R, 0.8)
    top = pole_box(R, 0.8)[3] - pole_box(R, 0.8)[5] / 2
    o, = observations(sight([(label, score, u, (top + H - 8) / 2, w, H - 8 - top)]), 1.2, 2.0, 1.15)
    assert math.isnan(o.dist) and o.tall is None


def test_gate_and_drums():
    """門、桶子跟桿子一樣用底的角度算距離。"""
    obs = observations(sight([pole_box(G, 6.0, size=1.5), pole_box(RD, 5.0, right=2.0, size=0.3)]), 1.2, 2.0, 1.15)
    gate, drum = sorted(obs, key=lambda o: o.kind, reverse=True)
    assert (gate.kind, gate.tall, drum.kind) == ('gate', None, 'drum')
    assert gate.dist == pytest.approx(6.0, abs=0.05) and drum.dist == pytest.approx(math.hypot(5, 2), abs=0.05)
    assert observations(sight([('qualification_gate', 0.9, 320, 240, 200, 100)]), 1.2, 2.0, 1.15) == []


def test_half_a_gate_is_not_used():
    """門只有一半在畫面裡：框的中間不是門的中間。桿子很細，沒關係。"""
    label, score, u, v, _, h = pole_box(G, 4.0, size=1.5)
    assert observations(sight([(label, score, W - 60, v, 120, h)]), 1.2, 2.0, 1.15) == []
    assert observations(sight([(R, score, W - 60, v, 120, h)]), 1.2, 2.0, 1.15)


def test_colour_goes_with_its_box():
    """顏色跟著分數最高的框；量不出來的是 None，全黑也不會出錯。"""
    boxes = sight([pole_box(R, 4.0, score=0.5), pole_box(B, 4.0, score=0.8), pole_box(Y, 4.0, right=2.0, score=0.7)])
    assert [s.label for s in boxes] == [B, Y, R]
    a, b = observations(boxes, 1.2, 2.0, 1.15, colours=[[0.1, 0.2, 0.4], [0.0, 0.0, 0.0], None])
    assert a.colour == (pytest.approx(math.log(0.104 / 0.404)), pytest.approx(math.log(0.204 / 0.404)))
    assert b.colour == (0.0, 0.0)
    assert all(o.colour is None for o in observations(boxes, 1.2, 2.0, 1.15))


# ---------- 記錄 ----------

def fly(log, t, yaw=0.0, depth=0.0, armed=False, surge=0.0, sway=0.0):
    a = -math.radians(yaw) / 2
    log.on_state(t, True, armed, 'ALT_HOLD')
    log.on_rel_alt(t, -depth)
    log.on_control(t, surge, sway)
    log.on_orientation(t, 0.0, 0.0, math.sin(a), math.cos(a))


def ready_log():
    log = TrackLog([FRONT], OdomConfig(speed_surge=1.0, deadband=0.0, tau=0.0))
    log.on_camera_info('front', W, H, [FX, 0, CX, 0, FX, CY, 0, 0, 1])
    return log


def test_log_starts_over_when_armed():
    log = ready_log()
    fly(log, 0.0, yaw=80.0, surge=0.5)
    assert log.on_detections(0.0, FRONT.frame_id, [pole_box(R, 3.0)])['tracks']
    fly(log, 0.1, yaw=80.0, surge=0.5)
    assert log.loc.pose == (0.0, 0.0)                   # 沒解鎖，推進器不會轉
    fly(log, 0.15, yaw=90.0)
    fly(log, 0.2, yaw=90.0, armed=True)
    assert log.on_detections(0.2, FRONT.frame_id, [])['tracks'] == []
    for i in range(1, 21):
        fly(log, 0.2 + 0.05 * i, yaw=90.0, depth=1.0, armed=True, surge=0.5)
    rec = log.on_detections(1.2, FRONT.frame_id, [pole_box(R, 3.0)])
    assert rec['heading'] == pytest.approx(0.0) and rec['pose'][0] == pytest.approx(0.5, abs=0.05)
    k = rec['tracks'][0]
    assert (k['x'], k['y']) == (pytest.approx(3.5 + CAM_FORWARD_M, abs=0.1), pytest.approx(0.0, abs=0.1))
    assert (k['bearing'], k['dist']) == (pytest.approx(0.0), pytest.approx(3.0, abs=0.05))
    json.dumps(rec, allow_nan=False)
    assert summary(rec).strip() == '沒有'


def raw(t, boxes, colours, frame_id=FRONT.frame_id):
    return dict(stamp=t, frame_id=frame_id, boxes=[[*b, c] for b, c in zip(boxes, colours)])


def test_raw_detections_replace_the_plain_ones():
    """有 /detections/raw 就只用它（同一次推論），顏色要跟到對的框。"""
    log = ready_log()
    fly(log, 0.0)
    boxes = [pole_box(B, 4.0, right=1.0, score=0.6), pole_box(R, 4.0, score=0.9)]
    assert log.on_detections(0.0, FRONT.frame_id, boxes)['boxes'] == 2      # 舊的 rosbag 只有這個
    fly(log, 1.1)
    rec = log.on_raw(raw(1.1, boxes, [[0.05, 0.1, 0.2], [0.2, 0.1, 0.1]]))
    red, blue = sorted(rec['tracks'], key=lambda k: abs(k['bearing']))
    assert red['colour'][0] > 0 > blue['colour'][0]
    assert log.on_detections(1.2, FRONT.frame_id, boxes) is None and log.problem == ''
    assert log.on_raw(raw(1.3, [], [], 'other')) is None and 'other' in log.problem
    json.dumps(rec, allow_nan=False)


def test_turning_on_the_spot_does_not_move_the_poles():
    """相機在轉動中心前面，原地轉的時候也會移動：算進去，桿子的位置才不會跟著轉。"""
    log = ready_log()
    fly(log, 0.0)
    for i in range(1, 121):
        t, yaw = 0.05 * i, 22.0 * math.sin(0.05 * i)
        fly(log, t, yaw=yaw, depth=1.0, armed=True)
        dx, dy = 3.0 - CAM_FORWARD_M * math.cos(math.radians(yaw)), -CAM_FORWARD_M * math.sin(math.radians(yaw))
        ahead = dx * math.cos(math.radians(yaw)) + dy * math.sin(math.radians(yaw))
        right = dy * math.cos(math.radians(yaw)) - dx * math.sin(math.radians(yaw))
        rec = log.on_detections(t, FRONT.frame_id, [pole_box(R, ahead, right=right)])
        k, = rec['tracks']
        assert (k['x'], k['y']) == (pytest.approx(3.0, abs=0.03), pytest.approx(0.0, abs=0.03))


def test_log_joining_after_arming_has_no_depth():
    log = ready_log()
    for i in range(20):
        fly(log, 0.05 * i, depth=1.0, armed=True)
    assert math.isnan(log.vehicle.depth(0.95))
    rec = log.on_detections(0.95, FRONT.frame_id, [pole_box(R, 3.0)])
    assert rec['tracks'][0]['dist'] == pytest.approx(3.0, abs=0.2)      # 用框高估的
    json.dumps(rec, allow_nan=False)


def dive(log, poles=(R, Y, B)):
    """在水面解鎖，下潛到 1 m，看到三根桿子。→ 現在的時間。"""
    for i in range(3):
        fly(log, 0.05 * i, yaw=30.0)
    for i in range(3, 60):
        depth = min(1.0, 0.05 * i)
        fly(log, 0.05 * i, yaw=30.0, depth=depth, armed=True)
        log.on_detections(0.05 * i, FRONT.frame_id,
                          [pole_box(p, 3.0, 1.5 * (q - 1), cam=depth + 0.2) for q, p in enumerate(poles)])
    return 0.05 * 59


def test_link_drop_is_not_a_disarm():
    """斷線時 mavros 送一筆 connected=false、armed=false：桿子、水面都要留著。"""
    log = ready_log()
    t = dive(log)
    ids = [k.id for k in log.tracker.tracks()]
    log.on_state(t + 0.01, False, False, '')
    for i in range(1, 20):
        fly(log, t + 0.05 * i, yaw=30.0, depth=1.0, armed=True)
    assert [k.id for k in log.tracker.tracks()] == ids and len(ids) == 3
    assert log.run == 1 and log.vehicle.depth(t + 0.95) == pytest.approx(1.0)


def test_rearming_under_water():
    """在水下上鎖又解鎖：可能真的還在水裡（零點沒變），也可能上次是在岸上解鎖的。等 adapter 的目標才知道深度。"""
    log = ready_log()
    t = dive(log)
    fly(log, t + 0.05, yaw=30.0, depth=1.0, armed=False)
    fly(log, t + 0.10, yaw=50.0, depth=0.8, armed=True)
    assert log.run == 2 and not log.tracker.tracks() and log.loc.pose == (0.0, 0.0)
    assert math.isnan(log.vehicle.depth(t + 0.1))
    for i in range(3, 20):
        fly(log, t + 0.05 * i, yaw=50.0, depth=0.8, armed=True)
        hold(log, t + 0.05 * i, 0.0, 30.0, 0.8, 20.0)
    assert log.vehicle.depth(t + 0.95) == pytest.approx(0.8)
    assert log.vehicle.heading(t + 0.95) == pytest.approx(20.0) and log.run == 2
    fly(log, t + 1.00, yaw=50.0, depth=0.05, armed=False)           # 浮上來之後再解鎖：重新歸零
    fly(log, t + 1.05, yaw=50.0, depth=0.05, armed=True)
    assert log.vehicle.depth(t + 1.05) == log.vehicle.heading(t + 1.05) == 0.0


def test_first_arming_always_zeroes():
    """深度計先在岸上讀到一個數字，放進水裡差 0.2 m：第一次解鎖時照 mission 重新歸零。"""
    log = ready_log()
    fly(log, 0.0, depth=0.0)
    fly(log, 0.05, depth=0.2)
    fly(log, 0.10, depth=0.2, armed=True)
    assert log.vehicle.depth(0.1) == 0.0


def hold(log, t, surface, yaw0, depth, yaw, armed=True):
    """任務的目標（深度、航向，zero 框）和 adapter 照它的零點（飛控座標）算出來、送給飛控的目標（解鎖著才送）。"""
    log.on_target(t, 'depth', depth)
    log.on_target(t, 'yaw', yaw)
    if armed:
        log.on_setpoint(t + 0.01, t + 0.01, 'depth', surface + depth)
        log.on_setpoint(t + 0.01, t + 0.01, 'yaw', -math.radians(yaw0 + yaw))


def test_zero_is_the_one_the_adapter_uses():
    """在岸上試解鎖過，下水後（浮著也比岸上深 0.2 m）任務重新歸零再解鎖：深度、方位 0 要跟 adapter 一樣。"""
    log = ready_log()
    fly(log, 0.0, yaw=100.0)
    fly(log, 0.05, yaw=100.0, armed=True)
    fly(log, 0.10, yaw=100.0)
    for i in range(3, 60):
        fly(log, 0.05 * i, yaw=30.0, depth=0.2, armed=i > 20)
        hold(log, 0.05 * i, 0.2, 30.0, 0.0, 10.0, armed=i > 20)
        rec = log.on_detections(0.05 * i, FRONT.frame_id, [pole_box(R, 5.0, cam=0.2)])
        if 20 < i < 26:
            assert rec['depth'] is None and rec['run'] == 2                             # 還不知道，不能用岸上的
        elif i > 27:
            assert log.vehicle.heading_at(0.05 * i - 0.05) == pytest.approx(0.0)        # 換之前拍的影像也對
            assert rec['depth'] == 0.0 and abs(rec['heading']) < 0.1 and rec['run'] == 3
    k, = rec['tracks']
    assert (k['x'], k['y']) == (pytest.approx(5.0 + CAM_FORWARD_M, abs=0.1), pytest.approx(0.0, abs=0.05))
    ids = {k['id']}
    for i in range(60, 120):                                        # 之後零點都一樣：不能又重來
        fly(log, 0.05 * i, yaw=30.0, depth=1.2, armed=True)
        hold(log, 0.05 * i, 0.2, 30.0, 1.0, 10.0)
        rec = log.on_detections(0.05 * i, FRONT.frame_id, [pole_box(R, 5.0, cam=1.2)])
        assert {k['id'] for k in rec['tracks']} == ids
    assert rec['depth'] == 1.0


def test_depth_is_known_after_joining_late():
    log = ready_log()
    for i in range(20):
        fly(log, 0.05 * i, yaw=20.0, depth=1.3, armed=True)
        hold(log, 0.05 * i, 0.3, 20.0, 1.0, 0.0)
    assert log.vehicle.depth(0.95) == pytest.approx(1.0)


def test_rearming_under_water_after_joining_late():
    """中途才啟動，之後在水下上鎖又解鎖，而且沒有定深：還是不知道水面在哪，不能當作現在就是。"""
    log = ready_log()
    fly(log, 0.0, depth=1.0, armed=True)
    fly(log, 0.05, depth=1.0)
    fly(log, 0.10, depth=1.0, armed=True)
    assert log.run == 1 and math.isnan(log.vehicle.depth(0.1))


def test_changing_targets_do_not_move_the_zero():
    """目標正在變的時候，不知道 adapter 送的是照哪一筆算的：不拿來推零點。"""
    log = ready_log()
    t = dive(log)
    ids, zero = [k.id for k in log.tracker.tracks()], (log.vehicle.surface, log.vehicle.yaw0)
    for i in range(1, 40):                                          # adapter 用的是前一筆：差 0.05 m、1.5 度
        fly(log, t + 0.05 * i, yaw=30.0, depth=1.0, armed=True)
        log.on_target(t + 0.05 * i, 'depth', 0.05 * i)
        log.on_target(t + 0.05 * i, 'yaw', 1.5 * i)
        log.on_setpoint(t + 0.05 * i, t + 0.05 * i, 'depth', 0.05 * (i - 1))
        log.on_setpoint(t + 0.05 * i, t + 0.05 * i, 'yaw', -math.radians(30.0 + 1.5 * (i - 1)))
    assert (log.vehicle.surface, log.vehicle.yaw0) == zero and [k.id for k in log.tracker.tracks()] == ids


@pytest.mark.parametrize('order,stall', [('ok', 0.0), ('early', 0.0), ('early', 0.45), ('early', 1.5), ('late', 0.0)])
def test_new_target_does_not_move_the_zero(order, stall):
    """目標停了很久之後變了。/auv_control 和 adapter 送出去的不一定照順序收到，配錯的話零點會差一整步：
    early：照新目標送的先到（節點或錄影卡住 stall 秒，之後才一起收到）；late：照舊目標送的晚到。"""
    log = ready_log()
    t = dive(log)
    for i in range(1, 40):
        fly(log, t + 0.05 * i, yaw=30.0, depth=1.0, armed=True)
        hold(log, t + 0.05 * i, 0.0, 30.0, 1.0, 0.0)
    ids, run, zero = [k.id for k in log.tracker.tracks()], log.run, (log.vehicle.surface, log.vehicle.yaw0)
    t += 2.0

    def target(t):
        log.on_target(t, 'depth', 1.4)
        log.on_target(t, 'yaw', 5.0)

    def setpoint(t, sent, depth, yaw):
        log.on_setpoint(t, sent, 'depth', depth)
        log.on_setpoint(t, sent, 'yaw', -math.radians(30.0 + yaw))
    if order == 'early':
        for q in range(1 + int(stall)):                             # adapter 每秒重送一次
            setpoint(t + stall, t + q, 1.4, 5.0)
    elif order == 'late':
        target(t)
        setpoint(t + 0.03, t - 0.01, 1.0, 0.0)
    for i in range(1, 40):
        fly(log, t + stall + 0.05 * i, yaw=30.0, depth=1.0, armed=True)
        target(t + stall + 0.05 * i)
        assert (log.vehicle.surface, log.vehicle.yaw0) == zero and log.run == run
    assert [k.id for k in log.tracker.tracks()] == ids


def test_zeroing_again_starts_over():
    """解鎖著又歸零一次：之後的目標都是照新的零點，之前的位置不能用。"""
    log = ready_log()
    t = dive(log)
    for i in range(1, 60):
        fly(log, t + 0.05 * i, yaw=30.0, depth=1.0, armed=True)
        hold(log, t + 0.05 * i, *((0.0, 30.0) if i < 30 else (0.4, -10.0)), 0.5, 0.0)
    assert log.vehicle.depth(t + 2.95) == pytest.approx(0.6) and log.vehicle.heading(t + 2.95) == pytest.approx(40.0)
    assert log.run == 2 and not log.tracker.tracks()


def test_no_thrust_when_the_flight_controller_is_in_another_mode():
    """adapter 只在 STABILIZE、ALT_HOLD 送推力，其他模式送中位。"""
    for mode, moved in (('ALT_HOLD', 1.0), ('STABILIZE', 1.0), ('MANUAL', 0.0), ('SURFACE', 0.0)):
        log = ready_log()
        fly(log, 0.0)
        for i in range(1, 22):
            log.on_state(0.05 * i, True, True, mode)
            log.on_control(0.05 * i, 1.0, 0.0)
            log.on_orientation(0.05 * i, 0.0, 0.0, 0.0, 1.0)
        assert log.loc.pose[0] == pytest.approx(moved, abs=0.06), mode


def test_disarm_after_joining_late_is_not_the_surface():
    log = ready_log()
    fly(log, 0.0, depth=1.0, armed=True)
    fly(log, 0.05, depth=1.0)
    fly(log, 0.10, depth=0.5)
    assert math.isnan(log.vehicle.depth(0.1))


def test_bad_thrust_does_not_break_the_position():
    log = ready_log()
    fly(log, 0.0)
    fly(log, 0.05, armed=True, surge=math.nan)
    fly(log, 0.10, armed=True, surge=1000.0)
    fly(log, 0.15, armed=True, surge=1000.0)
    assert log.loc.pose[0] == pytest.approx(0.1, abs=0.01)          # 滿推力 1 m/s，兩步 0.05 秒


def test_records_say_when_the_position_is_unknown():
    log = ready_log()
    t = dive(log)
    rec = log.on_detections(t + 0.01, FRONT.frame_id, [])
    assert (rec['run'], rec['armed'], rec['depth'], rec['odom']) == (1, True, 1.0, True)
    before = log.tracker.tracks()[0].sigma
    for i in range(1, 80):                                          # 用遙控器開：沒有 /auv_control
        log.on_state(t + 0.05 * i, True, True, 'ALT_HOLD')
        log.on_rel_alt(t + 0.05 * i, -1.0)
        log.on_orientation(t + 0.05 * i, 0.0, 0.0, math.sin(-math.radians(15)), math.cos(math.radians(15)))
        rec = log.on_detections(t + 0.05 * i, FRONT.frame_id, [])
    assert rec['odom'] is False and log.tracker.tracks()[0].sigma > before + 0.3


def test_reason_when_nothing_can_be_recorded():
    log = TrackLog([FRONT], OdomConfig())
    assert log.on_detections(0.0, 'other', []) is None and 'other' in log.problem
    assert log.on_detections(0.0, FRONT.frame_id, []) is None and 'camera_info' in log.problem
    log.on_camera_info('front', W, H, [FX, 0, CX, 0, FX, CY, 0, 0, 1])
    assert log.on_detections(0.0, FRONT.frame_id, []) is None and '航向' in log.problem
    fly(log, 0.0)
    assert log.on_detections(0.0, FRONT.frame_id, []) and log.problem == ''


def test_record_uses_the_moment_of_the_picture():
    """影像比遙測晚到：位置、航向要用拍攝那一刻的，不是最新的。bearing 相對船頭，右邊為正。"""
    log = ready_log()
    fly(log, 0.0)
    for i in range(1, 61):
        t = 0.05 * i
        fly(log, t, yaw=10.0 * t, depth=1.0, armed=True, sway=1.0)      # 一邊右轉一邊往右平移
    seen = log.on_detections(2.8, FRONT.frame_id, [pole_box(R, 3.0, right=1.0)])
    latest = log.on_detections(3.0, FRONT.frame_id, [])
    assert latest['pose'][1] - seen['pose'][1] > 0.1 and latest['heading'] - seen['heading'] == pytest.approx(2.0)
    assert seen['tracks'][0]['bearing'] == pytest.approx(math.degrees(math.atan2(1.0, 3.0)), abs=1.0)


def test_clock_set_back():
    """Jetson 校時把時鐘往回調：從頭開始，不要等到時鐘追上來。"""
    log = ready_log()
    t = 1000.0
    for i in range(30):
        fly(log, t + 0.05 * i, armed=True)
        log.on_detections(t + 0.05 * i, FRONT.frame_id, [pole_box(R, 3.0)])
    for i in range(30):
        fly(log, 10.0 + 0.05 * i, armed=True)
        rec = log.on_detections(10.0 + 0.05 * i, FRONT.frame_id, [pole_box(R, 3.0)])
    assert rec['tracks'][0]['hits'] == 2 and rec['run'] == 1       # 1.5 秒，一秒算一次
    for start, surface in ((2000.0, 0.1), (20.0, 0.3)):     # /auv_control 的目標沒變，也要從新的時間重新算「多久沒變」
        for when in (start, start + 0.5, start + 1.0):
            fly(log, when, depth=1.0, armed=True)
            hold(log, when, surface, 0.0, 0.5, 0.0)
        assert log.vehicle.surface == pytest.approx(surface)


def test_water_scales_the_focal_length():
    """內參在空氣中校正：水裡放大 1.33 倍，不修的話距離會少算、方位會偏。"""
    _, _, u, v, w, h = pole_box(R, 3.0, right=1.2)
    seen = (R, 0.9, CX + (u - CX) * 1.33, CY + (v - CY) * 1.33, w, h * 1.33)
    got = []
    for water in (1.0, 1.33):
        log = TrackLog([FRONT], OdomConfig(), water=water)
        log.on_camera_info('front', W, H, [FX, 0, CX, 0, FX, CY, 0, 0, 1])
        fly(log, 0.0)
        fly(log, 0.05, armed=True)
        fly(log, 0.10, armed=True, depth=1.2 - log.loc.cfg.cam_offset)
        k, = log.on_detections(0.1, FRONT.frame_id, [seen])['tracks']
        got.append((k['x'] - CAM_FORWARD_M, k['y']))
    assert got[0][0] < 2.4 and got[1] == (pytest.approx(3.0, abs=0.1), pytest.approx(1.2, abs=0.05))


def test_report_is_about_the_armed_part():
    runs = {}
    for i, (run, armed, depth) in enumerate([(0, None, None)] * 3 + [(0, True, None)] * 4 + [(0, False, None)] * 5
                                            + [(1, True, 0.5)] * 6 + [(1, False, None)] * 7):
        count(runs, dict(run=run, armed=armed, depth=depth, t=float(i), tracks=[]))
    text = report(runs)
    assert '開始錄時已經解鎖（3 秒，4 幀，不知道深度）' in text and '第 1 段（5 秒，6 幀）' in text
    runs = {}
    for i in range(3):
        count(runs, dict(run=0, armed=False, depth=0.0, t=float(i), tracks=[]))
    assert '解鎖之前（2 秒，3 幀）' in report(runs)


def test_bag_files(tmp_path):
    """一個檔一個檔、照錄的順序讀。還在錄的資料夾沒有 metadata.yaml；有的話照它寫的，才知道少了哪個檔。"""
    for i in (0, 2, 10, 9, 1):
        (tmp_path / f'bag_{i}.mcap').touch()
    assert [os.path.basename(f) for f in bag_files(str(tmp_path))] == [f'bag_{i}.mcap' for i in (0, 1, 2, 9, 10)]
    assert bag_files(str(tmp_path / 'bag_1.mcap')) == [str(tmp_path / 'bag_1.mcap')]
    (tmp_path / 'metadata.yaml').touch()                # 沒寫完
    assert len(bag_files(str(tmp_path))) == 5
    (tmp_path / 'metadata.yaml').write_text(
        'rosbag2_bagfile_information:\n  relative_file_paths: [bag_0.mcap, bag_1.mcap, gone.mcap]\n')
    assert [os.path.basename(f) for f in bag_files(str(tmp_path))] == ['bag_0.mcap', 'bag_1.mcap', 'gone.mcap']


def test_log_stale_control_and_unknown_camera():
    log = ready_log()
    fly(log, 0.0)
    fly(log, 0.05, armed=True, surge=0.5)
    for i in range(40):
        log.on_orientation(0.1 + 0.05 * i, 0.0, 0.0, 0.0, 1.0)
    assert log.loc.pose[0] == pytest.approx(0.25, abs=0.06)     # /auv_control 斷了 0.5 秒就當作停了
    assert log.on_detections(2.0, 'other_camera', []) is None
    assert TrackLog([FRONT]).on_detections(0.0, FRONT.frame_id, []) is None


# ---------- 整趟撞柱（離線的平面模型） ----------

class Watched(Harness):
    """任務照跑，旁邊的 TrackLog 收到一樣的資料；偵測另外加上實拍影片看到的毛病，只給 TrackLog。"""

    def __init__(self, world, odom, seed, magn=1.0, orange_as=O):
        super().__init__(world, FLARE_HIT)
        self.magn = magn            # 水下折射把角度放大幾倍（內參沒校正）
        self.log = TrackLog([FRONT], odom)
        self.log.on_camera_info('front', W, H, [FX, 0, CX, 0, FX, CY, 0, 0, 1])
        self.rng, self.records = random.Random(seed), []
        inner = self.perception.on_detections

        def on_detections(stamp, frame_id, dets, heading_at):
            seen = [d for d in dets if self.rng.random() > 0.2]
            rec = self.log.on_raw(raw(stamp, [self.spoil(d, orange_as) for d in seen], [self.paint(d[0]) for d in seen],
                                      frame_id))
            if rec:
                self.records.append(rec)
            return inner(stamp, frame_id, [(orange_as if d[0] == O else d[0], *d[1:]) for d in dets], heading_at)
        self.perception.on_detections = on_detections

    def paint(self, label):
        """量到的顏色。"""
        return [0.2 * math.exp(c + self.rng.gauss(0, 0.33)) for c in COLOUR[label]] + [0.2]

    def spoil(self, d, orange_as):
        label, score, u, v, w, h = d
        if label == O:
            label = orange_as
        if label == B and h / H < 0.15 and self.rng.random() < 0.7:
            label = R
        u, h = u + self.rng.gauss(0, 2), h * (1 + self.rng.gauss(0, 0.04))
        top, bottom = (min(float(H), max(0.0, CY + (e - CY) * self.magn)) for e in (v - h / 2, v + h / 2))
        return label, score, CX + (u - CX) * self.magn, (top + bottom) / 2, w, bottom - top

    def sense(self, n):
        yaw = -math.radians(self.world.yaw)
        self.log.on_state(self.t, True, self.armed, self.mode)
        self.log.on_rel_alt(self.t, -self.world.depth)
        if self.trace and self.armed:
            self.log.on_control(self.t, self.trace[-1][2].surge, self.trace[-1][2].sway)
        self.log.on_orientation(self.t, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        super().sense(n)


class Truth(Tracker):
    """記下每個地標的框其實是哪一支 flare 的。"""

    def __init__(self, real):
        super().__init__()
        self.real, self.hits = real, collections.defaultdict(collections.Counter)

    def _seen(self, k, o):
        self.hits[k.id][self.real(o)] += 1
        super()._seen(k, o)


@pytest.mark.parametrize('seed,scale,magn,orange_as', [
    (1, 1.0, 1.0, O), (2, 0.8, 1.0, O), (3, 1.25, 1.0, Y), (4, 0.75, 1.0, O), (5, 0.75, 1.0, Y), (6, 1.0, 1.33, O),
    (7, 0.8, 1.33, Y), (8, 1.25, 1.33, R)])
def test_whole_flare_mission(seed, scale, magn, orange_as):
    """三支都撞完：說得出顏色的都沒說錯，沒有同一支變成兩根，最後四支都知道。
    推算的速度差 25%、橘桿被認成別的顏色都一樣。水下折射（角度放大 1.33 倍）沒校正時，倒下的 flare 就在船旁邊
    （撞完原地掃下一支）方位差很多，會短暫變成兩根或叫錯顏色，之後要自己恢復。"""
    flares = {R: (-6.0, 0.5), Y: (-5.0, 5.0), B: (-6.0, -4.5)}
    where = {**flares, O: (-3.0, 2.5)}
    world = FlareWorld(flares, orange_xy=where[O], fallen_visible=True)
    h = Watched(world, OdomConfig(speed_surge=1.5 * scale, speed_sway=1.5 * scale, deadband=0.0, tau=1.5), seed, magn,
                orange_as)

    def real(o):
        """這個觀測是哪一支：方位跟真的最接近的。"""
        def off(label):
            dx, dy = where[label][0] - world.x, where[label][1] - world.y
            side = wrap(math.degrees(math.atan2(dy, dx)) - world.yaw)
            if abs(side) > 80:
                return 999.0
            return abs(wrap(world.yaw + math.degrees(math.atan(math.tan(math.radians(side)) * magn)) - o.bearing))
        return min(where, key=off)
    h.log.tracker = Truth(real)
    h.run(600.0)
    assert len(world.drops) == 3
    truth = {i: n.most_common(1)[0][0] for i, n in h.log.tracker.hits.items()}
    said = off = 0
    for rec in h.records:
        known = [k for k in rec['tracks'] if k['confirmed']]
        named = [k for k in known if k['label']]
        said += len(named)
        off += len({truth[k['id']] for k in known}) < len(known) or any(k['label'] != truth[k['id']] for k in named)
        assert not off or magn != 1.0, summary(rec)
    assert said > 500
    assert off <= 100, off                  # 10 幀/秒：最多 10 秒
    assert sorted(k['label'] for k in h.records[-1]['tracks'] if k['confirmed']) == sorted(where), summary(h.records[-1])


# ---------- 讀 rosbag（需要 ROS） ----------

def test_replay_a_bag(tmp_path, capsys):
    """寫一個小 rosbag，照使用者的方式跑，包含 topic 的名稱、影像的時間、MANUAL 時不算推力、從 adapter 的目標知道零點、
    上鎖之後還錄了很久、有一則訊息是壞的、少一個檔。"""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    pytest.importorskip('orca_msgs.msg')
    from geometry_msgs.msg import Quaternion
    from mavros_msgs.msg import AttitudeTarget, GlobalPositionTarget, State
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CameraInfo, Imu
    from std_msgs.msg import Float64
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

    from orca_mission import track_log
    from orca_mission.node import find_config, load_config
    from orca_msgs.msg import AuvControl

    front = next(c for c in load_config(find_config(None))[0] if c.forward_looking)
    kinds = {'/mavros/state': State, '/mavros/global_position/rel_alt': Float64, '/mavros/imu/data': Imu,
             '/auv_control': AuvControl, front.info_topic: CameraInfo, '/detections': Detection2DArray,
             '/mavros/setpoint_raw/global': GlobalPositionTarget, '/mavros/setpoint_raw/attitude': AttitudeTarget}
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(tmp_path / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    for topic, kind in kinds.items():
        name = f'{kind.__module__.split(".")[0]}/msg/{kind.__name__}'
        writer.create_topic(rosbag2_py.TopicMetadata(name=topic, type=name, serialization_format='cdr'))

    def put(topic, t, msg):
        writer.write(topic, msg if isinstance(msg, bytes) else serialize_message(msg), int(t * 1e9))

    def stamp(msg, t):
        msg.header.stamp.sec, msg.header.stamp.nanosec = int(t), int((t - int(t)) * 1e9)
        return msg
    for i in range(80):
        t = 100.0 + 0.05 * i
        depth = min(1.0, max(0.0, 0.1 * (i - 5)))
        put('/mavros/state', t, State(connected=True, armed=i > 4, mode='ALT_HOLD'))
        put('/mavros/global_position/rel_alt', t, Float64(data=-depth))
        put('/auv_control', t, AuvControl(mode=AuvControl.MODE_MANUAL, surge=1.0, target_depth=1.0, target_yaw=10.0,
                                          use_depth_target=True, use_yaw_target=True))
        if i > 4 and i % 20 == 0:                       # adapter 的零點：深度 0.2 m、航向 30 度（ENU）
            yaw = math.radians(30.0 - 10.0) / 2
            put('/mavros/setpoint_raw/global', t + 0.01, stamp(GlobalPositionTarget(altitude=-1.2), t + 0.01))
            put('/mavros/setpoint_raw/attitude', t + 0.01, stamp(AttitudeTarget(
                orientation=Quaternion(z=math.sin(yaw), w=math.cos(yaw))), t + 0.01))
        put('/mavros/imu/data', t, Imu(orientation=Quaternion(w=1.0)))
        put(front.info_topic, t, CameraInfo(width=W, height=H, k=[float(q) for q in (FX, 0, CX, 0, FX, CY, 0, 0, 1)]))
        label, score, u, v, w, h = pole_box(Y, 3.0, cam=depth)      # 深度讀數比實際多 0.2，相機又比船低 0.2
        det = Detection2D(results=[ObjectHypothesisWithPose()])
        det.results[0].hypothesis.class_id, det.results[0].hypothesis.score = label, score
        det.bbox.center.position.x, det.bbox.center.position.y = float(u), float(v)
        det.bbox.size_x, det.bbox.size_y = float(w), float(h)
        msg = Detection2DArray(detections=[det])
        msg.header.frame_id = front.frame_id
        put('/detections', t + 0.02, stamp(msg, t))     # 比拍攝的時間晚到
        if i == 40:
            put('/detections', t + 0.03, b'\x00\x01\x00\x00\xff')
    for i in range(120):                                # 任務結束：上鎖、沒有 /auv_control，還錄了兩分鐘
        t = 104.0 + i
        put('/mavros/state', t, State(connected=True, armed=False, mode='MANUAL'))
        put('/mavros/imu/data', t, Imu(orientation=Quaternion(w=1.0)))
        msg = Detection2DArray()
        msg.header.frame_id = front.frame_id
        put('/detections', t + 0.02, stamp(msg, t))
    del writer
    meta = tmp_path / 'bag' / 'metadata.yaml'
    names = 'relative_file_paths:\n'
    assert names in meta.read_text()
    meta.write_text(meta.read_text().replace(names, names + '    - gone_0.mcap\n'))
    out = tmp_path / 'out.jsonl'
    track_log.main(['--bag', str(tmp_path / 'bag'), '--out', str(out)])
    records = [json.loads(line) for line in out.read_text(encoding='utf-8').splitlines()]
    last = records[79]
    assert len(records) == 200 and last['t'] == pytest.approx(103.95) and last['run'] == 2
    assert last['pose'] == [0.0, 0.0] and last['odom'] and last['depth'] == 0.8 and last['heading'] == 30.0
    k, = last['tracks']
    assert k['label'] == Y and k['tall'] is False and k['dist'] == pytest.approx(3.0, abs=0.3)
    said = capsys.readouterr()
    assert records[-1]['tracks'][0]['age'] > 100 and '第 2 段（3 秒，53 幀），最後承認的地標：\n    ' in said.out      # 只看解鎖著的時候
    assert 'yellow_flare' in said.out and 'gone_0.mcap' in said.err and '有 1 則訊息' in said.err
    meta.unlink()                                       # 沒正常收尾的錄影也讀得到
    track_log.main(['--bag', str(tmp_path / 'bag'), '--out', str(out)])
    assert len(out.read_text(encoding='utf-8').splitlines()) == 200


def test_wrong_option_is_an_error():
    pytest.importorskip('rclpy')
    from orca_mission import track_log
    with pytest.raises(SystemExit):
        track_log.main(['--bga', 'x'])
