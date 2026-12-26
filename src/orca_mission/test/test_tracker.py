"""tracker.py、track_log.py（flare 追蹤，只記錄）的測試，不需要 ROS。"""
import collections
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
from orca_mission.tracker import SCALE, Observation, Tracker, TrackerConfig, assign, observations
from orca_mission.vehicle import wrap

FLARE_HIT = os.path.join(os.path.dirname(__file__), '..', 'trees', 'flare_hit.yaml')
R, Y, B, O = 'red_flare', 'yellow_flare', 'blue_flare', 'orange_flare'
CFG = TrackerConfig()


def ob(bearing, dist=math.nan, near=True, tall=False, **scores):
    """一根桿子的觀測；scores 用 red=0.9 這種寫法。"""
    scores = {f'{k}_flare': v for k, v in (scores or {'red': 0.9}).items()}
    return Observation(bearing=bearing, bearing_sigma=2.0, dist=dist, dist_sigma=0.2 * dist, scores=scores, near=near,
                       tall=tall)


def at(x, y, pose=(0.0, 0.0), near=True, tall=False, rng=None, **scores):
    """站在 pose 看 (x, y) 的桿子。給 rng 的話加上量測誤差。"""
    dx, dy = x - pose[0], y - pose[1]
    bearing, dist = math.degrees(math.atan2(dy, dx)), math.hypot(dx, dy)
    if rng:
        bearing, dist = bearing + rng.gauss(0, 1.0), dist * (1 + rng.gauss(0, 0.05))
    return ob(bearing, dist, near, tall, **scores)


def feed(tracker, frames, t0=0.0, dt=0.1, pose=(0.0, 0.0), view=None):
    """連續餵好幾幀，回傳最後的時間。"""
    t = t0
    for obs in frames:
        t += dt
        tracker.update(t, pose, obs, view)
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
    rng = random.Random(2)
    tr = Tracker()
    feed(tr, [[ob(30 + rng.gauss(0, 1.5), 3.0 + rng.gauss(0, 0.4), red=0.8)] for _ in range(100)])
    k = only(tr)
    assert k.confirmed and k.hits == 100
    assert math.hypot(k.x - 3 * math.cos(math.radians(30)), k.y - 3 * math.sin(math.radians(30))) < 0.4


def test_gap_while_moving_and_turning():
    """漏掉 2 秒，期間船往前又往旁邊走：回來時還是同一根，中間預測的方位也對。"""
    tr = Tracker()
    t = feed(tr, [[at(4, 1, yellow=0.9)] for _ in range(20)])
    first = only(tr).id
    for i in range(20):
        t += 0.1
        pose = (0.05 * i, 0.03 * i)
        tr.update(t, pose, [])
    bearing, dist = only(tr).bearing, only(tr).dist
    assert bearing == pytest.approx(math.degrees(math.atan2(1 - pose[1], 4 - pose[0])), abs=3)
    assert dist == pytest.approx(math.hypot(4 - pose[0], 1 - pose[1]), abs=0.4)
    tr.update(t + 0.1, pose, [at(4, 1, pose, yellow=0.9)])
    assert only(tr).id == first


def test_bearing_only_finds_position_by_moving():
    """估不出距離時，從兩個不同的地方看就交會出位置。"""
    tr = Tracker()
    t = 0.0
    for i in range(80):
        t += 0.1
        pose = (0.0, 0.04 * i)
        dx, dy = 3.0 - pose[0], 0.0 - pose[1]
        tr.update(t, pose, [ob(math.degrees(math.atan2(dy, dx)), blue=0.9)])
    k = only(tr)
    assert math.hypot(k.x - 3.0, k.y) < 0.6 and not k.ranged


def test_bearing_only_does_not_slide_when_still():
    """船停著、估不出距離：不管看多久，方位的雜訊都不能被當成「桿子比較近」。"""
    for seed in range(5):
        rng, tr = random.Random(seed), Tracker()
        feed(tr, [[ob(20 + rng.gauss(0, 1.5), blue=0.9)] for _ in range(300)])
        assert only(tr).dist > 2.5 and only(tr).sigma > 1.0


def test_seeing_one_pole_fixes_the_others():
    """推算的位置多算了 25%：回頭看到第一根時，還沒看到的第二根也跟著修正。"""
    tr = Tracker()
    t = feed(tr, [[at(4, -1.5, red=0.9), at(4, 1.5, yellow=0.9)] for _ in range(20)])
    a, b = (k.id for k in tr.tracks())
    for i in range(1, 61):                              # 真的走了 6 m（往左），推算成 7.5 m；這段什麼都沒看到
        t += 0.2
        tr.update(t, (0.0, -0.125 * i), [])
    real, thought = (0.0, -6.0), (0.0, -7.5)
    wrong = abs(tr.tracks()[1].dist - math.hypot(4, 7.5))
    for i in range(20):
        t += 0.1
        tr.update(t, thought, [at(4, -1.5, real, red=0.9)])
    assert [k.id for k in tr.tracks()] == [a, b]
    assert wrong > 1.0 and abs(tr.tracks()[1].dist - math.hypot(4, 7.5)) < 0.5
    assert tr.x[1] == pytest.approx(1.5, abs=0.4)       # 船的位置修正回來了
    assert tr.x[SCALE] == pytest.approx(-0.2, abs=0.08)         # 也知道推算的速度多算了：實際是 0.8 倍
    tr.update(t + 1, (0.0, -12.5), [])                  # 再走一段（實際 4 m、推算 5 m）：不用看到桿子就會扣掉
    assert tr.pose[1] + tr.x[1] == pytest.approx(-10.0, abs=0.5)


def test_labels_do_not_shift_to_the_next_pole():
    """兩根隔 2 m。走了 5 m 沒看到桿子，回來只看到其中的黃色，旁邊多了一根沒看過的橘色：
    整排錯開一根（紅 → 黃、黃 → 橘）也全部配得到，但不能這樣配。"""
    for seed in range(40):
        rng, tr = random.Random(seed), Tracker()
        t = feed(tr, [[at(3, -1, rng=rng, red=0.9), at(3, 1, rng=rng, yellow=0.9)] for _ in range(40)])
        red, yellow = (k.id for k in tr.tracks())
        for i in range(51):                             # 往前 2.5 m 再退回來
            t += 0.2
            tr.update(t, (2.5 - abs(2.5 - 0.1 * i), 0.0), [])
        for _ in range(20):
            t += 0.1
            tr.update(t, (0.0, 0.0), [at(3, 1, rng=rng, yellow=0.9), at(3, 3, rng=rng, orange=0.9)])
        got = {k.id: k for k in tr.tracks()}
        assert got[yellow].y == pytest.approx(1, abs=0.6) and got[red].y == pytest.approx(-1, abs=0.8), seed
        assert (got[red].label, got[yellow].label) == (R, Y), seed


def test_far_blue_box_is_not_the_yellow_pole():
    """位置不確定，只看到遠處的藍桿，而且離黃桿原本的位置比較近：遠處的黃和藍分得清，所以是藍的那根。"""
    tr = Tracker()
    t = feed(tr, [[at(5, 0, near=False, yellow=0.9), at(5, 2, near=False, blue=0.9)] for _ in range(40)])
    yellow, blue = (k.id for k in tr.tracks())
    for _ in range(50):
        t += 0.1
        tr.update(t, (0.0, 0.0), [], lost=True)
    feed(tr, [[at(5, 0.7, near=False, blue=0.9)] for _ in range(20)], t0=t)
    hits = {k.id: k.hits for k in tr.tracks()}
    assert hits == {yellow: 40, blue: 60}


def behind(tr):
    """撞上去：推算多走了一點，以為桿子在船身後面 0.3 m。→ 時間、船位"""
    t = feed(tr, [[at(2, 0, red=0.9)] for _ in range(20)])
    for i in range(24):
        t += 0.1
        tr.update(t, (0.1 * i, 0.0), [])
    assert abs(only(tr).bearing) > 90
    return t, (2.3, 0.0)


def test_pole_beside_the_boat_stays_one():
    """位置的誤差讓桿子跑到船身後面幾十公分，之後在前面看到它：還是同一根，不會先多出一根。"""
    tr = Tracker()
    t, pose = behind(tr)
    feed(tr, [[ob(0, 0.5, red=0.9)] for _ in range(30)], t0=t, pose=pose)
    assert only(tr).hits == 50 and tr.next_id == only(tr).id + 1
    assert only(tr).dist == pytest.approx(0.5, abs=0.2)


def test_pole_in_view_is_in_front():
    """同上，但估不出距離：看得到就表示在前面。"""
    tr = Tracker()
    t, pose = behind(tr)
    feed(tr, [[ob(0, red=0.9)] for _ in range(30)], t0=t, pose=pose)
    assert abs(only(tr).bearing) < 10 and only(tr).dist > 0.2


def test_current_is_learned():
    """水流每秒推 2 公分，推力算不出來：看著一根桿子一分鐘就知道，之後 40 秒什麼都沒看到也不會差太多。"""
    tr = Tracker()
    t = 0.0
    for _ in range(600):
        t += 0.1
        tr.update(t, (0.0, 0.0), [at(3, 0, (0.0, 0.02 * t), red=0.9)])
    for _ in range(400):
        t += 0.1
        tr.update(t, (0.0, 0.0), [])
    assert only(tr).y - tr.x[1] == pytest.approx(-0.02 * t, abs=0.3)     # 不估水流的話會差 0.8 m


def test_position_error_has_limits():
    """不知道船怎麼動太久，位置就沒有用了，刪掉。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(30)])
    for _ in range(200):
        t += 1.0
        tr.update(t, (0.0, 0.0), [], lost=True)
    assert tr.tracks() == []

def test_covariance_stays_valid():
    """亂走、亂看很久：共變異數還是對稱、對角線是正的，也沒有越來越多桿子。"""
    rng = random.Random(5)
    tr, poles = Tracker(), [(4, -2), (5, 1), (3, 4)]
    x = y = t = 0.0
    for _ in range(3000):
        t += 0.1
        x, y = max(-1, min(1.5, x + rng.gauss(0, 0.05))), max(-1, min(1, y + rng.gauss(0, 0.05)))
        tr.update(t, (x, y), [at(px, py, (x, y), red=0.7) for px, py in poles if rng.random() < 0.6], (0.0, 35.0))
        n = range(len(tr.x))
        assert all(tr.p[i][i] > 0 for i in n if i > 1 or t > 1)
        assert all(abs(tr.p[i][j] - tr.p[j][i]) < 1e-6 for i in n for j in n)
        assert all(tr.p[i][j] ** 2 <= tr.p[i][i] * tr.p[j][j] * 1.000001 + 1e-9 for i in n for j in n)
    assert len(tr.tracks()) == 3


def test_uncertainty_grows_when_unseen():
    tr = Tracker()
    t = feed(tr, [[at(3, 0)] for _ in range(20)])
    before = only(tr).sigma
    tr.update(t + 0.1, (2.0, 2.0), [])
    assert only(tr).sigma > before + 0.2


def test_two_poles_keep_their_ids():
    tr = Tracker()
    frames = [[at(4, -1.2, red=0.9), at(4, 1.2, yellow=0.9)][::1 if i % 2 else -1] for i in range(30)]
    feed(tr, frames)
    a, b = tr.tracks()
    assert (a.y < 0) != (b.y < 0) and a.hits == b.hits == 30


def test_time_going_back_is_ignored():
    tr = Tracker()
    feed(tr, [[at(3, 0)] for _ in range(5)])
    tr.update(0.05, (0, 0), [at(3, 0)])
    assert only(tr).hits == 5


# ---------- 承認與刪除 ----------

def test_flash_is_never_confirmed():
    tr = Tracker()
    t = feed(tr, [[], [at(3, 0)], [at(3, 0)]])
    assert not only(tr).confirmed
    feed(tr, [[]] * 12, t0=t)
    assert tr.tracks() == []


def test_needs_enough_frames_even_when_slow():
    """2 fps：時間夠了，但只看到 4 次還不承認，也不說是什麼顏色。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(4)], dt=0.5)
    assert not only(tr).confirmed and only(tr).label == ''
    feed(tr, [[at(3, 0, red=0.9)]], t0=t, dt=0.5)
    assert only(tr).confirmed and only(tr).label == R


def test_low_score_does_not_start_a_track_but_keeps_one():
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.45)] for _ in range(10)])
    assert tr.tracks() == []
    t = feed(tr, [[at(3, 0, red=0.6)] for _ in range(8)], t0=t)
    feed(tr, [[at(3, 0, red=0.45)] for _ in range(8)], t0=t)
    assert only(tr).hits == 16


def test_ghost_in_view_is_removed_but_not_out_of_view():
    for look, gone in ((0.0, True), (90.0, False)):
        tr = Tracker()
        t = feed(tr, [[at(3, 0)] for _ in range(20)], view=(0.0, 35.0))
        assert only(tr).confirmed
        feed(tr, [[]] * 60, t0=t, view=(look, 35.0))
        assert (tr.tracks() == []) is gone


def test_pole_seen_now_and_then_is_kept():
    tr = Tracker()
    t = feed(tr, [[at(3, 0)] for _ in range(20)], view=(0.0, 35.0))
    for _ in range(4):                                  # 每次漏 4 秒，但中間都有看到
        t = feed(tr, [[]] * 40 + [[at(3, 0)]], t0=t, view=(0.0, 35.0))
    assert only(tr).miss == 0.0 and only(tr).id == 1


def test_far_ghost_goes_away_too_but_slower():
    tr = Tracker()
    t = feed(tr, [[at(5, 0)] for _ in range(20)], view=(0.0, 35.0))
    t = feed(tr, [[]] * 100, t0=t, view=(0.0, 35.0))
    assert 1.0 < only(tr).miss < 3.0
    feed(tr, [[]] * 200, t0=t, view=(0.0, 35.0))
    assert tr.tracks() == []


def test_split_track_is_merged():
    """推算的位置突然跳了（碰撞）：會先多一根，之後合起來，留舊的 id 和顏色。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, yellow=0.9)] for _ in range(30)])
    old = only(tr)
    feed(tr, [[at(3, 1.3, yellow=0.9)] for _ in range(60)], t0=t, view=(0.0, 35.0))
    k = only(tr)
    assert k.id == old.id and k.label == Y and k.y == pytest.approx(1.3, abs=0.3)
    assert k.was == [old.id + 1]


def test_jump_with_two_poles_does_not_swap_them():
    """兩根隔 2 m，推算的位置橫向跳了 0.9 m：新的紅離舊的紅 0.9 m、離舊的黃 1.1 m，要跟近的那根合。"""
    for order in (1, -1):
        tr = Tracker()
        t = feed(tr, [[at(3, -1, red=0.9), at(3, 1, yellow=0.9)] for _ in range(40)], view=(0.0, 45.0))
        for _ in range(60):
            t = feed(tr, [[at(3, -1.9, red=0.9), at(3, 0.1, yellow=0.9)][::order]], t0=t, view=(0.0, 45.0))
            for k in tr.tracks():
                assert k.last_t < t or k.label in ('', R if k.y < -1 else Y)
        assert len(tr.tracks()) == 2 and all(k.label for k in tr.tracks())


def test_one_vague_box_does_not_move_a_known_pole():
    """位置很準的桿子漏了 0.7 秒，接著旁邊閃出一個估不出距離的框：不能把好的位置換掉。"""
    for bearing in range(8, 18):
        tr = Tracker()
        t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(40)], view=(0.0, 45.0))
        t = feed(tr, [[]] * 7, t0=t, view=(0.0, 45.0))
        feed(tr, [[ob(bearing, red=0.9)]], t0=t, view=(0.0, 45.0))
        k = tr.tracks()[0]
        assert k.dist == pytest.approx(3.0, abs=0.3) and k.sigma < 0.5


def test_merge_keeps_the_confirmed_id():
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)]] + [[at(3, 5.0, red=0.9)] for _ in range(8)])
    first, second = tr.tracks()
    assert second.confirmed and not first.confirmed
    tr.x[tr._at(1)[1]] = tr.x[tr._at(0)[1]] = 0.0       # 其實是同一根
    tr.update(t + 0.05, (0.0, 0.0), [])
    assert only(tr).id == second.id and only(tr).was == [first.id]


def test_merging_keeps_the_owner_of_a_name():
    tr = Tracker()
    feed(tr, [[at(3, -2, red=0.9), at(3, 2, red=0.9)] for _ in range(5)])
    a, b = (k.id for k in tr.live)
    tr.owner = {R: b, Y: 99}
    tr._absorb(0, 1, False)
    assert tr.owner == {R: a, Y: 99} and tr.live[0].was == [b]


def test_poles_seen_together_are_never_merged():
    tr = Tracker()
    feed(tr, [[at(3, -0.3, red=0.9), at(3, 0.3, yellow=0.9)] for _ in range(30)])
    assert len(tr.tracks()) == 2


def test_one_frame_with_two_boxes_does_not_block_merging():
    """同一根偶爾多出一個框，之後框都跟著新的那根：只一起出現過一次，不算兩根。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, yellow=0.9)] for _ in range(30)])
    t = feed(tr, [[at(3, 0, yellow=0.9), at(3, 1.3, yellow=0.9)]], t0=t)
    feed(tr, [[at(3, 1.3, yellow=0.9)] for _ in range(30)], t0=t, view=(0.0, 45.0))
    assert only(tr).label == Y


# ---------- 顏色 ----------

def test_far_red_that_turns_blue_is_one_blue_pole():
    """三亞影片的情形：藍桿在遠處一直被認成紅色，近了才變藍色。"""
    tr = Tracker()
    t = feed(tr, [[at(5, 0, near=False, red=0.8)] for _ in range(60)])
    k = only(tr)
    assert k.confirmed and k.label == '' and k.hint == R
    for i in range(40):                                 # 往前走 2 m
        pose = (min(2.0, 0.1 * i), 0.0)
        tr.update(t + 0.1 * (i + 1), pose, [at(5, 0, pose, near=i > 20, **({'blue': 0.8} if i > 20 else {'red': 0.8}))])
    assert (only(tr).id, only(tr).label, only(tr).how) == (k.id, B, 'seen')


def test_far_yellow_counts():
    tr = Tracker()
    feed(tr, [[at(5, 0, near=False, yellow=0.8)] for _ in range(40)])
    assert only(tr).label == Y


def test_mixed_near_colours_stay_unknown():
    tr = Tracker()
    feed(tr, [[at(3, 0, **({'red': 0.8} if i % 2 else {'blue': 0.8}))] for i in range(60)])
    assert only(tr).label == ''


def test_wrong_decision_can_be_changed():
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.8)] for _ in range(600)])         # 看很久也不能變成再也改不了
    assert only(tr).label == R
    feed(tr, [[at(3, 0, blue=0.8)] for _ in range(150)], t0=t)
    assert only(tr).label == B


def test_far_blue_takes_the_yellow_name_away():
    """配錯了、其實是遠處的藍桿：叫了一陣子黃色之後要能收回來，但遠處不能說它是藍色。"""
    tr = Tracker()
    t = feed(tr, [[at(5, 0, near=False, yellow=0.8)] for _ in range(40)])
    assert only(tr).label == Y
    feed(tr, [[at(5, 0, near=False, blue=0.8)] for _ in range(60)], t0=t)
    assert only(tr).label == ''
    assert only(tr).evidence.get(Y, 0.0) < 0.1          # 證據也扣掉，不是只有先不說


def test_measured_tall_pole_stays_orange_up_close():
    """橘桿常被認成黃色。遠處量過高度就知道是橘色；走近後框被畫面切到、量不出高度，也不能變回黃色。"""
    tr = Tracker()
    t = feed(tr, [[at(4, 0, tall=True, orange=0.9)] for _ in range(50)])
    feed(tr, [[ob(0, 1.2, tall=None, yellow=0.9)] for _ in range(100)], t0=t, pose=(2.8, 0.0))
    k = only(tr)
    assert (k.label, k.maybe_orange, k.tall, k.raw) == (O, True, True, Y)


def test_orange_next_to_a_known_red_is_not_merged_into_it():
    """紅桿不在原本的位置，旁邊出現橘桿：不能併進去、繼續叫紅色。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(40)], view=(0.0, 45.0))
    t = feed(tr, [[]] * 10, t0=t, view=(0.0, 45.0))
    for _ in range(40):
        t = feed(tr, [[at(3, 1.2, tall=True, orange=0.9)]], t0=t, view=(0.0, 45.0))
        assert not any(k.label == R and k.last_t == t for k in tr.tracks())
    assert all(not k.was for k in tr.tracks()) and any(k.label == O for k in tr.tracks())


def test_name_is_dropped_as_soon_as_it_looks_tall():
    tr = Tracker()
    t = feed(tr, [[ob(0, 3.0, tall=None, yellow=0.9)] for _ in range(40)])
    assert only(tr).label == Y and only(tr).tall is None
    feed(tr, [[ob(0, 3.0, tall=True, orange=0.9)]], t0=t)
    assert only(tr).label == '' and only(tr).maybe_orange


def three(third, n=30):
    return [[at(3, -2, red=0.9), at(3, 0, yellow=0.9), third] for _ in range(n)]


def by_place(tr):
    return {round(k.y): (k.label, k.how) for k in tr.tracks()}


def test_third_colour_by_elimination():
    tr = Tracker()
    feed(tr, three(at(4, 2, near=False, red=0.7)))
    assert by_place(tr) == {-2: (R, 'seen'), 0: (Y, 'seen'), 2: (B, 'elimination')}


def test_elimination_needs_a_height_or_the_orange_pole():
    """遠處的橘桿也會被認成紅色：第三根沒量過高度的話，要另外看到橘桿才能用排除法。"""
    tr = Tracker()
    feed(tr, three(at(4, 2, near=False, tall=None, red=0.7)))
    assert by_place(tr)[2] == ('', '')
    tr = Tracker()
    feed(tr, [f + [at(6, 5, near=False, orange=0.9)] for f in three(at(4, 2, near=False, tall=None, red=0.7))])
    assert by_place(tr)[2] == (B, 'elimination')


def test_yellow_is_never_guessed():
    """黃色在遠處也認得：第三根一次都沒被說是黃色，就不是黃桿。"""
    tr = Tracker()
    feed(tr, [[at(3, -2, red=0.9), at(3, 0, blue=0.9), at(4, 2, near=False, blue=0.7)] for _ in range(30)])
    assert by_place(tr)[2] == ('', '')


def test_yellow_is_not_guessed_from_a_few_wrong_boxes():
    """第三根一直被說是藍色，中間錯了幾次說是黃色：還是不能用排除法說它是黃桿。"""
    tr = Tracker()
    for i in range(300):
        feed(tr, [[at(3, -2, red=0.9), at(3, 0, blue=0.9),
                   at(4, 2, near=False, **{'yellow' if i % 20 == 0 else 'blue': 0.7})]], t0=0.1 * i)
        assert by_place(tr)[2] == ('', '')


def test_no_elimination_for_a_possible_duplicate():
    """一段時間不知道船怎麼動，之後看到的第三根離紅的 2.5 m，沒跟紅的一起出現過：可能就是紅的那根。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -2, red=0.9), at(3, 0, yellow=0.9)] for _ in range(30)])
    for _ in range(50):
        t += 0.1
        tr.update(t, (0.0, 0.0), [], lost=True)
    feed(tr, [[at(3, -4.6, near=False, blue=0.7)] for _ in range(20)], t0=t)
    assert [k.label for k in tr.tracks()] == [R, Y, '']


def test_no_elimination_against_near_evidence_or_orange():
    tr = Tracker()
    feed(tr, three(at(3, 2, red=0.5, blue=0.45)))       # 近處看不出來，而且比較像紅色
    assert by_place(tr)[2] == ('', '')
    tr = Tracker()
    feed(tr, three(at(4, 2, near=False, orange=0.7)))
    assert by_place(tr)[2][0] != B


def test_same_colour_twice():
    """兩根都說是紅色：證據差不多時都不知道，差很多時算多的那根。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -1.5, red=0.9), at(3, 1.5, red=0.9)] for _ in range(14)])
    assert [(k.label, k.how) for k in tr.tracks()] == [('', 'conflict')] * 2
    feed(tr, [[at(3, -1.5, red=0.9), at(3, 1.5, near=False, red=0.9)] for _ in range(60)], t0=t)
    assert sorted(k.label for k in tr.tracks()) == ['', R]


def test_same_colour_twice_prefers_the_one_seen_close():
    """遠處的門柱常被認成黃色：在近處看清楚過的那根留著名字，遠的那根不給。"""
    tr = Tracker()
    t = feed(tr, [[ob(0, 2.0, yellow=0.9)] for _ in range(40)])
    feed(tr, [[ob(0, 2.0, yellow=0.9), ob(60, 9.0, near=False, yellow=0.5)] for _ in range(400)], t)
    near, far = tr.tracks()
    assert near.label == Y and far.label == '' and far.hint == Y and far.confirmed


def test_name_is_withheld_while_it_looks_different():
    """知道是紅色之後，近處卻一直看成藍色：先不說，看回紅色再說。遠處的藍不算（分不清）。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(60)])
    t = feed(tr, [[at(3, 0, near=False, blue=0.9)] for _ in range(20)], t0=t)
    assert only(tr).label == R
    t = feed(tr, [[at(3, 0, blue=0.9)] for _ in range(3)], t0=t)
    assert only(tr).label == '' and only(tr).hint == R
    feed(tr, [[at(3, 0, red=0.9)] for _ in range(3)], t0=t)
    assert only(tr).label == R


def test_newcomer_does_not_take_the_name_away():
    """已經知道黃桿是哪一根，旁邊又冒出一根也說是黃色：原本的留著名字，新的標 conflict。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, yellow=0.9)] for _ in range(40)])
    feed(tr, [[at(3, 0, yellow=0.9), at(3, 1.8, yellow=0.6)] for _ in range(60)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [(Y, 'seen'), ('', 'conflict')]


def test_name_is_not_given_away_while_in_doubt():
    """近處看清楚的黃桿，離開畫面前被看錯兩、三次：先不說它是黃色，但也不能把名字讓給遠處像黃色的門柱。"""
    tr = Tracker()
    t = feed(tr, [[at(2.5, 0, yellow=0.9)] for _ in range(40)])
    t = feed(tr, [[at(2.5, 0, red=0.9)] for _ in range(3)], t0=t)
    feed(tr, [[ob(60, 5.0, near=False, yellow=0.8)] for _ in range(100)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [('', ''), ('', 'conflict')]


def test_name_is_not_given_away_while_it_might_be_orange():
    """跟上面一樣，但是看錯的那一下說是橘色。"""
    tr = Tracker()
    t = feed(tr, [[at(2.5, 0, yellow=0.9)] for _ in range(17)])
    t = feed(tr, [[at(2.5, 0, orange=0.9)]], t0=t + 1.0)
    feed(tr, [[ob(60, 5.0, near=False, yellow=0.8)] for _ in range(100)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [('', ''), ('', 'conflict')]
    assert tr.tracks()[0].maybe_orange and tr.live[0].doubt >= tr.cfg.doubt


def test_name_comes_back_after_the_doubt():
    """紅桿旁邊有一根一直被認成紅色的藍桿：紅桿看錯兩幀之後看回紅色，名字還是它的。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -1.5, red=0.9)] for _ in range(20)])
    t = feed(tr, [[at(3, -1.5, red=0.9), at(3, 1.5, red=0.9)] for _ in range(60)], t0=t)
    t = feed(tr, [[at(3, -1.5, blue=0.9), at(3, 1.5, red=0.9)] for _ in range(3)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [('', ''), ('', 'conflict')]
    feed(tr, [[at(3, -1.5, red=0.9), at(3, 1.5, red=0.9)] for _ in range(60)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [(R, 'seen'), ('', 'conflict')]


def test_merging_takes_over_what_was_seen_last():
    """船被推了一下，同一根變成兩根再合起來，這段時間都看成藍色：raw 要是藍色，也不能還說它是紅色。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(50)], view=(0.0, 45.0))
    t = feed(tr, [[]] * 10, t0=t, view=(0.0, 45.0))
    merged = False
    for _ in range(40):
        t = feed(tr, [[at(3, 1.3, blue=0.9)]], t0=t, view=(0.0, 45.0))
        for k in tr.tracks():
            merged = merged or bool(k.was)
            assert k.last_t != t or k.raw == B and k.label != R
    assert merged and len(tr.live) == 1


def test_merging_looks_at_what_was_seen_last():
    """兩根黃桿併起來，後面那根最近看到的是別的顏色：近處的紅色就先不說它是黃色，遠處的分不清、不算；比較舊的也不算。"""
    for last, swap, label, raw in ((dict(red=0.9), False, '', R), (dict(red=0.9, near=False), False, Y, R),
                                   (dict(red=0.9), True, Y, Y)):
        tr = Tracker()
        t = feed(tr, [[at(3, -3, yellow=0.9), at(3, 3, yellow=0.9)] for _ in range(50)])
        t = feed(tr, [[at(3, 3, **last)] for _ in range(5)], t0=t)
        if swap:
            feed(tr, [[at(3, -3, yellow=0.9)] for _ in range(5)], t0=t)
        a, b = tr.live
        assert (a.decided, a.doubt, b.decided) == (Y, 0.0, Y)
        tr._absorb(0, 1, False)
        tr._name()
        assert (only(tr).label, only(tr).raw) == (label, raw)


def test_merging_keeps_the_owner_of_a_name():
    tr = Tracker()
    feed(tr, [[at(3, -2, red=0.9), at(3, 2, red=0.9)] for _ in range(5)])
    a, b = (k.id for k in tr.live)
    tr.owner = {R: b, Y: 99}
    tr._absorb(0, 1, False)
    assert tr.owner == {R: a, Y: 99} and tr.live[0].was == [b]


def test_poles_seen_together_are_never_merged():
    tr = Tracker()
    feed(tr, [[at(3, -0.3, red=0.9), at(3, 0.3, yellow=0.9)] for _ in range(30)])
    assert len(tr.tracks()) == 2


def test_one_frame_with_two_boxes_does_not_block_merging():
    """同一根偶爾多出一個框，之後框都跟著新的那根：只一起出現過一次，不算兩根。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, yellow=0.9)] for _ in range(30)])
    t = feed(tr, [[at(3, 0, yellow=0.9), at(3, 1.3, yellow=0.9)]], t0=t)
    feed(tr, [[at(3, 1.3, yellow=0.9)] for _ in range(30)], t0=t, view=(0.0, 45.0))
    assert only(tr).label == Y


# ---------- 顏色 ----------

def test_far_red_that_turns_blue_is_one_blue_pole():
    """三亞影片的情形：藍桿在遠處一直被認成紅色，近了才變藍色。"""
    tr = Tracker()
    t = feed(tr, [[at(5, 0, near=False, red=0.8)] for _ in range(60)])
    k = only(tr)
    assert k.confirmed and k.label == '' and k.hint == R
    for i in range(40):                                 # 往前走 2 m
        pose = (min(2.0, 0.1 * i), 0.0)
        tr.update(t + 0.1 * (i + 1), pose, [at(5, 0, pose, near=i > 20, **({'blue': 0.8} if i > 20 else {'red': 0.8}))])
    assert (only(tr).id, only(tr).label, only(tr).how) == (k.id, B, 'seen')


def test_far_yellow_counts():
    tr = Tracker()
    feed(tr, [[at(5, 0, near=False, yellow=0.8)] for _ in range(40)])
    assert only(tr).label == Y


def test_mixed_near_colours_stay_unknown():
    tr = Tracker()
    feed(tr, [[at(3, 0, **({'red': 0.8} if i % 2 else {'blue': 0.8}))] for i in range(60)])
    assert only(tr).label == ''


def test_wrong_decision_can_be_changed():
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.8)] for _ in range(600)])         # 看很久也不能變成再也改不了
    assert only(tr).label == R
    feed(tr, [[at(3, 0, blue=0.8)] for _ in range(150)], t0=t)
    assert only(tr).label == B


def test_far_blue_takes_the_yellow_name_away():
    """配錯了、其實是遠處的藍桿：叫了一陣子黃色之後要能收回來，但遠處不能說它是藍色。"""
    tr = Tracker()
    t = feed(tr, [[at(5, 0, near=False, yellow=0.8)] for _ in range(40)])
    assert only(tr).label == Y
    feed(tr, [[at(5, 0, near=False, blue=0.8)] for _ in range(60)], t0=t)
    assert only(tr).label == ''
    assert only(tr).evidence.get(Y, 0.0) < 0.1          # 證據也扣掉，不是只有先不說


def test_measured_tall_pole_stays_orange_up_close():
    """橘桿常被認成黃色。遠處量過高度就知道是橘色；走近後框被畫面切到、量不出高度，也不能變回黃色。"""
    tr = Tracker()
    t = feed(tr, [[at(4, 0, tall=True, orange=0.9)] for _ in range(50)])
    feed(tr, [[ob(0, 1.2, tall=None, yellow=0.9)] for _ in range(100)], t0=t, pose=(2.8, 0.0))
    k = only(tr)
    assert (k.label, k.maybe_orange, k.tall, k.raw) == (O, True, True, Y)


def test_orange_next_to_a_known_red_is_not_merged_into_it():
    """紅桿不在原本的位置，旁邊出現橘桿：不能併進去、繼續叫紅色。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(40)], view=(0.0, 45.0))
    t = feed(tr, [[]] * 10, t0=t, view=(0.0, 45.0))
    for _ in range(40):
        t = feed(tr, [[at(3, 1.2, tall=True, orange=0.9)]], t0=t, view=(0.0, 45.0))
        assert not any(k.label == R and k.last_t == t for k in tr.tracks())
    assert all(not k.was for k in tr.tracks()) and any(k.label == O for k in tr.tracks())


def test_name_is_dropped_as_soon_as_it_looks_tall():
    tr = Tracker()
    t = feed(tr, [[ob(0, 3.0, tall=None, yellow=0.9)] for _ in range(40)])
    assert only(tr).label == Y and only(tr).tall is None
    feed(tr, [[ob(0, 3.0, tall=True, orange=0.9)]], t0=t)
    assert only(tr).label == '' and only(tr).maybe_orange


def three(third, n=30):
    return [[at(3, -2, red=0.9), at(3, 0, yellow=0.9), third] for _ in range(n)]


def by_place(tr):
    return {round(k.y): (k.label, k.how) for k in tr.tracks()}


def test_third_colour_by_elimination():
    tr = Tracker()
    feed(tr, three(at(4, 2, near=False, red=0.7)))
    assert by_place(tr) == {-2: (R, 'seen'), 0: (Y, 'seen'), 2: (B, 'elimination')}


def test_elimination_needs_a_height_or_the_orange_pole():
    """遠處的橘桿也會被認成紅色：第三根沒量過高度的話，要另外看到橘桿才能用排除法。"""
    tr = Tracker()
    feed(tr, three(at(4, 2, near=False, tall=None, red=0.7)))
    assert by_place(tr)[2] == ('', '')
    tr = Tracker()
    feed(tr, [f + [at(6, 5, near=False, orange=0.9)] for f in three(at(4, 2, near=False, tall=None, red=0.7))])
    assert by_place(tr)[2] == (B, 'elimination')


def test_yellow_is_never_guessed():
    """黃色在遠處也認得：第三根一次都沒被說是黃色，就不是黃桿。"""
    tr = Tracker()
    feed(tr, [[at(3, -2, red=0.9), at(3, 0, blue=0.9), at(4, 2, near=False, blue=0.7)] for _ in range(30)])
    assert by_place(tr)[2] == ('', '')


def test_yellow_is_not_guessed_from_a_few_wrong_boxes():
    """第三根一直被說是藍色，中間錯了幾次說是黃色：還是不能用排除法說它是黃桿。"""
    tr = Tracker()
    for i in range(300):
        feed(tr, [[at(3, -2, red=0.9), at(3, 0, blue=0.9),
                   at(4, 2, near=False, **{'yellow' if i % 20 == 0 else 'blue': 0.7})]], t0=0.1 * i)
        assert by_place(tr)[2] == ('', '')


def test_no_elimination_for_a_possible_duplicate():
    """一段時間不知道船怎麼動，之後看到的第三根離紅的 2.5 m，沒跟紅的一起出現過：可能就是紅的那根。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -2, red=0.9), at(3, 0, yellow=0.9)] for _ in range(30)])
    for _ in range(50):
        t += 0.1
        tr.update(t, (0.0, 0.0), [], lost=True)
    feed(tr, [[at(3, -4.6, near=False, blue=0.7)] for _ in range(20)], t0=t)
    assert [k.label for k in tr.tracks()] == [R, Y, '']


def test_no_elimination_against_near_evidence_or_orange():
    tr = Tracker()
    feed(tr, three(at(3, 2, red=0.5, blue=0.45)))       # 近處看不出來，而且比較像紅色
    assert by_place(tr)[2] == ('', '')
    tr = Tracker()
    feed(tr, three(at(4, 2, near=False, orange=0.7)))
    assert by_place(tr)[2][0] != B


def test_same_colour_twice():
    """兩根都說是紅色：證據差不多時都不知道，差很多時算多的那根。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -1.5, red=0.9), at(3, 1.5, red=0.9)] for _ in range(14)])
    assert [(k.label, k.how) for k in tr.tracks()] == [('', 'conflict')] * 2
    feed(tr, [[at(3, -1.5, red=0.9), at(3, 1.5, near=False, red=0.9)] for _ in range(60)], t0=t)
    assert sorted(k.label for k in tr.tracks()) == ['', R]


def test_same_colour_twice_prefers_the_one_seen_close():
    """遠處的門柱常被認成黃色：在近處看清楚過的那根留著名字，遠的那根不給。"""
    tr = Tracker()
    t = feed(tr, [[ob(0, 2.0, yellow=0.9)] for _ in range(40)])
    feed(tr, [[ob(0, 2.0, yellow=0.9), ob(60, 9.0, near=False, yellow=0.5)] for _ in range(400)], t)
    near, far = tr.tracks()
    assert near.label == Y and far.label == '' and far.hint == Y and far.confirmed


def test_name_is_withheld_while_it_looks_different():
    """知道是紅色之後，近處卻一直看成藍色：先不說，看回紅色再說。遠處的藍不算（分不清）。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(60)])
    t = feed(tr, [[at(3, 0, near=False, blue=0.9)] for _ in range(20)], t0=t)
    assert only(tr).label == R
    t = feed(tr, [[at(3, 0, blue=0.9)] for _ in range(3)], t0=t)
    assert only(tr).label == '' and only(tr).hint == R
    feed(tr, [[at(3, 0, red=0.9)] for _ in range(3)], t0=t)
    assert only(tr).label == R


def test_newcomer_does_not_take_the_name_away():
    """已經知道黃桿是哪一根，旁邊又冒出一根也說是黃色：原本的留著名字，新的標 conflict。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, yellow=0.9)] for _ in range(40)])
    feed(tr, [[at(3, 0, yellow=0.9), at(3, 1.8, yellow=0.6)] for _ in range(60)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [(Y, 'seen'), ('', 'conflict')]


def test_name_is_not_given_away_while_in_doubt():
    """近處看清楚的黃桿，離開畫面前被看錯兩、三次：先不說它是黃色，但也不能把名字讓給遠處像黃色的門柱。"""
    tr = Tracker()
    t = feed(tr, [[at(2.5, 0, yellow=0.9)] for _ in range(40)])
    t = feed(tr, [[at(2.5, 0, red=0.9)] for _ in range(3)], t0=t)
    feed(tr, [[ob(60, 5.0, near=False, yellow=0.8)] for _ in range(100)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [('', ''), ('', 'conflict')]


def test_name_is_not_given_away_while_it_might_be_orange():
    """跟上面一樣，但是看錯的那一下說是橘色。"""
    tr = Tracker()
    t = feed(tr, [[at(2.5, 0, yellow=0.9)] for _ in range(17)])
    t = feed(tr, [[at(2.5, 0, orange=0.9)]], t0=t + 1.0)
    feed(tr, [[ob(60, 5.0, near=False, yellow=0.8)] for _ in range(100)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [('', ''), ('', 'conflict')]
    assert tr.tracks()[0].maybe_orange and tr.live[0].doubt >= tr.cfg.doubt


def test_name_comes_back_after_the_doubt():
    """紅桿旁邊有一根一直被認成紅色的藍桿：紅桿看錯兩幀之後看回紅色，名字還是它的。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -1.5, red=0.9)] for _ in range(20)])
    t = feed(tr, [[at(3, -1.5, red=0.9), at(3, 1.5, red=0.9)] for _ in range(60)], t0=t)
    t = feed(tr, [[at(3, -1.5, blue=0.9), at(3, 1.5, red=0.9)] for _ in range(3)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [('', ''), ('', 'conflict')]
    feed(tr, [[at(3, -1.5, red=0.9), at(3, 1.5, red=0.9)] for _ in range(60)], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [(R, 'seen'), ('', 'conflict')]


def test_merging_takes_over_what_was_seen_last():
    """船被推了一下，同一根變成兩根再合起來，這段時間都看成藍色：raw 要是藍色，也不能還說它是紅色。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, red=0.9)] for _ in range(50)], view=(0.0, 45.0))
    t = feed(tr, [[]] * 10, t0=t, view=(0.0, 45.0))
    merged = False
    for _ in range(40):
        t = feed(tr, [[at(3, 1.3, blue=0.9)]], t0=t, view=(0.0, 45.0))
        for k in tr.tracks():
            merged = merged or bool(k.was)
            assert k.last_t != t or k.raw == B and k.label != R
    assert merged and len(tr.live) == 1


def test_merging_keeps_the_doubt():
    """併進來的那根先看成同一種顏色，後來一直看成別的（已經先不說了）：合起來之後也還是先不說。"""
    tr = Tracker()
    t = feed(tr, [[at(4.4, 0, yellow=0.9)] for _ in range(50)])
    t = feed(tr, [[at(3, 3, yellow=0.9)] for _ in range(30)], t0=t)
    feed(tr, [[at(3, 3, red=0.9)] for _ in range(5)], t0=t)
    a, b = tr.live
    assert (a.decided, a.doubt, b.decided) == (Y, 0.0, Y) and b.doubt > tr.cfg.doubt
    tr._absorb(0, 1, False)
    tr._name()
    assert (only(tr).label, only(tr).raw) == ('', R)


def test_orange_suspect_is_flagged():
    tr = Tracker()
    feed(tr, [[at(3, 0, **({'orange': 0.8} if i % 3 == 0 else {'yellow': 0.8}))] for i in range(40)])
    assert only(tr).maybe_orange and only(tr).label == ''


def test_orange_suspect_stays_unnamed_for_a_while():
    """黃桿看成橘色一秒多，再看回黃色：橘色的證據還佔兩成以上，不能馬上又叫黃色（撞到橘桿會中止）。"""
    tr = Tracker()
    t = feed(tr, [[at(3, 0, yellow=0.9)] for _ in range(30)])
    t = feed(tr, [[at(3, 0, orange=0.9)] for _ in range(12)], t0=t)
    t = feed(tr, [[at(3, 0, yellow=0.9)] for _ in range(8)], t0=t)
    assert tr.live[0].decided == Y and tr.live[0].doubt == 0.0 and only(tr).maybe_orange and only(tr).label == ''
    feed(tr, [[at(3, 0, yellow=0.9)] for _ in range(30)], t0=t)
    assert only(tr).label == Y


def test_tall_pole_does_not_keep_the_name():
    """近處一直被認成黃色的橘桿，量到高度就知道不是黃桿：名字馬上讓給真的那根。"""
    tr = Tracker()
    t = feed(tr, [[at(3, -1.5, tall=None, yellow=0.9), at(5, 2, near=False, yellow=0.9)] for _ in range(80)])
    assert [(k.label, k.how) for k in tr.tracks()] == [(Y, 'seen'), ('', 'conflict')]
    feed(tr, [[at(3, -1.5, tall=True, yellow=0.9), at(5, 2, near=False, yellow=0.9)]], t0=t)
    assert [(k.label, k.how) for k in tr.tracks()] == [('', ''), (Y, 'seen')]


def test_result_does_not_depend_on_frame_rate():
    got = []
    for fps in (5, 15, 30):
        tr = Tracker()
        feed(tr, [[at(3, 0, red=0.8)] for _ in range(int(1.6 * fps))], dt=1 / fps)
        got.append((only(tr).label, sum(only(tr).evidence.values()), only(tr).sigma))
    assert {g[0] for g in got} == {R}
    assert max(g[1] for g in got) - min(g[1] for g in got) < 0.5
    assert max(g[2] for g in got) - min(g[2] for g in got) < 0.1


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


def test_distance_of_a_pole_at_the_side():
    """池底的角度算出來的是沿光軸的距離，畫面旁邊的桿子要再除以 cos。"""
    o, = observations(sight([pole_box(R, 3.0, right=1.4)]), 1.2, 2.0, 1.15)
    assert o.dist == pytest.approx(math.hypot(3.0, 1.4), abs=0.02)
    assert o.dist_sigma == pytest.approx(CFG.range_frac * o.dist)


def test_red_and_blue_count_only_up_close():
    """框高夠了，但算出來的距離還是太遠：紅、藍不算數。"""
    near, far = (observations(sight([pole_box(R, d)]), 1.2, 2.0, 1.15)[0] for d in (CFG.color_max_dist - 0.2, CFG.color_max_dist + 0.2))
    assert near.near and not far.near


def test_two_boxes_on_one_pole_become_one():
    a, b = pole_box(R, 4.0), pole_box(B, 4.0, right=0.01, score=0.5)
    obs = observations(sight([a, b]), 1.2, 2.0, 1.15)
    assert len(obs) == 1 and obs[0].scores == {R: 0.9, B: 0.5}
    assert obs[0].dist == pytest.approx(4.0, abs=0.05)


def test_poles_one_behind_the_other_stay_two():
    obs = observations(sight([pole_box(R, 2.6), pole_box(B, 6.0)]), 1.2, 2.0, 1.15)
    assert len(obs) == 2


def test_tall_pole_is_orange_whatever_the_label():
    obs = observations(sight([pole_box(Y, 5.0, size=1.5)]), 1.2, 2.0, 1.15)
    assert list(obs[0].scores) == [O]


def test_far_is_not_near():
    far, close = (observations(sight([pole_box(R, d)]), 1.2, 2.0, 1.15)[0] for d in (6.0, 3.0))
    assert not far.near and close.near


def test_distance_from_box_height_when_the_floor_is_unknown():
    """不知道深度：整根都在畫面裡就用框高估，比較不準。"""
    o, = observations(sight([pole_box(R, 3.0)]), math.nan, 2.0, 1.15)
    assert o.dist == pytest.approx(3.0, abs=0.2) and o.dist_sigma == pytest.approx(CFG.size_frac * o.dist)
    cut = (R, 0.9, 320, H - 100, 30, 200)                   # 下緣被切到，深度又不知道：真的估不出來
    assert math.isnan(observations(sight([cut]), math.nan, 2.0, 1.15)[0].dist)


def test_hanging_things_are_not_poles():
    """資格賽的門柱掛在水面下，常被認成黃色 flare：底在水平線以上，不是立在池底。這個框是模擬裡真的出現過的。"""
    box = (Y, 0.55, 418, 213, 4, 30)
    assert observations(sight([box]), 1.2, 2.0, 1.15) == []
    assert len(observations(sight([box]), math.nan, 2.0, 1.15)) == 1            # 深度不明就無法判斷


def test_pole_cut_off_at_the_bottom():
    """很近，框的下緣被畫面切到：距離至少有上限，0.8 m 的桿子頂端也不可能太高。"""
    o, = observations(sight([pole_box(B, 0.8)]), 1.2, 2.0, 1.15)
    assert 0.4 < o.dist < 2.2 and o.tall is None and o.near and list(o.scores) == [B]
    o, = observations(sight([pole_box(Y, 0.9, size=1.5)]), 1.2, 2.0, 1.15)      # 橘桿被認成黃色
    assert o.tall and list(o.scores) == [O]


def test_bearing_is_less_certain_when_turning():
    still, turning = (observations(sight([pole_box(R, 3.0)]), 1.2, 2.0, 1.15, rate)[0].bearing_sigma for rate in (0, 60))
    assert turning > still + 1.0


def test_height_is_reported():
    short, tall = (observations(sight([pole_box(Y, 4.0, size=h)]), 1.2, 2.0, 1.15)[0].tall for h in (0.8, 1.5))
    assert short is False and tall is True


def test_box_almost_at_the_edge_counts_as_cut_off():
    """0.8 m 遠，底在畫面外，但模型的框只畫到離邊緣 8 px：不能當作底就在那裡（會算成 1.5 m）。"""
    label, score, u, _, w, _ = pole_box(R, 0.8)
    top = pole_box(R, 0.8)[3] - pole_box(R, 0.8)[5] / 2
    o, = observations(sight([(label, score, u, (top + H - 8) / 2, w, H - 8 - top)]), 1.2, 2.0, 1.15)
    assert o.dist < 1.2 and o.tall is None


def test_other_objects_are_ignored():
    assert observations(sight([('gate', 0.9, 320, 240, 200, 100)]), 1.2, 2.0, 1.15) == []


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
        fly(log, 0.05 * i, yaw=30.0, depth=min(1.0, 0.05 * i), armed=True)
        log.on_detections(0.05 * i, FRONT.frame_id, [pole_box(p, 3.0, 1.5 * (q - 1)) for q, p in enumerate(poles)])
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
        rec = log.on_detections(0.05 * i, FRONT.frame_id, [pole_box(R, 3.0, cam=0.2)])
        if 20 < i < 26:
            assert rec['depth'] is None and rec['run'] == 2                             # 還不知道，不能用岸上的
        elif i > 27:
            assert log.vehicle.heading_at(0.05 * i - 0.05) == pytest.approx(0.0)        # 換之前拍的影像也對
            assert rec['depth'] == 0.0 and abs(rec['heading']) < 0.1 and rec['run'] == 3
    k, = rec['tracks']
    assert (k['x'], k['y']) == (pytest.approx(3.0 + CAM_FORWARD_M, abs=0.05), pytest.approx(0.0, abs=0.05))
    ids = {k['id']}
    for i in range(60, 120):                                        # 之後零點都一樣：不能又重來
        fly(log, 0.05 * i, yaw=30.0, depth=1.2, armed=True)
        hold(log, 0.05 * i, 0.2, 30.0, 1.0, 10.0)
        rec = log.on_detections(0.05 * i, FRONT.frame_id, [pole_box(R, 3.0, cam=1.2)])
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


def test_ghosts_go_away_in_the_log():
    log = ready_log()
    t = dive(log)
    for i in range(1, 140):
        fly(log, t + 0.05 * i, yaw=30.0, depth=1.0, armed=True)
        rec = log.on_detections(t + 0.05 * i, FRONT.frame_id, [])
    assert len(rec['tracks']) == 2 and all(abs(k['bearing']) > 20 for k in rec['tracks'])       # 畫面邊緣的不一定看得到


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


def test_turning_makes_new_poles_less_certain():
    got = []
    for rate in (0.0, 40.0):
        log = ready_log()
        for i in range(20):
            fly(log, 0.05 * i, yaw=rate * 0.05 * i)
        log.on_detections(0.95, FRONT.frame_id, [pole_box(R, 6.0)])
        (xx, xy), (_, yy) = (row[-2:] for row in log.tracker.p[-2:])
        got.append(xx * yy - xy * xy)                   # 誤差橢圓的面積（平方）
    assert got[1] > 1.3 * got[0]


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
    assert rec['tracks'][0]['hits'] == 30 and rec['run'] == 1
    for start, surface in ((2000.0, 0.1), (20.0, 0.3)):     # /auv_control 的目標沒變，也要從新的時間重新算「多久沒變」
        for when in (start, start + 0.5, start + 1.0):
            fly(log, when, depth=1.0, armed=True)
            hold(log, when, surface, 0.0, 0.5, 0.0)
        assert log.vehicle.surface == pytest.approx(surface)


def test_water_scales_the_focal_length():
    """內參在空氣中校正：水裡放大 1.33 倍，不修的話距離會少算。"""
    box = pole_box(R, 3.0)
    _, _, u, v, w, h = box
    seen = (R, 0.9, u, CY + (v - CY) * 1.33, w, h * 1.33)
    got = []
    for water in (1.0, 1.33):
        log = TrackLog([FRONT], OdomConfig(), water=water)
        log.on_camera_info('front', W, H, [FX, 0, CX, 0, FX, CY, 0, 0, 1])
        fly(log, 0.0)
        fly(log, 0.05, armed=True)
        fly(log, 0.10, armed=True, depth=1.2 - log.loc.cfg.cam_offset)
        got.append(log.on_detections(0.1, FRONT.frame_id, [seen])['tracks'][0]['dist'])
    assert got[0] < 2.4 and got[1] == pytest.approx(3.0, abs=0.1)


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

    def __init__(self, world, odom, seed, magn=1.0):
        super().__init__(world, FLARE_HIT)
        self.magn = magn            # 水下折射把角度放大幾倍（內參沒校正）
        self.log = TrackLog([FRONT], odom)
        self.log.on_camera_info('front', W, H, [FX, 0, CX, 0, FX, CY, 0, 0, 1])
        self.rng, self.records = random.Random(seed), []
        inner = self.perception.on_detections

        def on_detections(stamp, frame_id, dets, heading_at):
            rec = self.log.on_detections(stamp, frame_id, [self.spoil(d) for d in dets if self.rng.random() > 0.2])
            if rec:
                self.records.append(rec)
            return inner(stamp, frame_id, dets, heading_at)
        self.perception.on_detections = on_detections

    def spoil(self, d):
        label, score, u, v, w, h = d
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
    """記下每根桿子的框其實是哪一支 flare 的。"""

    def __init__(self, real):
        super().__init__()
        self.real, self.hits = real, collections.defaultdict(collections.Counter)

    def _hit(self, i, o):
        self.hits[self.live[i].id][self.real(o)] += 1
        super()._hit(i, o)


@pytest.mark.parametrize('seed,scale,magn,orange_as', [
    (1, 1.0, 1.0, O), (2, 0.8, 1.0, O), (3, 1.25, 1.0, Y), (4, 0.75, 1.0, O), (5, 0.75, 1.0, Y), (6, 1.0, 1.33, O),
    (7, 0.8, 1.33, Y), (8, 1.25, 1.33, R)])
def test_whole_flare_mission(seed, scale, magn, orange_as):
    """三支都撞完：說得出顏色的都沒說錯，沒有同一支變成兩根，最後四支都知道。
    推算的速度差 25%、水下折射（角度放大 1.33 倍）沒校正、橘桿被認成別的顏色都一樣。"""
    flares = {R: (-6.0, 0.5), Y: (-5.0, 5.0), B: (-6.0, -4.5)}
    where = {**flares, O: (-3.0, 2.5)}
    world = FlareWorld(flares, orange_xy=where[O], orange_as=orange_as, fallen_visible=True)
    h = Watched(world, OdomConfig(speed_surge=1.5 * scale, speed_sway=1.5 * scale, deadband=0.0, tau=1.5), seed, magn)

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
    said = 0
    for rec in h.records:
        known = [k for k in rec['tracks'] if k['confirmed']]
        assert len({truth[k['id']] for k in known}) == len(known), summary(rec)
        for k in known:
            if k['label']:
                said += 1
                assert k['label'] == truth[k['id']], summary(rec)
    assert said > 500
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
    assert records[-1]['tracks'] == [] and '第 2 段（3 秒，53 幀），最後承認的桿子：\n    ' in said.out      # 只看解鎖著的時候
    assert 'yellow_flare' in said.out and 'gone_0.mcap' in said.err and '有 1 則訊息' in said.err
    meta.unlink()                                       # 沒正常收尾的錄影也讀得到
    track_log.main(['--bag', str(tmp_path / 'bag'), '--out', str(out)])
    assert len(out.read_text(encoding='utf-8').splitlines()) == 200


def test_wrong_option_is_an_error():
    pytest.importorskip('rclpy')
    from orca_mission import track_log
    with pytest.raises(SystemExit):
        track_log.main(['--bga', 'x'])
