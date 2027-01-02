"""AlignTo（時間窗內的幀數＋方位中位數）、ApproachFlare（跟丟要重新看到才衝）、ChaseFlare（不估距離）的單元測試。

用假的 Snapshot：每 0.1 s 一個 tick（偵測約 10 幀/秒，跟模擬的前視相機差不多），
每個 tick 給這一幀看到的東西（或沒看到）。
"""
import math
from types import SimpleNamespace

import pytest

from orca_mission.tasks import Status
from orca_mission.tasks.flare import ApproachFlare, ChaseFlare
from orca_mission.tasks.gate import AlignTo
from orca_mission.vehicle import Command

DT = 0.1
DEPTH = 1.0                  # 撞柱的深度讀數；相機實際 1.2 m（cam_offset 0.2），池深 2 m


class FakeSnap:
    def __init__(self, now, found, heading=0.0, depth=DEPTH, pose=(0.0, 0.0)):
        self.pose = pose
        self.now, self.heading, self.depth, self.found = now, heading, depth, found

    def sightings(self, labels, camera=None, max_age=0.5, min_score=0.0):
        labels = [labels] if isinstance(labels, str) else labels
        return [s for s in self.found if s.label in labels and (camera is None or s.camera == camera)
                and self.now - s.t <= max_age and s.score >= min_score]

    def best(self, labels, camera=None, max_age=0.5, min_score=0.0):
        found = self.sightings(labels, camera, max_age, min_score)
        return found[0] if found else None


def sighting(t, frame, label='red_flare', bearing=0.0, heading=0.0, score=0.6, dist=None, height=0.3, clip=False):
    """dist：flare（高 0.8 m、立在池底）的水平距離，給框的上下緣仰角；None 是不給（估不出距離）。"""
    below = 2.0 - (DEPTH + 0.2)
    elev_bottom = -math.degrees(math.atan2(below, dist)) if dist else math.nan
    return SimpleNamespace(label=label, score=score, camera='front', t=t, frame=frame, bearing=bearing,
                           heading=heading, abs_bearing=heading + bearing, offset_x=0.0, height=height,
                           elev_bottom=elev_bottom, elev_top=0.0 if dist else math.nan,
                           clipped=clip, clip_bottom=clip, clip_top=False)


def approach(**kw):
    """池深這幾個值平常由 TaskRunner.start() 從 config/orca.yaml 填，這裡不經 TaskRunner，自己給。"""
    return ApproachFlare(floor=2.0, cam_offset=0.2, **kw)


def run(task, frames, seconds, speed=0.0):
    """frames(i, t) → 這一幀看到的 sighting 或 None。speed：推算的位置往前走多快。
    回傳 (結束時間或 None, 每個 tick 的指令)。"""
    task.start(FakeSnap(0.0, []), Command(0.0, 0.0, DEPTH, 0.0))
    cmds = []
    shown = []
    for i in range(int(seconds / DT)):
        t = round(i * DT, 6)
        s = frames(i, t)
        if s is not None:
            shown = [s]
        cmds.append(task.tick(FakeSnap(t, shown, pose=(speed * t, 0.0))))
        if task.status != Status.RUNNING:
            return t, cmds
    return None, cmds


# ---------- AlignTo ----------

def test_align_tolerates_flickering_detection():
    """2026-12-10 模擬：每 3 幀只看到 1 幀、方位在 ±3° 內。舊的「連續 1.5 s」每掉一幀就重算、
    40 秒都沒對準；現在 1.5 s 內有 5 幀、中位數在 tol 內就算對準。"""
    task = AlignTo(labels=['red_flare'], tol=3.0)
    done, _ = run(task, lambda i, t: sighting(t, i, bearing=-2.6) if i % 3 == 0 else None, 45)
    assert task.status == Status.SUCCEEDED, task.feedback
    assert done < 3.0 and '對準' in task.message and '照樣往前' not in task.message


def test_align_ignores_one_or_two_stray_frames():
    """只有一兩幀（誤判）：不算對準；之後都沒看到，find_timeout 後失敗。"""
    task = AlignTo(labels=['red_flare'], tol=3.0, find_timeout=5.0)
    done, _ = run(task, lambda i, t: sighting(t, i, bearing=0.5) if i in (3, 4) else None, 20)
    assert task.status == Status.FAILED and done > 5.0


def test_align_needs_median_within_tol():
    """幀數夠，但大部分的方位在 tol 外（只有少數幾幀剛好在中央）：不算對準。"""
    task = AlignTo(labels=['red_flare'], tol=3.0, give_up_s=100.0)
    # 目標一直在右邊 8°（船轉不過去，例如飛控卡住）；每 4 幀有 1 幀方位 0
    done, cmds = run(task, lambda i, t: sighting(t, i, bearing=0.0 if i % 4 == 0 else 8.0), 10)
    assert done is None and task.status == Status.RUNNING
    assert cmds[-1].target_yaw > 0                     # 還在往右轉


def test_align_give_up_succeeds_only_if_recently_seen():
    """give_up_s 到了：最近 stable_s 秒內有看到就照樣往前；沒有就失敗。"""
    task = AlignTo(labels=['red_flare'], tol=3.0, give_up_s=5.0)
    run(task, lambda i, t: sighting(t, i, bearing=10.0), 10)
    assert task.status == Status.SUCCEEDED and '照樣往前' in task.message
    task = AlignTo(labels=['red_flare'], tol=3.0, give_up_s=5.0, find_timeout=20.0)
    run(task, lambda i, t: sighting(t, i, bearing=10.0) if t < 2.0 else None, 10)
    assert task.status == Status.FAILED


def test_align_pushes_past_yaw_deadzone():
    """方位超過 tol 時目標航向至少領先 yaw_step_min，避免飛控掉進 T200 死區；進 tol 後不加領先角。"""
    task = AlignTo(labels=['blue_drum'], tol=3.0, yaw_gain=0.8, yaw_step_min=3.5)
    _, cmds = run(task, lambda i, t: sighting(t, i, label='blue_drum', bearing=-3.1), 0.3)
    assert cmds[-1].target_yaw <= -3.5

    task_in = AlignTo(labels=['blue_drum'], tol=3.0, yaw_gain=0.8, yaw_step_min=3.5)
    _, cmds_in = run(task_in, lambda i, t: sighting(t, i, label='blue_drum', bearing=-1.0), 0.3)
    assert abs(cmds_in[-1].target_yaw) < task_in.p.yaw_step_min
    assert cmds_in[-1].target_yaw == pytest.approx(-0.8)


# ---------- ApproachFlare ----------

def test_approach_lost_near_does_not_ram():
    """估到約 2.3 m 之後跟丟：以前直接當作夠近、衝出去；現在停下來等，等不到就失敗（行為樹再找一次）。"""
    task = approach(labels=['red_flare'], near_dist=2.0, lost_timeout=5.0)
    done, cmds = run(task, lambda i, t: sighting(t, i, dist=3.0 - 0.05 * i) if i < 14 else None, 20)
    assert task.status == Status.FAILED and '不衝' in task.message
    lost = cmds[30:]                                   # 最後一幀 1.3 s，max_age 0.5 s → 1.8 s 起跟丟，lost_grace_s 1 s 之後停
    assert lost and all(c.surge == 0.0 and c.sway == 0.0 for c in lost)
    assert done > 1.3 + 5.0


def test_approach_rams_only_after_seeing_it_again():
    """跟丟、停下來，重新看到而且估的距離 ≤ near_dist 持續 near_s 才成功；重新看到後 surge 從 0 再 ramp。"""
    task = approach(labels=['red_flare'], near_dist=2.0, lost_timeout=5.0)

    def frames(i, t):
        if i < 10:
            return sighting(t, i, dist=2.6)            # 還遠：往前
        if i < 30:
            return None                                # 跟丟 2 s
        return sighting(t, i, dist=1.9)                # 重新看到、夠近
    done, cmds = run(task, frames, 20)
    assert task.status == Status.SUCCEEDED and '夠近了' in task.message
    assert 3.0 + task.p.near_s - 1e-6 <= done < 4.0
    # 最後一幀 0.9 s，max_age 0.5 s 內還算看得到（最後一次 1.4 s）；之後 lost_grace_s 1 秒內照原來的 surge 往前，之後停著
    assert all(c.surge == cmds[14].surge > 0 for c in cmds[15:24])
    assert all(c.surge == 0.0 for c in cmds[26:30])
    assert cmds[30].surge < task.p.surge               # 重新看到：從 0 再 ramp，不是直接全速


def test_approach_single_near_frame_is_not_enough():
    """只有一幀估得很近（誤判），下一幀又在 2.6 m：不成功。"""
    task = approach(labels=['red_flare'], near_dist=2.0)
    done, _ = run(task, lambda i, t: sighting(t, i, dist=1.5 if i == 20 else 2.6), 4)
    assert done is None and task.status == Status.RUNNING


def test_approach_brief_dropouts_keep_moving():
    """2026-12-10 模擬 seed 8：2～3 m 時偵測時有時無，每掉一幀就停、surge 重新 ramp，surge 卡在死區不動。
    現在掉幀不到 lost_grace_s：照原來的 surge 往前、不重新 ramp，surge 照樣加到全速。"""
    task = approach(labels=['red_flare'], near_dist=2.0)
    # 看到 3 幀、斷 0.8 s（max_age 0.5 s → 跟丟約 0.3 s），一直重複；距離維持 2.6 m（還不夠近）
    done, cmds = run(task, lambda i, t: sighting(t, i, dist=2.6) if i % 11 < 3 else None, 8)
    assert done is None and task.status == Status.RUNNING
    assert all(c.surge > 0 for c in cmds[1:])
    assert max(c.surge for c in cmds) == task.p.surge


# until_lost：接近到看不見

def test_until_lost_goes_past_near_dist_then_succeeds_when_unseen():
    """估到 near_dist 以內還看得到：繼續往前；連續 lost_grace_s 秒看不見才成功，這段時間照樣往前
    （最後一筆是結束，推力一律歸 0）。"""
    task = approach(labels=['red_flare'], near_dist=2.5, until_lost=True)
    done, cmds = run(task, lambda i, t: sighting(t, i, dist=3.0 - 0.05 * i) if i <= 40 else None, 20)
    assert task.status == Status.SUCCEEDED and '看不見了' in task.message, task.message
    # 最後一幀 4.0 s（估約 1 m），max_age 0.5 s 內還算看得到，再過 lost_grace_s 1 s
    assert done == pytest.approx(5.5, abs=0.21)
    assert all(c.surge > 0 for c in cmds[1:-1])


def test_until_lost_does_not_ram_when_lost_far_away():
    """還在 4 m 就看不見（偵測不穩）：不是太近，停下來等，等不到就失敗、不衝。"""
    task = approach(labels=['red_flare'], until_lost=True, lost_near_dist=3.0, lost_timeout=5.0)
    _, cmds = run(task, lambda i, t: sighting(t, i, dist=4.0) if i < 14 else None, 20)
    assert task.status == Status.FAILED and '不衝' in task.message
    assert cmds[-1].surge == 0.0


def near_sighting(t, i, bearing):
    s = sighting(t, i, bearing=bearing)
    s.clip_bottom = s.clipped = True
    return s


def test_until_lost_goes_straight_within_straight_dist():
    """2.0 m 之後下半截出畫面、估不出距離：照樣平移對齊，推算再走 0.5 m（離柱子 1.5 m）才不管方位差、直直往前。
    2026-12-30 模擬：很近時方位差從 1° 跳到 +9°、-21°，sway 衝到上限、surge 停掉。"""
    task = approach(labels=['red_flare'], until_lost=True, straight_dist=1.5)

    def frames(i, t):
        if i <= 25:                                    # 2.5 s 時離 2.0 m，之後估不出來
            return sighting(t, i, bearing=4.0, dist=2.5 - 0.02 * i)
        return near_sighting(t, i, 4.0 if i < 60 else -21.0) if i < 70 else None
    _, cmds = run(task, frames, 20, speed=0.2)         # 5.0 s 時推算離 1.5 m，再過 near_s 0.3 s
    assert task.status == Status.SUCCEEDED, task.message
    assert all(c.sway > 0 for c in cmds[:50])
    assert all(c.sway == 0.0 and c.surge == task.p.surge for c in cmds[55:-1])
    assert {c.target_yaw for c in cmds} == {0.0}


def test_until_lost_goes_straight_when_distance_was_never_known():
    """一直估不出距離：下半截出畫面就直直往前。"""
    task = approach(labels=['red_flare'], until_lost=True)
    _, cmds = run(task, lambda i, t: near_sighting(t, i, 4.0), 2)
    assert cmds[0].sway > 0 and all(c.sway == 0.0 for c in cmds[4:])


def test_until_lost_one_clipped_frame_is_not_enough():
    """只有一幀的框碰到畫面下緣（誤判）：照樣平移對齊。"""
    task = approach(labels=['red_flare'], until_lost=True)
    _, cmds = run(task, lambda i, t: near_sighting(t, i, 4.0) if i == 5 else sighting(t, i, bearing=4.0, dist=3.0), 2)
    assert all(c.sway > 0 for c in cmds)


def test_until_lost_clipped_bottom_counts_as_near():
    """估不出距離（下半截出畫面）之後看不見：也是太近。"""
    def frames(i, t):
        s = sighting(t, i)
        s.clip_bottom = s.clipped = True
        return s if i < 20 else None
    task = approach(labels=['red_flare'], until_lost=True)
    run(task, frames, 20)
    assert task.status == Status.SUCCEEDED, task.message


# ---------- 鎖定之後放寬門檻（base.tracked） ----------

def test_align_track_accepts_low_score_near_locked_bearing():
    """分數 0.45（< min_score 0.5）：沒放寬時看不到、find_timeout 後失敗；放寬到 0.4 時，
    在鎖定方位（開始時的目標航向 0°）± 5° 內就收，照樣對準。"""
    frames = lambda i, t: sighting(t, i, bearing=1.0, score=0.45)  # noqa: E731
    task = AlignTo(labels=['red_flare'], find_timeout=5.0)
    run(task, frames, 10)
    assert task.status == Status.FAILED
    task = AlignTo(labels=['red_flare'], track_min_score=0.4, track_gate=5.0)
    done, _ = run(task, frames, 10)
    assert task.status == Status.SUCCEEDED and done < 2.0


def test_track_ignores_low_score_off_bearing():
    """低分的框在鎖定方位 ± track_gate 外（畫面別處的誤判）：不收；高分的照收。"""
    task = AlignTo(labels=['red_flare'], track_min_score=0.4, track_gate=5.0, find_timeout=5.0)
    run(task, lambda i, t: sighting(t, i, bearing=20.0, score=0.45), 10)
    assert task.status == Status.FAILED
    task = approach(labels=['red_flare'], track_min_score=0.4, track_gate=5.0, find_timeout=5.0)
    run(task, lambda i, t: sighting(t, i, bearing=15.0, score=0.45, dist=4.0), 10)
    assert task.status == Status.FAILED and '沒看到' in task.message
    task = approach(labels=['red_flare'], track_min_score=0.4, track_gate=5.0)
    done, cmds = run(task, lambda i, t: sighting(t, i, bearing=2.0, score=0.45, dist=4.0), 3)
    assert done is None and task.status == Status.RUNNING and cmds[-1].surge > 0


def test_track_skip_keeps_strict_threshold():
    """track_skip 裡的 label 不放寬。"""
    frames = lambda i, t: sighting(t, i, label='yellow_flare', bearing=1.0, score=0.45)  # noqa: E731
    task = AlignTo(labels=['yellow_flare'], track_min_score=0.4, track_skip=['yellow_flare'], find_timeout=5.0)
    run(task, frames, 10)
    assert task.status == Status.FAILED
    task = AlignTo(labels=['yellow_flare'], track_min_score=0.4, track_skip=['red_flare'])
    run(task, frames, 10)
    assert task.status == Status.SUCCEEDED


# ---------- ChaseFlare：轉 yaw 把柱子放在畫面中間、不估距離（flare_single、flare_hit） ----------

def chaser(**kw):
    return ChaseFlare(labels=['red_flare', 'yellow_flare', 'orange_flare'], **kw)


def test_chase_turns_to_the_pole_bearing_while_moving():
    """目標航向 = 柱子的絕對方位；偏 25° 也照樣往前，不平移。估不出距離（dist 沒給）也一樣。"""
    task = chaser()
    _, cmds = run(task, lambda i, t: sighting(t, i, bearing=25.0), 4)
    assert task.status == Status.RUNNING
    assert all(c.target_yaw == 25.0 and c.sway == 0.0 for c in cmds)
    assert all(c.surge > 0 for c in cmds[1:]) and cmds[-1].surge == task.p.surge


def test_chase_keeps_going_after_s_then_succeeds():
    """貼近（底部出了畫面）後看不見：照最後的航向、同樣的推力往前，從最後一幀算起 after_s 秒才結束。"""
    task = chaser(after_s=3.0)
    done, cmds = run(task, lambda i, t: sighting(t, i, bearing=5.0, clip=True) if i <= 30 else None, 20)
    assert task.status == Status.SUCCEEDED, task.message
    assert done == pytest.approx(6.0, abs=0.21)
    assert all(c.surge == task.p.surge and c.target_yaw == 5.0 for c in cmds[25:-1])


def test_chase_resumes_when_seen_again():
    """斷 2 秒又看到：繼續對準，after_s 重新算，中間推力沒有掉。"""
    task = chaser(after_s=3.0)

    def frames(i, t):
        if i <= 30:
            return sighting(t, i, bearing=5.0)
        return sighting(t, i, bearing=-8.0, clip=True) if 50 <= i <= 60 else None
    done, cmds = run(task, frames, 20)
    assert task.status == Status.SUCCEEDED and done == pytest.approx(9.0, abs=0.21)
    assert cmds[-2].target_yaw == -8.0 and all(c.surge == task.p.surge for c in cmds[25:-1])


def chase_turning(task, frames, seconds):
    """同 run，但船頭每個 tick 直接轉到目標航向。frames(t, heading) → 這一幀看到的列表。回傳 [(t, 指令)]。"""
    task.start(FakeSnap(0.0, []), Command(0.0, 0.0, DEPTH, 0.0))
    heading, out = 0.0, []
    for i in range(int(seconds / DT)):
        t = round(i * DT, 6)
        cmd = task.tick(FakeSnap(t, frames(i, t, heading), heading=heading))
        heading = cmd.target_yaw
        out.append((t, cmd))
        if task.status != Status.RUNNING:
            break
    return out


def test_chase_never_seen_looks_all_around_then_fails():
    """一直沒看到：不往前，rescan_s 秒後轉一圈找，轉完都沒有才失敗。"""
    task = chaser(rescan_s=5.0)
    out = chase_turning(task, lambda i, t, h: [], 60)
    assert task.status == Status.FAILED and all(c.surge == 0.0 for _, c in out)
    assert all(c.target_yaw == 0.0 for t, c in out if t <= 5.0)
    assert len({c.target_yaw for _, c in out}) == 8        # 45 度一步，整圈都看過


def test_chase_looks_around_and_hits_what_it_finds():
    """一開始的方向沒有柱子，柱子其實在右邊 90 度：自己轉過去找到、接著往前；找到之前不往前。"""
    def frames(i, t, heading):
        off = (90.0 - heading + 180.0) % 360.0 - 180.0
        return [sighting(t, i, 'yellow_flare', bearing=off, heading=heading, clip=t > 20)] if abs(off) < 25 and t < 25 else []
    task = chaser(rescan_s=5.0, after_s=3.0)
    out = chase_turning(task, frames, 60)
    assert task.status == Status.SUCCEEDED, task.message
    assert task.outputs == {'flare_target': ['yellow_flare']}
    moving = [(t, c) for t, c in out if c.surge > 0]
    assert moving and moving[0][0] > 5.0 and all(c.target_yaw == pytest.approx(90.0) for _, c in moving)


def test_chase_lost_far_away_is_not_a_hit():
    """整支柱子都還在畫面裡就看不見（還很遠）：往前 rescan_s 秒、不算撞過，停下來轉一圈找，都沒有就失敗。"""
    task = chaser(rescan_s=5.0, after_s=3.0)
    out = chase_turning(task, lambda i, t, h: [sighting(t, i, heading=h)] if i <= 30 else [], 80)
    assert task.status == Status.FAILED, task.message
    assert all(c.surge > 0 for t, c in out if 0.5 < t < 7.9)            # 偵測斷一下不停
    assert all(c.surge == 0.0 for t, c in out if t > 8.2)               # 最後一幀 3.0 s + 5 s
    assert len({c.target_yaw for t, c in out if t > 8.2}) == 8


def test_chase_lost_far_away_then_found_and_hit():
    """很遠跟丟、重新找到之後接著撞：貼近才看不見，成功。"""
    def frames(i, t, h):
        return [sighting(t, i, heading=h, clip=t > 18)] if (t <= 3 or 9 <= t < 20) and h == 0 else []
    task = chaser(rescan_s=5.0, after_s=3.0)
    out = chase_turning(task, frames, 80)
    assert task.status == Status.SUCCEEDED and out[-1][0] == pytest.approx(23.0, abs=0.3), task.message


def test_chase_pole_wobbling_at_contact_still_counts_as_near():
    """撞到時柱子在晃：消失前最後幾幀底部又入鏡，還是算貼近。"""
    task = chaser(after_s=3.0, near_s=1.0)
    run(task, lambda i, t: sighting(t, i, clip=i <= 25) if i <= 30 else None, 20)
    assert task.status == Status.SUCCEEDED, task.message


def test_chase_ignores_single_frames_while_looking_around():
    """重新找的時候只閃過一幀（誤判）：不往前。"""
    task = chaser(rescan_s=2.0)
    out = chase_turning(task, lambda i, t, h: [sighting(t, i, heading=h)] if i == 40 else [], 60)
    assert task.status == Status.FAILED and all(c.surge == 0.0 for _, c in out)


def test_chase_stays_on_the_same_pole():
    """畫面裡有兩支：跟離目標航向近的，不管顏色和分數；跟的那支不見之後，也不轉去追遠處的另一支。"""
    task = chaser(after_s=3.0)
    task.start(FakeSnap(0.0, []), Command(0.0, 0.0, DEPTH, 0.0))
    cmds = []
    for i in range(100):
        t = round(i * DT, 6)
        found = [sighting(t, i, 'red_flare', bearing=30.0, score=0.9)]
        if i <= 30:
            found.append(sighting(t, i, 'orange_flare', bearing=4.0, score=0.6, clip=True))
        cmds.append(task.tick(FakeSnap(t, found)))
        if task.status != Status.RUNNING:
            break
    assert task.status == Status.SUCCEEDED and t == pytest.approx(6.0, abs=0.21)
    assert all(c.target_yaw == 4.0 for c in cmds)


def test_chase_track_skip_keeps_strict_threshold():
    """track_skip 裡的 label，分數低於 min_score 就不收，方位再近也一樣；其他的在 track_gate 內照收。"""
    for skip, moves in ([], True), (['red_flare'], False):
        task = chaser(track_min_score=0.4, track_skip=skip)
        _, cmds = run(task, lambda i, t: sighting(t, i, bearing=1.0, score=0.45), 3)
        assert (cmds[-1].surge > 0) == moves, skip
