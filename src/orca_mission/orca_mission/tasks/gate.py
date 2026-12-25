"""過門用的執行器：轉向對準（AlignTo）、平移對準（CenterGate）、接近（ApproachGate）。

ApproachGate 不看門框多寬：一直往前走到完全看不到門才結束（門框寬度到某個比例就盲走的做法，
在水下畫面裡門框邊緣常被散射吃掉，寬度不可靠）。
行為樹：
  trees/gate_pass.yaml：不轉向，航向從解鎖起就鎖住，對準只用 sway
    Dive → CenterGate → ApproachGate → Cruise（盲走過門）→ Hold（停）
    → TurnTo 180°（U-turn）→ Cruise（不看門、往回直走，二次過門）→ Finish（上浮）
  trees/gate_pass_yaw.yaml：先轉向對準門，AlignTo 結束時把當下的航向鎖住，之後一樣
    Dive → AlignTo → CenterGate → ApproachGate → Cruise → Hold → TurnTo 180° → Cruise → Finish
"""
import dataclasses
import math
import statistics

from ..vehicle import Command, clamp, wrap
from .base import Task, _labels, finite_or, tracked


class AlignTo(Task):
    """原地轉 yaw，讓目標中心落在畫面水平中央。

    每一筆新的偵測：目標航向 = 拍攝當下的航向 + yaw_gain × 方位角（最多 yaw_step_max 度）。
    方位超過 tol 且 yaw_step_min > 0 時至少領先 yaw_step_min 度：小角度誤差讓飛控輸出的 PWM
    落在 T200 ±28 µs 死區裡轉不動（2026-12-11 drop_rfdetr 模擬：yaw_gain 0.5 在剩 -3.1° 時
    只給飛控 -1.55°，PWM 落在 ±17 µs 死區卡了約 10 秒）。
    對準的判斷看「最近 stable_s 秒內看到的幀」，不要求連續：至少 min_frames 幀，而且這些幀的方位
    （絕對方位減掉現在的航向；拍攝當下的航向不知道時用畫面上的方位角）的中位數在 ± tol 內，
    就把目前的航向鎖成目標航向後結束。偶爾掉幾幀不會重新計時；只有一兩幀的誤判也不會被當成對準。
    2026-12-10 模擬：紅 flare 在約 2.6 m 時分數 0.52～0.61 在門檻邊上、時有時無，方位一直在 ±3° 內，
    舊的「連續 stable_s 秒」每掉一幀就重算，40 秒都沒對準、整支跳過。
    find_timeout 秒都沒看到：失敗（不會自己轉頭找）。
    give_up_s 秒還沒對準：最近 stable_s 秒內有看到就照樣算成功（往下走），沒有就失敗。
    track_min_score ≥ 0：開始時的目標航向（前一步 Search 掃到的方位）就是鎖定的方位，分數在
    track_min_score～min_score 之間的框，只收目前目標航向 ± track_gate 度內的（base.tracked）。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['gate', 'qualification_gate'])
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5            # 偵測超過這麼久就當作現在沒看到
        yaw_gain: float = 0.8
        yaw_step_min: float = 3.5       # 還沒進 tol 時目標航向至少領先這麼多度，避免掉進 T200 ±28 µs 死區（0 = 不設）
        yaw_step_max: float = 15.0
        tol: float = 3.0
        stable_s: float = 1.5           # 看最近這麼久的幀
        min_frames: int = 4             # 其中至少幾幀（模擬的前視偵測約 10 幀/秒；Jetson 兩台相機共用偵測，會更少）
        track_min_score: float = -1.0   # 鎖定方位附近放寬到這個分數；< 0 不放寬
        track_gate: float = 5.0         # 放寬的範圍：目前目標航向 ± 這個 [deg]
        track_skip: list = dataclasses.field(default_factory=list)   # 這些 label 不放寬
        find_timeout: float = 20.0
        give_up_s: float = 40.0

    def on_start(self, snap):
        self.target = self.hold.target_yaw
        self.last_frame = None
        self.seen_t = snap.now
        self.recent = []                # (拍攝時間, 絕對方位, 畫面上的方位角)

    def rel(self, abs_bearing, bearing, heading):
        if math.isfinite(abs_bearing) and math.isfinite(heading):
            return wrap(abs_bearing - heading)
        return bearing

    def step(self, snap):
        p = self.p
        s = tracked(snap, _labels(p.labels), p.camera, p.max_age, p.min_score, p.track_min_score, p.track_gate,
                    self.target, skip=_labels(p.track_skip))
        timed_out = self.elapsed(snap) > p.give_up_s
        if s is not None:
            self.seen_t = snap.now
            # 每筆偵測只用一次：同一筆配上更新後的航向重算，目標會越推越遠
            if s.frame != self.last_frame:
                self.last_frame = s.frame
                base = finite_or(s.heading, snap.heading)
                step = clamp(p.yaw_gain * s.bearing, p.yaw_step_max)
                if abs(s.bearing) > p.tol and p.yaw_step_min > 0:
                    step = math.copysign(min(max(abs(step), p.yaw_step_min), p.yaw_step_max), s.bearing)
                if math.isfinite(base):         # 遙測斷了一下、航向不明：目標留在原來的
                    self.target = wrap(base + step)
                self.recent.append((s.t, s.abs_bearing, s.bearing))
        self.recent = [r for r in self.recent if snap.now - r[0] <= p.stable_s]
        hold = Command(0.0, 0.0, self.hold.target_depth, self.target)
        if not self.recent:
            self.feedback = f'找 {"/".join(_labels(p.labels))}（{snap.now - self.seen_t:.1f} s 沒看到）'
            if timed_out or snap.now - self.seen_t > p.find_timeout:
                return self.fail('沒看到目標')
            return hold
        rels = [self.rel(a, b, snap.heading) for _, a, b in self.recent]
        med = statistics.median(rels)
        n = len(rels)
        self.feedback = (f'方位中位數 {med:+.1f}°（{p.stable_s:g} s 內 {n} 幀，要 {p.min_frames}）'
                         + (f'，現在 {s.label} {s.bearing:+.1f}°（{s.score:.2f}）' if s else '，現在沒看到'))
        aligned = n >= p.min_frames and abs(med) <= p.tol
        if aligned or timed_out:
            # 剛好在遙測中斷時對準：鎖在正在轉過去的目標，不能鎖成 NaN（之後的執行器都從它開始）
            lock = Command(0.0, 0.0, self.hold.target_depth, finite_or(snap.heading, self.target))
            if aligned:
                return self.succeed(f'對準（{p.stable_s:g} s 內 {n} 幀、方位中位數 {med:+.1f}°），'
                                    f'鎖航向 {lock.target_yaw:+.1f}°', lock)
            return self.succeed(f'{p.give_up_s:.0f} 秒內沒對準（{p.stable_s:g} s 內 {n} 幀、方位中位數 {med:+.1f}°），'
                                '照樣往前', lock)
        return hold


class CenterGate(Task):
    """航向鎖住不動，只用 sway 左右平移，讓門的中心落在船頭正前方。

    對準的判斷用「門中心離畫面中央幾個門寬」：lateral = offset_x / (2 × 門框寬)。
    這個比例等於「船偏離門中線的距離 / 門寬」，跟距離、相機內參都無關
    （例：門寬 1.5 m、tol 0.1 → 船偏離門中線 ±15 cm 以內）。
    |lateral| ≤ tol 持續 stable_s 秒算對準，成功（下一步 ApproachGate 開始往前）。
    還沒對準時 sway 至少 sway_min：偏離只比門檻大一點時，sway_gain × offset_x 太小（例如 0.03），
    推進器推不動船，會一直卡到 give_up_s（模擬實測：偏離 +0.13 門寬、sway 0.03，卡滿 40 秒）。
    find_timeout 秒都沒看到：失敗。
    give_up_s 秒還沒對準：看得到就照樣算成功（往前時 ApproachGate 會繼續用 sway 修），看不到就失敗。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['gate', 'qualification_gate'])
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        sway_gain: float = 0.8          # sway = sway_gain × offset_x（跟 ApproachGate 相同）
        sway_max: float = 0.3
        sway_min: float = 0.08          # 還沒對準時 sway 至少這麼大（推得動船的最小推力）
        tol: float = 0.1                # 對準門檻：|偏離| ≤ 門寬 × tol
        stable_s: float = 1.5
        find_timeout: float = 20.0
        give_up_s: float = 40.0

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        self.seen_t = snap.now

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        s = snap.best(_labels(p.labels), p.camera, p.max_age, p.min_score)
        timed_out = self.elapsed(snap) > p.give_up_s
        if s is None:
            self.held(False, snap.now, 0)
            self.feedback = f'找 {"/".join(_labels(p.labels))}（{snap.now - self.seen_t:.1f} s 沒看到）'
            if timed_out or snap.now - self.seen_t > p.find_timeout:
                return self.fail('沒看到目標')
            return stop                                     # 看不到就停住，不亂平移
        self.seen_t = snap.now
        lateral = s.offset_x / (2.0 * s.width) if s.width > 0 else math.inf
        self.feedback = f'{s.label} 偏離 {lateral:+.2f} 門寬（offset {s.offset_x:+.2f} 寬 {s.width:.2f}）'
        if self.held(abs(lateral) <= p.tol, snap.now, p.stable_s):
            return self.succeed(f'對準，偏離 {lateral:+.2f} 門寬', stop)
        if timed_out:
            return self.succeed(f'{p.give_up_s:.0f} 秒內沒對準（偏離 {lateral:+.2f} 門寬），照樣往前', stop)
        sway = 0.0
        if abs(lateral) > p.tol:
            sway = math.copysign(max(p.sway_min, abs(clamp(p.sway_gain * s.offset_x, p.sway_max))), s.offset_x)
        return Command(0.0, sway, depth, self.yaw)


class ApproachGate(Task):
    """鎖住目前的目標航向往前走，門的左右偏移只用 sway 修正，一直走到完全看不到門。

    門框再寬都不停，看得到就繼續接近。沒有偵測持續 lost_s 秒才算完全看不到（這段時間照樣直走，
    偵測偶爾掉幾幀不算）：
      這一段看過的門框最寬 ≥ lost_near_width：門太近、超出視野，成功（接下來盲走）。
        用「看過最寬」而不是最後一筆，因為最後幾幀可能只框到門的一部分，框反而變窄。
      否則（門還很遠就看不到，多半是偵測不穩）：停下來等，reacquire_s 秒還沒看到就失敗。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['gate', 'qualification_gate'])
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        surge: float = 0.2
        sway_gain: float = 0.8
        sway_max: float = 0.3
        sway_deadband: float = 0.03
        forward_offset_max: float = 0.25
        lost_s: float = 1.0             # 這麼久沒有偵測才算完全看不到門
        lost_near_width: float = 0.4    # 看過的門框最寬到這個：看不到是因為太近（成功）；否則當作偵測不穩
        reacquire_s: float = 5.0

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        self.seen_t = snap.now
        self.seen_width = 0.0           # 最後一筆的門框寬（只給 log 看）
        self.max_width = 0.0            # 這一段看過最寬的門框

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        ahead = Command(p.surge, 0.0, depth, self.yaw)
        s = snap.best(_labels(p.labels), p.camera, p.max_age, p.min_score)
        if s is None:
            lost = snap.now - self.seen_t
            widths = f'最後門框寬 {self.seen_width:.2f}、最寬 {self.max_width:.2f}'
            self.feedback = f'看不到門 {lost:.1f} s（{widths}）'
            if lost < p.lost_s:                 # 偵測偶爾掉幾幀：直走，不平移
                return ahead
            if self.max_width >= p.lost_near_width:
                return self.succeed(f'近距離完全看不到門（{widths}）', ahead)
            if lost > p.lost_s + p.reacquire_s:
                return self.fail(f'遠距離跟丟（{widths}）', stop)
            return stop                         # 停下來等門再出現
        self.seen_t, self.seen_width = snap.now, s.width
        self.max_width = max(self.max_width, s.width)
        self.feedback = f'{s.label} 偏移 {s.offset_x:+.2f} 寬 {s.width:.2f}（{s.score:.2f}）'
        sway = 0.0 if abs(s.offset_x) < p.sway_deadband else clamp(p.sway_gain * s.offset_x, p.sway_max)
        surge = p.surge if abs(s.offset_x) <= p.forward_offset_max else 0.0
        return Command(surge, sway, depth, self.yaw)
