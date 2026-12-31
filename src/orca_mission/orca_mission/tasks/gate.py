"""過門用的執行器：原地轉頭找門（FindGate）、轉向對準（AlignTo）、平移對準（CenterGate）、接近（ApproachGate）。

ApproachGate 不看門框多寬：一直往前走到完全看不到門才結束（門框寬度到某個比例就盲走的做法，
在水下畫面裡門框邊緣常被散射吃掉，寬度不可靠）。
行為樹：
  trees/gate_pass.yaml：不轉向，航向從解鎖起就鎖住，對準只用 sway
    Dive → CenterGate → ApproachGate → Cruise（盲走過門）→ Hold（停）
    → TurnTo 180°（U-turn）→ Cruise（不看門、往回直走，二次過門）→ Finish（上浮）
  trees/gate_pass_yaw.yaml：原地轉頭找門（找不到就往前走一段再找），找到後轉回歸零時的航向鎖住，
  往門那邊 sway 平移到門正前方，過門後就上浮
    Dive → FindGate（沒找到：TurnTo 0° → Cruise，再找）→ TurnTo 0°
    → CenterGate（hint = 門的方位）→ ApproachGate（這兩步包在 AvoidObstacle 裡）→ Cruise → Hold → Finish
"""
import dataclasses
import math
import statistics

from ..vehicle import Command, clamp, wrap
from .base import Task, _labels, finite_or, just_seen, tracked


class FindGate(Task):
    """原地轉頭找門：從開始時的目標航向（歸零時的船頭方向）起，依序看 0、+step、−step、+2·step、−2·step …
    度，到 ±max_angle 為止。每個方向轉到之後等 settle_s 秒，再看 dwell_s 秒；只在停住時看（轉動中的方位不準）。

    一次停留中門出現 ≥ min_hits 幀就算找到：記下門中心的方位（相對開始的航向，中位數），
    寫進 outputs['gate_bearing']，成功（不轉回去；下一步 TurnTo 0° 轉回歸零時的航向）。
    一開始就看得到門的話不會轉。所有方向都沒看到：失敗。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['gate', 'qualification_gate'])
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        step: float = 30.0              # 每次多轉幾度（前視水平視角：模擬 56°、D435i 69°，30° 有重疊）
        max_angle: float = 90.0         # 左右最多轉到幾度
        turn_tol: float = 5.0           # 航向誤差在這以內算轉到了 [deg]
        settle_s: float = 0.3
        dwell_s: float = 1.0
        min_hits: int = 3
        turn_timeout: float = 8.0       # 一步轉這麼久還沒轉到：照樣在這裡看

    @classmethod
    def check(cls, params):
        for k in ('step', 'max_angle'):
            if k in params and params[k] <= 0:
                raise ValueError(f'{k} 要是正數')

    def on_start(self, snap):
        self.yaw0 = self.hold.target_yaw
        n = int(math.floor(self.p.max_angle / self.p.step + 1e-9))
        self.angles = [0.0] + [sign * k * self.p.step for k in range(1, n + 1) for sign in (1, -1)]
        self.k = 0
        self.phase, self.t_phase = 'turn', snap.now
        self.hits = {}

    def target(self):
        return wrap(self.yaw0 + self.angles[self.k])

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        cmd = Command(0.0, 0.0, depth, self.target())
        where = f'{self.angles[self.k]:+.0f}°（第 {self.k + 1}/{len(self.angles)} 個方向）'
        if self.phase == 'turn':
            err = wrap(snap.heading - self.target()) if math.isfinite(snap.heading) else math.nan
            self.feedback = f'轉到 {where}'
            if self.held(abs(err) <= p.turn_tol, snap.now, p.settle_s) or snap.now - self.t_phase > p.turn_timeout:
                self.phase, self.t_phase, self.hits = 'dwell', snap.now, {}
            return cmd
        for s in snap.sightings(_labels(p.labels), p.camera, p.max_age, p.min_score):
            if s.t >= self.t_phase and s.frame not in self.hits:
                self.hits[s.frame] = s
        self.feedback = f'看 {where}：門 {len(self.hits)} 幀'
        if snap.now - self.t_phase < p.dwell_s:
            return cmd
        if len(self.hits) >= p.min_hits:
            ss = list(self.hits.values())
            # 絕對方位（拍攝當下的航向 + 畫面上的方位）不知道時，用這個方向的目標航向 + 畫面上的方位
            bearings = [s.abs_bearing if math.isfinite(s.abs_bearing) else wrap(self.target() + s.bearing) for s in ss]
            rel = wrap(statistics.median(bearings) - self.yaw0)
            self.outputs = {'gate_bearing': rel}
            return self.succeed(f'看 {where} 時找到門：門中心在 {rel:+.1f}°（相對歸零時的航向，{len(ss)} 幀）', cmd)
        self.k += 1
        if self.k >= len(self.angles):
            self.k -= 1
            return self.fail(f'左右各轉到 {p.max_angle:g}° 都沒看到 {"/".join(_labels(p.labels))}',
                             Command(0.0, 0.0, depth, self.yaw0))
        self.phase, self.t_phase = 'turn', snap.now
        return Command(0.0, 0.0, depth, self.target())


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
    stop_camera 有給：這台相機（底部）已經看到目標就直接成功、不轉（已經在目標上方，前視看不到它）。
    bottom_labels 有給：stop_camera 改看這些 label，而且前視還看得到目標時不理它（drop_ball_color）。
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
        stop_camera: str = ''           # 這台相機看到目標就不用對準了；空字串 = 不看
        stop_min_score: float = 0.35
        bottom_labels: list = dataclasses.field(default_factory=list)   # 空的 = 同 labels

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
        front = p.bottom_labels and snap.best(_labels(p.labels), p.camera, p.max_age, p.min_score) is not None
        if p.stop_camera and not front:
            below = just_seen(snap, _labels(p.bottom_labels or p.labels), p.stop_camera, p.stop_min_score)
            if below is not None:
                return self.succeed(f'{p.stop_camera} 已經看到 {below.label}，不用轉',
                                    Command(0.0, 0.0, self.hold.target_depth, self.hold.target_yaw))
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
    沒看到門不超過 lost_s 秒：照上一個指令、計時繼續（遠處的門分數在門檻上下跳，每斷一幀就重算的話，
    已經對準了還會停在原地等：2026-12-29 Gazebo 門在 11 m，等了 9 秒）。
    hint（門中心的方位，相對歸零時的航向 [deg]，例如 FindGate 的 @gate_bearing）：看不到門時往門那邊
    以 sway_max 平移找門（門在船頭轉回來之後的視野外）；看到過門之後，看不到時往最後看到的那邊平移。
    hint 不給（NaN）時看不到門就停住。
    還沒對準時 sway 至少 sway_min：偏離只比門檻大一點時，sway_gain × offset_x 太小（例如 0.03），
    推進器推不動船，會一直卡到 give_up_s（模擬實測：偏離 +0.13 門寬、sway 0.03，卡滿 40 秒）；
    0.08 也低於死區，最後半個門寬只剩約 4 cm/s，要蹭 7～17 秒（2026-12-29 Gazebo）。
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
        sway_min: float = 0.12          # 還沒對準時 sway 至少這麼大：要比推進器死區（約 0.09）大，再大會衝過頭
        tol: float = 0.1                # 對準門檻：|偏離| ≤ 門寬 × tol
        stable_s: float = 1.5
        find_timeout: float = 20.0
        give_up_s: float = 40.0
        hint: float = math.nan          # 門中心的方位（相對歸零時的航向）[deg]；看不到門時往這邊平移找
        lost_s: float = 0.5             # 沒看到門不超過這麼久：照上一個指令，對準的計時不重來（遠處的門會一閃一閃）
        hint_deadband: float = 3.0      # hint 跟鎖住的航向差在這以內：當作門在正前方，看不到就停住

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        self.seen_t = snap.now
        self.last = None                # 看得到門時最後送的指令
        self.side = 0.0                 # 看不到門時往哪邊平移：+1 右舷、−1 左舷、0 停住
        if math.isfinite(self.p.hint):
            rel = wrap(self.p.hint - self.yaw)
            if abs(rel) > self.p.hint_deadband:
                self.side = math.copysign(1.0, rel)

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        s = snap.best(_labels(p.labels), p.camera, p.max_age, p.min_score)
        timed_out = self.elapsed(snap) > p.give_up_s
        if s is None:
            if self.last is not None and snap.now - self.seen_t <= p.lost_s:
                return self.last
            self.held(False, snap.now, 0)
            where = '' if not self.side else f'，往{"右" if self.side > 0 else "左"}平移找'
            self.feedback = f'找 {"/".join(_labels(p.labels))}（{snap.now - self.seen_t:.1f} s 沒看到{where}）'
            if timed_out or snap.now - self.seen_t > p.find_timeout:
                return self.fail('沒看到目標')
            if self.side:
                return Command(0.0, self.side * p.sway_max, depth, self.yaw)
            return stop                                     # 不知道門在哪邊：停住，不亂平移
        self.seen_t = snap.now
        if self.side and abs(s.offset_x) > 0.05:
            self.side = math.copysign(1.0, s.offset_x)      # 之後跟丟就往最後看到的那邊找
        lateral = s.offset_x / (2.0 * s.width) if s.width > 0 else math.inf
        self.feedback = f'{s.label} 偏離 {lateral:+.2f} 門寬（offset {s.offset_x:+.2f} 寬 {s.width:.2f}）'
        if self.held(abs(lateral) <= p.tol, snap.now, p.stable_s):
            return self.succeed(f'對準，偏離 {lateral:+.2f} 門寬', stop)
        if timed_out:
            return self.succeed(f'{p.give_up_s:.0f} 秒內沒對準（偏離 {lateral:+.2f} 門寬），照樣往前', stop)
        sway = 0.0
        if abs(lateral) > p.tol:
            sway = math.copysign(max(p.sway_min, abs(clamp(p.sway_gain * s.offset_x, p.sway_max))), s.offset_x)
        self.last = Command(0.0, sway, depth, self.yaw)
        return self.last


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
