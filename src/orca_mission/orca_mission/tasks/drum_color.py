"""drop_ball_color 用的執行器：前視找桶（RF-DETR），前視看不到了才換底部作主；底部只認藍色，不用模型。

行為樹（trees/drop_ball_color.yaml）：
  Dive → FindDrum → AlignTo → ApproachDrum（只看前視；看不到了換底部）→ CenterBlue（只看底部）→ DropBall
  沒看到藍桶、對不準時用 SweepMat 沿綠墊掃。

底部的藍桶是 /detections/mat 的 blue_blob（tools/cv/drum_cv.py --mat-only 的 detect_blue_blob：藍色、形狀像桶子、
周圍是綠墊），藍色比例是同一支程式的 blue_fill。底部畫面上方 = 船頭、右方 = 右舷。
"""
import dataclasses
import math

from ..perception import BLOB_LABEL
from ..vehicle import Command, clamp, wrap
from .base import Status, Task, _labels, just_seen
from .drum import CenterOver


class ApproachDrum(Task):
    """開到 drum 上方。前視還看得到時底部看到什麼都不理；前視看不到了，才換底部作主。

    前視看得到：船頭一直跟著 drum（每一幀把目標航向往它的方位修 yaw_gain 倍）往前，推力 surge_far。
      只跟離目前目標航向 track_gate 度以內的框：drum 從下緣出去之後，隔壁 2 m 的紅桶可能被認成藍的，不能轉過去追。
    前視連續 lock_s 秒看不到：航向鎖住、用 surge 慢慢直走，底部看到藍色塊持續 see_s 秒就成功。看最後一次在畫面哪裡：
      - 框的下緣到了 edge_y 以下（從畫面下緣出去）：drum 已經在船的前下方，正式換成底部，之後前視再看到什麼都不理。
      - 在畫面中間不見的：多半是漏偵測。一樣慢慢直走、看底部，但前視又看到就回去跟著它。
    開過綠墊了（底部看過綠墊到畫面中央，現在在後方或看不到了，持續 mat_s 秒）還沒看到藍色塊：前視把紅桶認成藍桶、
    或開偏了，失敗。直走了 blind_s 秒也失敗。樹裡接 SweepMat。
    一開始前視就沒看到：底部看到就成功（在綠墊上掃到的），都沒有就停住等，find_timeout 秒後失敗。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['blue_drum'])         # 前視
        bottom_labels: list = dataclasses.field(default_factory=lambda: [BLOB_LABEL])   # 底部
        mat_labels: list = dataclasses.field(default_factory=lambda: ['target_mat'])
        camera: str = 'front'
        bottom_camera: str = 'bottom'
        min_score: float = 0.5
        bottom_min_score: float = 0.35
        mat_min_score: float = 0.5
        max_age: float = 0.5
        surge_far: float = 0.25         # 前視看得到時的前進推力
        surge: float = 0.2              # 前視看不到之後的前進推力
        surge_ramp_s: float = 2.0       # 從 0 加到全部花幾秒（一下子加上去船頭會被推歪）
        yaw_gain: float = 0.2
        track_gate: float = 20.0        # [deg]；隔壁的 drum 在 2 m 外，3 m 遠時差 34°
        forward_bearing_max: float = 10.0   # 方位差超過這個 [deg] 先停下來轉，不往前
        lock_s: float = 1.0
        edge_y: float = 0.85            # 畫面中央 0、下緣 1
        see_s: float = 0.2
        blind_s: float = 25.0
        find_timeout: float = 10.0
        mat_behind: float = 0.4         # 綠墊的中心到了船後方這麼多（offset_y）：開過綠墊了
        mat_s: float = 0.5

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        # 前視最後看到的那筆；開始時用前一步（AlignTo）剛看到的，免得第一幀剛好漏掉
        self.front = just_seen(snap, _labels(self.p.labels), self.p.camera, self.p.min_score, within=1.0)
        self.bottom_only = False        # 已經正式換成底部
        self.go_t = None                # 這次開始往前的時間，推力從這裡慢慢加
        self.on_mat = False
        self.past_t = None              # 從什麼時候開始綠墊在後面

    def rel(self, s):
        """目標相對目標航向的方位 [deg]，右邊為正；拍攝當下的航向不知道時用畫面上的方位。"""
        return wrap(s.abs_bearing - self.yaw) if math.isfinite(s.abs_bearing) else s.bearing

    def go(self, snap, top):
        self.go_t = snap.now if self.go_t is None else self.go_t
        k = min(1.0, (snap.now - self.go_t) / self.p.surge_ramp_s) if self.p.surge_ramp_s > 0 else 1.0
        return Command(top * k, 0.0, self.hold.target_depth, self.yaw)

    def step(self, snap):
        p = self.p
        stop = Command(0.0, 0.0, self.hold.target_depth, self.yaw)
        if not self.bottom_only:
            seen = snap.sightings(_labels(p.labels), p.camera, p.max_age, p.min_score)
            s = next((x for x in seen if self.front is None or abs(self.rel(x)) <= p.track_gate), None)
            if s is not None:
                return self.follow(snap, s)

        below = snap.best(_labels(p.bottom_labels), p.bottom_camera, p.max_age, p.bottom_min_score)
        if self.front is None:
            below = below or just_seen(snap, _labels(p.bottom_labels), p.bottom_camera, p.bottom_min_score)
            if below is not None:
                return self.succeed(f'前視沒看到，{p.bottom_camera} 已經看到 {below.label}', stop)
            self.feedback = f'前視找 {"/".join(_labels(p.labels))}（{self.elapsed(snap):.1f} s 沒看到）'
            return self.fail('前視沒看到目標', stop) if self.elapsed(snap) > p.find_timeout else stop

        gone = snap.now - self.front.t
        if gone <= p.lock_s:            # 可能只是掉幾幀：照走，還不看底部
            self.held(False, snap.now, 0)
            self.feedback = f'前視 {gone:.1f} s 沒看到'
            return self.go(snap, p.surge)
        if not self.bottom_only and self.front.offset_y + self.front.height >= p.edge_y:
            self.bottom_only = True
        why = '桶子從畫面下緣出去' if self.bottom_only else '在畫面中間不見，看到會再跟'
        self.feedback = f'前視看不到 {gone:.1f} s（{why}），直走看 {p.bottom_camera}'
        if self.held(below is not None, snap.now, p.see_s):
            return self.succeed(f'前視看不到之後 {gone:.1f} s，{p.bottom_camera} 看到 {below.label}（offset '
                                f'{below.offset_x:+.2f}, {below.offset_y:+.2f}），航向鎖在 {self.yaw:+.1f}°', stop)
        if below is None and self.passed_mat(snap):
            return self.fail(f'開過綠墊了，{p.bottom_camera} 沒看到 {"/".join(_labels(p.bottom_labels))}（前視認錯桶？）', stop)
        if gone > p.blind_s:
            return self.fail(f'前視看不到之後走了 {p.blind_s:g} 秒，{p.bottom_camera} 還是沒看到', stop)
        return self.go(snap, p.surge)

    def follow(self, snap, s):
        """前視看得到：船頭跟著它往前。"""
        p, rel = self.p, self.rel(s)
        self.held(False, snap.now, 0)
        self.past_t = None
        if self.front is None or s.frame != self.front.frame:
            self.yaw = wrap(self.yaw + p.yaw_gain * rel)
        self.front = s
        self.feedback = f'前視 {s.label} 方位差 {rel:+.1f}°（{s.score:.2f}）'
        if abs(rel) > p.forward_bearing_max:
            self.go_t = None
            return Command(0.0, 0.0, self.hold.target_depth, self.yaw)
        return self.go(snap, p.surge_far)

    def passed_mat(self, snap):
        """底部看過綠墊到畫面中央，現在它在船後方（或看不到了）持續 mat_s 秒。"""
        p = self.p
        mat = snap.best(_labels(p.mat_labels), p.bottom_camera, p.max_age, p.mat_min_score)
        self.on_mat = self.on_mat or mat is not None and bool(mat.offset_y > -0.15)
        past = self.on_mat and (mat is None or mat.offset_y > p.mat_behind)
        self.past_t = None if not past else snap.now if self.past_t is None else self.past_t
        return past and snap.now - self.past_t >= p.mat_s


class CenterBlue(CenterOver):
    """航向、深度鎖住，用 surge、sway 平移到藍色塊的中心在 aim，船停住了才算成功（接著就放球）。

    放球條件：圓圈裡的藍色 ≥ fill_min，再加下面任一項，先成立的先放：
      - 中心誤差 ≤ tol 個直徑、船相對 drum 的速度 ≤ still，連續 stable_s 秒；
      - 速度 ≤ still_fill，連續 fill_s 秒（有側流、一直在小幅修正，或差幾公分修不掉）。比例 0.8 時中心最多偏約 16 cm，離桶邊還有約 14 cm。
    要看速度：球會帶著船的速度落下去（模擬：1.1、2.4 cm/s 時球在桶裡一直滾，
    上浮後才停，沒有分；0.3 cm/s 時 1 秒就停了）。
    速度用藍色塊在畫面上移動多快算（最近 vel_s 秒的斜率，單位是每秒幾個直徑），不用 DVL、不用知道視角、深度。
    圓圈的圓心離 aim 超過 0.15 個直徑就不採用：drum_cv.py 的 --aim-x、--aim-y 跟這裡不一樣時不會放球。

    推力 = kp × 誤差 − kd × 速度 + 累加的量（誤差、速度都用 drum 直徑當單位）：船重、水平阻力小，只看誤差推會一直衝過頭；
    有水流時誤差不會自己變 0，所以船停住了卻還沒進 tol 時每秒多推 ki × 誤差
    （最多 sum_max）。還在移動時不累加，不然到了中心會停不住。
    算出來小於 rest 就不推；要推就至少 min_effort（低於這個 T200 不出力）。
    看不到時往最後看到的方向慢慢移，lost_timeout 秒都沒看到失敗；give_up_s 秒沒停好也失敗。
    """

    @dataclasses.dataclass
    class Params(CenterOver.Params):
        labels: list = dataclasses.field(default_factory=lambda: [BLOB_LABEL])
        fill_min: float = 0.8
        fill_s: float = 5.0             # 0 = 一定要到 tol
        still: float = 0.005            # 船相對 drum 的速度上限 [m/s]（用 target_size 換算）
        still_fill: float = 0.015       # 同上，給 fill_s 那一項
        vel_s: float = 0.8
        kp: float = 0.4
        kd: float = 1.0
        ki: float = 0.05
        sum_max: float = 0.12
        rest: float = 0.03

    @classmethod
    def check(cls, params):
        if 'fill_min' in params and not 0 < params['fill_min'] <= 1:
            raise ValueError('fill_min 要大於 0、最多 1：底部只認顏色，一定要看比例')

    def on_start(self, snap):
        super().on_start(snap)
        self.path = []                  # 最近 vel_s 秒的 (拍攝時間, x 誤差, y 誤差) [直徑]
        self.good_t = None              # 比例夠、船停住，從什麼時候開始
        self.sum = [0.0, 0.0]           # x、y 累加的推力（抵水流）

    def fill(self, snap, s):
        p = self.p
        near = [r for r in snap.sightings(['blue_fill'], p.camera, p.max_age, 0.0)
                if r.width <= p.fill_size * s.width
                and math.hypot((r.offset_x - p.aim_x) / (2.0 * s.width), (r.offset_y - p.aim_y) / (2.0 * s.height)) <= 0.15]
        return max(near, key=lambda r: r.width).score if near else math.nan

    def velocity(self):
        """誤差的變化率 [直徑／秒]（最小平方的斜率）；看得還不夠久：None。"""
        if len(self.path) < 3 or self.path[-1][0] - self.path[0][0] < 0.5 * self.p.vel_s:
            return None
        n = len(self.path)
        tm = sum(q[0] for q in self.path) / n
        var = sum((q[0] - tm) ** 2 for q in self.path)
        return tuple(sum((q[0] - tm) * q[i] for q in self.path) / var for i in (1, 2))

    def push(self, err, vel, extra):
        p = self.p
        a = p.kp * err + p.kd * vel + extra     # err 是 drum 相對 aim 的位置，船往它開時 err 變小、vel 是負的
        return 0.0 if abs(a) < p.rest else math.copysign(min(max(abs(a), p.min_effort), p.max_effort), a)

    def step(self, snap):
        p = self.p
        stop = Command(0.0, 0.0, self.hold.target_depth, self.yaw)
        s = snap.best(_labels(p.labels), p.camera, p.max_age, p.min_score)
        if s is None:
            self.path, self.good_t = [], None
            cmd = super().step(snap)    # 往最後看到的方向移、跟丟就失敗
            return cmd if self.status != Status.RUNNING or self.elapsed(snap) <= p.give_up_s else self.fail(
                f'{p.give_up_s:g} 秒內沒對準（現在看不到）', stop)
        self.seen_t = snap.now
        self.last_err = (s.offset_x, s.offset_y)
        # 框的寬、高就是一個直徑。被畫面邊緣切到時框變窄、誤差算得偏大，方向還是對的，只會推得比較用力
        dx, dy = (s.offset_x - p.aim_x) / (2.0 * s.width), (s.offset_y - p.aim_y) / (2.0 * s.height)
        if not self.path or s.t > self.path[-1][0]:
            dt = min(s.t - self.path[-1][0], 0.3) if self.path else 0.0
            self.path.append((s.t, dx, dy))
        else:
            dt = 0.0
        self.path = [q for q in self.path if s.t - q[0] <= p.vel_s]
        vel = self.velocity()
        err, speed = math.hypot(dx, dy), math.hypot(*vel) * p.target_size if vel else math.inf
        if err > p.tol and speed <= p.still_fill:
            self.sum = [clamp(v + p.ki * e * dt, p.sum_max) for v, e in zip(self.sum, (dx, dy))]
        fill = self.fill(snap, s)
        cm = err * p.target_size * 100
        blue = ('收不到藍色比例（drum_cv.py 停了，或 --aim-x、--aim-y 跟 aim 不一樣）' if math.isnan(fill)
                else f'藍色 {fill * 100:.0f}%')
        what = f'誤差 {err:.3f} 直徑（約 {cm:.0f} cm；x {dx:+.3f}、y {dy:+.3f}）、{blue}' + (
            f'、速度 {speed * 100:.1f} cm/s' if vel else '')
        self.feedback = what
        good = fill >= p.fill_min and speed <= p.still_fill          # fill 是 NaN 時不成立
        self.good_t = None if not good else snap.now if self.good_t is None else self.good_t
        centred = self.held(good and err <= p.tol and speed <= p.still, snap.now, p.stable_s)
        if centred or p.fill_s > 0 and good and snap.now - self.good_t >= p.fill_s:
            return self.succeed(f'停好了：{what}' + ('' if centred else f'；比例夠了 {p.fill_s:g} 秒'), stop)
        if self.elapsed(snap) > p.give_up_s:
            return self.fail(f'{p.give_up_s:g} 秒內沒停好（{what}）', stop)
        vx, vy = vel or (0.0, 0.0)
        return Command(-self.push(dy, vy, self.sum[1]), self.push(dx, vx, self.sum[0]), self.hold.target_depth, self.yaw)
