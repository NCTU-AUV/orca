"""閃避障礙物（碰到就 abort 的橘色 flare）：一看到就規劃一條繞過它、回到門中線的路徑，航向不動。

行為樹用 AvoidObstacle 裝飾節點（bt/behaviours.py）包住過門的動作（CenterGate、ApproachGate）。
它每次 tick 看前視有沒有障礙物（obstacles），估出障礙物在哪（推算位置的 zero 框）、門中線在哪，
照「現在的位置直直往門中線走」會不會離障礙物太近（needs_dodge），會就停掉裡面的動作、跑 Dodge，
跑完再從頭重跑裡面的動作（對準門、接近門）。

座標：航向鎖住（ψ = 開始時的目標航向），用「前進 a、右舷 b」兩個軸（a = p·(cos ψ, sin ψ)、
b = p·(−sin ψ, cos ψ)，p 是 zero 框的推算位置）。障礙物在 (fa, fb)，門中線是 b = gb。

路徑（Dodge，三個點，航向全程不動，surge、sway 一起出，斜著走）：
  W1 = (fa − pass_len, fb + s·clearance)   在障礙物前 pass_len 公尺就要偏到旁邊
  W2 = (fa + pass_len, fb + s·clearance)   保持這個橫向，直到過了障礙物 pass_len 公尺
  G  = (fa + pass_len + merge, gb)         斜著回到門中線（看不到門：回到開始閃時的橫向）
s（往右 +1、往左 −1）挑時間比較短的那邊：每一段的時間 = max(|Δa| / 前進速度, |Δb| / 橫移速度)；
時間一樣（常見：都是前進決定的）就挑橫移總距離比較短的那邊。
障礙物在畫面左邊、右邊、中間都一樣算：看的是它跟門中線的相對位置，不是等它到畫面正中間。
走的時候障礙物、門還看得到就更新它們的位置（取平均），三個點跟著重算（s 不變）。

速度：送 surge、sway 的比例讓「推算的速度」朝向目前的點，兩軸都不超過 surge、sway。
船停推之後還會滑（速度一階延遲 tau），所以用「位置 + 速度 × tau」（預估停下來的位置）來算方向和到了沒；
接手時的速度從推算位置帶進來（前一個動作可能正在橫移）。橫向差 lat_tol 以內不修；要修就至少 sway_min
（剛好超過死區的小推力，推算以為幾乎不動，Gazebo 裡會推著船漂）。障礙物看不到時（太近、出了畫面），
還沒過它、已經在它旁邊時不往它那邊橫移，旁邊那段多走 blind_extra 才斜回去。障礙物的位置以最近的觀測為主。
距離用框下緣（池底）的俯角估（flare.py 的 flare_distance，橘色高 1.5 m），太近、框下緣出畫面時估不出來，
那時就不更新障礙物的位置，用之前的。位移都是推算的（config/orca.yaml 的 odometry），實機要先校正。
"""
import dataclasses
import math

from ..vehicle import Command
from .base import Task, _labels
from .flare import FLARE_LABELS, flare_distance, too_tall

ORANGE_SIZE = 1.5       # 橘色 flare 的實際高度 [m]
GATE_LABELS = ['gate', 'qualification_gate']


def axes(yaw):
    h = math.radians(yaw)
    return (math.cos(h), math.sin(h)), (-math.sin(h), math.cos(h))


def to_ab(p, yaw):
    u, r = axes(yaw)
    return p[0] * u[0] + p[1] * u[1], p[0] * r[0] + p[1] * r[1]


def obstacles(snap, labels, camera, min_score, max_age, see_dist, floor, cam_offset, pole_max, near_guess=None):
    """前視看到的障礙物 → [(Sighting, 估的距離, zero 框的 (x, y))]，近的在前。
    label 在 labels 裡，或是紅黃藍 flare 但估出來的實際高度 > pole_max（橘色被認成黃的）；距離估得出來、≤ see_dist。
    near_guess：框下緣出了畫面（太近、估不出距離）時當作在這個距離 [m]；None = 這種不算
    （例如平移到門中線之後，flare 才從畫面邊緣進來、已經在前面 2.5 m）。"""
    names = _labels(labels)
    cam = snap.depth + cam_offset
    out = []
    for s in snap.sightings(names + [lbl for lbl in FLARE_LABELS if lbl not in names], camera, max_age, min_score):
        if s.label not in names and not too_tall(s, snap, floor, pole_max, cam_offset):
            continue
        d = flare_distance(s, cam, floor, ORANGE_SIZE)
        if not math.isfinite(d) and near_guess is not None and s.clip_bottom:
            d = near_guess
        b = s.abs_bearing if math.isfinite(s.abs_bearing) else snap.heading + s.bearing
        if not (math.isfinite(d) and d <= see_dist and math.isfinite(b)):
            continue
        b = math.radians(b)
        out.append((s, d, (snap.pose[0] + d * math.cos(b), snap.pose[1] + d * math.sin(b))))
    return sorted(out, key=lambda o: o[1])


def gate_lateral(snap, yaw, labels, camera, min_score, max_age, gate_width, max_frame_width=0.8):
    """看得到門：門中線的橫向座標 gb（同 to_ab 的 b）；看不到、或門框太寬（太近、被切到）：None。
    門中心離船的橫向距離 = offset_x / (2 × 框寬) × 門寬（CenterGate 的算法，跟距離、內參無關）。
    框碰到畫面左右緣（offset_x ± 框寬 到 ±1）也不算。"""
    s = snap.best(_labels(labels), camera, max_age, min_score)
    if s is None or not 0 < s.width <= max_frame_width:
        return None
    if s.offset_x - s.width <= -0.98 or s.offset_x + s.width >= 0.98:
        return None                 # 框碰到畫面左右緣：門被切掉一部分，框變窄，算出來的偏移會爆掉
    return to_ab(snap.pose, yaw)[1] + s.offset_x / (2.0 * s.width) * gate_width


def seg_dist(p, a, b):
    """點 p 到線段 ab 的距離。"""
    ax, ay = b[0] - a[0], b[1] - a[1]
    n = ax * ax + ay * ay
    t = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / n))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def needs_dodge(start, obstacle, gb, clearance):
    """(a, b) 座標：從 start 直直往門中線（障礙物旁邊的 (fa, gb)）走，會不會離障礙物 < clearance。
    障礙物已經在後面（fa ≤ start 的 a）：不用閃。"""
    fa, fb = obstacle
    if fa <= start[0]:
        return False
    return seg_dist(obstacle, start, (fa, gb)) < clearance


def plan(start, obstacle, gb, side, clearance, pass_len, merge):
    """(a, b) 座標的三個點 [W1, W2, G]。"""
    fa, fb = obstacle
    off = fb + side * clearance
    return [(fa - pass_len, off), (fa + pass_len, off), (fa + pass_len + merge, gb)]


def path_time(start, points, u_max, v_max):
    t, prev = 0.0, start
    for p in points:
        t += max(abs(p[0] - prev[0]) / u_max, abs(p[1] - prev[1]) / v_max)
        prev = p
    return t


def lateral_travel(start, points):
    total, prev = 0.0, start
    for p in points:
        total += abs(p[1] - prev[1])
        prev = p
    return total


def pick_side(start, obstacle, gate_b, clearance, pass_len, merge, u_max, v_max, prefer=1.0):
    """+1 右舷、−1 左舷：先比時間（差 5% 以內算一樣），一樣就比橫移的總距離（差 5 cm 以內算一樣），
    再一樣就照 prefer。前進比較慢時兩邊的時間常常一樣（都是前進決定的），這時橫移少的那邊離障礙物、門中線都比較順。"""
    cost = {}
    for s in (1.0, -1.0):
        pts = plan(start, obstacle, gate_b, s, clearance, pass_len, merge)
        cost[s] = (path_time(start, pts, u_max, v_max), lateral_travel(start, pts))
    (tr, lr), (tl, ll) = cost[1.0], cost[-1.0]
    if abs(tr - tl) > 0.05 * min(tr, tl):
        return 1.0 if tr < tl else -1.0
    if abs(lr - ll) > 0.05:
        return 1.0 if lr < ll else -1.0
    return prefer


def speed_of(cmd, scale, deadband):
    """推力 → 推算的速度（同 localizer.py）。"""
    if abs(cmd) <= deadband:
        return 0.0
    return scale * (cmd - math.copysign(deadband, cmd)) / (1.0 - deadband)


def cmd_of(speed, scale, deadband):
    """推算的速度 → 推力（speed_of 的反函數）；速度很小時 0。"""
    if abs(speed) < 1e-3 or scale <= 0:
        return 0.0
    return math.copysign(deadband + abs(speed) * (1.0 - deadband) / scale, speed)


class Dodge(Task):
    """一看到障礙物就規劃路徑繞過去、回到門中線，航向不動。見檔頭。

    obstacle_x、obstacle_y：開始時估的障礙物位置（zero 框）；gate_b：門中線的橫向座標（NaN = 看不到門，
    回到開始時的橫向）。side：0 自己挑（pick_side），+1／−1 指定。"""

    @dataclasses.dataclass
    class Params:
        obstacle_x: float
        obstacle_y: float
        gate_b: float = math.nan
        side: float = 0.0
        prefer: float = 1.0             # 兩邊差不多時往哪邊（+1 右、−1 左）
        clearance: float = 1.2          # 經過障礙物旁邊時，船中心離它的橫向距離 [m]
        pass_len: float = 0.8           # 障礙物前後各這麼長要保持在旁邊 [m]
        merge: float = 1.0              # 過了之後斜著回到門中線的前進距離 [m]
        surge: float = 0.2              # 推力上限
        sway: float = 0.3
        tol: float = 0.15               # 到點的門檻（前進）[m]
        lat_tol: float = 0.25           # 橫向差這麼多以內就不再修（不送 sway），也算到點 [m]
        sway_min: float = 0.15          # 要修橫向時 sway 至少這麼大：剛好超過死區的小推力，推算以為幾乎不動，
                                        # 實際（Gazebo）會推著船慢慢漂（2026-12-29：sway 0.092 五秒漂了 1.1 m）
        lost_s: float = 0.5             # 障礙物這麼久沒看到算看不到
        blind_extra: float = 1.0        # 看不到障礙物時，旁邊那段再多走這麼長才斜回去 [m]
        near_width: float = 0.6         # 繞完時看不到門、最後看到的門框寬 ≥ 這個（畫面寬的比例）：門已經很近、
                                        # 出了畫面，outputs 的 gate_close 為 True（AvoidObstacle 接著盲衝過門）。
                                        # 還看得到門就不算，照樣重跑對準、接近門
        lost_gate_s: float = 0.3        # 繞完時門這麼久沒看到算看不到（繞完常常離門很近，剛出畫面也要算看不到，
                                        # 不然重跑 CenterGate 會看不到門、一直平移找）
        vel_a: float = 0.0              # 開始時的速度（推算，前進、右舷）[m/s]：前一個動作可能還在橫移
        vel_b: float = 0.0
        timeout: float = 60.0
        labels: list = dataclasses.field(default_factory=lambda: ['orange_flare'])
        gate_labels: list = dataclasses.field(default_factory=lambda: list(GATE_LABELS))
        gate_width: float = 1.5
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        see_dist: float = 8.0
        assoc: float = 1.5              # 新的觀測離目前估的位置這麼近才算同一個障礙物 [m]
        floor: float = None             # 以下不給就用 config/orca.yaml 的 odometry（TaskRunner.start 填）
        cam_offset: float = None
        pole_max: float = None
        tau: float = None
        deadband: float = None
        speed_surge: float = None
        speed_sway: float = None

    @classmethod
    def check(cls, params):
        if params.get('side', 0.0) not in (0, 1, -1):
            raise ValueError(f'side 要是 0（自己挑）、1（右）或 -1（左），拿到 {params.get("side")!r}')
        for k in ('clearance', 'surge', 'sway'):
            if k in params and params[k] <= 0:
                raise ValueError(f'{k} 要是正數')

    def on_start(self, snap):
        p = self.p
        self.yaw = self.hold.target_yaw
        self.obs = to_ab((p.obstacle_x, p.obstacle_y), self.yaw)
        self.n_obs = 1
        here = to_ab(snap.pose, self.yaw)
        self.gb = p.gate_b if math.isfinite(p.gate_b) else here[1]
        self.u_max = speed_of(p.surge, p.speed_surge, p.deadband)
        self.v_max = speed_of(p.sway, p.speed_sway, p.deadband)
        self.side = p.side or pick_side(here, self.obs, self.gb, p.clearance, p.pass_len, p.merge,
                                        self.u_max, self.v_max, p.prefer)
        self.i = 0
        self.prev = (snap.now, here)
        self.vel = (p.vel_a, p.vel_b)  # 接手時船可能還在動（例如 CenterGate 正在橫移），慣性要算進去
        self.seen_t = snap.now
        self.gate_w = 0.0               # 最後看到的門框寬
        self.gate_t = -math.inf
        self.gb_known = math.isfinite(p.gate_b)     # 門中線是看門估的（不是開始時的橫向）
        self.final = False              # 繞完、看不到門：用推算位置把橫向修回門中線，再盲衝
        self.closest = math.inf
        self.where = '右' if self.side > 0 else '左'

    def observe(self, snap):
        """障礙物、門還看得到：更新它們的位置。"""
        p = self.p
        for s, d, xy in obstacles(snap, p.labels, p.camera, p.min_score, p.max_age, p.see_dist,
                                  p.floor, p.cam_offset, p.pole_max):
            ab = to_ab(xy, self.yaw)
            if math.hypot(ab[0] - self.obs[0], ab[1] - self.obs[1]) > p.assoc:
                continue
            self.n_obs = min(self.n_obs + 1, 20)
            k = max(1.0 / self.n_obs, 0.3)  # 近的觀測比較重要：推算位置會漂，舊的觀測換算過來不準
            self.seen_t = snap.now
            self.obs = (self.obs[0] + (ab[0] - self.obs[0]) * k, self.obs[1] + (ab[1] - self.obs[1]) * k)
            break
        s = snap.best(_labels(p.gate_labels), p.camera, p.max_age, p.min_score)
        if s is not None:
            self.gate_w, self.gate_t = s.width, snap.now
        g = gate_lateral(snap, self.yaw, p.gate_labels, p.camera, p.min_score, p.max_age, p.gate_width)
        if g is not None:
            self.gb += (g - self.gb) * 0.2
            self.gb_known = True

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        here = to_ab(snap.pose, self.yaw)
        t0, prev = self.prev
        if snap.now > t0:
            dt = snap.now - t0
            vel = ((here[0] - prev[0]) / dt, (here[1] - prev[1]) / dt)
            self.vel = tuple(v + (w - v) * 0.5 for v, w in zip(self.vel, vel))
            self.prev = (snap.now, here)
        tau = p.tau or 0.0
        ahead = (here[0] + self.vel[0] * tau, here[1] + self.vel[1] * tau)     # 現在停推會停在哪
        self.observe(snap)
        self.closest = min(self.closest, math.hypot(here[0] - self.obs[0], here[1] - self.obs[1]))
        blind = snap.now - self.seen_t > p.lost_s
        points = plan(here, self.obs, self.gb, self.side, p.clearance, p.pass_len, p.merge)
        if blind:                       # 看不到障礙物：旁邊那段多走 blind_extra 才斜回去
            extra = p.blind_extra
            points = [points[0], (points[1][0] + extra, points[1][1]), (points[2][0] + extra, points[2][1])]
        while self.i < len(points):
            wa, wb = points[self.i]
            if ahead[0] >= wa - p.tol and abs(ahead[1] - wb) <= p.lat_tol:
                self.i += 1
            elif self.i < 2 and ahead[0] >= wa + p.tol and abs(ahead[1] - points[1][1]) <= p.lat_tol:
                self.i += 1             # 已經在旁邊、往前超過了（例如重新估的位置往後移）
            else:
                break
        if self.i >= len(points) or self.final:
            return self.finish(snap, here, stop)
        if self.elapsed(snap) > p.timeout:
            return self.fail(f'{p.timeout:g} 秒還沒繞過（第 {self.i + 1}/3 點）', stop)
        wa, wb = points[self.i]
        da, db = wa - ahead[0], wb - ahead[1]
        da = max(da, 0.0)               # 前進已經超過這個點、橫向還沒到：只橫移，不倒退
        scale = min(self.u_max / abs(da) if abs(da) > 1e-6 else math.inf,
                    self.v_max / abs(db) if abs(db) > 1e-6 else math.inf)
        if not math.isfinite(scale):
            return stop
        surge = cmd_of(da * scale, p.speed_surge, p.deadband)
        sway = cmd_of(db * scale, p.speed_sway, p.deadband)
        if abs(db) <= p.lat_tol:
            sway = 0.0                  # 差一點點就不修
        elif abs(sway) < p.sway_min:
            sway = math.copysign(p.sway_min, sway)
        inside = self.side * (ahead[1] - self.obs[1]) < p.clearance + p.lat_tol
        if blind and self.i < 2 and sway * self.side < 0 and inside:
            sway = 0.0                  # 看不到障礙物、還沒過它、已經在它旁邊：不往它那邊靠
                                        # （還在 clearance 外面就可以靠過去：到旁邊那條線就停，不會更近）
        names = ('偏到旁邊', '從旁邊經過', '回到門中線')
        self.feedback = (f'往{self.where}繞，{names[self.i]}{"（看不到）" if blind else ""}：還差前進 {da:+.2f}、橫移 {db:+.2f} m'
                         f'（障礙物 a {self.obs[0]:.1f} b {self.obs[1]:+.2f}，門中線 b {self.gb:+.2f}）')
        return Command(max(-p.surge, min(p.surge, surge)), max(-p.sway, min(p.sway, sway)), depth, self.yaw)

    def finish(self, snap, here, stop):
        """繞完：
        - 還看得到門：gate_close 為 False，AvoidObstacle 從頭重跑對準、接近門（對齊完才盲衝）。
        - 看不到門，但門中線是看門估的（或最後看到的門框寬 ≥ near_width）：門已經很近、出了畫面
          （CenterGate 看不到門，只會一直平移找）。先用推算位置把橫向修回門中線（差 ≤ lat_tol），
          gate_close 為 True，AvoidObstacle 接著盲衝過門。
        - 看不到門、也沒估過門中線：gate_close 為 False，重跑對準、接近門。
          看門估過門中線的話，outputs['gate_bearing'] 改成「從這裡看門中線在哪邊」，CenterGate 看不到門時
          往那邊找（不是起點看到門的那邊：繞完的位置已經不是起點）。"""
        p = self.p
        visible = snap.now - self.gate_t < p.lost_gate_s
        done = f'閃過了：往{self.where}繞，離障礙物最近 {self.closest:.1f} m（推算）'
        if not visible and (self.gb_known or self.gate_w >= p.near_width):
            self.final = True
            db = self.gb - here[1]
            if abs(db) > p.lat_tol and self.elapsed(snap) <= p.timeout:
                self.feedback = f'繞完、看不到門：平移回門中線，還差 {db:+.2f} m'
                return Command(0.0, math.copysign(max(p.sway_min, min(p.sway, abs(db))), db),
                               self.hold.target_depth, self.yaw)
            self.outputs = {'gate_close': True}
            return self.succeed(f'{done}，門很近、出了畫面（最後框寬 {self.gate_w:.2f}，離門中線 {db:+.2f} m），'
                                '接著盲衝', stop)
        self.outputs = {'gate_close': False}
        if self.gb_known:
            diff = self.gb - here[1]
            self.outputs['gate_bearing'] = self.yaw + (0.0 if abs(diff) <= p.lat_tol else math.copysign(45.0, diff))
        return self.succeed(f'{done}，回到門中線（b {self.gb:+.2f}，這裡 {here[1]:+.2f}）'
                            + ('' if visible else '，現在看不到門'), stop)
