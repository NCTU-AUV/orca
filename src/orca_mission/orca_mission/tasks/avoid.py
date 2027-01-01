"""閃避橘色 flare（碰到就 abort）：只看畫面上的比例，不估距離、不用推算位置，航向不動。

行為樹用 AvoidObstacle 裝飾節點（bt/behaviours.py）包住過門的動作；船在往前、flare 擋在路上時，
停掉裡面的動作跑 Dodge，繞完從頭重跑裡面的動作（回到門中線靠視覺，CenterGate）。

lane = offset_x / (2 × 框寬)：flare 離「船頭正前方那條線」幾個 flare 寬（右正左負）。
分子分母都跟焦距成正比、跟距離成反比，除完就跟距離、焦距、水下折射無關（跟 CenterGate 的 lateral 同一招）。

Dodge 的三個階段：
  1. 讓開：往 side 橫移，直到 flare 在旁邊 ≥ lane_min 個寬。框寬 ≥ near_width（近）時不前進，只橫移。
  2. 前進：空間夠了就直走，直到 flare 從側邊離開畫面。
  3. 經過：flare 從側邊離開畫面時還在前方 3 m 多（水下視角），之後固定再直走 pass_s 秒就算閃過了，
     不管看不看得到門、不估還差多遠。所以 pass_s 要照實際船速訂：約 4.5 m ÷ 船速。
     途中又看到 flare：回到 1、2 照畫面走，之後重新計時。
繞完回到門中線靠 CenterGate；outputs['gate_bearing'] 告訴它看不到門時往哪邊找（gate_now）。

超過 timeout 秒不算失敗，一樣回去對準門、繼續任務（往前時還擋路，AvoidObstacle 會再避一次）。
但 flare 已經離開畫面時它可能就在船旁邊，這時往門平移會撞上，所以先照 1～3 走完才結束
（不會沒完沒了：看不到 flare 時最多再橫移 sway_s、直走 pass_s 秒）。
"""
import dataclasses
import math
import statistics

from ..vehicle import Command
from .base import Task, _labels

GATE_LABELS = ['gate', 'qualification_gate']


def lane_of(offset_x, width):
    """目標中心離船頭正前方那條線幾個「目標寬」（右正左負）。跟距離、焦距都無關。"""
    return offset_x / (2.0 * width) if width > 0 else math.copysign(math.inf, offset_x)


def side_clipped(s, edge=0.98):
    """框碰到畫面左右緣：寬度變窄，不能拿來算比例。"""
    return s.offset_x - s.width <= -edge or s.offset_x + s.width >= edge


def gate_lane(snap, labels, camera, min_score, max_age, gate_ratio, max_frame_width=0.8):
    """門中線在船的哪邊，換成「幾個 flare 寬」；看不到、太近、或門框被切到就 None。"""
    s = snap.best(_labels(labels), camera, max_age, min_score)
    if s is None or not 0 < s.width <= max_frame_width or side_clipped(s, 0.93):
        return None
    return lane_of(s.offset_x, s.width) * gate_ratio


def in_the_way(lane, gate, lane_min):
    """從船現在的位置（0）平移到門中線（gate）、再往前走，這條帶子左右各 lane_min 以內有沒有 flare。"""
    return min(0.0, gate) - lane_min < lane < max(0.0, gate) + lane_min


def pick_side(lane, gate, lane_min, prefer=1.0):
    """+1 往右、-1 往左：挑橫移總量（繞出去 + 回門中線）小的那邊；差不到半個 flare 寬就照 prefer。"""
    cost = {s: abs(lane + s * lane_min) + abs(lane + s * lane_min - gate) for s in (1.0, -1.0)}
    if abs(cost[1.0] - cost[-1.0]) <= 0.5:
        return prefer
    return min(cost, key=cost.get)


class FlareTrack:
    """最近幾幀的橘色 flare：寬度、lane 取中位數。每一幀偵測只用一次。"""

    def __init__(self, window=5):
        self.window = window
        self.items = []             # (t, offset_x, width, lane)
        self.frame = None
        self.width = 0.0            # 最近一次沒被左右緣切到的寬（中位數）

    def update(self, snap, labels, camera, min_score, max_age, see_width, near=None):
        """這次有新的觀測就回傳它的 Sighting，否則 None。near：只收 offset_x 在它附近的（鎖定同一支）。"""
        found = [s for s in snap.sightings(_labels(labels), camera, max_age, min_score)
                 if s.width >= see_width]
        if near is not None:
            found = [s for s in found if abs(s.offset_x - near) <= 0.4]
        if not found:
            return None
        s = max(found, key=lambda s: s.width)       # 框最寬 = 最近
        if s.frame == self.frame:
            return None
        self.frame = s.frame
        w = s.width
        if side_clipped(s):
            w = max(w, self.width)                  # 切到的框變窄：用之前的寬，lane 才不會假的變大
        self.items = [i for i in self.items if s.t - i[0] <= 1.0][-(self.window - 1):]
        self.items.append((s.t, s.offset_x, w, lane_of(s.offset_x, w)))
        self.width = statistics.median(i[2] for i in self.items)
        return s

    @property
    def n(self):
        return len(self.items)

    @property
    def lane(self):
        return statistics.median(i[3] for i in self.items)

    @property
    def offset(self):
        return self.items[-1][1]


class Dodge(Task):
    """往旁邊讓開、直走過去，航向不動。見檔頭。寬度都是框寬 / 畫面寬。"""

    @dataclasses.dataclass
    class Params:
        lane: float                     # 開始時 flare 在哪（幾個 flare 寬，右正左負）
        width: float                    # 開始時的框寬 / 畫面寬
        offset: float = 0.0
        gate: float = math.nan          # 門中線（幾個 flare 寬）；NaN = 沒看到
        side: float = 0.0                       # 0 自己挑，+1／−1 指定
        prefer: float = 1.0                     # 兩邊差不多時往哪邊（+1 右、−1 左）
        lane_min: float = 8.0                   # flare 要在旁邊幾個 flare 寬才往前過（8 × 15 cm = 1.2 m）
        lane_keep: float = 0.85                 # 夠了之後，掉到 lane_min × 這個以下才再橫移（避免來回切換）
        slow_lane: float = 2.0                  # 還差這麼多個寬以內就用 sway_slow，減少滑過頭
        sway_slow: float = 0.15                 # 要比 T200 死區大
        near_width: float = 0.045               # 框到這麼寬、空間還不夠：不前進
        surge: float = 0.3                      # 實機水下定深 0.30 m/s（2026-12-12 的 DVL）
        sway: float = 0.3
        lost_s: float = 0.7                     # 這麼久沒看到才算看不到
        sway_s: float = 7.0                     # 空間還不夠就跟丟：往外橫移累計到這麼多秒
        pass_s: float = 15.0                    # flare 離開畫面後固定再直走幾秒（約 4.5 m；改 surge 要跟著改）
        timeout: float = 90.0                   # 超過、而且 flare 還在前面看得到：結束，回去重新對準門
        labels: list = dataclasses.field(default_factory=lambda: ['orange_flare'])
        gate_labels: list = dataclasses.field(default_factory=lambda: list(GATE_LABELS))
        gate_ratio: float = 10.0                # 門寬 / flare 寬 = 1.5 m / 0.15 m（用實際的框量過再改）
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        see_width: float = 0.018                # 框比這個窄不看

    @classmethod
    def check(cls, params):
        if params.get('side', 0.0) not in (0, 1, -1):
            raise ValueError(f'side 要是 0（自己挑）、1（右）或 -1（左），拿到 {params.get("side")!r}')
        for k in ('lane_min', 'surge', 'sway', 'pass_s', 'gate_ratio'):
            if k in params and params[k] <= 0:
                raise ValueError(f'{k} 要是正數')

    def on_start(self, snap):
        p = self.p
        self.yaw = self.hold.target_yaw
        g = p.gate if math.isfinite(p.gate) else 0.0
        self.side = p.side or pick_side(p.lane, g, p.lane_min, p.prefer)
        self.where = '右' if self.side > 0 else '左'
        self.gate = p.gate if math.isfinite(p.gate) else None   # 最後看到的門中線
        self.gate_ref = p.lane                                  # 那時 flare 的 lane
        self.track = FlareTrack()
        self.track.width = p.width
        self.last_lane, self.last_offset, self.seen_t = p.lane, p.offset, snap.now
        self.clear = False              # 旁邊的空間夠了
        self.pass_t = None              # 開始盲走的時間
        self.swayed = 0.0               # 累計往外橫移幾秒
        self.t_prev = snap.now
        self.outputs = {'dodge_side': self.side}        # 往哪邊繞的：繞完要重新找目標時，從反方向找（ScanFor）

    def gate_now(self):
        """門中線現在在船的哪邊（幾個 flare 寬，右正左負）；沒看過門就 None。
        最後看到門之後船又橫移了多少，用 flare 的 lane 變化補回來（橫移時兩者變一樣多）。"""
        return None if self.gate is None else self.gate + self.last_lane - self.gate_ref

    def set_gate_bearing(self):
        g = self.gate_now()
        if g is not None:               # 沒看過門就不輸出：沿用 FindGate 找到的方位。CenterGate 只看正負
            side = -self.side if abs(g) < 1.0 else math.copysign(1.0, g)    # 幾乎在正前方、分不出來：往反側
            self.outputs['gate_bearing'] = self.yaw + 45.0 * side

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        dt, self.t_prev = snap.now - self.t_prev, snap.now
        stop = Command(0.0, 0.0, depth, self.yaw)
        out = Command(0.0, self.side * p.sway, depth, self.yaw)
        ahead = Command(p.surge, 0.0, depth, self.yaw)
        s = self.track.update(snap, p.labels, p.camera, p.min_score, p.max_age, p.see_width, self.last_offset)
        if s is not None:
            self.seen_t, self.last_offset, self.last_lane = snap.now, self.track.offset, self.track.lane
            self.pass_t = None          # 又看到了：回去照畫面走
        g = gate_lane(snap, p.gate_labels, p.camera, p.min_score, p.max_age, p.gate_ratio)
        if g is not None:
            self.gate, self.gate_ref = g, self.last_lane
        if self.elapsed(snap) > p.timeout and self.pass_t is None and snap.now - self.seen_t <= p.lost_s:
            self.set_gate_bearing()
            return self.succeed(f'{p.timeout:g} 秒還沒繞過，flare 還在前面：重新對準門，繼續任務', stop)
        room = -self.side * self.last_lane      # flare 在繞行方向的反側有幾個 flare 寬
        if self.pass_t is None and snap.now - self.seen_t > p.lost_s:
            # 看不到：從該出去的那一側離開畫面（或空間已經夠）才算正常
            if self.clear or self.swayed >= p.sway_s:
                self.pass_t = snap.now
            else:                       # 空間還不夠就跟丟：不前進，橫移補滿 sway_s 秒
                self.swayed += dt
                self.feedback = f'往{self.where}繞，看不到 flare，再橫移（{self.swayed:.1f}/{p.sway_s:g} s）'
                return out
        if self.pass_t is not None:
            left = p.pass_s - (snap.now - self.pass_t)
            self.feedback = f'從旁邊經過，剩 {left:.1f} s'
            if left > 0:
                return ahead
            self.set_gate_bearing()
            return self.succeed(f'閃過了：往{self.where}繞', stop)
        self.clear = room >= p.lane_min * (p.lane_keep if self.clear else 1.0)
        self.feedback = f'往{self.where}繞：flare 在旁邊 {room:.1f}/{p.lane_min:g} 個寬、框寬 {self.track.width:.3f}'
        if self.clear:
            return ahead
        self.swayed += dt
        sway = p.sway_slow if p.lane_min - room < p.slow_lane else p.sway
        surge = 0.0 if self.track.width >= p.near_width else p.surge
        return Command(surge, self.side * sway, depth, self.yaw)
