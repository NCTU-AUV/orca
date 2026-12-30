"""推算位置（dead reckoning）與 flare 地圖。不 import ROS，可以單獨測。

水平方向沒有感測器（沒有 DVL、GPS），只能用「送出去的推力 × 時間」推算：
- 速度跟推力成正比（扣掉 T200 的死區），一階延遲 tau 秒才跟上；
- 沿著當下的航向（飛控回報的）積分成位置。
誤差會隨走的距離累積（推力和速度的比例不準、水流、碰撞），所以只拿來「大概往那邊走、走到附近再用相機找」，
不拿來對準。速度的比例在 config/orca.yaml 的 odometry（模擬用 rosbag 的真值校正過，實機要在水池量）。

座標（zero 框）：歸零時的船頭為 +x、右舷為 +y，單位 m；航向 0 = +x、順時針為正（跟目標航向同一個框），
原點是開始送 DEPTH_HOLD 指令時的位置（解鎖前船不動，等於歸零的位置）。

flare 地圖：前視相機每一幀的紅黃藍、橘色 flare，估得出距離（tasks/flare.py 的 flare_distance）就換算成
zero 框的位置，同一個 label 的多次觀測取平均。跟舊的平均差太遠（> jump_m，flare 被撞走、或之前看錯）時改用新的。
轉向太快時（航向內插不準）不記。
"""
import dataclasses
import math

from .tasks.flare import FLARE_LABELS, flare_distance, too_tall

MAP_LABELS = FLARE_LABELS + ['orange_flare']


@dataclasses.dataclass
class OdomConfig:
    speed_surge: float = 1.0        # 推力 1.0 時的前進速度 [m/s]（扣掉死區之後線性）
    speed_sway: float = 1.0         # 推力 1.0 時的橫移速度 [m/s]
    deadband: float = 0.05          # |推力| ≤ 這個當作 0（T200 死區）
    tau: float = 1.5                # 速度跟上推力的時間常數 [s]
    floor: float = 2.0              # 池深 [m]（估 flare 距離用）
    cam_offset: float = 0.2         # 相機實際深度 = 深度讀數 + 這個 [m]
    pole_max: float = 1.15          # 實際高度超過這個的紅黃藍 flare 不記（橘色被認錯）
    map_max_dist: float = 7.0       # 只記這個距離內的觀測 [m]（遠的距離估得不準）
    max_turn_rate: float = 10.0     # 航向變化超過這個 [deg/s] 不記
    jump_m: float = 2.5             # 新觀測跟舊位置差超過這個 [m]：當作 flare 換位置了，重來
    max_n: int = 20                 # 平均最多算幾筆（之後新的觀測權重不再變小）


@dataclasses.dataclass
class MapEntry:
    x: float
    y: float
    n: int
    t: float


def describe_flares(flare_map):
    """flare 地圖 → 給人看的一行；沒看過任何 flare 是空字串。"""
    return '；'.join(f'{label} {"前" if x >= 0 else "後"} {abs(x):.1f} m、{"右" if y >= 0 else "左"} {abs(y):.1f} m（{n} 次）'
                    for label, (x, y, n) in sorted(flare_map.items()))


class Localizer:
    def __init__(self, cfg=None):
        self.cfg = cfg or OdomConfig()
        self.x = self.y = 0.0
        self.u = self.v = 0.0           # 機體座標的速度（前、右）[m/s]
        self.t = None
        self.last_heading = None
        self.flares = {}                # label → MapEntry
        self.seen_frames = {}           # 相機 → 最後處理的 frame seq

    @property
    def pose(self):
        return (self.x, self.y)

    def _speed(self, cmd, scale):
        c = self.cfg
        if abs(cmd) <= c.deadband:
            return 0.0
        return scale * (cmd - math.copysign(c.deadband, cmd)) / (1.0 - c.deadband)

    def update(self, now, heading, cmd=None):
        """每一步呼叫：cmd 是這一步送出去的 Command（沒在送 DEPTH_HOLD 時給 None，速度歸 0）。"""
        dt = 0.0 if self.t is None else max(0.0, min(0.5, now - self.t))
        self.t = now
        c = self.cfg
        if cmd is None or not math.isfinite(heading):
            self.u = self.v = 0.0
            return
        want_u = self._speed(cmd.surge, c.speed_surge)
        want_v = self._speed(cmd.sway, c.speed_sway)
        k = min(1.0, dt / c.tau) if c.tau > 0 else 1.0
        self.u += (want_u - self.u) * k
        self.v += (want_v - self.v) * k
        h = math.radians(heading)
        self.x += (self.u * math.cos(h) - self.v * math.sin(h)) * dt
        self.y += (self.u * math.sin(h) + self.v * math.cos(h)) * dt

    def observe(self, snap, camera='front'):
        """把前視最新一幀看到的 flare 記進地圖（每一幀只處理一次）。"""
        c = self.cfg
        turning = False
        if self.last_heading is not None and math.isfinite(snap.heading):
            h0, t0 = self.last_heading
            if snap.now > t0:
                rate = abs((snap.heading - h0 + 180.0) % 360.0 - 180.0) / (snap.now - t0)
                turning = rate > c.max_turn_rate
        if math.isfinite(snap.heading):
            self.last_heading = (snap.heading, snap.now)
        frame = snap.frames.get(camera)
        if frame is None:
            return
        seq, _, sightings = frame
        if self.seen_frames.get(camera) == seq:
            return
        self.seen_frames[camera] = seq
        if turning:
            return
        cam = snap.depth + c.cam_offset
        for s in sightings:
            if s.label not in MAP_LABELS or not math.isfinite(s.abs_bearing):
                continue
            if s.label != 'orange_flare' and too_tall(s, snap, c.floor, c.pole_max, c.cam_offset):
                continue
            d = flare_distance(s, cam, c.floor, 1.5 if s.label == 'orange_flare' else 0.8)
            if not (math.isfinite(d) and d <= c.map_max_dist):
                continue
            b = math.radians(s.abs_bearing)
            self.add(s.label, self.x + d * math.cos(b), self.y + d * math.sin(b), snap.now)

    def add(self, label, x, y, t):
        e = self.flares.get(label)
        if e is None or math.hypot(x - e.x, y - e.y) > self.cfg.jump_m:
            self.flares[label] = MapEntry(x, y, 1, t)
            return
        n = min(e.n + 1, self.cfg.max_n)
        e.x += (x - e.x) / n
        e.y += (y - e.y) / n
        e.n, e.t = n, t

    def flare_map(self):
        """給 Snapshot 用：{label: (x, y, 觀測次數)}。"""
        return {k: (e.x, e.y, e.n) for k, e in self.flares.items()}
