"""閃避障礙物（碰到就 abort 的橘色 flare）：左右平移閃過，往前走過它，再平移回原來的前進線。

行為樹用 AvoidObstacle 裝飾節點（bt/behaviours.py）包住會往前走的動作（例如過門的 CenterGate、ApproachGate）。
它每次 tick 先看前視有沒有障礙物擋在前進線上（in_path），有就停掉裡面的動作、跑 Dodge，
閃完再從頭重跑裡面的動作。

擋路的判斷（in_path）：
- label 在 labels 裡（預設 orange_flare），或是紅黃藍 flare 但估出來的實際高度 > pole_max（橘色被認成黃的）；
- 估的水平距離 ≤ trigger_dist，而且離船的前進線（橫向）≤ half_width：橫向 = 距離 × sin(方位角)。
- 距離用框下緣（池底）的俯角估（flare.py 的 flare_distance，橘色高 1.5 m）。太近時框下緣出畫面，
  過門的淺深度（相機比橘色 flare 頂端還高或差不多）上緣也估不出來，這時當作 near_guess 公尺。
  所以 trigger_dist 要比「下緣開始出畫面」的距離遠：相機深 0.5 m、池深 2 m、垂直半視角 27.5° 時約 2.9 m，
  實機 RealSense 的垂直視角比較小，會更遠。

Dodge 的四段（航向全程鎖住，前視相機一直朝前）：
  settle   停下來 settle_s 秒（原本的動作可能還在往前漂）
  shift    往 side 那邊 sway，推算的橫向位移到 shift 公尺。船停推之後還會滑一段（速度一階延遲 tau 秒，
           滑約 速度 × tau），所以用「位移 + 速度 × tau」到了就停推，不然會多偏約半公尺
  forward  往前 surge，推算的前進距離到 forward 公尺（AvoidObstacle 給：估的距離 + past）。
           走的時候前面又看到障礙物擋在前進線上（平移不夠），再多平移一次 shift（最多 extra_shifts 次）
  back     往反方向 sway，平移回原來的前進線（橫向位移回到 0，一樣算進滑行）
位移用推算位置（Snapshot.pose，推力 × 時間，config/orca.yaml 的 odometry），實機要先校正比例。
每一段超過 phase_timeout 秒：失敗。
"""
import dataclasses
import math

from ..vehicle import Command
from .base import Task, _labels
from .flare import FLARE_LABELS, flare_distance, too_tall

ORANGE_SIZE = 1.5       # 橘色 flare 的實際高度 [m]


def in_path(snap, labels, camera, min_score, max_age, trigger_dist, half_width, floor, cam_offset, pole_max,
            near_guess=2.0):
    """前視看到、擋在前進線上最近的障礙物 → (Sighting, 估的距離, 橫向偏移 [m，右舷為正])；沒有就 None。"""
    obstacles = _labels(labels)
    cam = snap.depth + cam_offset
    best = None
    for s in snap.sightings(obstacles + [lbl for lbl in FLARE_LABELS if lbl not in obstacles],
                            camera, max_age, min_score):
        if s.label not in obstacles and not too_tall(s, snap, floor, pole_max, cam_offset):
            continue
        d = flare_distance(s, cam, floor, ORANGE_SIZE)
        if not math.isfinite(d):
            if not s.clip_bottom:
                continue
            d = near_guess              # 框下緣出畫面：已經很近了
        lateral = d * math.sin(math.radians(s.bearing))
        if d <= trigger_dist and abs(lateral) <= half_width and (best is None or d < best[1]):
            best = (s, d, lateral)
    return best


class Dodge(Task):
    """左右平移 shift 公尺閃過障礙物 → 往前 forward 公尺 → 平移回原來的前進線。見檔頭。"""

    @dataclasses.dataclass
    class Params:
        side: float = 1.0               # +1 往右舷平移、-1 往左舷
        shift: float = 1.2              # 平移多遠 [m]
        forward: float = 5.0            # 平移之後往前走多遠 [m]（從開始閃的位置算）
        surge: float = 0.2
        sway: float = 0.3
        settle_s: float = 1.0
        tol: float = 0.05               # 平移的距離差這麼多以內就算到了 [m]
        phase_timeout: float = 30.0
        extra_shifts: int = 1           # 往前走時還看到障礙物擋路，最多再多平移幾次
        labels: list = dataclasses.field(default_factory=lambda: ['orange_flare'])
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        trigger_dist: float = 2.5       # 往前走時重新檢查擋路的距離（比 AvoidObstacle 的近：剛平移完它還在前面）
        half_width: float = 0.7
        floor: float = None             # 這三個同 ScanFor：不給就用 config/orca.yaml 的
        cam_offset: float = None
        pole_max: float = None
        tau: float = None               # 速度跟上推力的時間常數 [s]，不給就用 config/orca.yaml 的 odometry

    @classmethod
    def check(cls, params):
        if params.get('side', 1.0) not in (1, -1, 1.0, -1.0):
            raise ValueError(f'side 要是 1（右）或 -1（左），拿到 {params.get("side")!r}')
        for k in ('shift', 'forward', 'surge', 'sway'):
            if k in params and params[k] <= 0:
                raise ValueError(f'{k} 要是正數')

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        self.origin = snap.pose
        self.side = 1.0 if self.p.side > 0 else -1.0
        self.want = self.p.shift        # 目前要平移到的橫向距離（往前時再平移會加大）
        self.extra = 0
        self.phase, self.t_phase = 'settle', snap.now
        self.prev = (snap.now, 0.0)
        self.v = 0.0                    # 往 side 那邊的橫向速度（推算）[m/s]

    def offset(self, snap):
        """推算位置相對開始閃的地方：(前進, 往 side 那邊的橫向) [m]。"""
        h = math.radians(self.yaw)
        dx, dy = snap.pose[0] - self.origin[0], snap.pose[1] - self.origin[1]
        fwd = dx * math.cos(h) + dy * math.sin(h)
        right = -dx * math.sin(h) + dy * math.cos(h)
        return fwd, right * self.side

    def to(self, phase, snap):
        self.phase, self.t_phase = phase, snap.now

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        fwd, lat = self.offset(snap)
        t0, lat0 = self.prev
        if snap.now > t0:
            self.v += (((lat - lat0) / (snap.now - t0)) - self.v) * 0.5
            self.prev = (snap.now, lat)
        coast = self.v * (p.tau or 0.0)  # 現在停推還會滑多遠
        where = '右' if self.side > 0 else '左'
        if snap.now - self.t_phase > p.phase_timeout:
            return self.fail(f'{self.phase} 超過 {p.phase_timeout:g} 秒（前進 {fwd:.1f} m、橫移 {lat:.1f} m）', stop)
        if self.phase == 'settle':
            self.feedback = f'停下來，準備往{where}平移 {self.want:.1f} m'
            if snap.now - self.t_phase >= p.settle_s:
                self.to('shift', snap)
            return stop
        if self.phase == 'shift':
            self.feedback = f'往{where}平移 {lat:.2f} / {self.want:.1f} m'
            if lat + coast >= self.want - p.tol:
                self.to('forward', snap)
                return stop
            return Command(0.0, self.side * p.sway, depth, self.yaw)
        if self.phase == 'forward':
            self.feedback = f'往前 {fwd:.2f} / {p.forward:.1f} m（橫移 {lat:.2f} m）'
            if fwd >= p.forward:
                self.to('back', snap)
                return stop
            hit = in_path(snap, p.labels, p.camera, p.min_score, p.max_age, p.trigger_dist, p.half_width,
                          p.floor, p.cam_offset, p.pole_max)
            if hit is not None and self.extra < p.extra_shifts:
                self.extra += 1
                self.want += p.shift
                s, d, _ = hit
                self.feedback = f'{s.label} 還在前面（約 {d:.1f} m、方位 {s.bearing:+.1f}°），再往{where}平移'
                self.to('shift', snap)
                return stop
            return Command(p.surge, 0.0, depth, self.yaw)
        # back
        self.feedback = f'平移回前進線，還差 {lat:.2f} m'
        if lat + coast <= p.tol:
            return self.succeed(f'閃過了：往{where}平移 {self.want:.1f} m、往前 {fwd:.1f} m，回到前進線', stop)
        return Command(0.0, -self.side * p.sway, depth, self.yaw)
