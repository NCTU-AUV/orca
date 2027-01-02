"""撞柱（Communication & Localization）用的執行器：找 flare（ScanFor、Search）、接近 flare（ApproachFlare、ChaseFlare）。

行為樹（trees/flare_hit.yaml），每一支：
  PickFlare（任務層，決定顏色）→ Search（原地掃一圈，沒看到就照 legs 走一段再掃）
  → ChaseFlare（往前走、轉 yaw 把柱子放在畫面正中間，離開畫面後再往前幾秒，不看距離）→ MarkHit，接著找下一支。
  深度全程固定（行為樹的 depth）
只撞一支的測試（trees/flare_single.yaml）：ScanFor 找到 → ChaseFlare，撞法一樣，但不管顏色：看到柱子（包括橘色）就撞

距離：flare 立在池底、高度已知，用框下緣（池底）或上緣（頂端）的俯角和相機深度估（flare_distance）。
桿子只有 1.6 cm 粗，框寬不可靠；框高在相機比 flare 頂端高時會先變大再變小（下半截出畫面），也不能當遠近。

偵測距離（2026-12-03 模擬 detect_sweep，水下效果開）：紅 flare 連續偵測到約 4 m，黃、藍約 6 m，
橘色約 8 m。所以從遠處原地掃一圈常常什麼都看不到，要走一段再掃（Search 的 legs）。

橘色 flare（撞到會立即 abort）只看偵測模型給的 label（orange_flare），不用框的幾何量高度來猜：
模型把橘色認成 yellow_flare 時（2026-12-03 模擬同一次 sweep 29 次）就當成黃的，要靠模型改善。
池深（floor）、相機深度的補償（cam_offset）只在 config/orca.yaml 的 odometry 設：執行器的參數
沒給（None）時由 TaskRunner.start() 填那一份，跟 flare 地圖一致。
"""
import dataclasses
import math
import statistics

from ..vehicle import Command, wrap
from .base import Status, Task, _labels, is_number, tracked
from .basic import Cruise, TurnTo

FLARE_LABELS = ['red_flare', 'yellow_flare', 'blue_flare']


def flare_distance(s, cam_depth, floor, size=0.8):
    """立在池底、高 size 的 flare 的水平距離 [m]，估不出來時 NaN。
    下緣沒被切到：池底的俯角 → d = (池深 − 相機深度) / tan(俯角)。
    下緣被切到（太近、相機在 flare 頂端上方）：用頂端 → d = (頂端深度 − 相機深度) / tan(俯角)。
    水下折射會把 tan 放大（平面視窗約 1.33 倍），實機的內參要在水裡校正，不然距離會估短。"""
    if not math.isfinite(cam_depth):
        return math.nan
    if not s.clip_bottom and math.isfinite(s.elev_bottom) and s.elev_bottom < -1.0 and floor - cam_depth > 0.05:
        return (floor - cam_depth) / math.tan(math.radians(-s.elev_bottom))
    top = floor - size
    if not s.clip_top and math.isfinite(s.elev_top) and s.elev_top < -1.0 and top - cam_depth > 0.1:
        return (top - cam_depth) / math.tan(math.radians(-s.elev_top))
    return math.nan


def actual_height(label):
    """柱子的實際高度 [m]（rulebook：橘色 1.5 m，紅黃藍 0.8 m），只用來比誰近。"""
    return 1.5 if label == 'orange_flare' else 0.8


def blocking(snap, target, p):
    """前進方向上比目標近的障礙物（avoid 的 label，例如橘色 flare），沒有就 None。
    p：ApproachFlare 的參數。遠近用「框高 / 實際高度」比，不估距離。"""
    for a in snap.sightings(_labels(p.avoid), p.camera, p.max_age, p.min_score):
        closer = a.height / p.avoid_size > target.height / p.target_size
        if abs(a.bearing) <= p.avoid_bearing and closer:
            return a
    return None


class ScanFor(Task):
    """原地轉一圈找 labels：每轉 step 度停下來，等航向穩定 settle_s 秒，再看 dwell_s 秒。

    只在停住的時候看：轉向中的絕對方位內插誤差大（遙測 20 Hz，但 mavros 拉參數時只有約 5 Hz）；
    細的 flare 轉動時也容易糊掉。
    一次停留中某個 label 出現 ≥ min_hits 幀才算看到，記下它的絕對方位（中位數）與框高。
    同一個 label 在相鄰兩次停留都看到時，留畫面上比較靠中央的那次（方位比較準）。

    - labels 只有一個：看到就停，不用轉完。
    - labels 有好幾個（沒有順序，最近的先撞）：轉完 sweep 度，挑最近的（flare_distance）。
      stop_on_seen：不轉完，哪個方向先看到就停（同一個方向看到好幾支才挑最近的）。
    挑定之後把目標航向設成它的絕對方位、outputs['flare_target'] = [挑到的 label]，成功；
    之後的 AlignTo 再細修。轉完都沒看到：失敗。

    預設往右轉。away_from：剛往哪邊繞過障礙物（+1 右、−1 左、0 沒有），從反方向開始找：往右繞之後目標在左邊，
    往右找幾乎要轉一整圈。行為樹給 '@dodge_side'（AvoidObstacle）。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: list(FLARE_LABELS))
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        step: float = 45.0              # 每次轉幾度（前視水平視角：模擬 56°、D435i 69°，45° 有重疊）
        sweep: float = 360.0            # 總共看多大的範圍（從開始的航向往右轉）
        turn_tol: float = 5.0           # 航向誤差在這以內算轉到了 [deg]（飛控的航向常常停在差 2～3° 的地方，
                                        # 2026-12-03 模擬：目標 +148°、停在 +151°）
        settle_s: float = 0.3           # 轉到之後再等這麼久才開始看
        dwell_s: float = 1.0            # 每個方向看幾秒（15 fps 的偵測約 15 幀）
        min_hits: int = 3               # 一次停留至少看到幾幀才算
        stop_on_seen: bool = False      # labels 有好幾個時，看到任何一個就停，不轉完一圈
        turn_timeout: float = 8.0       # 一步轉這麼久還沒轉到：不等了，照樣在這裡看
        # 這兩個不給就用 config/orca.yaml 的 odometry（見檔頭）
        floor: float = None             # 池深 [m]（估 flare 的距離、挑最近的用；0 = 不估，比框高）
        cam_offset: float = None        # 相機的實際深度 = 深度讀數 + 這個 [m]（歸零時船浮在水面，相機已經在水面下；
                                        # 模擬的船原點浮在 0.21 m）
        away_from: float = 0.0          # +1：往左轉著找；0、−1：往右

    @classmethod
    def check(cls, params):
        v = params.get('away_from', 0.0)
        if is_number(v) and v not in (0, 1, -1):
            raise ValueError(f'away_from 要是 0、1（剛往右繞）或 -1（剛往左繞），拿到 {v!r}')

    def on_start(self, snap):
        self.yaw0 = self.hold.target_yaw
        self.turn = -1.0 if self.p.away_from > 0 else 1.0
        self.k = 0
        self.n = max(1, math.ceil(self.p.sweep / self.p.step - 1e-9))
        self.phase, self.t_phase = 'turn', snap.now
        self.found = {}                 # label → dict(abs_bearing, height, off, hits)

    def target(self):
        return wrap(self.yaw0 + self.turn * self.k * self.p.step)

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        cmd = Command(0.0, 0.0, depth, self.target())
        labels = _labels(p.labels)
        if self.phase == 'turn':
            err = wrap(snap.heading - self.target()) if math.isfinite(snap.heading) else math.nan
            self.feedback = f'轉到 {self.target():+.0f}°（第 {self.k + 1}/{self.n} 個方向）'
            if self.held(abs(err) <= p.turn_tol, snap.now, p.settle_s):
                self.phase, self.t_phase, self.hits = 'dwell', snap.now, {}
            elif snap.now - self.t_phase > p.turn_timeout:
                self.phase, self.t_phase, self.hits = 'dwell', snap.now, {}    # 差一點：照樣看（框的方位用絕對方位，不受影響）
            return cmd

        # dwell：收這段時間拍到的偵測（每一幀只收一次）
        for s in snap.sightings(labels, p.camera, p.max_age, p.min_score):
            if s.t < self.t_phase or not math.isfinite(s.abs_bearing) or s.frame in self.hits.get(s.label, {}):
                continue
            self.hits.setdefault(s.label, {})[s.frame] = s
        seen = ', '.join(f'{lbl} {len(v)}' for lbl, v in self.hits.items()) or '沒看到'
        self.feedback = f'看 {self.target():+.0f}°（第 {self.k + 1}/{self.n} 個方向）：{seen}'
        if snap.now - self.t_phase < p.dwell_s:
            return cmd
        for lbl, frames in self.hits.items():
            if len(frames) < p.min_hits:
                continue
            ss = list(frames.values())
            dists = [d for d in (flare_distance(s, snap.depth + p.cam_offset, p.floor) for s in ss)
                     if math.isfinite(d)]
            cand = dict(abs_bearing=statistics.median(s.abs_bearing for s in ss),
                        height=statistics.median(s.height for s in ss),
                        dist=statistics.median(dists) if dists else math.nan,
                        off=statistics.median(abs(s.offset_x) for s in ss), hits=len(ss))
            prev = self.found.get(lbl)
            if prev is None or cand['off'] < prev['off']:
                self.found[lbl] = cand
        if self.found and (len(labels) == 1 or p.stop_on_seen):
            return self.pick(depth)
        self.k += 1
        self.phase, self.t_phase = 'turn', snap.now
        if self.k >= self.n:
            if self.found:
                return self.pick(depth)
            return self.fail(f'轉了 {p.sweep:g}° 沒看到 {"/".join(labels)}', cmd)
        return Command(0.0, 0.0, depth, self.target())

    def pick(self, depth):
        # 最近的：估得出距離的比距離；估不出來的（少見）排在後面、比框高
        def key(kv):
            f = kv[1]
            return (0, f['dist']) if math.isfinite(f['dist']) else (1, -f['height'])
        lbl, f = min(self.found.items(), key=key)
        self.outputs = {'flare_target': [lbl]}
        desc = lambda v: f'約 {v["dist"]:.1f} m' if math.isfinite(v['dist']) else f'框高 {v["height"]:.2f}'  # noqa: E731
        others = '，'.join(f'{k} {desc(v)}' for k, v in self.found.items() if k != lbl)
        return self.succeed(f'{lbl} 在 {f["abs_bearing"]:+.1f}°（{desc(f)}）' + (f'；其他：{others}' if others else ''),
                            Command(0.0, 0.0, depth, f['abs_bearing']))


class Area:
    """可以走的範圍：泳池（arena）座標的長方形，換算成 zero 框（localizer.py）來判斷。

    origin：歸零（出發）時船在 arena 的位置 (x, y)；假設那時船頭朝 arena +y（起始區、START=drop 都是）。
    所以 zero 框的 +x（船頭）= arena +y、+y（右舷）= arena +x：arena = (ox + y, oy + x)。
    bounds：[xmin, xmax, ymin, ymax]（arena）。origin 或 bounds 沒給：不限制。
    """

    def __init__(self, origin, bounds):
        self.ok = bool(origin) and bool(bounds)
        if self.ok:
            self.ox, self.oy = (float(v) for v in origin)
            self.x0, self.x1, self.y0, self.y1 = (float(v) for v in bounds)

    def to_arena(self, x, y):
        return self.ox + y, self.oy + x

    def inside(self, x, y):
        if not self.ok:
            return True
        ax, ay = self.to_arena(x, y)
        return self.x0 <= ax <= self.x1 and self.y0 <= ay <= self.y1

    def ahead_ok(self, pose, heading, look):
        """從 pose 往 heading 走 look 公尺還在範圍內（或者本來就在外面、這一步是往裡面走）。"""
        if not self.ok or not math.isfinite(heading):
            return True
        h = math.radians(heading)
        nx, ny = pose[0] + look * math.cos(h), pose[1] + look * math.sin(h)
        if self.inside(nx, ny):
            return True
        return not self.inside(*pose) and self._outside_by(nx, ny) < self._outside_by(*pose)

    def _outside_by(self, x, y):
        ax, ay = self.to_arena(x, y)
        return max(self.x0 - ax, ax - self.x1, 0.0) + max(self.y0 - ay, ay - self.y1, 0.0)


class GoToPoint(Task):
    """照推算的位置（Snapshot.pose）往 zero 框的 (x, y) 走：船頭一直轉向那個點，偏差 ≤ turn_tol 度才前進，
    距離 ≤ arrive 就成功。位置是推算的、會有誤差，到了之後要用相機再找。"""

    @dataclasses.dataclass
    class Params:
        x: float
        y: float
        surge: float = 0.25
        arrive: float = 2.5
        turn_tol: float = 15.0

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        px, py = snap.pose
        dx, dy = p.x - px, p.y - py
        d = math.hypot(dx, dy)
        bearing = math.degrees(math.atan2(dy, dx))
        self.feedback = f'往 ({p.x:+.1f}, {p.y:+.1f}) 走，還有約 {d:.1f} m'
        if d <= p.arrive:
            return self.succeed(f'到了 ({p.x:+.1f}, {p.y:+.1f}) 附近（推算 {d:.1f} m）', Command(0.0, 0.0, depth, bearing))
        err = wrap(snap.heading - bearing) if math.isfinite(snap.heading) else math.inf
        return Command(p.surge if abs(err) <= p.turn_tol else 0.0, 0.0, depth, bearing)


class Search(Task):
    """找 labels：
    1. 地圖上有（之前看過，Snapshot.flare_map）而且推算在 map_near 公尺外：先往那裡走（GoToPoint），到了再掃。
       走到一半被擋下來、掃完沒看到：再往那裡走，最多 map_tries 次。
    2. 原地 ScanFor。
    3. 沒看到：照 legs 一段一段走（轉到 yaw、以 surge 走 seconds 秒），每走完一段再掃一次。
    任何一次掃到就成功（outputs 同 ScanFor），legs 走完都沒掃到就失敗。

    legs：[[yaw, seconds], ...]，yaw 是相對歸零時的航向（跟 TurnTo 一樣）。
    掃描的參數（step、dwell_s…）跟 ScanFor 一樣。

    走的時候（legs、往地圖上的點）一直看：
    - 看到目標持續 see_s 秒：停下來原地掃（掃到就成功）。
    - 前方 ± block_bearing 度內、估約 block_dist 公尺內有別的 flare（紅黃藍）：
      停下來原地掃，不撞它（深度固定時船身跟 flare 一樣高；照順序時順手撞掉別支會丟掉 60 分）。
      ignore 裡的（已經撞過的，行為樹給 '@flares_hit'）不擋：撞倒的 flare 躺在旁邊還認得出來，
      2026-12-03 模擬撞完藍的之後一直被它擋住、走不回黃的那邊。
    - 推算的位置再往前 look_ahead 公尺會出 bounds（arena 座標，見 Area）：這段不走了（不撞池壁、不回到門的另一邊）。
      剛開始走就出界的那段直接跳過、不掃。還在轉頭（沒有往前）時不算：盲衝過 flare 之後船頭常常朝著界外，
      一轉頭就被取消的話走不到地圖上的下一支。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: list(FLARE_LABELS))
        legs: list = dataclasses.field(default_factory=list)
        surge: float = 0.25
        camera: str = 'front'
        min_score: float = 0.5
        step: float = 45.0
        dwell_s: float = 1.0
        min_hits: int = 3
        floor: float = None             # 這兩個同 ScanFor：不給就用 config/orca.yaml 的
        cam_offset: float = None
        see_s: float = 0.3              # 走的時候看到目標多久就停下來掃
        block_bearing: float = 20.0     # 走的時候前方這個角度內 [deg]
        block_dist: float = 1.5         # 有別的 flare 在這個距離內 [m] 就停下來
        ignore: list = dataclasses.field(default_factory=list)   # 不當成障礙物的 label（撞過的）
        use_map: bool = True
        map_tries: int = 3              # 往地圖上的點最多走幾次
        map_near: float = 4.0           # 地圖上的目標推算在這個距離內：直接原地掃，不先走過去 [m]
        arrive: float = 2.5             # 往地圖上的點走到推算這個距離內就停下來掃 [m]
        go_timeout: float = 90.0        # 往地圖上的點最多走幾秒
        origin: list = dataclasses.field(default_factory=list)  # 出發時船在 arena 的 (x, y)
        bounds: list = dataclasses.field(default_factory=list)  # 可以走的範圍 [xmin, xmax, ymin, ymax]（arena）
        look_ahead: float = 1.0
        min_leg_s: float = 2.0          # 一段走不到這麼久就被切掉（出界）：不掃，直接下一段

    @classmethod
    def check(cls, params):
        # 這三個是各自的池子要用 -p 改的，打錯要在岸上就發現
        def numbers(v, n):
            return isinstance(v, (list, tuple)) and len(v) == n and all(is_number(x) for x in v)
        for leg in params.get('legs', []):
            if not numbers(leg, 2):
                raise ValueError(f'legs 的每一段要是 [yaw, seconds]，拿到 {leg!r}')
        origin, b = params.get('origin', []), params.get('bounds', [])
        if origin and not numbers(origin, 2):
            raise ValueError(f'origin 要是 [x, y]（或 []），拿到 {origin!r}')
        if b and not (numbers(b, 4) and b[0] < b[1] and b[2] < b[3]):
            raise ValueError(f'bounds 要是 [xmin, xmax, ymin, ymax]（或 []），拿到 {b!r}')

    def on_start(self, snap):
        for leg in self.p.legs:
            if not (isinstance(leg, (list, tuple)) and len(leg) == 2):
                raise RuntimeError(f'legs 的每一段要是 [yaw, seconds]，拿到 {leg!r}')
        self.area = Area(self.p.origin, self.p.bounds)
        self.i = 0                      # 走到第幾段（0 = 還沒走 legs）
        self.map_goes = 0
        self.where = '原地'
        target = self.mapped(snap)
        if target is not None:
            self.go(snap, target, self.hold)
        else:
            self.start_sub(snap, self.scan(), self.hold)

    def mapped(self, snap):
        """地圖上離推算位置最近的目標 (label, x, y)，在 map_near 外才回傳；沒有就 None。"""
        if not self.p.use_map or self.map_goes >= self.p.map_tries:
            return None
        px, py = snap.pose
        best = None
        for lbl in _labels(self.p.labels):
            e = snap.flare_map.get(lbl)
            if e is None or not self.area.inside(e[0], e[1]):
                continue
            d = math.hypot(e[0] - px, e[1] - py)
            if best is None or d < best[0]:
                best = (d, lbl, e[0], e[1])
        if best is None or best[0] <= self.p.map_near:
            return None
        return best[1:]

    def go(self, snap, target, hold):
        lbl, x, y = target
        self.map_goes += 1
        self.where = f'往地圖上的 {lbl}（第 {self.map_goes} 次）'
        self.t_sub = snap.now
        self.start_sub(snap, GoToPoint(x=x, y=y, surge=self.p.surge, arrive=self.p.arrive), hold)

    def scan(self):
        p = self.p
        return ScanFor(labels=p.labels, camera=p.camera, min_score=p.min_score, step=p.step,
                       dwell_s=p.dwell_s, min_hits=p.min_hits, floor=p.floor, cam_offset=p.cam_offset)

    def start_sub(self, snap, task, hold):
        self.sub = task
        self.t_sub = snap.now
        task.start(snap, hold.stopped())

    def ahead(self, snap):
        """走的時候前視看到什麼：('target', s)、('block', s) 或 None。"""
        p = self.p
        targets = _labels(p.labels)
        cam = snap.depth + p.cam_offset
        found = None
        ignore = set(_labels(p.ignore))
        for s in snap.sightings(FLARE_LABELS, p.camera, 0.5, p.min_score):
            if s.label in targets:
                found = found or ('target', s)
                continue
            if s.label in ignore:
                continue
            d = flare_distance(s, cam, p.floor)
            near = d <= p.block_dist if math.isfinite(d) else s.clip_bottom
            if abs(s.bearing) <= p.block_bearing and near:
                return 'block', s
        return found

    def next_leg(self, snap, cmd):
        """開始下一段（先轉向）；出界的段跳過。沒有下一段：回傳 False。"""
        while self.i < len(self.p.legs):
            yaw, _ = self.p.legs[self.i]
            self.i += 1
            if self.area.ahead_ok(snap.pose, float(yaw), self.p.look_ahead + 0.5):
                self.where = f'第 {self.i}/{len(self.p.legs)} 段'
                self.start_sub(snap, TurnTo(yaw=float(yaw), tol=5.0, stable_s=0.5), cmd)
                return True
        return False

    def step(self, snap):
        cmd = self.sub.tick(snap)
        self.feedback = f'{self.where} {self.sub.name}：{self.sub.feedback}'
        moving = isinstance(self.sub, (Cruise, GoToPoint))
        if moving and self.sub.status == Status.RUNNING:
            seen = self.ahead(snap)
            stop = None
            if self.held(seen is not None, snap.now, self.p.see_s if seen and seen[0] == 'target' else 0.0):
                kind, s = seen
                stop = '看到目標' if kind == 'target' else f'前面約 {s.bearing:+.0f}° 近處有 {s.label}，不撞它'
            elif cmd.surge > 0 and not self.area.ahead_ok(snap.pose, snap.heading, self.p.look_ahead):
                stop = '再往前會出界'
                if isinstance(self.sub, Cruise) and snap.now - self.t_sub < self.p.min_leg_s:
                    self.sub.status = Status.CANCELED
                    if not self.next_leg(snap, cmd):
                        return self.fail('legs 都出界了', cmd)
                    return cmd.stopped()
            elif isinstance(self.sub, GoToPoint) and snap.now - self.t_sub > self.p.go_timeout:
                stop = f'{self.p.go_timeout:g} 秒還沒走到'
            if stop:
                self.sub.status = Status.CANCELED
                self.where = f'{self.where}（{stop}）'
                self.start_sub(snap, self.scan(), cmd)
                return cmd.stopped()
        if self.sub.status == Status.RUNNING:
            return cmd
        if isinstance(self.sub, ScanFor):
            if self.sub.status == Status.SUCCEEDED:
                self.outputs = self.sub.outputs
                return self.succeed(f'{self.where}掃到：{self.sub.message}', cmd)
            target = self.mapped(snap)          # 掃的時候地圖可能多了東西（例如遠處看到目標）
            if target is not None:
                self.go(snap, target, cmd)
            elif not self.next_leg(snap, cmd):
                return self.fail(f'走完 {len(self.p.legs)} 段都沒掃到 {"/".join(_labels(self.p.labels))}', cmd)
        elif isinstance(self.sub, TurnTo):
            _, seconds = self.p.legs[self.i - 1]
            self.start_sub(snap, Cruise(seconds=float(seconds), surge=self.p.surge), cmd)
        else:                                   # Cruise、GoToPoint 走完
            self.start_sub(snap, self.scan(), cmd)
        return cmd.stopped()


class ApproachFlare(Task):
    """鎖住目前的目標航向往前走，左右用 sway 修，直到估出來的距離（flare_distance）≤ near_dist。

    之後由行為樹用 Cruise 盲衝過去。相機比 flare 頂端高時，下半截出畫面後改用頂端的俯角估距離；
    相機跟頂端差不多高（深度固定在撞的深度時）近處估不出距離：下半截出畫面、而且上一次估的已經
    ≤ lost_near_dist，就當作夠近了。框高在相機高於頂端時會先變大再變小，不拿來判斷遠近。
    「夠近」要在看得到目標的時候連續成立 near_s 秒才成功，一兩幀的誤判不會讓船衝出去。
    左右修正跟 ApproachTarget 一樣看「絕對方位相對鎖住的航向」，不看畫面上的 offset_x。
    跟丟（不管估的距離多近）：lost_grace_s 秒內照原來的 surge 往前（不重新 ramp）；更久就停下來等，
    重新看到才繼續（要再確認一次夠近才衝）；lost_timeout 秒都沒重新看到就失敗，由行為樹「再找一次」。
    以前跟丟時估的已經 ≤ lost_near_dist 就直接當作夠近、衝出去，2026-12-10 模擬兩趟的紅 flare 都是
    這樣衝的（估約 2.1～2.3 m），沒有確認目標還在前面。改成停下來等之後，同一天 seed 8 在 2～3 m
    偵測時有時無，每掉一幀就停、surge 從 0 重新 ramp，surge 一直在 0.01～0.06（推進器死區）不動，
    90 秒逾時，所以加了 lost_grace_s。
    until_lost：不看 near_dist，看得到就一直往前，直到連續
    lost_grace_s 秒看不見才成功（接著盲衝）。只有上一次估的 ≤ lost_near_dist、或最後一幀的下半截已經出畫面，
    才算「太近所以看不見」；還遠就看不見的是偵測不穩，照上面的跟丟處理（停下來等，等不到就失敗，不衝）。
    until_lost 時，離柱子 straight_dist 以內連續 near_s 秒之後就不再平移，照鎖住的航向直直往前。約 2 m 內下半截
    出畫面、相機估不出距離，改用最後一次估的距離減掉之後推算往前走了多少（Snapshot.pose）；一直估不出距離的話，
    下半截出畫面就算。為什麼不一直平移：越近方位差跳得越大，2026-12-30 模擬最後 1 秒從 1° 跳到 9°，sway 衝到上限，
    差點從旁邊滑過去。
    track_min_score ≥ 0：鎖住的航向 ± track_gate 度內，分數 track_min_score 以上的框也收（base.tracked），
    track_skip 裡的 label 除外。
    一開始 find_timeout 秒都沒看到：失敗。

    障礙物（碰到就 abort 的橘色 flare）：avoid 的 label，在前進方向 ± avoid_bearing 度內、
    而且比目標近（框高 / 實際高度比較大）：停下來、失敗。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['red_flare'])
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        surge: float = 0.2
        surge_ramp_s: float = 2.0
        sway_gain: float = 0.06         # sway = sway_gain × 方位差 [deg]
        sway_min: float = 0.1           # 小於這個 T200 不出力
        sway_max: float = 0.3
        sway_deadband: float = 1.0
        forward_bearing_max: float = 10.0   # 方位差超過這個 [deg] 先停下來平移
        near_dist: float = 2.0          # 估的距離 ≤ 這個 [m] 算夠近
        near_s: float = 0.3
        until_lost: bool = False        # 不看 near_dist，接近到看不見為止
        straight_dist: float = 1.5      # until_lost：離柱子這麼近 [m] 就不再平移，直直往前
        lost_near_dist: float = 3.0     # 下半截出畫面（估不出距離）時，上一次估的在這以內就算夠近
        lost_timeout: float = 5.0       # 跟丟後最多等幾秒重新看到（2026-12-10 模擬：紅 flare 在 2～3 m 時偵測
                                        # 時有時無，中間斷 2～3.5 s 是常有的）
        lost_grace_s: float = 1.0       # 跟丟這麼久以內照原來的 surge 往前（偵測偶爾掉幾幀）
        track_min_score: float = -1.0   # 鎖住的航向附近放寬到這個分數；< 0 不放寬
        track_gate: float = 5.0         # 放寬的範圍：鎖住的航向 ± 這個 [deg]
        track_skip: list = dataclasses.field(default_factory=list)   # 這些 label 不放寬
        find_timeout: float = 10.0
        target_size: float = 0.8        # 目標的實際高度 [m]
        floor: float = None             # 這兩個同 ScanFor：不給就用 config/orca.yaml 的
        cam_offset: float = None
        avoid: list = dataclasses.field(default_factory=lambda: ['orange_flare'])
        avoid_size: float = 1.5
        avoid_bearing: float = 15.0

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        self.seen_t = None
        self.last_dist = math.inf
        self.dist_pose = None           # 估 last_dist 那時的推算位置
        self.last_clipped = False       # 最後看到的那一幀，下半截出畫面了
        self.straight = False           # until_lost 的最後一段：不再平移
        self.go_t = None                # 這次開始往前（一開始、或跟丟後重新看到）的時間，surge 從這裡重新 ramp
        self.last_surge = 0.0

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        labels = _labels(p.labels)
        s = tracked(snap, labels, p.camera, p.max_age, p.min_score, p.track_min_score, p.track_gate, self.yaw,
                    skip=_labels(p.track_skip))
        if s is None:
            self.held(False, snap.now, 0)
            if self.seen_t is not None and snap.now - self.seen_t <= p.lost_grace_s:
                self.feedback = f'掉幀 {snap.now - self.seen_t:.1f} s（上次估約 {self.last_dist:.1f} m），照樣往前'
                return Command(self.last_surge, 0.0, depth, self.yaw)
            if p.until_lost and self.seen_t is not None and (
                    self.last_dist <= p.lost_near_dist or self.last_clipped):
                clipped = '、下半截出畫面' if self.last_clipped else ''
                return self.succeed(f'看不見了（上次估約 {self.last_dist:.1f} m{clipped}），當作夠近了', stop)
            self.go_t = None
            self.last_surge = 0.0
            if self.seen_t is None:
                self.feedback = f'找 {"/".join(labels)}（{self.elapsed(snap):.1f} s 沒看到）'
                if self.elapsed(snap) > p.find_timeout:
                    return self.fail('前視沒看到目標', stop)
                return stop
            lost = snap.now - self.seen_t
            self.feedback = f'跟丟 {lost:.1f} s（上次估約 {self.last_dist:.1f} m），停下來等重新看到'
            if lost > p.lost_timeout:
                return self.fail(f'跟丟 {p.lost_timeout:g} 秒沒重新看到（上次估約 {self.last_dist:.1f} m），不衝', stop)
            return stop
        self.seen_t = snap.now
        self.go_t = snap.now if self.go_t is None else self.go_t
        dist = flare_distance(s, snap.depth + p.cam_offset, p.floor, p.target_size)
        if math.isfinite(dist):
            self.last_dist, self.dist_pose = dist, snap.pose
        self.last_clipped = s.clip_bottom
        rel = wrap(s.abs_bearing - self.yaw) if math.isfinite(s.abs_bearing) else s.bearing
        self.feedback = f'{s.label} 方位差 {rel:+.1f}°、估約 {dist:.1f} m（{s.score:.2f}）'
        blocker = blocking(snap, s, p)
        if blocker is not None:
            return self.fail(f'{blocker.label} 擋在前面（方位 {blocker.bearing:+.1f}°、框高 {blocker.height:.2f}），'
                             '可能是橘色 flare', stop)
        clipped_near = not math.isfinite(dist) and s.clip_bottom and self.last_dist <= p.lost_near_dist
        near = (math.isfinite(dist) and dist <= p.near_dist) or clipped_near
        if not p.until_lost and self.held(near, snap.now, p.near_s):
            if clipped_near:
                return self.succeed(f'下半截出畫面，上次估約 {self.last_dist:.1f} m，當作夠近了', stop)
            return self.succeed(f'夠近了：估約 {dist:.1f} m、方位差 {rel:+.1f}°', stop)
        ramp = (snap.now - self.go_t) / p.surge_ramp_s if p.surge_ramp_s > 0 else 1.0
        surge = p.surge * min(1.0, ramp)
        left = self.dist_left(snap)
        close = left <= p.straight_dist if math.isfinite(left) else s.clip_bottom
        if p.until_lost and self.held(close, snap.now, p.near_s):
            self.straight = True
        if self.straight:
            self.feedback += '，直直往前'
            self.last_surge = surge
            return Command(surge, 0.0, depth, self.yaw)
        sway = 0.0
        if abs(rel) >= p.sway_deadband:
            sway = math.copysign(min(max(p.sway_gain * abs(rel), p.sway_min), p.sway_max), rel)
        if abs(rel) > p.forward_bearing_max:
            surge = 0.0
        self.last_surge = surge
        return Command(surge, sway, depth, self.yaw)

    def dist_left(self, snap):
        """離柱子還有多遠 [m]：最後一次估的距離，減掉之後沿航向推算走了多少。沒估過是 inf。"""
        if self.dist_pose is None:
            return math.inf
        yaw = math.radians(self.yaw)
        dx, dy = snap.pose[0] - self.dist_pose[0], snap.pose[1] - self.dist_pose[1]
        return self.last_dist - (dx * math.cos(yaw) + dy * math.sin(yaw))


class ChaseFlare(Task):
    """看著柱子往前走，轉 yaw 把它放在畫面正中間；貼近之後柱子離開畫面，照最後的航向再往前 after_s 秒就成功。

    全程不估距離，也不平移。目標航向 = 柱子的絕對方位（拍攝當下的航向 + 畫面上的方位角），轉到了柱子就在正中間；
    用拍攝當下的航向算，影像晚到也不會轉過頭。一看到就開始往前，不等對準。

    看不見的時候分兩種，看消失之前柱子的底部是不是已經在畫面外（框碰到畫面下緣，near_s 秒內有過就算）：
    - 已經在畫面外：貼近了。照同樣的推力往前，從最後看到的那一幀算起 after_s 秒就成功。又看到了就繼續對準、重新計時。
      2027-01-02 量過：模擬的藍、黃柱離船中心約 0.3 m（快碰到）才看不見，實機 3 趟也都是底部出了畫面、貼上去才看不見。
    - 整支都還在畫面裡：還很遠，只是沒偵測到。不算撞過。先照原來的航向往前（偵測在 2～3 m 常斷 2～3.5 s，
      2026-12-10 模擬，不能一斷就停），rescan_s 秒都沒再看到就停下來重新找。
      2027-01-02 模擬：紅柱在 6 m 外只看到半秒，之後分數 0.2～0.3，舊的寫法往前 6 秒、離 5 m 就記成撞過。
    重新找（find_again）：從現在的航向開始轉一圈（ScanFor，每次轉 scan_step 度，看到就停），找到就轉過去、繼續撞；
    轉完一圈都沒看到才失敗。一開始就沒看到也一樣，只是等的 rescan_s 秒不往前（前一步掃描留下的舊畫面不算看到）。
    一直找不到、撞不到的上限是行為樹那個節點的 timeout：flare_hit 跳過這支，flare_single 上浮。

    不判斷顏色：labels 裡的都當成同一種柱子。同一支柱子的 label 跳來跳去也照樣跟。要撞特定的一支就只給那一個 label
    （flare_hit）；flare_single 給全部，包括橘色。畫面裡有好幾支時，跟方位離現在的目標航向最近的那支；開始跟之後，
    差超過 follow_gate 度的是別支，不跟（撞完之後看到遠處的另一支，不會轉過去）。
    track_min_score、track_gate：分數只有 track_min_score～min_score 的，離目標航向 track_gate 度以內才收；
    track_skip 裡的 label 不放寬。

    外面包 AvoidObstacle 時（flare_single_avoid，繞過去而不是失敗），下面三種情形不用閃（ignores）：
    - 船頭離目標航向超過 dodge_yaw_tol 度：一看到柱子就邊走邊轉，還沒轉到時船頭前面的東西不在路上。
    - 看到的障礙物都沒有比柱子近（closer）：走不到它那裡。柱子看不見時跟最後看到的那一幀比，
      所以柱子被障礙物擋住時照樣會閃。
    - 柱子的下緣已經在畫面外（約 1.5～2.7 m 內）、而且沒有比它近的障礙物，這樣連續 commit_s 秒：之後都不閃了。
      不然撞到柱子後繼續往前，會為了後面的障礙物去閃。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['red_flare'])
        camera: str = 'front'
        min_score: float = 0.5
        max_age: float = 0.5
        surge: float = 0.2              # 整段都用這個推力，看不見之後也是
        surge_ramp_s: float = 2.0       # 一開始 surge 從 0 加到 surge 花幾秒
        after_s: float = 3.0            # 貼近、柱子離開畫面後再往前幾秒（小於 max_age 時等於 max_age）
        track_min_score: float = -1.0
        track_gate: float = 5.0
        track_skip: list = dataclasses.field(default_factory=list)   # 這些 label 不放寬
        follow_gate: float = 20.0       # 開始跟之後，方位離目標航向超過這個 [deg] 的當成別支柱子
        near_s: float = 1.0             # 最後看到之前這麼久以內，柱子底部出過畫面：算貼近了（撞到時柱子會晃，底部偶爾又入鏡）
        rescan_s: float = 5.0           # 還沒貼近就這麼久沒看到：重新轉一圈找（偵測常斷 2～3.5 s，也含轉過去的時間）
        scan_step: float = 45.0         # 重新找的時候每次轉幾度（同 ScanFor 的 step）
        dodge_yaw_tol: float = 5.0      # 以下兩個只有外面包 AvoidObstacle 時用到
        commit_s: float = 0.5

    @classmethod
    def check(cls, params):
        if is_number(params.get('after_s')) and params['after_s'] < 0:
            raise ValueError('after_s 不能是負的')

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        self.scan = None                # 正在重新找（ScanFor），沒有就 None
        self.forget(snap.now)

    def forget(self, wait_t):
        """當成還沒看到過柱子。wait_t：從什麼時候開始等看到柱子。"""
        self.wait_t = wait_t
        self.go_t = None                # 開始往前的時間，surge 從這裡 ramp
        self.seen = None                # 最後一次看到的那筆
        self.clip_t = None              # 最後一次看到柱子底部在畫面外的時間
        self.close_t = None             # 從什麼時候開始「柱子很近、沒有更近的障礙物」
        self.committed = False          # 到柱子前面了，不再閃

    def closer(self, s):
        """障礙物 s 比柱子（最後看到的那一幀）近。用「框高 / 實際高度」比，不估距離。"""
        return s.height / actual_height(s.label) > self.seen.height / actual_height(self.seen.label)

    def ignores(self, snap, obstacles):
        if self.seen is None:
            return False
        if self.committed or not abs(wrap(snap.heading - self.yaw)) <= self.p.dodge_yaw_tol:
            return True
        if any(self.closer(s) for s in obstacles):
            self.close_t = None
            return False
        if not self.seen.clip_bottom:
            self.close_t = None
        elif self.close_t is None:
            self.close_t = snap.now
        elif snap.now - self.close_t >= self.p.commit_s:
            self.committed = True
        return bool(obstacles) or self.committed

    def pick(self, snap):
        """這一幀要跟的柱子：離目標航向最近的那支，沒有就 None。"""
        p = self.p
        lo = p.min_score if p.track_min_score < 0 else min(p.track_min_score, p.min_score)
        strict = _labels(p.track_skip)
        found = []
        for s in snap.sightings(_labels(p.labels), p.camera, p.max_age, lo):
            off = abs(wrap(s.abs_bearing - self.yaw)) if math.isfinite(s.abs_bearing) else abs(s.bearing)
            if s.score < p.min_score and (off > p.track_gate or s.label in strict):
                continue
            if self.seen is not None and off > p.follow_gate:
                continue
            if self.seen is None and s.t < self.wait_t:
                continue                # 剛才掃描時拍的舊畫面不算，轉過來之後要真的再看到
            found.append((off, s))
        return min(found, key=lambda f: f[0])[1] if found else None

    def find_again(self, snap):
        """沒看到柱子：等到 rescan_s 秒還是沒有，就轉一圈找。回傳這一步的指令（不往前）。"""
        p = self.p
        stop = Command(0.0, 0.0, self.hold.target_depth, self.yaw)
        if self.scan is None:
            waited = snap.now - self.wait_t
            self.feedback = f'找 {"/".join(_labels(p.labels))}（{waited:.1f} s 沒看到）'
            if waited <= p.rescan_s:
                return stop
            # 多轉一步，最後回到原來的方向再看一次：柱子最可能在那裡，第一次看的時候可能剛好偵測不到。
            # 不估距離（floor = 0），同一個方向看到好幾支時比框高
            self.scan = ScanFor(labels=p.labels, camera=p.camera, min_score=p.min_score, max_age=p.max_age,
                                step=p.scan_step, sweep=360.0 + p.scan_step, stop_on_seen=True, floor=0.0, cam_offset=0.0)
            self.scan.start(snap, stop)
        cmd = self.scan.tick(snap)
        self.feedback = f'沒看到柱子，重新找：{self.scan.feedback}'
        if self.scan.status == Status.FAILED:
            return self.fail(f'沒看到柱子，重新找也沒有：{self.scan.message}', cmd)
        if self.scan.status == Status.SUCCEEDED:
            self.outputs = self.scan.outputs        # 給了好幾個 label 時，這次找到的可能是別支
            self.yaw, self.scan = cmd.target_yaw, None
            self.forget(snap.now)
        return cmd

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        # 重新找的時候由 ScanFor 決定看到了沒（停住、好幾幀才算），不因為轉頭時的一幀就往前
        s = self.pick(snap) if self.scan is None else None
        if s is not None:
            self.seen = s
            if s.clip_bottom:
                self.clip_t = s.t
            self.go_t = snap.now if self.go_t is None else self.go_t
            if math.isfinite(s.abs_bearing):
                self.yaw = s.abs_bearing
            self.feedback = f'{s.label} 在畫面 {s.bearing:+.1f}°（{s.score:.2f}），目標航向 {self.yaw:+.1f}°'
        elif self.seen is None:
            return self.find_again(snap)
        else:
            gone = snap.now - self.seen.t
            near = self.clip_t is not None and self.seen.t - self.clip_t <= p.near_s
            if not near:
                if gone > p.rescan_s:           # 還很遠，不是撞到了：重新找
                    self.forget(self.seen.t)
                    return self.find_again(snap)
                self.feedback = f'還沒貼近就看不見 {gone:.1f} / {p.rescan_s:g} s，照航向 {self.yaw:+.1f}° 往前'
            else:
                self.feedback = f'貼近後看不見 {gone:.1f} / {p.after_s:g} s，照航向 {self.yaw:+.1f}° 往前'
                if gone >= p.after_s:
                    return self.succeed(f'貼近後柱子離開畫面，又往前走了 {gone:.1f} s（最後在畫面 {self.seen.bearing:+.1f}°、'
                                        f'框高 {self.seen.height:.2f}）', Command(0.0, 0.0, depth, self.yaw))
        ramp = (snap.now - self.go_t) / p.surge_ramp_s if p.surge_ramp_s > 0 else 1.0
        return Command(p.surge * min(1.0, ramp), 0.0, depth, self.yaw)
