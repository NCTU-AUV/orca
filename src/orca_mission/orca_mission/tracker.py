"""flare 追蹤：把每一幀的偵測框整理成「場上有哪幾根桿子、各在哪、什麼顏色」。不 import ROS，可以單獨測。

目前只記錄（track_log.py），任務程式沒有用到，不影響船的動作。

為什麼要這一層：模型每一幀各看各的。2026-12-26 用三亞的實拍影片量，藍桿 90 幀裡有 54 幀（都在遠處）被認成紅色，
而且是連續錯，把每一幀的顏色加起來投票反而更糟；漏幾幀時任務程式就當成目標不見了。

每收到一幀（update）做四件事：
1. 預測：桿子不會動，會動的是船。每根桿子的位置記在 zero 框（同 localizer.py），漏幾幀時用船現在的航向和
   推算位置就知道它應該在哪個方位。推算的位置會飄，而且一飄全部桿子一起偏，所以「船飄了多少」（還有速度差幾成、
   水流）跟桿子的位置一起估（同一個共變異數矩陣）：看到其中一根就修正了船的位置，其他沒看到的也跟著變準。
2. 配對：這一幀的框跟桿子一對一配（匈牙利法，總代價最小），主要看位置，顏色只在兩根都說得通時當參考：
   同一根桿子的顏色會跳，要求顏色相同才配的話會變成兩根。
3. 更新：配到的用卡爾曼濾波修正位置。方位準、距離不準，所以沿視線和垂直視線分開算；估不出距離時只修正方位。
   航向當作已知（飛控給的），所以是線性的，沒有一般 SLAM 線性化發散的問題。
   應該看得到卻一直沒看到的刪掉；只閃一下的不會被承認（confirmed）。
4. 顏色：遠處的紅、藍分不清，不算數；近處的才累積，夠多而且夠一致才決定，不然就是不知道（label 是空字串）。
   決定之後又看到別的顏色，就先不說。場上每種顏色只有一根，所以三根裡確定兩根，剩下那根就是第三種顏色
   （how 是 elimination）。

連續幾幀的錯是同一個原因（同樣的光線、角度），不能當成獨立的證據：證據、位置都按經過的時間算，不按幀數，
所以相機 5 fps 或 30 fps 結果差不多。

門檻的依據都很少（一段實拍影片加上模擬），要用水池的紀錄再校正。
"""
import dataclasses
import math

from .localizer import MAP_LABELS as POLE_LABELS
from .tasks.flare import FLARE_LABELS, flare_distance, pole_height
from .vehicle import wrap

ORANGE, YELLOW = 'orange_flare', 'yellow_flare'
CONFUSED = ('red_flare', 'blue_flare')     # 遠處會互相認錯的顏色
SIZE = {ORANGE: 1.5}                       # 桿子的高度 [m]，其他是 0.8
COLOUR_TOP = 0.85                          # 紅黃藍的頂端離池底最多這麼高 [m]
CLOSEST = 0.3                              # 相機離桿子最近大概就這樣 [m]，再近就撞到了
ELEV_MARGIN = 3.0                          # 仰角的誤差 [deg]
EDGE = 0.05                                # 離畫面上下緣這麼近（半個畫面高的幾成，480 px 高時是 12 px）就當作被切到
HANGING_ELEV = -1.0                        # 底的仰角比這高就不是立在池底 [deg]（立在池底的要 40 m 外才會這樣）


@dataclasses.dataclass(frozen=True)
class TrackerConfig:
    # 觀測的誤差（1 個標準差）
    bearing_sigma: float = 2.0      # 方位 [deg]
    bearing_frac: float = 0.1       # 離畫面中央每 1°，方位再多這麼多度（水下折射、內參沒校正）
    time_sigma: float = 0.05        # 影像跟航向的時間差 [s]：轉向時方位的誤差 = 這個 × 轉速
    range_frac: float = 0.2         # 距離的誤差是距離的幾成（用桿子頂端估的時候加倍）
    side_sigma: float = 0.1         # 垂直視線方向至少有這麼多誤差 [m]
    size_frac: float = 0.4          # 看不出底在哪、用框高估距離時，誤差是距離的幾成
    clip_share: tuple = (0.6, 0.3)  # 底被畫面切到：一定比「底剛好在畫面邊緣」近，當作那個距離的（幾成，誤差幾成）
    default_range: float = 4.0      # 估不出距離的新桿子先假設在這麼遠 [m]
    default_range_sigma: float = 2.0
    # 位置隨時間、距離變不準
    scale_sigma: float = 0.25       # 推算的速度可能差幾成
    current_sigma: float = 0.015    # 水流 [m/s]：推力算不出來、一直往同一個方向飄
    drift: float = 0.1              # 船每走 1 m，推算位置的變異增加多少 [m²]（走 4 m 約 0.6 m）
    still: float = 0.002            # 船每秒增加多少 [m²]（水流、慢慢漂）
    lost: float = 0.1               # 不知道船怎麼動時（沒有 /auv_control）改成這麼多 [m²]：這時 0.5 m/s 也推算不出來
    pole_drift: float = 0.0005      # 桿子每秒增加多少 [m²]（航向慢慢飄、桿子被推到）
    min_sigma: float = 0.15         # 判斷兩根是不是同一根時，位置的誤差至少算這麼多 [m]
    max_sigma: float = 3.0          # 大過這個 [m] 就沒有用了，刪掉
    # 配對
    gate: float = 9.0               # 差距（誤差的倍數平方）超過這個不配：約 3 個標準差
    apart: float = 16.0             # 用排除法時，兩根的差距要超過這個（4 個標準差）才確定不是同一根
    met_hits: int = 3               # 在同一幀一起出現過這麼多次，一定是兩根
    colour_cost: float = 4.0        # 顏色跟已經確定的不一樣時，配對的代價多這麼多：位置差不多時才有影響
    merge_dist: float = 1.5         # 兩根離這麼近 [m]、又從來沒在同一幀出現過：是同一根（規則沒寫間距，模擬至少 2 m）
    replace_s: float = 0.5          # 應該看得到卻這麼久 [s] 沒看到、旁邊倒是多了一根：推算的位置跳掉了，也當成同一根
    # 承認與刪除
    new_score: float = 0.5          # 分數到這麼高才會新增一根
    confirm_hits: int = 5           # 看到這麼多次、
    confirm_s: float = 0.4          # 而且前後超過這麼久 [s]，才承認
    tentative_s: float = 1.0        # 還沒承認的，這麼久 [s] 沒看到就刪掉
    miss_s: float = 5.0             # 承認過的：應該看得到、卻累計這麼久 [s] 沒看到就刪掉
    visible_range: tuple = (1.5, 3.5, 6.0)  # 在前兩個數字之間 [m]、
    visible_far: float = 0.2        # （到第三個數字為止看不到也算，但只算這麼多）
    visible_fov: float = 0.7        # 而且在視角的這個比例以內，才算「應該看得到」（水下視角比較小）
    # 顏色
    corr_s: float = 0.5             # 這麼久 [s] 內的觀測合起來只算一次
    color_min_height: float = 0.15  # 框高至少是畫面高的這麼多，紅、藍才算數（三亞影片 105/720 px 以下大多認錯）
    color_max_dist: float = 3.3     # 而且估得出距離時要在這個距離內 [m]
    far_weight: float = 0.5         # 遠處的黃、橘比較可靠，算一部分
    decide_min: float = 2.5         # 證據累積到這麼多（約 1.25 秒）、
    decide_share: float = 0.9       # 而且這個顏色佔這麼多，才決定
    doubt: float = 0.25             # 決定之後又看到別的顏色，累積到這麼多（約 0.13 秒）就先不說，看回原本的顏色再說
    evidence_max: float = 6.0       # 證據最多累積這麼多，之後新的會慢慢蓋過舊的
    orange_share: float = 0.2       # 橘色的證據佔這麼多就當作可能是橘色，不叫別的名字（撞到會 abort，寧可錯殺）


@dataclasses.dataclass(frozen=True)
class Observation:
    """一幀裡的一根桿子（同一根的好幾個框已經合成一個）。"""
    bearing: float          # zero 框的方位 [deg]
    bearing_sigma: float
    dist: float             # 水平距離 [m]，估不出來時 NaN
    dist_sigma: float
    scores: dict            # label → 分數
    near: bool              # 夠近，紅、藍可信
    tall: bool = None       # 比紅黃藍高（是橘色）。量不出高度時 None

    @property
    def score(self):
        return max(self.scores.values())


@dataclasses.dataclass(frozen=True)
class TrackInfo:
    """給外面看的一根桿子。"""
    id: int
    x: float                # zero 框 [m]
    y: float
    sigma: float            # 相對船的位置，誤差最大方向的標準差 [m]
    label: str              # 確定的顏色，不知道時是空字串
    how: str                # 怎麼知道的：seen（看到的）、elimination（排除法）。不知道時是空字串，
                            # 或 conflict（看起來是某個顏色，但另外一根也是，而且那根比較可信或一樣可信）
    hint: str               # 目前比較像哪一種（含遠處的紅、藍），只供參考
    maybe_orange: bool      # 有橘色的跡象，不要撞。False 只代表沒有跡象，要 tall 是 False 才是量過
    tall: bool              # 量到的高度比紅黃藍高。沒量過（深度不明、一直被畫面切到）時 None
    confirmed: bool
    ranged: bool            # 量過距離。False 時 dist、x、y 是假設的，只有方位能用
    hits: int
    last_t: float           # 最後一次看到的時間
    miss: float             # 應該看得到卻沒看到，累計幾秒
    was: list               # 後來發現是同一根、併進來的 id
    raw: str                # 最後一次看到時模型說的顏色。跟 label 不同時不要相信 label（影片裡叫錯的都是這樣）
    bearing: float          # 從最近一幀的船位看它的方位（zero 框，[deg]）、距離 [m]；沒看到時是預測的
    dist: float
    evidence: dict          # label → 累積的證據


# ---------- 框 → 觀測 ----------

def _same_pole(a, b):
    """兩個框是不是同一根桿子（模型沒有去重複，同一根會同時給兩種顏色的框）。
    桿子很細，框差幾個像素 IoU 就很低，所以看重疊佔小框的多少。高度差很多的是一前一後的兩根。"""
    # offset 以半個畫面為 1，width、height 以整個畫面為 1，所以框的半寬剛好是 width
    ix = min(a.offset_x + a.width, b.offset_x + b.width) - max(a.offset_x - a.width, b.offset_x - b.width)
    iy = min(a.offset_y + a.height, b.offset_y + b.height) - max(a.offset_y - a.height, b.offset_y - b.height)
    if ix <= 0 or iy <= 0:
        return False
    small = 4 * min(a.width * a.height, b.width * b.height)
    return ix * iy > 0.6 * small and min(a.height, b.height) > 0.6 * max(a.height, b.height)


def _near_edge(s):
    """框離畫面上下緣只差一點點也當作被切到：很近的桿子底在畫面外，但模型的框會抖幾個像素、沒有剛好貼到邊，
    照著算的話距離會多一倍。"""
    return dataclasses.replace(s, clip_top=s.clip_top or s.offset_y - s.height < EDGE - 1.0,
                               clip_bottom=s.clip_bottom or s.offset_y + s.height > 1.0 - EDGE)


def _nearer_than(s, below):
    """底被畫面切到的桿子一定比這近 [m]；沒被切到或深度不明時 NaN。below 是池底比相機低多少 [m]。"""
    if not s.clip_bottom or not below > 0.05:
        return math.nan
    return below / math.tan(math.radians(max(1.0, -s.elev_bottom)))


def _highest_top(below, nearer_than):
    """底被切到時量不出高度，但 0.8 m 的桿子頂端最多只會出現在這個仰角 [deg]，更高的一定是橘色。沒被切到時 NaN。"""
    if not math.isfinite(nearer_than):
        return math.nan
    above = COLOUR_TOP - below                          # 頂端比相機高多少：比相機高時越近仰角越大，比相機低時相反
    return math.degrees(math.atan2(above, CLOSEST if above > 0 else nearer_than)) + ELEV_MARGIN


def observations(sightings, cam_depth, floor, pole_max, turn_rate=0.0, cfg=None):
    """一台前視相機一幀的 Sighting → [Observation]。cam_depth 是相機的實際深度，不知道時給 NaN（就沒有距離）。
    turn_rate 是拍攝當下的轉速 [deg/s]。"""
    c = cfg or TrackerConfig()
    groups = []
    for s in sorted(sightings, key=lambda s: -s.score):
        if s.label not in POLE_LABELS or not math.isfinite(s.abs_bearing):
            continue
        g = next((g for g in groups if _same_pole(g[0], s)), None)
        if g is None:
            groups.append([s])
        else:
            g.append(s)
    out = []
    for g in groups:
        s = _near_edge(g[0])                            # 分數最高的框當作位置
        if not s.clip_bottom and s.elev_bottom > HANGING_ELEV and math.isfinite(cam_depth):
            continue                                    # 底在水平線以上：掛在水面下的東西（資格賽的門柱），不是立在池底
        scores = {}
        for q in g:
            scores[q.label] = max(scores.get(q.label, 0.0), q.score)
        height = pole_height(s, cam_depth, floor)
        nearer_than = _nearer_than(s, floor - cam_depth)
        tall = height > pole_max if math.isfinite(height) else None
        if s.elev_top > _highest_top(floor - cam_depth, nearer_than):
            tall = True
        if tall:                                        # 比紅黃藍高：是橘色，不管模型說什麼顏色
            scores = {ORANGE: s.score}
        size = SIZE.get(max(scores, key=scores.get), 0.8)
        dist = flare_distance(s, cam_depth, floor, size)
        frac = c.range_frac * (2.0 if s.clip_bottom else 1.0)
        if not math.isfinite(dist) and not s.clipped:   # 整根都在畫面裡，底卻不在水平線以下：很遠，用框高估
            angle = math.tan(math.radians(s.elev_top)) - math.tan(math.radians(s.elev_bottom))
            if angle > 0.0:
                dist, frac = size / angle, c.size_frac
        sigma = frac * dist
        if not math.isfinite(dist) and math.isfinite(nearer_than):
            dist, sigma = (share * nearer_than for share in c.clip_share)
        slant = 1.0 / math.cos(math.radians(s.bearing))    # 上面算的是沿光軸的距離，斜著看的比較遠
        dist, sigma = dist * slant, sigma * slant
        near = s.height >= c.color_min_height or s.clip_bottom
        if math.isfinite(dist) and dist > c.color_max_dist:
            near = False
        out.append(Observation(
            bearing=s.abs_bearing,
            bearing_sigma=math.hypot(c.bearing_sigma, c.bearing_frac * s.bearing, c.time_sigma * turn_rate),
            dist=dist, dist_sigma=sigma,
            scores=scores, near=near, tall=tall))
    return out


# ---------- 配對 ----------

def assign(cost, miss):
    """匈牙利法：cost[i][j] 是第 i 列配第 j 行的代價，None 是不能配；不配的代價是 miss。
    → {i: j}，總代價最小。桿子只有幾根，O(n³) 沒關係。"""
    n = len(cost)
    m = len(cost[0]) if n else 0
    if not n or not m:
        return {}
    big = 1e9
    # 每一列多一個自己的「不配」，矩陣就一定配得滿
    a = [[big if c is None else c for c in row] + [miss if k == i else big for k in range(n)]
         for i, row in enumerate(cost)]
    w = m + n
    u, v, owner, way = [0.0] * (n + 1), [0.0] * (w + 1), [0] * (w + 1), [0] * (w + 1)
    for i in range(1, n + 1):
        owner[0], j0 = i, 0
        low, used = [math.inf] * (w + 1), [False] * (w + 1)
        while owner[j0]:
            used[j0] = True
            i0, delta, j1 = owner[j0], math.inf, 0
            for j in range(1, w + 1):
                if used[j]:
                    continue
                cur = a[i0 - 1][j - 1] - u[i0] - v[j]
                if cur < low[j]:
                    low[j], way[j] = cur, j0
                if low[j] < delta:
                    delta, j1 = low[j], j
            for j in range(w + 1):
                if used[j]:
                    u[owner[j]] += delta
                    v[j] -= delta
                else:
                    low[j] -= delta
            j0 = j1
        while j0:
            owner[j0] = owner[way[j0]]
            j0 = way[j0]
    return {owner[j] - 1: j - 1 for j in range(1, m + 1) if owner[j]}


# ---------- 追蹤 ----------

def _add(store, key, amount, limit):
    """store[key] += amount；總和超過 limit 時一起縮小，之後新的會慢慢蓋過舊的。"""
    store[key] = store.get(key, 0.0) + amount
    total = sum(store.values())
    if total > limit:
        for k in store:
            store[k] *= limit / total


def _share(store, key):
    total = sum(store.values())
    return store.get(key, 0.0) / total if total > 0 else 0.0


class _Track:
    """一根桿子，位置在 Tracker 的狀態向量裡。"""

    def __init__(self, tid, t):
        self.id = tid
        self.was = []               # 併進來的那幾根原本的 id
        self.first_t = self.last_t = t
        self.hits = 0
        self.raw = ''
        self.miss = 0.0             # 應該看得到卻沒看到，累計幾秒
        self.confirmed = False
        self.ranged = False         # 量過距離
        self.evidence = {}          # label → 累積的證據（近處的，加上遠處的黃、橘）
        self.hints = {}             # label → 遠處的紅、藍，只供參考
        self.heights = {}           # 量高度的結果：True（比紅黃藍高）、False → 累積多少
        self.close = 0.0            # 近處看清楚過多少（不分顏色）
        self.decided = ''
        self.doubt = 0.0            # 決定之後又看到別的顏色，累積多少
        self.together = {}          # 別根的 id → 在同一幀一起出現過幾次

    @property
    def tall(self):
        """比紅黃藍高（橘色）？沒量過是 None。"""
        return _share(self.heights, True) >= 0.5 if self.heights else None


def _axes(bearing):
    """方位 → （沿視線、垂直視線）的單位向量。航向 0 = +x、順時針（往 +y）為正。"""
    b = math.radians(bearing)
    return (math.cos(b), math.sin(b)), (-math.sin(b), math.cos(b))


SCALE = 2           # 狀態向量裡的位置：推算的速度差幾成
CURRENT = 3         # 水流 (2)
FIRST = 5           # 第一根桿子從這裡開始


class Tracker:
    """狀態向量 x = [船飄了多少 (2), 推算的速度差幾成 (1), 水流 (2), 第 1 根的位置 (2), 第 2 根的位置 (2), …]，
    p 是它的共變異數。
    船的位置 = 推算的位置（pose）+ x[0:2]。live 的順序跟狀態向量裡的順序一樣。

    速度、水流也一起估，是因為推力換算的速度沒校正時會一直差同樣的比例，水流會一直往同一邊推，走越遠、越久差越多；
    只當成隨機的誤差會太有把握，走一段看不到桿子的路之後就把旁邊那根認成原本那根。"""

    def __init__(self, cfg=None):
        self.cfg = cfg or TrackerConfig()
        self.next_id = 1
        self.reset()

    def reset(self):
        """重新開始（座標的原點換了）。id 不重複使用。"""
        self.live = []
        self.x = [0.0] * FIRST
        self.p = [[0.0] * FIRST for _ in range(FIRST)]
        self.p[SCALE][SCALE] = self.cfg.scale_sigma ** 2
        for i in (0, 1):
            self.p[CURRENT + i][CURRENT + i] = self.cfg.current_sigma ** 2
        self.t = None
        self.pose = None
        self.names = {}             # id → (label, how)
        self.owner = {}             # label → 目前是哪一根（id）

    # ---------- 每一幀 ----------

    def update(self, t, pose, obs, view=None, lost=False):
        """t：拍攝時間；pose：那時船的推算位置 (x, y)；obs：observations() 的結果，沒看到東西也要給空的。
        view：(鏡頭朝的方位 [deg], 半視角 [deg])，用來判斷哪些桿子應該看得到；不給就不刪承認過的。
        lost：不知道船怎麼動，pose 不能信。
        時間倒退的幀不處理。"""
        if self.t is not None and t <= self.t:
            return
        dt = 0.0 if self.t is None else t - self.t
        move = (0.0, 0.0) if self.pose is None else (pose[0] - self.pose[0], pose[1] - self.pose[1])
        self.t, self.pose = t, pose
        self._predict(dt, move, lost)
        c = self.cfg
        # 不配的代價跟「差到剛好不配」一樣：再高的話，寧可整排錯開一根也要全部配到
        pairs = assign([[self._cost(i, o) for o in obs] for i in range(len(self.live))], miss=c.gate)
        seen = {self.live[i].id: self.live[i] for i in pairs}
        for i, j in pairs.items():
            self._hit(i, obs[j])
        for j, o in enumerate(obs):
            if j not in pairs.values() and o.score >= c.new_score:
                k = self._new(o)
                seen[k.id] = k
        for k in seen.values():
            for other in seen.keys() - {k.id}:
                k.together[other] = k.together.get(other, 0) + 1
        self._forget(seen, dt, view)
        self._merge()
        self._name()

    # ---------- 狀態向量 ----------
    # 量到的都是「第 i 根相對船的位置，投影到某個方向」，寫成 [(狀態的索引, 係數), ...]

    def _predict(self, dt, move, lost):
        """船推算走了 move：實際走的是 (1 + 速度差幾成) 倍，加上水流 × 時間，再加上隨機的誤差。"""
        c, p = self.cfg, self.p
        for i in (0, 1):
            self.x[i] += self.x[SCALE] * move[i] + self.x[CURRENT + i] * dt
        for i in (0, 1):                                # p = F p Fᵀ，F 跟單位矩陣只差 SCALE、CURRENT 那幾欄
            p[i] = [a + move[i] * b + dt * q for a, b, q in zip(p[i], p[SCALE], p[CURRENT + i])]
        for row in p:
            for i in (0, 1):
                row[i] += move[i] * row[SCALE] + dt * row[CURRENT + i]
        for i in (0, 1):
            p[i][i] += c.drift * math.hypot(*move) + (c.lost if lost else c.still) * dt
        for i in range(FIRST, len(p)):
            p[i][i] += c.pole_drift * dt

    @staticmethod
    def _at(i):
        """第 i 根的位置在狀態向量的哪兩格。"""
        return FIRST + 2 * i, FIRST + 1 + 2 * i

    def _relative(self, i, axis):
        a, b = self._at(i)
        return [(0, -axis[0]), (1, -axis[1]), (a, axis[0]), (b, axis[1])]

    def _cov(self, a, b):
        return sum(ca * cb * self.p[i][j] for i, ca in a for j, cb in b)

    def _offset(self, i, axis):
        """第 i 根相對船的位置，投影到 axis。"""
        return (sum(cf * self.x[j] for j, cf in self._relative(i, axis))
                - self.pose[0] * axis[0] - self.pose[1] * axis[1])

    def _correct(self, h, error, var):
        """h 方向量到的跟估的差 error、量測的變異是 var：卡爾曼更新，所有相關的狀態一起動。"""
        n = range(len(self.x))
        ph = [sum(cf * self.p[i][j] for j, cf in h) for i in n]
        s = sum(cf * ph[j] for j, cf in h) + var
        for i in n:
            self.x[i] += ph[i] / s * error
            row, k = self.p[i], ph[i] / s
            for j in n:
                row[j] -= k * ph[j]

    def _drop(self, i):
        """拿掉第 i 根。"""
        del self.live[i]
        j = self._at(i)[0]
        del self.x[j:j + 2], self.p[j:j + 2]
        for row in self.p:
            del row[j:j + 2]

    def _new(self, o):
        """用一個觀測新增一根：位置 = 船 + 觀測，所以船的誤差也是它的誤差。"""
        c = self.cfg
        d, sd = (o.dist, o.dist_sigma) if math.isfinite(o.dist) else (c.default_range, c.default_range_sigma)
        ahead, right = _axes(o.bearing)
        va, vr = sd * sd, self._side_var(d, o)
        for row in self.p:
            row += row[:2]
        self.p += [list(row) for row in self.p[:2]]
        n = len(self.x)
        for i in range(2):
            self.x.append(self.pose[i] + self.x[i] + d * ahead[i])
            for j in range(2):
                self.p[n + i][n + j] += va * ahead[i] * ahead[j] + vr * right[i] * right[j]
        self.live.append(_Track(self.next_id, self.t))
        self.next_id += 1
        self._hit(len(self.live) - 1, o)
        return self.live[-1]

    def _sigma(self, i):
        """第 i 根相對船的位置，誤差最大方向的標準差 [m]。"""
        hx, hy = self._relative(i, (1.0, 0.0)), self._relative(i, (0.0, 1.0))
        xx, xy, yy = self._cov(hx, hx), self._cov(hx, hy), self._cov(hy, hy)
        return math.sqrt(max(0.0, (xx + yy) / 2 + math.hypot((xx - yy) / 2, xy)))

    # ---------- 配對與更新 ----------

    def _side_var(self, dist, o):
        return self.cfg.side_sigma ** 2 + (dist * math.radians(o.bearing_sigma)) ** 2

    def _cost(self, i, o):
        """第 i 根配這個觀測的代價；差太遠回傳 None。"""
        ahead, right = _axes(o.bearing)
        ha, hr = self._relative(i, ahead), self._relative(i, right)
        r, var = self._offset(i, ahead), self._cov(ha, ha)
        # 估在船的另一邊就不是它，除非只差一點點：撞上去時桿子就在船邊，位置差幾十公分前後就反了
        if r <= 0.0 and r * r > self.cfg.gate * var:
            return None
        side = -self._offset(i, right)
        noise = self._side_var(max(r, 0.0), o)
        s_side = self._cov(hr, hr) + noise
        if not math.isfinite(o.dist):
            d2, spread = side * side / s_side, s_side / noise
        else:
            e, noise_r = o.dist - r, o.dist_sigma ** 2
            s_ahead, s_mix = var + noise_r, self._cov(ha, hr)
            det = s_ahead * s_side - s_mix ** 2
            d2 = (e * e * s_side - 2 * e * side * s_mix + side * side * s_ahead) / det
            spread = det / (noise * noise_r)
        if d2 > self.cfg.gate:
            return None
        # 位置很不確定的桿子誰都配得上：加上這一項，讓比較確定的那根優先
        cost = d2 + math.log(max(1.0, spread))
        k, label = self.live[i], max(o.scores, key=o.scores.get)
        if k.decided and (o.near or not {label, k.decided} <= set(CONFUSED)):   # 遠處的紅、藍會互相認錯，不算
            cost += self.cfg.colour_cost * (1.0 - _share(k.evidence, label))
        return cost

    def _hit(self, i, o):
        c, k, t = self.cfg, self.live[i], self.t
        first = k.hits == 0
        # 連續幾幀的誤差是同一個原因：越密，每一幀的份量越小，合起來跟 corr_s 一次差不多
        weight = 1.0 if first else min(1.0, (t - k.last_t) / c.corr_s)
        if not first:                                   # 第一次是用這個觀測建立的，不重複算
            self._locate(i, o, weight)
        k.hits += 1
        k.last_t, k.miss = t, 0.0
        k.raw = max(o.scores, key=o.scores.get)
        k.ranged = k.ranged or math.isfinite(o.dist)
        if k.hits >= c.confirm_hits and t - k.first_t >= c.confirm_s:
            k.confirmed = True
        self._colour(k, o, 0.2 if first else weight)

    def _locate(self, i, o, weight):
        """用這個觀測修正位置。"""
        # 投影到「估的方位」而不是「量到的方位」：用量到的，方位的誤差每一幀都會被當成桿子比較近的證據，
        # 估不出距離時桿子會自己慢慢滑到船邊
        bearing, r, _ = self._where(i)
        if abs(wrap(o.bearing - bearing)) < 60.0:
            side = r * math.sin(math.radians(wrap(o.bearing - bearing)))
        else:                                           # 桿子就在船邊，估的方位沒有意義
            bearing = o.bearing
            r, side = (f * self._offset(i, axis) for f, axis in zip((1.0, -1.0), _axes(bearing)))
        ahead, right = _axes(bearing)
        self._correct(self._relative(i, right), side, self._side_var(max(r, 0.0), o) / weight)
        dist, sigma = o.dist, o.dist_sigma
        if not math.isfinite(dist) and r < CLOSEST:     # 看得到，所以一定在前面
            dist, sigma = 2 * CLOSEST, CLOSEST
        if math.isfinite(dist):
            self._correct(self._relative(i, ahead), dist - self._offset(i, ahead), sigma ** 2 / weight)

    def _colour(self, k, o, weight):
        c = self.cfg
        if o.tall is not None:
            _add(k.heights, o.tall, weight, c.evidence_max)
        # 量過高度、確定是橘色的，走近之後（量不出高度了）模型說它是黃色也不信
        scores = {ORANGE: 1.0} if k.tall else o.scores
        total = sum(scores.values())
        if total <= 0.0:
            return
        for label, score in scores.items():
            w = weight * score / total
            if o.near:
                k.close += w
                _add(k.evidence, label, w, c.evidence_max)
            elif label in CONFUSED:                     # 遠處分不出是紅是藍，但不會是黃色
                _add(k.hints, label, w, c.evidence_max)
                if YELLOW in k.evidence:
                    k.evidence[YELLOW] = max(0.0, k.evidence[YELLOW] - w * c.far_weight)
            else:
                _add(k.evidence, label, w * c.far_weight, c.evidence_max)
        self._decide(k)
        if not k.decided:
            k.doubt = 0.0
        elif o.near or not {max(scores, key=scores.get), k.decided} <= set(CONFUSED):   # 遠處的紅、藍不算
            same = scores.get(k.decided, 0.0) / total
            w = weight * (1.0 if o.near else c.far_weight)
            k.doubt = min(2.0, max(0.0, k.doubt + w * (1 - same) - 2 * w * same))

    def _decide(self, k):
        c = self.cfg
        best = max(k.evidence, key=k.evidence.get, default='')
        if best and sum(k.evidence.values()) >= c.decide_min and _share(k.evidence, best) >= c.decide_share:
            k.decided = best
        elif k.decided and (_share(k.evidence, k.decided) < 0.5     # 後來看到的跟之前不一樣：變回不知道
                            or k.evidence[k.decided] < 0.5 * c.decide_min):
            k.decided = ''

    def _maybe_orange(self, k):
        return bool(k.tall) or _share(k.evidence, ORANGE) >= self.cfg.orange_share

    # ---------- 刪除與合併 ----------

    def _forget(self, seen, dt, view):
        c = self.cfg
        for i in reversed(range(len(self.live))):
            k = self.live[i]
            if k.id not in seen:
                if not k.confirmed:
                    gone = self.t - k.last_t > c.tentative_s
                else:
                    if view is not None:
                        k.miss += min(dt, c.corr_s) * self._expected(i, view)
                    gone = k.miss > c.miss_s
                if gone or self._sigma(i) > c.max_sigma:
                    self._drop(i)

    def _expected(self, i, view):
        """這一幀應該看得到第 i 根嗎：1 應該、0 不一定，遠一點的看不到也正常，只算一部分。位置不確定時不算。"""
        c = self.cfg
        bearing, dist, sigma = self._where(i)
        near, far, limit = c.visible_range
        if not near <= dist <= limit or abs(wrap(bearing - view[0])) + sigma > c.visible_fov * view[1]:
            return 0.0
        return 1.0 if dist <= far else c.visible_far

    def _merge(self):
        """同一根桿子變成兩根時合起來，最近的兩根先合。"""
        while True:
            pairs = []
            for i in range(len(self.live)):
                for j in range(i + 1, len(self.live)):
                    dist, jumped = self._same(i, j)
                    if dist is not None:
                        pairs.append((dist, i, j, jumped))
            if not pairs:
                return
            self._absorb(*min(pairs)[1:])

    def _same(self, i, j):
        """第 i 根（舊的）跟第 j 根是不是同一根：（相距幾公尺，是不是推算的位置跳掉了），不是的話 (None, False)。"""
        c, a, b = self.cfg, self.live[i], self.live[j]
        if self._met(a, b) or (a.decided in FLARE_LABELS and self._maybe_orange(b)
                               or b.decided in FLARE_LABELS and self._maybe_orange(a)):
            return None, False
        dist, d2 = self._apart(i, j)
        if dist <= c.merge_dist:
            if d2 <= c.gate:
                return dist, False
            if a.miss > c.replace_s and b.confirmed:
                return dist, True
        return None, False

    def _met(self, a, b):
        """這一幀就一起出現，或一起出現過好幾次：是兩根。以前只有一、兩次的，可能是模型對同一根多給一個框。"""
        return a.last_t == b.last_t == self.t or (
            max(a.together.get(b.id, 0), b.together.get(a.id, 0)) >= self.cfg.met_hits)

    def _apart(self, i, j):
        """第 i 根跟第 j 根差多遠：（距離 [m]，誤差的倍數平方）。"""
        (ax, ay), (bx, by) = self._at(i), self._at(j)
        dx, dy = self.x[bx] - self.x[ax], self.x[by] - self.x[ay]
        hx, hy = [(ax, -1.0), (bx, 1.0)], [(ay, -1.0), (by, 1.0)]
        floor = self.cfg.min_sigma ** 2
        xx, xy, yy = self._cov(hx, hx) + floor, self._cov(hx, hy), self._cov(hy, hy) + floor
        return math.hypot(dx, dy), (dx * dx * yy - 2 * dx * dy * xy + dy * dy * xx) / (xx * yy - xy * xy)

    def _absorb(self, i, j, jumped):
        """第 j 根併進第 i 根。"""
        c, a, b = self.cfg, self.live[i], self.live[j]
        ia, ib = self._at(i)[0], self._at(j)[0]
        if jumped:                                      # 舊的位置沒有用：直接換成新的
            for q in (0, 1):
                self.x[ia + q] = self.x[ib + q]
                self.p[ia + q] = list(self.p[ib + q])
            for row in self.p:
                row[ia:ia + 2] = row[ib:ib + 2]
        else:                                           # 兩根的位置其實相同，等於多量到一次：船的位置也一起修正
            for q in (0, 1):
                self._correct([(ia + q, -1.0), (ib + q, 1.0)], self.x[ia + q] - self.x[ib + q], c.min_sigma ** 2)
        gone = b.id
        if b.confirmed and not a.confirmed:             # 承認過的 id 已經給外面看過了，留著
            a.id, gone = b.id, a.id
        a.was += b.was + [gone]
        self.owner = {label: a.id if tid == gone else tid for label, tid in self.owner.items()}
        if b.last_t > a.last_t:                         # 最近看到的是 b
            a.raw = b.raw
            if b.raw != (a.decided or b.decided) and b.evidence.get(b.raw):     # 而且跟之前決定的顏色不一樣：先不說
                a.doubt = max(a.doubt, b.doubt, c.doubt)
        a.last_t, a.miss = max(a.last_t, b.last_t), min(a.miss, b.miss)
        a.first_t = min(a.first_t, b.first_t)
        a.hits += b.hits
        a.close += b.close
        a.confirmed, a.ranged = a.confirmed or b.confirmed, a.ranged or b.ranged
        for mine, other in ((a.evidence, b.evidence), (a.hints, b.hints), (a.heights, b.heights)):
            for key, v in other.items():
                _add(mine, key, v, c.evidence_max)
        a.decided = a.decided or b.decided
        self._decide(a)
        for other, n in b.together.items():
            a.together[other] = a.together.get(other, 0) + n
        for k in self.live:
            if gone in k.together:
                k.together[a.id] = k.together.get(a.id, 0) + k.together.pop(gone)
        self._drop(j)

    # ---------- 顏色 ----------

    def _name(self):
        """決定每根桿子的顏色。同一種顏色只能有一根；確定兩種之後剩下那根用排除法。"""
        c = self.cfg
        self.names, live = {}, [k for k in self.live if k.confirmed]
        for label in POLE_LABELS:
            claim = [k for k in live if k.decided == label and (label == ORANGE or not k.tall)]
            # 兩根都說自己是同一種顏色：在近處看清楚過的優先（遠處的門柱常被認成黃、橘色），再來是證據多一倍以上的，
            # 再來是原本就叫這個名字的，不然都不知道
            clear = [k for k in claim if k.close >= c.decide_min] or claim
            clear.sort(key=lambda k: -k.evidence.get(label, 0.0))
            best = next((k for k in clear if k.id == self.owner.get(label)), None)
            if clear and (len(clear) == 1 or clear[0].evidence[label] >= 2 * clear[1].evidence[label]):
                best = clear[0]
            for k in claim:
                self.names[k.id] = (label, 'seen') if k is best else ('', 'conflict')
            if best and (best.doubt >= c.doubt or label != ORANGE and self._maybe_orange(best)):
                # 先不說，但顏色還是它的，不讓給別根
                self.names[best.id] = ('', '')
            if best:
                self.owner[label] = best.id
        self._eliminate(live)

    def _eliminate(self, live):
        """場上紅黃藍各一根：不可能是橘色的剛好三根、確定了兩根，剩下那根就是第三種顏色。
        條件很嚴，因為多出來的一根可能是重複的、倒影，或還沒認出來的橘桿。"""
        thin = [k for k in live if not self._maybe_orange(k)]
        left = [k for k in thin if not self.names.get(k.id, ('',))[0]]
        if len(thin) != 3 or len(left) != 1:
            return
        k = left[0]
        colour = (set(FLARE_LABELS) - {self.names[q.id][0] for q in thin if q is not k}).pop()
        other = max((v for q, v in k.evidence.items() if q != colour), default=0.0)
        if (other > 0.3 * sum(k.evidence.values())                      # 近處看到的是別的顏色
                or colour not in CONFUSED and (                         # 黃色在遠處也認得，卻多半說是紅、藍
                    k.evidence.get(colour, 0.0) <= self.cfg.far_weight * sum(k.hints.values()))
                or k.tall is None and len(thin) == len(live)            # 沒量過高度，也沒看到另外一根橘色的
                or not all(self._different(k, q) for q in thin if q is not k)):
            return
        self.names[k.id] = (colour, 'elimination')

    def _different(self, a, b):
        """確定是兩根不同的桿子，不是同一根因為位置跳掉而重複：一起出現過，或隔得比誤差遠很多。"""
        return self._met(a, b) or self._apart(self.live.index(a), self.live.index(b))[1] > self.cfg.apart

    # ---------- 查詢 ----------

    def _where(self, i):
        """從最近一幀的船位看第 i 根：（方位 [deg], 距離 [m], 方位的誤差 [deg]）。"""
        dx, dy = self._offset(i, (1.0, 0.0)), self._offset(i, (0.0, 1.0))
        dist, bearing = math.hypot(dx, dy), math.degrees(math.atan2(dy, dx))
        h = self._relative(i, _axes(bearing)[1])
        return bearing, dist, math.degrees(math.atan2(math.sqrt(max(0.0, self._cov(h, h))), max(dist, 1e-6)))

    def tracks(self):
        """→ [TrackInfo]，舊的在前。"""
        out = []
        for i, k in enumerate(self.live):
            label, how = self.names.get(k.id, ('', ''))
            both = dict(k.hints)
            for q, v in k.evidence.items():
                both[q] = both.get(q, 0.0) + v
            bearing, dist, _ = self._where(i)
            x, y = self._at(i)
            out.append(TrackInfo(
                id=k.id, x=self.x[x], y=self.x[y], sigma=self._sigma(i), label=label, how=how,
                hint=label or max(both, key=both.get, default=''), maybe_orange=self._maybe_orange(k), tall=k.tall,
                confirmed=k.confirmed, ranged=k.ranged, hits=k.hits, last_t=k.last_t, miss=k.miss, was=list(k.was),
                raw=k.raw, bearing=bearing, dist=dist, evidence=dict(k.evidence)))
        return out
