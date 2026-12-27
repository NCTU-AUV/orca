"""地標追蹤：把每一幀的偵測框整理成「池底有哪些東西、各在哪、叫什麼」。不 import ROS，可以單獨測。

目前只記錄（track_log.py），任務程式沒有用到，不影響船的動作。

桿子、門、桶子都是立在池底、不會動的東西，全部用同一種方法處理，差別只有 KINDS 裡的名字、數量、高度。每一幀四步：

1. 配對：這一幀的每個框是記住的哪一個（匈牙利法，總代價最小）。看位置差多少，再加上長得像不像（模型說的名字、高度）。
2. 更新：會動的是船，不是地標，而且推算的位置一飄，全部地標一起偏。所以「船飄了多少」跟所有地標的位置放在同一個
   卡爾曼濾波裡：看到任何一個，船和其他沒看到的也一起修正。航向當作已知（飛控給的），所以是線性的。
   方位準、距離不準，所以沿視線和垂直視線分開算。距離是用「底在水平線下幾度」算的，同樣差 1 度，遠的差好幾公尺、
   近的只差幾公分，所以誤差照記住的距離算。估不出距離時只修正方位；底被畫面切到的話還知道它比某個距離近，記得太遠
   就拉近。
3. 承認：看到兩次才算數，每一種最多只有場上那麼多個，取看過最多次的；門旁邊的高桿子是門柱，不算。
   其他的（假框）一陣子沒看到就忘掉。
4. 取名字：模型看單一根桿子的顏色，在沒看過的水裡會認錯（水把紅色吸掉，深藍的池子裡紅桿都被認成藍的）。但同一池水
   裡幾根互相比不會：藍的一定最不紅，黃的一定比紅的綠。所以把每一種取名字的方法都算一次機率，乘起來的有：
   模型的分數、兩兩比顏色、高度（橘桿 1.5 m，其他 0.8 m），場上每個名字只有固定幾個。
   只看到一根時沒得比，就只剩模型的分數（TrackInfo.compared 是 False，這種在沒看過的水裡不能信）。
   不拿桶子當顏色的基準：材質、角度不同，14 部真實影片有 9 部紅桿比紅桶不紅，試過反而把紅桿叫成藍的。
   差很遠的兩根比起來也不準：水會吸掉紅色，越遠越不紅。

連續幾幀的錯是同一個原因（同樣的光線、角度），不能當成獨立的證據，所以位置、次數都按經過的時間算，不按幀數，
相機 5 fps 或 30 fps 結果差不多。

規則只留拿掉會變差的，2026-12-27 一條一條關掉比過（模擬的錄影和隨機的場地，加上漏看、認錯、假框、推算不準等干擾）。
要加新的規則，先確認它在全部的情況平均都沒有比較差，不要只為了某一種情況加。

取名字的公式同一天用真實影像驗證過（模型自己的框）：看過的泳池（10 段影片）全對。沒看過的深藍泳池（只有 2 段）三根
都看到時全對；三根沒有都看到時會錯，紅、黃兩根最嚴重（75% 是錯的），因為「比較不紅的那根」也可能是藍的。
位置的部分只在模擬驗證過，要用水池的紀錄再校正。
"""
import collections
import dataclasses
import math

ORANGE = 'orange_flare'
EDGE = 4.0                  # 框離畫面邊緣這麼多 [%]（畫面寬、高的）以內就當作被切到：模型的框會抖幾個像素
GATE_POST = 1.5             # 離門的中心這麼近 [m] 的高桿子是門柱（門寬 1.5 m，柱子跟橘桿一樣高）
CLOSEST = 0.3               # 相機離東西最近大概就這樣 [m]，再近就撞到了
DARK = 0.004                # 比這暗的（線性光，大約是像素值 21）當作雜訊。深藍的水裡紅色只剩雜訊，紅桿是因為「比藍桿暗」才分得
                            # 出來。用真實影像試過：0.004～0.02 都對，0.001 以下會把紅藍叫反
STANDING_ELEV = -1.0        # 底的仰角比這高 [deg] 就不是立在池底（要 40 m 外才會這樣）：掛在水面下的資格賽門、倒影


@dataclasses.dataclass(frozen=True)
class Kind:
    names: dict             # 名字（模型的類別） → 場上有幾個
    height: float           # 立在池底有多高 [m]


KINDS = {
    'gate': Kind({'gate': 1}, 1.5),         # 排第一個：認桿子之前要先知道門在哪
    'flare': Kind({'red_flare': 1, 'yellow_flare': 1, 'blue_flare': 1, ORANGE: 1}, 0.8),
    'drum': Kind({'red_drum': 3, 'blue_drum': 1}, 0.3),
}
KIND_OF = {name: kind for kind, k in KINDS.items() for name in k.names}


@dataclasses.dataclass(frozen=True)
class TrackerConfig:
    # 量測的誤差（1 個標準差）
    bearing_sigma: float = 3.0      # 方位 [deg]
    elev_sigma: float = 1.5         # 底的仰角 [deg]。越遠，同樣的角度差越多公尺，所以遠處的距離自然不太算數
    size_frac: float = 0.4          # 不知道深度、只能用框高估距離時差幾成
    # 推算的船位有多不準
    scale: float = 0.4              # 速度可能差幾成（1 個標準差）：推力換算的速度沒校正時，一直差同樣的比例
    drift: float = 0.07             # 每走 1 m 多這麼多 [m²]（走 4 m 約差 0.5 m）
    still: float = 0.01             # 每秒多這麼多 [m²]：水流（一分鐘約差 0.8 m）
    lost: float = 0.1               # 不知道船怎麼動時（沒有 /auv_control），改成每秒這麼多 [m²]
    # 配對、新增、刪除
    gate: float = 10.0              # 配對的代價（_cost）超過這個就當成新的。位置很準時，真的是同一個有 99% 比這小；越不
                                    # 確定，要越像才配。太小會把一個拆成兩個，太大會把同方向一近一遠的兩根當成一根
    min_score: float = 0.4          # 同一個東西的分數加起來要這麼高
    once_s: float = 1.0             # 這麼久 [s] 內看到的都算同一次（同樣的光線、角度，錯也一起錯）
    # 取名字
    wrong: float = 0.02             # 顏色比反、高度量錯、都不是（假的東西），各有多少機會；同一個東西模型突然改口也是
    model_wrong: float = 0.1        # 模型一直把它認成別的，每個名字各有多少機會。沒看過的水裡會很有把握地認錯，所以比較大
    colour_sigma: float = 0.15      # 比顏色時量到的誤差（log 比例）


@dataclasses.dataclass(frozen=True)
class Observation:
    """一幀裡看到的一個東西（同一個東西的好幾個框已經合成一個）。"""
    kind: str
    bearing: float          # zero 框的方位 [deg]
    dist: float             # 水平距離 [m]，估不出來時 NaN
    below: float            # 池底比相機低多少 [m]，不知道時 NaN（這時距離是用框高估的）
    scores: dict            # 名字 → 模型的分數
    within: float = math.inf    # 距離一定比這小 [m]（底被畫面切到）
    tall: bool = None       # 比紅黃藍高（橘桿）。量不出高度時 None
    colour: tuple = None    # (log 紅/藍, log 綠/藍)，沒量到時 None

    @property
    def score(self):
        return sum(self.scores.values())


@dataclasses.dataclass(frozen=True)
class TrackInfo:
    """給外面看的一個地標。"""
    id: int
    kind: str               # flare、drum、gate
    label: str              # 名字；機率不到一半時是空字串
    prob: float             # 是這個名字的機率（label 是空字串時，是最可能的那個名字的機率；還沒承認時是 0）
    probs: dict             # 每個名字的機率，還沒承認時是空的
    compared: bool          # 紅、黃、藍桿有跟別根比過顏色。False 時名字幾乎只靠模型，沒看過的水裡不能信。橘桿看
                            # 高度，不看這個；桶子也一律是 False：看到兩個以上、有量到顏色才會互相比，不然也只靠模型
    x: float                # zero 框 [m]
    y: float
    sigma: float            # 相對船的位置，誤差最大方向的標準差 [m]
    bearing: float          # 從最近一幀的相機位置看它的方位（zero 框，[deg]）、距離 [m]
    dist: float
    ranged: bool            # 量過距離。False 時 dist、x、y 是假設的，只有方位能用
    tall: bool              # 比紅黃藍高。沒量過時 None
    colour: tuple           # (log 紅/藍, log 綠/藍)，沒量到時 None
    confirmed: bool
    hits: int
    last_t: float           # 最後一次看到的時間


# ---------- 框 → 觀測 ----------

def _overlap(a, b):
    """兩個框是不是同一個東西：模型沒有去重複，同一根桿子會同時給兩種顏色的框。
    桿子很細，框差幾個像素 IoU 就很低，所以左右看重疊佔細的那個的多少，
    上下看佔高的那個的多少（一前一後的兩根，上下差很多）。"""
    # offset 以半個畫面為 1，width、height 以整個畫面為 1，所以框的半寬剛好是 width
    ix = min(a.offset_x + a.width, b.offset_x + b.width) - max(a.offset_x - a.width, b.offset_x - b.width)
    iy = min(a.offset_y + a.height, b.offset_y + b.height) - max(a.offset_y - a.height, b.offset_y - b.height)
    return ix > 0 and iy > 0 and ix * iy > 0.6 * 4 * min(a.width, b.width) * max(a.height, b.height)


def observations(sightings, cam_depth, floor, pole_max, cfg=None, colours=()):
    """一台前視相機一幀的 Sighting → [Observation]。cam_depth 是相機的實際深度，不知道時給 NaN。
    colours：跟 sightings 一一對應的 [R, G, B]（線性光）或 None。"""
    c = cfg or TrackerConfig()
    colours = list(colours) or [None] * len(sightings)
    groups = []
    for s, rgb in sorted(zip(sightings, colours), key=lambda q: -q[0].score):
        if s.label not in KIND_OF or not math.isfinite(s.abs_bearing):
            continue
        g = next((g for g in groups if KIND_OF[g[0][0].label] == KIND_OF[s.label] and _overlap(g[0][0], s)), None)
        if g is None:
            groups.append([(s, rgb)])
        else:
            g.append((s, rgb))
    return [o for o in (_observe(g, floor - cam_depth, pole_max, c) for g in groups) if o]


def _observe(group, below, pole_max, c):
    """同一個東西的框 → Observation，不能用時 None。below：池底比相機低多少 [m]。"""
    s, rgb = group[0]                           # 位置、顏色用分數最高的那個框
    kind = KIND_OF[s.label]
    scores = {}
    for q, _ in group:
        scores[q.label] = max(scores.get(q.label, 0.0), q.score)
    if sum(scores.values()) < c.min_score:
        return None
    edge = EDGE / 50.0
    top_cut = s.clip_top or s.offset_y - s.height < edge - 1.0
    bottom_cut = s.clip_bottom or s.offset_y + s.height > 1.0 - edge
    if kind != 'flare' and abs(s.offset_x) + s.width > 1.0 - edge:
        return None                             # 門、桶子只看到半邊：框的中間不是它的中間
    known = below > 0.05                        # 深度不明時是 False（NaN）
    if known and not bottom_cut and s.elev_bottom > STANDING_ELEV:
        return None
    height, dist, within, tall = KINDS[kind].height, math.nan, math.inf, None
    down, up = math.tan(math.radians(-s.elev_bottom)), math.tan(math.radians(s.elev_top))
    slant = 1.0 / math.cos(math.radians(s.bearing))     # 算出來的是沿光軸的距離，斜著看的比較遠
    if known and bottom_cut:
        within = slant * below / max(down, 0.02)
    elif known:
        dist = below / down
        if kind == 'flare' and not top_cut:
            tall = below + dist * up > pole_max
            height = 1.5 if tall else height
    elif not bottom_cut and not top_cut and up + down > 0.0:
        dist = height / (up + down)
    colour = None
    if rgb:
        r, g, b = (math.log(v + DARK) for v in rgb)
        colour = (r - b, g - b)
    return Observation(
        kind=kind, bearing=s.abs_bearing, dist=dist * slant, below=below if known else math.nan, within=within,
        scores=scores, tall=tall, colour=colour)


# ---------- 配對 ----------

def assign(cost, miss):
    """匈牙利法：cost[i][j] 是第 i 列配第 j 行的代價，None 是不能配；不配的代價是 miss。
    → {i: j}，總代價最小。東西只有幾個，O(n³) 沒關係。"""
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


# ---------- 取名字 ----------

@dataclasses.dataclass(frozen=True)
class Look:
    """一個地標長什麼樣：從好幾次看到的整理出來，用來配對和取名字。"""
    scores: dict            # 名字 → 平均分數
    colour: tuple = None    # (log 紅/藍, log 綠/藍)
    tall: float = None      # 量到「比紅黃藍高」的比例，沒量過時 None


def _before(a, b, x, y, c):
    """顏色 a 的東西量到 x、顏色 b 的量到 y（都是 Look），說得通的機率。不能比的是 0.5。
    藍的一定最不紅（紅/藍最低）；黃的一定比紅的綠（綠/藍高）。"""
    if a == b or 'orange' in (a, b) or not x.colour or not y.colour:
        return 0.5
    if 'blue' in (a, b):
        i, sign = 0, 1.0 if b == 'blue' else -1.0
    else:
        i, sign = 1, 1.0 if a == 'yellow' else -1.0
    z = sign * (x.colour[i] - y.colour[i]) / c.colour_sigma
    return c.wrong + (1.0 - 2.0 * c.wrong) * 0.5 * math.erfc(-z / math.sqrt(2.0))


def _fits(look, names, model_wrong, c):
    """單獨看一個東西，叫每個名字有多說得通（加起來是 1）：模型的分數 × 高度對不對。"""
    total = max(1.0, sum(look.scores.values()))
    p = {n: look.scores.get(n, 0.0) / total + model_wrong for n in names}
    if look.tall is not None:
        p = {n: v * (c.wrong + (1.0 - 2.0 * c.wrong) * (look.tall if n == ORANGE else 1.0 - look.tall)) for n, v in p.items()}
    total = sum(p.values())
    return {n: v / total for n, v in p.items()}


def name(looks, counts, cfg=None):
    """替同一類的幾個東西取名字。looks：[Look]；counts：名字 → 場上有幾個。
    → 每個東西一個 {名字: 機率}，'' 是都不是。把每一種排法的機率都算出來，再照每個東西叫什麼加起來。"""
    c = cfg or TrackerConfig()
    colour = {n: n.split('_')[0] for n in counts}
    alone = [{'': c.wrong, **_fits(k, counts, c.model_wrong, c)} for k in looks]
    out = [dict.fromkeys(['', *counts], 0.0) for _ in looks]

    def go(names, p):
        i = len(names)
        if i == len(looks):
            for k, n in enumerate(names):
                out[k][n] += p
            return
        for n, q in alone[i].items():
            if n and names.count(n) >= counts[n]:
                continue
            for k, m in enumerate(names):
                if n and m:
                    q *= 2.0 * _before(colour[m], colour[n], looks[k], looks[i], c)
            go(names + [n], p * q)

    go([], 1.0)
    for p in out:
        total = sum(p.values())
        for n in p:
            p[n] /= total
    return out


# ---------- 追蹤 ----------

class _Track:
    """一個地標。位置在 Tracker 的狀態向量裡，跟 Tracker.live 同樣的順序。"""

    def __init__(self, tid, kind, t):
        self.id, self.kind = tid, kind
        self.last_t = t
        self.view_t = -math.inf                 # 最後一次記下長相的時間
        self.hits = 0                           # 記了幾次長相
        self.ranged = False
        self.total = collections.Counter()      # 分數、顏色、高度加起來多少
        self.times = collections.Counter()      # 加了幾次
        self.look = None                        # 整理好的長相（Look）

    def add(self, o):
        """記下這次的長相：每一次一樣重，平均。"""
        seen = {**{n: o.scores.get(n, 0.0) for n in KINDS[self.kind].names}, 'tall': o.tall}
        if o.colour:
            seen['rb'], seen['gb'] = o.colour
        for n, v in seen.items():
            if v is not None:
                self.total[n] += v
                self.times[n] += 1
        m = {n: self.total[n] / self.times[n] for n in self.times}
        self.look = Look({n: m[n] for n in KINDS[self.kind].names}, (m['rb'], m['gb']) if 'rb' in m else None, m.get('tall'))


def _unlike(kind, a, b, c):
    """兩個長相（Look）有多不像同一個東西，跟誤差的倍數平方可以相加。長得一模一樣是 0。
    不管模型說得對不對：認錯的時候，通常每次都認成同一個，還是像。"""
    p, q = (_fits(k, KINDS[kind].names, c.wrong, c) for k in (a, b))
    pq, pp, qq = (sum(x[n] * y[n] for n in x) for x, y in ((p, q), (p, p), (q, q)))
    return -2.0 * math.log(pq / math.sqrt(pp * qq))


def _axes(bearing):
    """方位 → （沿視線、垂直視線）的單位向量。航向 0 = +x、順時針（往 +y）為正。"""
    b = math.radians(bearing)
    return (math.cos(b), math.sin(b)), (-math.sin(b), math.cos(b))


SCALE, FIRST = 2, 3         # 狀態向量裡，推算的速度差幾成、第一個地標在哪裡


class Tracker:
    """狀態向量 x = [船飄了多少 (2), 推算的速度差幾成, 第 1 個地標的位置 (2), 第 2 個的位置 (2), …]，p 是它的共變異數。
    船的位置 = 推算的位置（pose）+ x[0:2]。"""

    def __init__(self, cfg=None):
        self.cfg = cfg or TrackerConfig()
        self.next_id = 1
        self.reset()

    def reset(self):
        """重新開始（座標的原點換了）。id 不重複使用。"""
        self.live = []
        self.x = [0.0] * FIRST
        self.p = [[0.0] * FIRST for _ in range(FIRST)]
        self.p[SCALE][SCALE] = self.cfg.scale ** 2
        self.t = self.pose = self.eye = None

    def update(self, t, pose, obs, lost=False, cam=(0.0, 0.0)):
        """t：拍攝時間；pose：那時船的推算位置 (x, y)；cam：相機比船的中心多 (x, y)；
        obs：observations() 的結果，沒看到東西也要給空的。
        lost：不知道船怎麼動，pose 不能信。時間倒退的幀不處理。"""
        if self.t is not None and t <= self.t:
            return
        c = self.cfg
        dt = 0.0 if self.t is None else t - self.t
        move = (0.0, 0.0) if self.pose is None else (pose[0] - self.pose[0], pose[1] - self.pose[1])
        self.t, self.pose, self.eye = t, pose, (pose[0] + cam[0], pose[1] + cam[1])
        self._predict(dt, move, lost)
        # 不配的代價跟「差到剛好不配」一樣：再高的話，寧可整排錯開一個也要全部配到
        pairs = assign([[self._cost(i, o) for o in obs] for i in range(len(self.live))], miss=c.gate)
        for i, j in pairs.items():
            self._locate(i, obs[j], min(1.0, (t - self.live[i].last_t) / c.once_s))
        for i, j in pairs.items():
            self._seen(self.live[i], obs[j])
        for j, o in enumerate(obs):
            if j not in pairs.values():
                self._new(o)
        self._forget()

    # ---------- 位置 ----------

    def _predict(self, dt, move, lost):
        """船推算走了 move，實際走的是 (1 + 差幾成) 倍，再加上隨機的誤差。"""
        c, p = self.cfg, self.p
        for i in (0, 1):
            self.x[i] += self.x[SCALE] * move[i]
            p[i] = [a + move[i] * b for a, b in zip(p[i], p[SCALE])]
        for row in p:
            for i in (0, 1):
                row[i] += move[i] * row[SCALE]
        for i in (0, 1):
            p[i][i] += c.drift * math.hypot(*move) + (c.lost if lost else c.still) * dt

    # 量到的都是「第 i 個相對船的位置，投影到某個方向」，寫成 [(狀態的索引, 係數), ...]

    @staticmethod
    def _at(i):
        return FIRST + 2 * i, FIRST + 1 + 2 * i

    def _relative(self, i, axis):
        a, b = self._at(i)
        return [(0, -axis[0]), (1, -axis[1]), (a, axis[0]), (b, axis[1])]

    def _cov(self, a, b):
        return sum(ca * cb * self.p[i][j] for i, ca in a for j, cb in b)

    def _offset(self, i, axis):
        """第 i 個相對船的位置，投影到 axis。"""
        return (sum(cf * self.x[j] for j, cf in self._relative(i, axis))
                - self.eye[0] * axis[0] - self.eye[1] * axis[1])

    def _where(self, i):
        """從最近一幀的相機位置看第 i 個：（方位 [deg], 距離 [m]）。"""
        dx, dy = self._offset(i, (1.0, 0.0)), self._offset(i, (0.0, 1.0))
        return math.degrees(math.atan2(dy, dx)), math.hypot(dx, dy)

    def _sigma(self, i):
        """第 i 個相對船的位置，誤差最大方向的標準差 [m]。"""
        hx, hy = self._relative(i, (1.0, 0.0)), self._relative(i, (0.0, 1.0))
        xx, xy, yy = self._cov(hx, hx), self._cov(hx, hy), self._cov(hy, hy)
        return math.sqrt(max(0.0, (xx + yy) / 2 + math.hypot((xx - yy) / 2, xy)))

    def _side_var(self, dist):
        return (max(dist, CLOSEST) * math.radians(self.cfg.bearing_sigma)) ** 2

    def _correct(self, h, error, var):
        """h 方向量到的跟估的差 error、量測的變異是 var：卡爾曼更新，所有相關的狀態一起動。"""
        n = range(len(self.x))
        ph = [sum(cf * self.p[i][j] for j, cf in h) for i in n]
        s = sum(cf * ph[j] for j, cf in h) + var
        for i in n:
            k = ph[i] / s
            self.x[i] += k * error
            row = self.p[i]
            for j in n:
                row[j] -= k * ph[j]

    def _locate(self, i, o, weight):
        """用這個觀測修正位置。weight：離上次越近，跟上次越像是同一個錯，份量越小。"""
        # 投影到「估的方位」而不是「量到的方位」：用量到的，方位的誤差每一幀都會被當成比較近的證據，
        # 估不出距離時地標會自己慢慢滑到船邊
        bearing, r = self._where(i)
        ahead, right = _axes(bearing)
        side = r * math.sin(math.radians(o.bearing - bearing))
        self._correct(self._relative(i, right), side, self._side_var(r) / weight)
        r = self._offset(i, ahead)
        error, sigma = self._range(r, o)
        if math.isfinite(error):
            self._correct(self._relative(i, ahead), error, sigma ** 2 / weight)

    def _dist_sigma(self, dist, o):
        """這麼遠的東西，距離會量錯多少 [m]。"""
        if math.isfinite(o.below):
            return math.radians(self.cfg.elev_sigma) * (dist * dist + o.below * o.below) / o.below
        return self.cfg.size_frac * dist

    def _range(self, r, o):
        """距離差多少、誤差多少，r 是現在估的距離。真正量到的是角度，跟 1 / 距離成正比，所以在 r 這裡換算成公尺：直接用量到
        的距離算的話，量得太近的份量比量得太遠的重，會越估越近；很遠的框也會跟誰都配得上。
        量不出距離時還是知道它在前面、比 within 近：r 不在這個範圍就當作量到範圍的邊緣，在的話沒有距離可以說（NaN）。"""
        near = max(r, CLOSEST)
        if math.isfinite(o.dist):
            return near - r + near * (1.0 - near / o.dist), self._dist_sigma(near, o)
        if CLOSEST <= r <= o.within:
            return math.nan, math.nan
        return min(near, o.within) - r, CLOSEST

    # ---------- 配對、新增、刪除 ----------

    def _cost(self, i, o):
        """第 i 個配這個觀測的代價，不同種類不能配（None）。位置差了誤差的幾倍的平方，加上「位置很不確定的誰都配得上」、長得不像
        的代價。"""
        k = self.live[i]
        if k.kind != o.kind:
            return None
        ahead, right = _axes(o.bearing)
        ha, hr = self._relative(i, ahead), self._relative(i, right)
        r, side = self._offset(i, ahead), self._offset(i, right)
        noise = self._side_var(r)
        s_side = self._cov(hr, hr) + noise
        e, sigma = self._range(r, o)
        if math.isfinite(e):
            s_ahead, s_mix = self._cov(ha, ha) + sigma ** 2, self._cov(ha, hr)
            det = s_ahead * s_side - s_mix ** 2
            d2 = (e * e * s_side + 2 * e * side * s_mix + side * side * s_ahead) / det
            spread = det / (noise * sigma ** 2)
        else:
            d2, spread = side * side / s_side, s_side / noise
        return d2 + math.log(spread) + _unlike(k.kind, k.look, Look(o.scores, tall=o.tall), self.cfg)

    def _new(self, o):
        """用一個觀測新增一個：位置 = 船 + 觀測，所以船的誤差也是它的誤差。"""
        d, sd = o.dist, self._dist_sigma(o.dist, o)
        if not math.isfinite(d):                        # 估不出距離：先假設，之後從不同方向看到就會準
            d, sd = min(4.0, 0.6 * o.within), min(2.0, 0.3 * o.within)
        ahead, right = _axes(o.bearing)
        va, vr = sd * sd, self._side_var(d)
        for row in self.p:
            row += row[:2]
        self.p += [list(row) for row in self.p[:2]]
        n = len(self.x)
        for i in range(2):
            self.x.append(self.eye[i] + self.x[i] + d * ahead[i])
            for j in range(2):
                self.p[n + i][n + j] += va * ahead[i] * ahead[j] + vr * right[i] * right[j]
        self.live.append(_Track(self.next_id, o.kind, self.t))
        self.next_id += 1
        self._seen(self.live[-1], o)

    def _seen(self, k, o):
        """記下這次看到的樣子。"""
        k.last_t = self.t
        k.ranged = k.ranged or math.isfinite(o.dist)
        if self.t - k.view_t < self.cfg.once_s:
            return
        k.view_t = self.t
        k.hits += 1
        k.add(o)

    def _drop(self, i):
        del self.live[i]
        j = self._at(i)[0]
        del self.x[j:j + 2], self.p[j:j + 2]
        for row in self.p:
            del row[j:j + 2]

    def _known(self):
        """承認的那幾個（索引）：每一種只有場上那麼多個，取看得最多次的，而且至少看到兩次。門柱不算桿子。"""
        out = set()
        for kind, k in KINDS.items():
            ids = [i for i, q in enumerate(self.live) if q.kind == kind and q.hits >= 2 and not self._gate_post(i, out)]
            out.update(sorted(ids, key=lambda i: -self.live[i].hits)[:sum(k.names.values())])
        return out

    def _gate_post(self, i, gates):
        """是不是門柱：在承認的門（gates）旁邊，而且沒有量到它是矮的。"""
        def place(j):
            return [self.x[n] for n in self._at(j)]
        tall = self.live[i].look.tall
        return self.live[i].kind == 'flare' and (tall is None or tall > 0.5) and any(
            math.dist(place(i), place(j)) < GATE_POST for j in gates)

    def _forget(self):
        """沒承認的，一陣子沒看到就刪掉，看過越多次等越久（看到一次的等 2 秒）。"""
        known = self._known()
        for i in reversed(range(len(self.live))):
            if i not in known and self.t - self.live[i].last_t > 2 * self.cfg.once_s * self.live[i].hits:
                self._drop(i)

    # ---------- 查詢 ----------

    def tracks(self):
        """→ [TrackInfo]，舊的在前。只替承認了的取名字。"""
        looks, known, named = [k.look for k in self.live], self._known(), {}
        for kind, k in KINDS.items():
            ids = [i for i in sorted(known) if self.live[i].kind == kind]
            named.update(zip(ids, name([looks[i] for i in ids], k.names, self.cfg)))
        coloured = [i for i in named if self.live[i].kind == 'flare' and looks[i].colour and named[i][ORANGE] < 0.5]
        out = []
        for i, k in enumerate(self.live):
            probs = {n: p for n, p in named.get(i, {}).items() if n}
            best = max(probs, key=probs.get, default='')
            bearing, dist = self._where(i)
            x, y = self._at(i)
            out.append(TrackInfo(
                id=k.id, kind=k.kind, label=best if probs.get(best, 0.0) > 0.5 else '', prob=probs.get(best, 0.0),
                probs=probs, x=self.x[x], y=self.x[y], sigma=self._sigma(i), bearing=bearing, dist=dist,
                compared=i in coloured and len(coloured) > 1,
                ranged=k.ranged, tall=None if looks[i].tall is None else looks[i].tall > 0.5, colour=looks[i].colour,
                confirmed=i in known, hits=k.hits, last_t=k.last_t))
        return out
