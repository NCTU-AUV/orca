"""執行器（Task）的共同介面。

一個 Task 是「一段有開始、有結束的動作」，形式跟 ROS action 一樣：
  goal     = 建構時給的參數（Params dataclass，行為樹 YAML 裡那個節點的參數）
  feedback = self.feedback（給人看的一行字，狀態 JSON 和 log 會帶）
  result   = self.status（SUCCEEDED／FAILED／CANCELED）＋ self.message，
             以及 self.outputs（成功時寫進行為樹的 Context.memory，例如掃描挑到的 flare）

TaskRunner 以 20 Hz 呼叫 step(snap)，Task 回傳這一步的 Command（目標深度、目標航向、surge、sway）。
閉迴路（姿態、定深、定向）在飛控；Task 只決定「目標」和正規化的推力，不算力矩。
Task 不碰 ROS，也不能歸零、解鎖、切模式（那些只有任務層的行為節點能做）。
"""
import dataclasses
import enum
import math

from ..perception import seen_key
from ..vehicle import Command, wrap


class Status(enum.Enum):
    RUNNING = 'RUNNING'
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'
    CANCELED = 'CANCELED'


class Task:
    @dataclasses.dataclass
    class Params:
        pass

    @classmethod
    def check(cls, params):
        """載入樹時檢查 YAML 給的參數（dict，不含執行時才有值的 '@名稱'），不對就丟 ValueError。
        名稱、必填、數字、列表 loader 已經檢查過，這裡只放這個執行器自己的規則。"""

    def __init__(self, params=None, **kwargs):
        self.p = params if params is not None else self.Params(**kwargs)
        self.status = Status.RUNNING
        self.feedback = ''
        self.message = ''
        self.outputs = {}           # 成功時交給行為樹的結果（寫進 Context.memory，後面的節點用 @名稱 引用）
        self.hold = Command()       # 開始時正在送的指令（目前的目標深度、航向）
        self.last = self.hold       # 上一步回傳的指令
        self.t0 = None
        self._since = None

    @property
    def name(self):
        return type(self).__name__

    def start(self, snap, hold):
        """TaskRunner 在開始時呼叫一次。hold：目前正在送的指令（推力已歸 0）。"""
        self.hold = self.last = hold
        self.t0 = snap.now
        self.on_start(snap)

    def on_start(self, snap):
        pass

    def resume_from(self, prev):
        """行為樹的同一個節點上次被中斷（取消），現在重新開始：start 之前呼叫，prev 是上次的執行器。預設從頭來。"""

    def ignores(self, snap, obstacles):
        """外面包了 AvoidObstacle 時，每次判斷擋不擋路之前問一次：True = 現在不用閃（之前累積的觀測也丟掉）。
        obstacles：這一幀看到的障礙物（Sighting 的列表，可能是空的）。預設都交給 AvoidObstacle 判斷。"""
        return False

    def tick(self, snap):
        """TaskRunner 每一步呼叫這個（不要覆寫）。"""
        self.last = self.step(snap)
        return self.last

    def step(self, snap):
        """子類別實作：回傳這一步的 Command；結束時呼叫 succeed()／fail() 並回傳它的結果。"""
        raise NotImplementedError

    # ---------- 小工具 ----------

    def elapsed(self, snap):
        return snap.now - self.t0

    def succeed(self, message='', cmd=None):
        """成功結束。cmd：結束時的目標（預設是上一步的）；推力一律歸 0。"""
        self.status, self.message = Status.SUCCEEDED, message
        return (cmd or self.last).stopped()

    def fail(self, message, cmd=None):
        self.status, self.message = Status.FAILED, message
        return (cmd or self.last).stopped()

    def held(self, ok, now, seconds):
        """條件 ok 連續成立滿 seconds 秒才回傳 True。"""
        if not ok:
            self._since = None
            return False
        self._since = now if self._since is None else self._since
        return now - self._since >= seconds


def params_of(task_cls):
    """Task 的參數表：{名稱: 預設值（沒有預設值時是 dataclasses.MISSING）}。"""
    return {f.name: (f.default if f.default is not dataclasses.MISSING else
                     f.default_factory() if f.default_factory is not dataclasses.MISSING else
                     dataclasses.MISSING)
            for f in dataclasses.fields(task_cls.Params)}


def finite_or(v, default):
    return v if v is not None and math.isfinite(v) else default


def is_number(v):
    """YAML 給的值是不是可以用的數字（true/false、NaN、無限大都不算）。"""
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _labels(v):
    """label 參數可以寫一個字串或一串，一律換成列表。"""
    return [v] if isinstance(v, str) else list(v)


def just_seen(snap, labels, camera, min_score, within=2.0):
    """within 秒內 camera 看過 labels 其中之一（不一定還看得到）：最近的那筆，沒有就 None。
    給「剛在底部相機看到、船還在滑行就換下一個執行器」用：畫面邊緣的目標常常掉幀，不能當成沒看過。"""
    seen = [s for s in (snap.last_seen.get(seen_key(label, camera)) for label in labels)
            if s is not None and s.camera == camera and s.score >= min_score and snap.now - s.t < within]
    return max(seen, key=lambda s: s.t, default=None)


def tracked(snap, labels, camera, max_age, min_score, track_min_score, gate, ref, skip=()):
    """已經鎖定目標之後找它：分數 ≥ min_score 的照收；分數只有 track_min_score～min_score 的，
    絕對方位（不知道時用拍攝當下的航向 + 方位角）要在 ref ± gate 度內才收。都沒有：None。

    找目標（決定要撞哪支）用嚴格的 min_score；鎖定之後在已知的方位附近放寬，偵測在門檻邊上時才不會
    一直跟丟（2026-12-10 模擬：紅 flare 在 2.6 m，門檻 0.5 時每 1.5 秒中位數 1 幀、0.4 時 11 幀）。
    畫面其他地方的低分框（誤判）不收。track_min_score < 0：不放寬（跟以前一樣只看 min_score）。
    skip 裡的 label 不放寬（只看 min_score）。
    """
    lo = min_score if track_min_score < 0 else min(track_min_score, min_score)
    for s in snap.sightings(labels, camera, max_age, lo):      # 分數高的在前
        if s.score >= min_score:
            return s
        if s.label in skip:
            continue
        a = s.abs_bearing
        if not math.isfinite(a) and math.isfinite(s.heading):
            a = s.heading + s.bearing
        if math.isfinite(a) and math.isfinite(ref) and abs(wrap(a - ref)) <= gate:
            return s
    return None
