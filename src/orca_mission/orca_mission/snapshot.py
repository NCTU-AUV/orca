"""每次 tick 給行為樹和執行器的唯讀快照。不 import ROS。"""
import math
from dataclasses import dataclass, field

from .perception import find


@dataclass(frozen=True)
class Snapshot:
    now: float                      # 秒；跟偵測的 stamp 同一個時鐘（ROS 時間）
    connected: bool = False         # mavros 連上飛控
    armed: bool = False
    mode: str = ''                  # 飛控模式（ALT_HOLD、MANUAL…）
    zeroed: bool = False
    depth: float = math.nan         # [m]，往下為正；沒有資料時 NaN
    heading: float = math.nan       # [deg]，順時針為正；沒有資料時 NaN
    adapter_alive: bool = False
    telemetry_ok: bool = True       # 深度、航向的原始資料還在更新（VehicleState.fresh，歸零前也能看）
    killed: object = None           # /kill_switch：True = kill、False = 正常運行；1 秒內沒收到是 None
    cameras_ready: frozenset = frozenset()      # 有內參可用的相機（收到 camera_info，或用標稱視角）
    cameras_uncalibrated: frozenset = frozenset()   # 收到 camera_info 但裡面沒有內參，config 也沒給標稱視角
    detections_t: float = -math.inf            # 最後一次收到 /detections
    frames: dict = field(default_factory=dict)  # Perception.snapshot()
    last_seen: dict = field(default_factory=dict)   # label → Sighting（桶子模型的鍵見 perception.seen_key）
    plumb_at: object = lambda t: (0.0, 0.0)     # VehicleState.plumb_at
    dropper_holding: object = None  # 放球機構：True 吸住、False 放開、None 沒有回報（/ball_dropper/holding）
    flare_order: str = ''           # 水下通訊收到的 flare 順序（例如 R-B-Y），還沒收到是空字串
    pose: tuple = (0.0, 0.0)        # 推算的位置（localizer.py 的 zero 框：歸零時船頭 +x、右舷 +y）[m]
    flare_map: dict = field(default_factory=dict)  # 看過的 flare 推算位置：label → (x, y, 觀測次數)

    @property
    def state_ok(self):
        return math.isfinite(self.depth) and math.isfinite(self.heading)

    def sightings(self, labels, camera=None, max_age=0.5, min_score=0.0):
        return find(self.frames, self.now, labels, camera, max_age, min_score)

    def best(self, labels, camera=None, max_age=0.5, min_score=0.0):
        found = self.sightings(labels, camera, max_age, min_score)
        return found[0] if found else None
