"""偵測結果 → 方位。這個檔案不 import ROS，可以單獨測。

輸入是 orca_perception 的 /detections（vision_msgs/Detection2DArray）：
- bbox 是原始影像的像素座標（detector 不做 letterbox，不用還原）；
- header 沿用影像的：stamp 是拍攝時間，frame_id 是哪一台相機。
  每台相機的 frame_id 要不一樣（config/cameras.yaml）。

每一筆偵測換算成 Sighting：
- bearing／elevation：相對相機光軸的水平、垂直角度 [deg]，用該相機 camera_info 的內參。
  內參是空氣中的；平面視窗在水下會把角度放大約 1.33 倍，閉迴路會收斂，只是等效增益變小。
  沒校正的相機 camera_info 裡的內參全是 0：config 有給標稱視角（hfov）就用它換算，沒給就不能用。
- heading：拍攝當下的航向（VehicleState.heading_at 內插）。
- elev_top／elev_bottom：框上緣、下緣的仰角；clip_top／clip_bottom：框碰到畫面上緣／下緣。
- abs_bearing：目標的絕對方位 = heading + 相機安裝的 yaw + bearing，只有前視相機有意義
  （朝下的相機是 NaN）。轉向中內插的誤差會變大（遙測 20 Hz，但 mavros 拉參數時只有約 5 Hz）；
  要用絕對方位時，先讓船停止轉向再量比較準。

另外保留「各 label 最後一次被看到」的那筆（last_seen），不做任何估測。

偵測可以有好幾個來源（source）：主要的是 /detections（RF-DETR，source 是空字串），另外 /detections/mat 是傳統 CV 的
綠墊和「底部畫面中央圓圈裡藍色的比例」（tools/cv/drum_cv.py --mat-only，source 'mat'）。每台相機、每個來源各留最新一次，
不會互相蓋掉。
/detections/bucket 是底部相機專用的桶子模型（ml/bottom_bucket，source 'bucket'）：框的中心就是圓心，可以在畫面外。
它跟 RF-DETR 認的是同一種東西，所以分開查：相機要寫 'bottom:bucket' 才找得到，寫 'bottom' 或不指定相機的都看不到它。
"""
import math
from dataclasses import dataclass, field


@dataclass(frozen=True)
class CameraConfig:
    name: str                   # front、bottom
    frame_id: str               # 影像 header.frame_id
    info_topic: str             # camera_info 的 topic
    mount_yaw: float = 0.0      # 光軸相對船頭，往右為正 [deg]
    mount_pitch: float = 0.0    # 光軸仰角，0 = 前視、-90 = 朝下 [deg]
    image_yaw: float = 0.0      # 朝下的相機：船頭在畫面的哪個方向，從畫面上方順時針 [deg]
    hfov: float = 0.0           # 標稱水平視角 [deg]：camera_info 沒有內參時用；0 = 不用
    width: int = 0              # 標稱的影像大小 [px]：camera_info 連大小都沒有時用
    height: int = 0

    @property
    def forward_looking(self):
        return abs(self.mount_pitch) < 45.0

    def nominal(self, width, height):
        """標稱視角換算的內參（針孔、光軸在畫面正中央、沒有畸變）；沒給 hfov 或不知道大小時 None。"""
        w, h = width or self.width, height or self.height
        if not (self.hfov > 0 and w and h):
            return None
        f = (w / 2) / math.tan(math.radians(self.hfov / 2))
        return Intrinsics(w, h, f, f, w / 2, h / 2)


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(frozen=True)
class Sighting:
    label: str
    score: float
    camera: str
    t: float                # 拍攝時間（跟 Snapshot.now 同一個時鐘）
    frame: int              # 這台相機的第幾個偵測結果（每則 /detections +1）
    u: float                # bbox 中心 [px]
    v: float
    offset_x: float         # 畫面中央 0、右緣 +1、左緣 -1
    offset_y: float         # 畫面中央 0、下緣 +1、上緣 -1
    bearing: float          # 相對光軸，往右為正 [deg]
    elevation: float        # 相對光軸，往上為正 [deg]
    width: float            # bbox 寬 / 畫面寬
    height: float           # bbox 高 / 畫面高
    heading: float          # 拍攝當下的航向 [deg]，不知道時 NaN
    abs_bearing: float      # 絕對方位 [deg]（前視相機），否則 NaN
    elev_top: float = math.nan      # 框的上緣、下緣相對光軸的仰角 [deg]（立在池底的東西用來估距離）
    elev_bottom: float = math.nan
    clip_top: bool = False          # 框碰到畫面的上緣（東西超出畫面）
    clip_bottom: bool = False       # 框碰到畫面的下緣
    image_yaw: float = 0.0          # 這台相機的 CameraConfig.image_yaw
    aspect: float = 4 / 3           # 畫面寬 / 高

    def on_deck(self, x, y):
        """朝下的相機：畫面上的向量（往右 x、往下 y，兩個要同單位）→ 船上的（往前, 往右舷）。"""
        a = math.radians(self.image_yaw)
        return x * math.sin(a) - y * math.cos(a), x * math.cos(a) + y * math.sin(a)

    @property
    def ahead(self):
        """目標在船的前方多遠（負的是後方），單位同 offset_y（半個畫面高）。"""
        return self.on_deck(self.offset_x * self.aspect, self.offset_y)[0]

    @property
    def clipped(self):
        """框碰到畫面的上緣或下緣：高度不準。"""
        return self.clip_top or self.clip_bottom


@dataclass
class _Frame:
    seq: int = 0
    t: float = -math.inf
    sightings: list = field(default_factory=list)


MAT_SOURCE = 'mat'          # /detections/mat：傳統 CV
# 這個來源只收這些 label：桶子只認 /detections 的，那邊就算發了桶子也不能拿來對準、放球。
# blue_fill：score 是藍色佔圓圈的比例、框是圓圈（圓心在畫面正中央，有大有小好幾個）；不是東西，不記進 last_seen
FILL_LABEL = 'blue_fill'
MAT_LABELS = ('target_mat', FILL_LABEL)
BUCKET_SOURCE = 'bucket'    # /detections/bucket：底部相機的桶子模型
BUCKET_LABELS = ('blue_drum', 'red_drum')
# 分數不到 BUCKET_SURE 的，圓至少要有幾個直徑伸進畫面才算看到。2027-01-01 模擬：池底加綠墊的邊會被認成很大的圓、
# 只有一小角在畫面裡（分數 0.21～0.31，伸進來最多 0.18 個直徑），當真的話還沒到桶子就停下來對準、跟丟。
# 真的桶子只露一段時：模擬 0.25 個直徑就有 0.9 以上；實拍有一張 0.33 分、0.32 個直徑
BUCKET_SURE = 0.5
BUCKET_MIN_INSIDE = 0.25


class Perception:
    def __init__(self, cameras):
        self.cameras = {c.name: c for c in cameras}
        self.by_frame_id = {c.frame_id: c for c in cameras}
        self.intrinsics = {}                        # name → Intrinsics
        self.frames = {c.name: _Frame() for c in cameras}   # 主要來源是相機名稱；其他來源是「相機:來源」
        self.last_seen = {}                         # label → Sighting
        self.uncalibrated = set()                   # camera_info 沒有內參、也沒有標稱視角的相機

    def on_camera_info(self, camera, width, height, k):
        """回傳 True：這台相機沒校正，開始用標稱視角（只有第一次）。有校正的內參一律優先。"""
        if width and height and k[0] > 0 and k[4] > 0:
            self.intrinsics[camera] = Intrinsics(width, height, k[0], k[4], k[2], k[5])
            self.uncalibrated.discard(camera)
            return False
        if camera in self.intrinsics:
            return False
        nominal = self.cameras[camera].nominal(width, height)
        if nominal is None:
            self.uncalibrated.add(camera)
            return False
        self.intrinsics[camera] = nominal
        return True

    def on_detections(self, stamp, frame_id, detections, heading_at, source=''):
        """detections：[(label, score, 中心 u, 中心 v, 寬, 高)]（像素）。
        heading_at(t) → 航向 [deg] 或 NaN。回傳換算好的 Sighting 列表；不認得的相機回傳 None。"""
        cam = self.by_frame_id.get(frame_id)
        if cam is None:
            return None
        k = self.intrinsics.get(cam.name)
        if source == MAT_SOURCE:
            detections = [d for d in detections if d[0] in MAT_LABELS]
        elif source == BUCKET_SOURCE:
            detections = [d for d in detections if d[0] in BUCKET_LABELS and k is not None
                          and (d[1] >= BUCKET_SURE
                               or inside(d[2], d[3], (d[4] + d[5]) / 2, k.width, k.height) >= BUCKET_MIN_INSIDE)]
        key = f'{cam.name}:{source}' if source else cam.name
        name = key if source == BUCKET_SOURCE else cam.name     # Sighting.camera：要用這個名稱才查得到
        frame = self.frames.setdefault(key, _Frame())
        frame.seq += 1
        frame.t = stamp
        if k is None:                   # 還沒有內參
            frame.sightings = []
            return []
        heading = heading_at(stamp)
        out = []
        for label, score, u, v, w, h in detections:
            bearing = math.degrees(math.atan2(u - k.cx, k.fx))
            elevation = math.degrees(math.atan2(k.cy - v, k.fy))
            absb = math.nan
            if cam.forward_looking and math.isfinite(heading):
                absb = (heading + cam.mount_yaw + bearing + 180.0) % 360.0 - 180.0
            out.append(Sighting(
                label=label, score=score, camera=name, t=stamp, frame=frame.seq, u=u, v=v,
                offset_x=(u - k.cx) / (k.width / 2), offset_y=(v - k.cy) / (k.height / 2),
                bearing=bearing, elevation=elevation, width=w / k.width, height=h / k.height,
                heading=heading, abs_bearing=absb,
                elev_top=math.degrees(math.atan2(k.cy - (v - h / 2), k.fy)),
                elev_bottom=math.degrees(math.atan2(k.cy - (v + h / 2), k.fy)),
                clip_top=v - h / 2 <= 1.0, clip_bottom=v + h / 2 >= k.height - 1.0,
                image_yaw=cam.image_yaw, aspect=k.width / k.height))
        out.sort(key=lambda s: -s.score)
        frame.sightings = out
        for s in out:
            if s.label == FILL_LABEL:
                continue
            label = seen_key(s.label, s.camera)
            prev = self.last_seen.get(label)
            if prev is None or s.t >= prev.t:
                self.last_seen[label] = s
        return out

    def snapshot(self):
        """給 Snapshot 用：每台相機、每個來源最新一次的偵測（唯讀的 tuple）。"""
        return {name: (f.seq, f.t, tuple(f.sightings)) for name, f in self.frames.items()}


def inside(u, v, d, width, height):
    """圓（圓心 u, v、直徑 d）伸進畫面多少個直徑：圓心在畫面裡 ≥ 0.5，整個在畫面外 ≤ 0。"""
    out = math.hypot(u - min(max(u, 0.0), width), v - min(max(v, 0.0), height))
    return 0.5 - out / d if d > 0 else 0.0


def seen_key(label, camera):
    """last_seen 的鍵：平常是 label；桶子模型的另外放，不跟 RF-DETR 看到的同名桶子互相蓋掉。"""
    return f'{camera}/{label}' if camera and camera.endswith(':' + BUCKET_SOURCE) else label


def _from(name, camera):
    """frames 的這一筆是不是 camera 的。桶子模型的要指名才算。"""
    cam, _, source = name.partition(':')
    return name == camera if source == BUCKET_SOURCE else camera is None or cam == camera


def find(frames, now, labels, camera=None, max_age=0.5, min_score=0.0):
    """frames（Perception.snapshot()）裡符合條件的 Sighting，分數高的在前。
    只看各相機、各來源「最新那一次」的偵測，而且要在 max_age 秒內拍的。"""
    labels = {labels} if isinstance(labels, str) else set(labels)
    out = []
    for name, (_, t, sightings) in frames.items():
        if not _from(name, camera):
            continue
        if now - t > max_age:
            continue
        out.extend(s for s in sightings if s.label in labels and s.score >= min_score)
    out.sort(key=lambda s: -s.score)
    return out
