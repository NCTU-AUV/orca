"""在 Jetson 上定深、定向的控制器：飛控認不到深度計、切不進 ALT_HOLD 時，由 auv_adapter 用外部的深度
（DVL 的 /dvl/depth）自己算垂直推力。這個檔案不 import ROS，可以單獨測（test/test_depth_hold.py）。

飛控留在 STABILIZE（姿態自穩，垂直方向是開迴路的推力），這裡補上兩件 ALT_HOLD 原本做的事：

定深（DepthHold）
  - 深度量測大約 8 Hz、雜訊約 0.7 cm（DVL 的壓力）。先用 alpha-beta 濾波器估深度和下沉速度，
    控制迴路（adapter 的 20 Hz）用外插到當下的估計值。
  - 兩圈（跟 ArduSub 自己的定深同一個架構）：
      外圈  要的下沉速度 = kz ×（目標深度 - 目前深度），限制在 ±max_rate；
      內圈  推力 = hover - kv·ev - ki·∫ev，ev = 要的下沉速度 - 估計的下沉速度
            （往下為正；推力往上為正，所以要往下時推力更負）。
    hover 是維持深度大約要的推力：船是正浮力，要一直往下壓，所以是負的。hover 設得不準時，積分在
    下潛的過程中就會補上（它積的是速度誤差，不是深度誤差，目標還很遠時不會累積出過衝）。
  - 輸出飽和時只讓積分往離開飽和的方向走，而且有上限。
  - 前進補償：前後推力會讓船身俯仰、把船往下帶（實機 surge 0.3 時約等於多往下推 0.09），推力一停又消失。
    只靠積分去追的話，去程累積的修正在停下來的瞬間變成過頭，船會往上浮二、三十公分。所以直接加
    surge_ff × |surge|（一階延遲 surge_ff_tau 秒，跟俯仰建立的時間差不多），積分就不用累積。
  - surge_ff_learn：補償係數估不準的時候（2026-12-12 實機第三次：給 0.09，實際要 0.17 左右），差的部分還是
    會進積分，停下來一樣反彈。所以前進中（|surge| > 0.05）把本來要加進積分的量改成修補償係數 k：
    前進時學到的修正跟著 surge 一起消失，積分維持前進前的值。k 在上鎖（reset）後回到 surge_ff。
  - 深度超過 stale_s 沒更新：先用「hover + 積分項」（學到的懸停推力）撐 coast_s 秒，不追目標；
    再久就不出力（update 回傳 None），由 adapter 送 0，船慢慢浮上來。恢復後接著定深。
  - 預設的增益是照模擬量到的垂直動態挑的（test/test_depth_hold.py 的 Plant）：0.5 m 的階梯約 12 秒進到 ±2 cm、
    過衝約 2 cm；推力強度、浮力、反應時間各差到兩倍時過衝仍在 5 cm 以內。實機要下水用 water_depth.py 調。

定向（yaw_effort）
  - STABILIZE 下 yaw 搖桿是轉速指令，放開（0）時飛控鎖住當下的航向。所以用比例控制把航向誤差換成轉速，
    再換成搖桿量；誤差小於 tol 就送 0 交給飛控鎖。
  - 搖桿有死區（RC4_DZ）：小於死區的量飛控當成 0，所以搖桿量 = 死區 + 轉速／滿轉速 ×（1 - 死區）。

方向與單位同 orca_msgs/AuvControl：深度往下為正 [m]；heave 往上為正、yaw 順時針為正，範圍 [-1, 1]。
"""
import dataclasses
import math


@dataclasses.dataclass
class DepthHoldConfig:
    kz: float = 0.3             # 外圈：每公尺深度誤差要多少升降速度 [1/s]
    kv: float = 0.25            # 內圈：每 m/s 速度誤差給多少推力
    ki: float = 0.15            # 內圈的積分：每公尺（速度誤差的積分）給多少推力
    hover: float = -0.16        # 維持深度大約要的 heave（負 = 往下推）。每台船不一樣，實際的值在 config/auv_adapter.yaml
    max_effort: float = 0.6     # |heave| 上限
    i_limit: float = 0.3        # 積分項的上限
    max_rate: float = 0.15      # 升降速度的上限 [m/s]；沒給目標深度時 heave = ±1 的升降速度也是它
    surge_ff: float = 0.0       # 前進補償：|surge| = 1 時少往下推多少（0 = 不補償）；surge_ff_learn 時是起始值
    surge_ff_tau: float = 0.7   # 補償跟上 surge 的時間常數 [s]
    surge_ff_learn: bool = False    # 前進中把本來要進積分的修正改成修補償係數（見檔頭）
    surge_ff_max: float = 1.0   # 學到的補償係數的上限
    surge_ff_gain: float = 1.0  # 修補償係數的速度，相對於積分（ki）的倍數
    alpha: float = 0.5          # alpha-beta 濾波器：深度的修正比例
    beta: float = 0.1           # 速度的修正比例
    stale_s: float = 0.6        # 深度量測超過這麼久沒更新就不再追目標（8 Hz 時約連掉 5 筆）
    coast_s: float = 2.0        # 之後再用懸停推力撐這麼久，還沒恢復就不出力
    jump_m: float = 0.5         # 跟估計值差超過這個的量測當成壞值丟掉；連續 jump_n 筆都這樣就相信它、重新開始
    jump_n: int = 4
    # IMU 的垂直加速度融合進深度、速度的估計（0 = 不用，只用 alpha-beta）。值是觀測器的頻寬 [rad/s]：
    # 比它快的變化看 IMU，比它慢的看深度量測。做法跟 ArduSub 的 ALT_HOLD 一樣（AC_PosControl 最內圈用
    # AHRS 的垂直加速度）：推力一有變化，加速度馬上看得到，不用等深度變了才知道
    imu_w: float = 0.0
    imu_stale_s: float = 0.25   # IMU 超過這麼久沒更新就退回 alpha-beta
    imu_bias_max: float = 0.5   # 加速度偏差估計值的上限 [m/s²]


@dataclasses.dataclass
class YawConfig:
    kp: float = 1.5             # 每度誤差給多少 deg/s
    max_rate: float = 40.0      # 轉速上限 [deg/s]
    full_rate: float = 202.5    # 搖桿打到底的轉速 [deg/s] = 45 × ACRO_YAW_P（CUAV V5、模擬 4.5；AET-H743 是 3.375 → 151.9）
    deadzone: float = 0.10      # 搖桿死區 = RC4_DZ / 400（RC4_DZ 40）
    tol: float = 1.5            # 誤差在這個角度內就送 0，交給飛控鎖住航向 [deg]


@dataclasses.dataclass
class ThrustConfig:
    """垂直推進器的推力修正（見 linearize）。"""
    enable: bool = False
    deadband: float = 0.0625    # 推進器不出力的指令範圍（25 µs / 400）
    reverse: float = 0.8        # 往上推的推力相對於往下推的比例
    # 飛控輸出 1～4（垂直推進器）往下推時 PWM 增減的方向。2026-12-12 實機懸停時的輸出是 (-, +, +, -)
    signs: list = dataclasses.field(default_factory=lambda: [-1, 1, 1, -1])
    stale_s: float = 0.5        # 飛控的輸出（/mavros/rc/out）超過這麼久沒更新就不修正


def clamp(v, limit):
    return max(-limit, min(limit, v))


def accel_down(qw, qx, qy, qz, ax, ay, az, gravity=9.80665):
    """/mavros/imu/data 的姿態（機體 FLU → ENU）跟機體座標的加速度（含重力）→ 垂直加速度，往下為正、扣掉重力 [m/s²]。"""
    up = 2.0 * (qx * qz - qw * qy) * ax + 2.0 * (qy * qz + qw * qx) * ay + (1.0 - 2.0 * (qx * qx + qy * qy)) * az
    return gravity - up


def thrust(x, cfg):
    """一顆垂直推進器的指令（往下為正，[-1, 1]）→ 推力（任意單位）：死區之外跟指令的平方成正比。"""
    m = max(0.0, abs(x) - cfg.deadband)
    return m * m if x > 0.0 else -cfg.reverse * m * m


def thruster_offsets(pwm, cfg):
    """飛控輸出 1～4 的 PWM → 每顆相對於四顆平均的偏移（往下為正，[-1, 1]）。
    這是飛控為了修俯仰、橫滾加上去的，跟 heave 無關。"""
    down = [s * (p - 1500.0) / 400.0 for s, p in zip(cfg.signs, pwm)]
    mean = sum(down) / len(down)
    return [d - mean for d in down]


def linearize(heave, offsets, cfg):
    """heave：定深要的垂直推力，意思是「四顆垂直推進器都出這麼多」時的推力。
    offsets：飛控目前加在每顆上的偏移（thruster_offsets）。回傳實際要送的 heave。

    飛控修俯仰時前後兩對垂直推進器的指令差很多（實機前進時差到 ±0.24），而推力有死區、又跟指令的
    平方成正比，所以同一個 heave，偏移越大，四顆加起來往下的推力越大。2026-12-12 實機 qual_video：
    前進時定深以為只出了 5% 的力，實際有懸停的七、八成；前進停下後以為出了六成，實際是 1.2 倍。
    這裡反過來解：找一個 heave，讓四顆照目前的偏移加起來的推力等於定深要的。"""
    if not cfg.enable or not offsets or max(abs(e) for e in offsets) < 0.01:
        return heave
    want = thrust(-heave, cfg)
    lo, hi = -1.0, 1.0          # 往下為正的平均指令
    for _ in range(24):
        mid = 0.5 * (lo + hi)
        if sum(thrust(mid + e, cfg) for e in offsets) / len(offsets) < want:
            lo = mid
        else:
            hi = mid
    return -0.5 * (lo + hi)


def wrap_deg(v):
    """換算到 [-180, 180)。"""
    return (v + 180.0) % 360.0 - 180.0


def yaw_effort(error_deg, cfg):
    """航向誤差（目標 - 目前，順時針為正，已 wrap）→ yaw 搖桿量。"""
    if not math.isfinite(error_deg) or abs(error_deg) <= cfg.tol:
        return 0.0
    rate = min(cfg.max_rate, cfg.kp * abs(error_deg))
    stick = cfg.deadzone + (1.0 - cfg.deadzone) * rate / cfg.full_rate
    return math.copysign(min(1.0, stick), error_deg)


class DepthHold:
    """時間一律用呼叫端給的 t（秒，單調遞增）。

    measure(t, depth)   每收到一筆深度量測呼叫
    update(t, target)   控制迴路每一步呼叫，回傳 heave；深度不可用時回傳 None
    reset()             不在定深時（上鎖、別的模式）每一步呼叫，下次 update 從當下的深度重新開始
    """

    def __init__(self, cfg=None):
        self.cfg = cfg or DepthHoldConfig()
        self.z = None           # 估計的深度（最後一筆量測當下）
        self.v = 0.0            # 估計的下沉速度 [m/s]
        self.t_meas = -math.inf     # 最後一筆深度量測的時間
        self.t_est = -math.inf      # z、v 是哪個時間的值（不用 IMU 時 = t_meas）
        self.a = 0.0            # 最後一筆 IMU 的垂直加速度（往下為正）
        self.b = 0.0            # 估計的加速度偏差
        self.t_acc = -math.inf
        self.rejected = 0
        self.reset()

    # ---------- 估測 ----------

    def imu_active(self, t):
        return self.cfg.imu_w > 0.0 and t - self.t_acc <= self.cfg.imu_stale_s

    def propagate(self, t):
        """用最後一筆加速度把 z、v 推到 t。"""
        dt = min(0.3, t - self.t_est)
        if dt > 0.0:
            acc = self.a - self.b
            self.z += self.v * dt + 0.5 * acc * dt * dt
            self.v += acc * dt
        self.t_est = max(self.t_est, t)

    def accel(self, t, a_down):
        """每收到一筆 IMU 呼叫。a_down：垂直加速度，往下為正、扣掉重力（accel_down）。"""
        if not math.isfinite(a_down) or self.cfg.imu_w <= 0.0:
            return
        if self.z is not None and self.imu_active(t):
            self.propagate(t)
        self.a, self.t_acc = a_down, t

    def measure(self, t, depth):
        if not math.isfinite(depth):
            return
        c = self.cfg
        dt = t - self.t_meas
        if self.z is None or dt <= 0.0 or dt > c.stale_s:
            # 第一筆，或斷了一陣子：重新開始
            self.z, self.v, self.t_meas, self.t_est, self.rejected = depth, 0.0, t, t, 0
            return
        imu = self.imu_active(t)
        if imu:
            self.propagate(t)
            predicted = self.z
        else:
            predicted = self.z + self.v * (t - self.t_est)
        residual = depth - predicted
        if abs(residual) > c.jump_m:
            self.rejected += 1
            if self.rejected < c.jump_n:
                return
            self.z, self.v, self.t_meas, self.t_est, self.rejected = depth, 0.0, t, t, 0
            return
        self.rejected = 0
        if imu:
            # 三個極點都在 imu_w 的觀測器：深度量測修正 z、v，還有加速度的偏差
            w, g = c.imu_w, min(dt, 0.3)
            self.z = predicted + min(1.0, 3.0 * w * g) * residual
            self.v += 3.0 * w * w * g * residual
            self.b = clamp(self.b - w * w * w * g * residual, c.imu_bias_max)
        else:
            self.z = predicted + c.alpha * residual
            self.v += c.beta / dt * residual
        self.t_meas = self.t_est = t

    def fresh(self, t):
        return self.z is not None and t - self.t_meas <= self.cfg.stale_s

    def estimate(self, t):
        """外插到 t 的 (深度, 下沉速度)；深度不可用時是 (None, 0.0)。"""
        if not self.fresh(t):
            return None, 0.0
        return self.z + self.v * (t - self.t_est), self.v

    # ---------- 控制 ----------

    def reset(self):
        self.setpoint = None    # 要維持的深度
        self.v_des = 0.0        # 這一步要的下沉速度 [m/s]
        self.integral = 0.0     # 速度誤差的積分 [m]
        self.ff = 0.0           # 目前的前進補償（加在 heave 上）= k × s
        self.k = self.cfg.surge_ff      # 補償係數（surge_ff_learn 時會在前進中修正）
        self.s = 0.0            # |surge| 經過一階延遲
        self.t_ctrl = None

    def update(self, t, target=None, rate=0.0, surge=0.0):
        """target：目標深度（跟量測同一個座標）；None 時改用 rate（[-1, 1]，往上為正）當升降速度，
        0 = 維持放開當下的深度（同 ALT_HOLD 下的 heave）。surge：這一步送出去的前後推力，算前進補償用。"""
        c = self.cfg
        z, v = self.estimate(t)
        if z is None:
            if self.t_ctrl is not None and t - self.t_meas <= c.stale_s + c.coast_s:
                self.t_ctrl = t
                return clamp(c.hover + self.ff - c.ki * self.integral, c.max_effort)   # 短暫斷訊：懸停推力
            self.reset()
            return None
        dt = 0.0 if self.t_ctrl is None else max(0.0, min(0.2, t - self.t_ctrl))
        self.t_ctrl = t
        if target is not None and math.isfinite(target):
            self.setpoint = target
        elif self.setpoint is None or (math.isfinite(rate) and rate != 0.0):
            self.setpoint = z                       # 沒給目標：停下來時維持當下的深度
        if target is None and math.isfinite(rate) and rate != 0.0:
            self.v_des = -clamp(rate, 1.0) * c.max_rate
        else:
            self.v_des = clamp(c.kz * (self.setpoint - z), c.max_rate)

        cmd = min(1.0, abs(surge)) if math.isfinite(surge) else 0.0
        self.s += (cmd - self.s) * (min(1.0, dt / c.surge_ff_tau) if c.surge_ff_tau > 0.0 else 1.0)

        ev = self.v_des - v                         # 還要再往下多快
        raw = c.hover + self.k * self.s - c.kv * ev - c.ki * self.integral
        # 輸出飽和時只讓積分往「離開飽和」的方向走
        if abs(raw) < c.max_effort or (raw > 0.0) == (ev > 0.0):
            learned = False
            if c.surge_ff_learn and cmd > 0.05 and self.s > 0.05:
                k = self.k - c.surge_ff_gain * c.ki * ev * dt / self.s     # 本來要進積分的修正，改記在補償係數上
                if 0.0 <= k <= c.surge_ff_max:
                    self.k, learned = k, True
            if not learned:
                self.integral += ev * dt
                if c.ki > 0.0:
                    self.integral = clamp(self.integral, c.i_limit / c.ki)
        self.ff = self.k * self.s
        return clamp(c.hover + self.ff - c.kv * ev - c.ki * self.integral, c.max_effort)
