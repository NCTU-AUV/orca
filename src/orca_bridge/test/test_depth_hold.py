"""depth_hold.py 的測試：用簡化的垂直運動模型閉迴路跑。不需要 ROS。

模型（Plant）的結構和數字來自 2026-12-12 在模擬（Gazebo + ArduSub SITL，STABILIZE）做的開迴路測試：
固定的 heave 之下船很快到一個穩定的升降速度（阻力大），推力有死區（|heave| < 0.09 不出力），
不出力時以 0.17 m/s 往上浮，heave -0.20 時 0.22 m/s 往下、-0.30 時 0.64 m/s。所以
  穩定的下沉速度 = gain × max(0, |heave| - deadband) × 方向 - buoy，速度以時間常數 tau 跟上。
懸停的 heave = -(deadband + buoy / gain) ≈ -0.14。實機還沒量過，測試裡把 gain、buoy、tau 各改一輪確認不會振盪。
量測 8 Hz、雜訊 0.7 cm、延遲 0.1 秒（DVL 壓力 2026-12-12 實機靜置量到的雜訊）。控制 20 Hz，同 auv_adapter。
"""
import math
import random
import statistics

import pytest

from orca_bridge.depth_hold import (DepthHold, DepthHoldConfig, ThrustConfig, YawConfig, accel_down, linearize,
                                    thrust, thruster_offsets, wrap_deg, yaw_effort)

DT = 0.005


class Plant:
    def __init__(self, gain=3.55, buoy=0.173, tau=0.5, deadband=0.09, depth=0.0, seed=1):
        self.z, self.w, self.thrust = depth, 0.0, 0.0      # 深度（往下 +）、下沉速度、實際推力（往上 +，扣掉死區之後）
        self.gain, self.buoy, self.tau, self.deadband = gain, buoy, tau, deadband
        self.rng = random.Random(seed)
        self.history = []                                   # (t, z)，給延遲的量測用

    @property
    def hover(self):
        return -(self.deadband + self.buoy / self.gain)

    def step(self, t, heave):
        cmd = 0.0 if abs(heave) <= self.deadband else math.copysign(abs(heave) - self.deadband, heave)
        self.thrust += (cmd - self.thrust) * DT / 0.1      # 推進器的延遲
        steady = -self.gain * self.thrust - self.buoy
        self.w += (steady - self.w) * DT / self.tau
        self.z += self.w * DT
        if self.z <= 0.0:                                   # 水面
            self.z, self.w = 0.0, max(0.0, self.w)
        self.history.append((t, self.z))

    def measured(self, t, latency=0.1, noise=0.007):
        while len(self.history) > 1 and self.history[1][0] <= t - latency:
            self.history.pop(0)
        return self.history[0][1] + self.rng.gauss(0.0, noise)


def run(hold, plant, seconds, target=None, rate=0.0, measure=lambda t: True, t0=0.0):
    """閉迴路跑 seconds 秒，回傳 [(t, 真實深度, heave)]（20 Hz）。measure(t) 為 False 時那筆量測不送（模擬斷訊）。"""
    out = []
    heave = 0.0
    steps = int(round(seconds / DT))
    for i in range(steps):
        t = t0 + i * DT
        plant.step(t, heave)
        if i % 25 == 0 and measure(t):                      # 8 Hz
            hold.measure(t, plant.measured(t))
        if i % 10 == 0:                                     # 20 Hz
            u = hold.update(t, target(t) if callable(target) else target, rate)
            heave = 0.0 if u is None else u
            out.append((t, plant.z, u))
    return out


def tail(log, seconds):
    end = log[-1][0]
    return [z for t, z, _ in log if t > end - seconds]


def test_step_to_depth():
    plant, hold = Plant(), DepthHold()
    log = run(hold, plant, 40.0, target=0.5)
    depths = [z for _, z, _ in log]
    assert max(depths) < 0.5 + 0.05                         # 過衝 < 5 cm
    reached = next(t for t, z, _ in log if abs(z - 0.5) < 0.02)
    assert reached < 15.0
    last = tail(log, 10.0)
    assert abs(statistics.mean(last) - 0.5) < 0.01          # 穩態誤差 < 1 cm
    assert statistics.pstdev(last) < 0.015                  # 波動 < 1.5 cm


@pytest.mark.parametrize('plant', [
    dict(gain=1.8), dict(gain=7.0), dict(buoy=0.08), dict(buoy=0.30), dict(tau=0.25), dict(tau=1.0),
    dict(gain=7.0, tau=1.0), dict(gain=1.8, buoy=0.30)])
def test_robust_to_plant(plant):
    """推力強度、浮力（= 懸停推力，跟設定的 hover 差到 0.1）、反應時間跟模擬量到的不一樣時：
    不振盪、過衝有限，積分把 hover 的誤差吃掉。"""
    plant, hold = Plant(**plant), DepthHold()
    log = run(hold, plant, 60.0, target=0.5)
    assert max(z for _, z, _ in log) < 0.5 + 0.08
    last = tail(log, 10.0)
    assert abs(statistics.mean(last) - 0.5) < 0.015
    assert statistics.pstdev(last) < 0.015


def test_change_target_up_and_down():
    plant, hold = Plant(), DepthHold()
    log = run(hold, plant, 90.0, target=lambda t: 0.3 if t < 30 else (0.6 if t < 60 else 0.2))
    for end, want in ((30.0, 0.3), (60.0, 0.6), (90.0, 0.2)):
        seg = [z for t, z, _ in log if end - 8.0 < t <= end]
        assert abs(statistics.mean(seg) - want) < 0.015, (end, want)
    assert max(z for _, z, _ in log) < 0.6 + 0.05
    assert min(z for t, z, _ in log if t > 75) > 0.2 - 0.05


def test_big_step_does_not_wind_up():
    """目標遠在 3 m：設定深度慢慢移動，推力不該長時間飽和，到了之後過衝也要小。"""
    plant, hold = Plant(), DepthHold()
    log = run(hold, plant, 60.0, target=3.0)
    assert max(z for _, z, _ in log) < 3.0 + 0.08
    assert abs(statistics.mean(tail(log, 10.0)) - 3.0) < 0.015
    saturated = sum(1 for _, _, u in log if u is not None and abs(u) >= hold.cfg.max_effort - 1e-9)
    assert saturated < 0.05 * len(log)


def test_stale_measurement_stops_and_recovers():
    plant, hold = Plant(), DepthHold()
    log = run(hold, plant, 60.0, target=0.5, measure=lambda t: not 20.0 <= t < 28.0)
    coast = [u for t, _, u in log if 20.8 < t < 22.4]
    assert coast and all(u is not None and abs(u - plant.hover) < 0.03 for u in coast)   # 先用懸停推力撐
    assert abs(next(z for t, z, _ in log if t > 22.4) - 0.5) < 0.05                       # 這段深度大致不變
    during = [u for t, _, u in log if 23.0 < t < 28.0]
    assert during and all(u is None for u in during)        # 再久就不出力
    assert min(z for t, z, _ in log if 24.0 < t < 29.0) < 0.3   # 船往上浮
    assert abs(statistics.mean(tail(log, 8.0)) - 0.5) < 0.015   # 恢復後回到目標


def test_short_dropout_rides_through():
    """斷 1.5 秒（比 stale_s 長、比 stale_s + coast_s 短）：深度幾乎不動。"""
    plant, hold = Plant(), DepthHold()
    log = run(hold, plant, 40.0, target=0.5, measure=lambda t: not 25.0 <= t < 26.5)
    assert all(u is not None for t, _, u in log if t > 1.0)
    assert all(abs(z - 0.5) < 0.04 for t, z, _ in log if t > 24.0)


def run_with_surge(cfg, seconds=55.0, push=0.09):
    """定深 0.3 m；第 20～30 秒前進（surge 0.3），船被往下帶：等效多往下推 push，一階延遲 0.7 秒。
    回傳 [(t, 深度)]。"""
    plant, hold = Plant(buoy=(0.21 - 0.09) * 3.55), DepthHold(cfg)      # 實機的懸停推力 -0.21
    out, heave, drag = [], 0.0, 0.0
    for i in range(int(round(seconds / DT))):
        t = i * DT
        surge = 0.3 if 20.0 <= t < 30.0 else 0.0
        drag += (push * surge / 0.3 - drag) * DT / 0.7
        plant.step(t, heave - drag)
        if i % 25 == 0:
            hold.measure(t, plant.measured(t))
        if i % 10 == 0:
            heave = hold.update(t, 0.3, surge=surge)
            out.append((t, plant.z))
    return out


def test_surge_feedforward():
    """前進補償：去程不會被帶深、停下來不會反彈；沒有補償時兩者都很大（2026-12-12 實機看到的樣子）。"""
    def worst(log):
        return (max(z for t, z in log if 20 <= t < 30) - 0.3, 0.3 - min(z for t, z in log if 30 <= t < 45))
    deep, rebound = worst(run_with_surge(DepthHoldConfig(hover=-0.21)))
    assert deep > 0.15 and rebound > 0.15
    deep, rebound = worst(run_with_surge(DepthHoldConfig(hover=-0.21, surge_ff=0.3)))
    assert deep < 0.05 and rebound < 0.05
    # 補償估得不準（實際只有六成，或多了四成）也要比沒有補償好很多
    for push in (0.055, 0.125):
        deep, rebound = worst(run_with_surge(DepthHoldConfig(hover=-0.21, surge_ff=0.3), push=push))
        assert deep < 0.12 and rebound < 0.12, (push, deep, rebound)


def test_surge_feedforward_learns():
    """補償係數估得差很多（實際干擾是估的 0～2 倍）時，前進中的偏移還是有，但停下來不會反彈：
    前進時的修正記在補償係數上，跟著 surge 一起消失。"""
    def after(cfg, push):
        return max(abs(z - 0.3) for t, z in run_with_surge(cfg, push=push) if 31 <= t < 45)
    for push in (0.0, 0.055, 0.09, 0.125, 0.18):
        assert after(DepthHoldConfig(hover=-0.21, kz=0.5, surge_ff=0.3, surge_ff_learn=True), push) < 0.05, push
    assert after(DepthHoldConfig(hover=-0.21, kz=0.5, surge_ff=0.3), 0.18) > 0.15       # 不學的話反彈很大
    assert after(DepthHoldConfig(hover=-0.21, kz=0.5, surge_ff=0.3), 0.0) > 0.15


def test_thruster_offsets():
    """2026-12-12 實機的兩個時刻：懸停、前進中（飛控為了拉平機頭，前面一對往下、後面一對往上）。"""
    cfg = ThrustConfig(enable=True)
    hover = thruster_offsets([1500 - 88, 1500 + 87, 1500 + 60, 1500 - 60], cfg)
    assert hover == pytest.approx([0.036, 0.033, -0.034, -0.034], abs=0.002)
    surge = thruster_offsets([1500 - 110, 1500 + 105, 1500 - 95, 1500 + 100], cfg)
    assert surge == pytest.approx([0.25, 0.24, -0.26, -0.27], abs=0.02)


def test_linearize():
    cfg = ThrustConfig(enable=True)
    force = lambda heave, offsets: sum(thrust(-heave + e, cfg) for e in offsets) / len(offsets)
    # 沒有偏移、沒開、沒有資料：原樣
    assert linearize(-0.2, [0.0] * 4, cfg) == -0.2
    assert linearize(-0.2, [0.25, 0.25, -0.25, -0.25], ThrustConfig()) == -0.2
    assert linearize(-0.2, None, cfg) == -0.2
    # 有偏移：修正後四顆加起來的推力等於「四顆都出 heave」的推力
    for offsets in ([0.035, 0.035, -0.035, -0.035], [0.125, 0.125, -0.125, -0.125], [0.25, 0.24, -0.26, -0.27],
                    [-0.2, -0.2, 0.2, 0.2], [0.1, -0.1, 0.05, -0.05]):
        for heave in (-0.5, -0.3, -0.19, -0.1, 0.15, 0.3):
            out = linearize(heave, offsets, cfg)
            assert force(out, offsets) == pytest.approx(thrust(-heave, cfg), abs=1e-5), (offsets, heave)
    # 實機前進停下後的那一刻：前面一對 105、後面一對 5（平均 heave -0.13），實際推力比懸停還大；
    # 修正後同樣要 -0.13 的推力，只需要送很小的 heave
    off = [0.125, 0.125, -0.125, -0.125]
    assert force(-0.13, off) > 1.1 * force(-0.185, [0.035, 0.035, -0.035, -0.035])
    assert -0.06 < linearize(-0.13, off, cfg) < 0.0
    # 前進中（前後差 ±0.25）：要懸停的推力時，送出去的平均指令很小
    assert abs(linearize(-0.19, [0.25, 0.25, -0.25, -0.25], cfg)) < 0.06


def test_accel_down():
    g = 9.80665
    assert accel_down(1, 0, 0, 0, 0, 0, g) == pytest.approx(0.0)             # 水平靜止
    assert accel_down(1, 0, 0, 0, 0, 0, g - 0.1) == pytest.approx(0.1)       # 往下加速：量到的比重力小
    # 機頭朝下 10°（繞機體 y 軸）靜止：重力分到 x、z 兩軸，垂直加速度還是 0
    th = math.radians(10.0)
    q = (math.cos(th / 2), 0.0, math.sin(th / 2), 0.0)
    assert accel_down(*q, -g * math.sin(th), 0.0, g * math.cos(th)) == pytest.approx(0.0, abs=1e-9)


def imu_run(cfg, imu, seconds=30.0, bias=0.05, drop=None):
    """船定在 1 m，第 10 秒起突然以 0.1 m/s² 往下加速 1 秒（推力突然變大），之後等速下沉。
    回傳 (hold, [(t, 真實速度, 估計速度)])。drop：(開始, 結束) 這段時間 IMU 沒資料。"""
    rnd, rnd_imu = random.Random(3), random.Random(4)
    hold = DepthHold(cfg)
    z, v, out = 1.0, 0.0, []
    for i in range(int(seconds / 0.005)):
        t = i * 0.005
        a = 0.1 if 10.0 <= t < 11.0 else 0.0
        v += a * 0.005
        z += v * 0.005
        if i % 25 == 0:
            hold.measure(t, z + rnd.gauss(0, 0.007))
        if i % 10 == 0:
            if imu and not (drop and drop[0] <= t < drop[1]):
                hold.accel(t, a + bias + rnd_imu.gauss(0, 0.03))
            out.append((t, v, hold.estimate(t)[1]))
    return hold, out


def test_imu_fusion_sees_velocity_sooner():
    """融合 IMU：速度的變化馬上看得到，加速度的偏差會自己估出來；只用深度量測要慢半秒以上。"""
    def reach(out, level=0.05):
        return next(t for t, _, ve in out if t >= 10.0 and ve >= level)
    hold, fused = imu_run(DepthHoldConfig(imu_w=1.0), imu=True)
    _, plain = imu_run(DepthHoldConfig(), imu=False)
    assert reach(fused) < 10.75                         # 真實速度在 10.5 秒到 0.05 m/s
    assert reach(plain) > reach(fused) + 0.3
    assert hold.b == pytest.approx(0.05, abs=0.02)      # 偏差
    late = [ve - v for t, v, ve in fused if t >= 20.0]
    assert abs(statistics.mean(late)) < 0.01 and statistics.pstdev(late) < 0.015
    # 沒開（imu_w = 0）時 accel() 沒有作用：跟只用深度量測一樣
    _, off = imu_run(DepthHoldConfig(), imu=True)
    assert [ve for _, _, ve in off] == [ve for _, _, ve in plain]


def test_imu_fusion_falls_back_without_imu():
    """IMU 中途沒資料：退回 alpha-beta，估計值不會跑掉；IMU 回來之後繼續融合。"""
    hold, out = imu_run(DepthHoldConfig(imu_w=1.0), imu=True, drop=(12.0, 20.0))
    assert all(abs(ve - v) < 0.04 for t, v, ve in out if t >= 13.0)
    assert hold.imu_active(29.99)
    hold, out = imu_run(DepthHoldConfig(imu_w=1.0), imu=True, drop=(12.0, 99.0))
    assert not hold.imu_active(29.99)
    assert all(abs(ve - v) < 0.04 for t, v, ve in out if t >= 13.0)


def test_rate_mode_holds_then_moves():
    plant, hold = Plant(depth=0.4), DepthHold()
    log = run(hold, plant, 25.0, rate=0.0)
    assert abs(statistics.mean(tail(log, 8.0)) - 0.4) < 0.03    # 沒給目標：維持開始時的深度
    start = plant.z
    run(hold, plant, 6.0, rate=-1.0, t0=25.0)                   # 往下，速度 max_rate
    assert 6.0 * hold.cfg.max_rate * 0.5 < plant.z - start < 6.0 * hold.cfg.max_rate * 1.2
    log = run(hold, plant, 25.0, rate=0.0, t0=31.0)             # 放開：停在放開時的深度附近
    assert abs(statistics.mean(tail(log, 8.0)) - hold.setpoint) < 0.02
    assert abs(hold.setpoint - plant.z) < 0.03


def test_reset_clears_state():
    plant, hold = Plant(), DepthHold()
    run(hold, plant, 30.0, target=0.5)
    assert hold.integral != 0.0
    hold.reset()
    assert hold.setpoint is None and hold.integral == 0.0
    hold.update(30.0)                                       # 沒給目標：維持當下的深度
    assert hold.setpoint == pytest.approx(plant.z, abs=0.03)


def test_outlier_rejected_but_real_jump_accepted():
    hold = DepthHold()
    for i in range(16):
        hold.measure(i * 0.125, 0.30)
    hold.measure(2.0, 5.0)                                  # 一筆壞值
    assert hold.estimate(2.0)[0] == pytest.approx(0.30, abs=0.01)
    for i in range(4):                                      # 連續好幾筆都在新的值：相信它
        hold.measure(2.125 + i * 0.125, 5.0)
    assert hold.estimate(2.5)[0] == pytest.approx(5.0, abs=0.01)


def test_no_measurement_yet():
    hold = DepthHold()
    assert hold.update(0.0, 0.5) is None
    hold.measure(0.0, float('nan'))
    assert hold.update(0.05, 0.5) is None


def test_estimator_noise_and_rate():
    """靜止時估出來的速度雜訊要小；等速下沉時要跟得上。"""
    rng, hold = random.Random(3), DepthHold()
    vs = []
    for i in range(400):
        t = i * 0.125
        hold.measure(t, 0.5 + rng.gauss(0.0, 0.007))
        vs.append(hold.estimate(t)[1])
    assert statistics.pstdev(vs[40:]) < 0.012               # < 1.2 cm/s
    hold = DepthHold()
    for i in range(80):
        t = i * 0.125
        hold.measure(t, 0.1 * t)
    z, v = hold.estimate(80 * 0.125)
    assert v == pytest.approx(0.1, abs=0.005) and z == pytest.approx(1.0, abs=0.01)


def test_yaw_effort():
    cfg = YawConfig()
    assert yaw_effort(0.0, cfg) == 0.0
    assert yaw_effort(cfg.tol, cfg) == 0.0 and yaw_effort(-cfg.tol, cfg) == 0.0
    small = yaw_effort(3.0, cfg)
    assert cfg.deadzone < small < cfg.deadzone + 0.05       # 剛超過死區，轉得慢
    assert yaw_effort(-3.0, cfg) == -small                  # 順時針為正
    full = cfg.deadzone + (1.0 - cfg.deadzone) * cfg.max_rate / cfg.full_rate
    assert yaw_effort(170.0, cfg) == pytest.approx(full)    # 轉速上限
    assert yaw_effort(float('nan'), cfg) == 0.0
    assert wrap_deg(190.0) == -170.0 and wrap_deg(-180.0) == -180.0


def test_yaw_loop_converges():
    """飛控的行為簡化成：搖桿超過死區的部分 → 轉速，0 → 停住。"""
    cfg = YawConfig()
    heading, target = 0.0, 90.0
    for _ in range(int(12.0 / 0.05)):
        r = yaw_effort(wrap_deg(target - heading), cfg)
        rate = 0.0 if abs(r) <= cfg.deadzone else math.copysign(
            (abs(r) - cfg.deadzone) / (1.0 - cfg.deadzone) * cfg.full_rate, r)
        heading += rate * 0.05
    assert abs(wrap_deg(target - heading)) <= cfg.tol + 0.5
