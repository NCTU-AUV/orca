"""離線測試用的平面模型：代替船、飛控、adapter、相機與偵測，不需要 ROS 和 Gazebo。

跑的是整套架構：行為樹（YAML）→ TaskRunner → Shaper → 「飛控」，影像經 Perception 換算方位。

- 航向：追目標航向，上限 60°/s；深度、前進、平移都是一階延遲
- 遙測：深度、航向、模式、解鎖狀態 4 Hz。實機、模擬現在是 20 Hz（mavros 拉參數時約 5 Hz），這裡故意用比較差的情形
- 相機：640 px 寬、fx 462（HFOV 約 69°），10 Hz、延遲 0.15 秒；太近（min_range）就偵測不到。
  前視看門（World），DrumWorld 另外有池底的 drum，前視、底部相機都看得到；FlareWorld 是撞柱用的 flare
- 放球機構：set_hold 馬上生效，/ball_dropper/holding 跟著變；記下放球時船的位置（drop_xy）
- 「adapter」：DEPTH_HOLD 時馬上切 ALT_HOLD；ALT_HOLD、STABILIZE 才能解鎖；沒解鎖時推進器不出力；
  目標航向相對歸零時的航向（加回歸零時的世界航向再給「飛控」）
座標：x 是起點的正前方，y 是右邊，航向順時針為正。
"""
import dataclasses
import math

import numpy as np
import py_trees

from orca_mission.bt.behaviours import Context
from orca_mission.bt.loader import build, read
from orca_mission.localizer import Localizer, OdomConfig
from orca_mission.perception import CameraConfig, Perception
from orca_mission.snapshot import Snapshot
from orca_mission.task_runner import Mode, TaskRunner
from orca_mission.vehicle import Command, Limits, Shaper, VehicleState, wrap

DT = 0.05
W, H, FX, CX, CY = 640, 480, 462.0, 320.0, 240.0
FXB = (W / 2) / math.tan(math.radians(35.0))      # 底部相機的預設：水平視角 70°（drop_ball 系列是照這個寫的；模擬現在是 40°）
GATE_W = 1.5
SPEED = 1.0         # 推力 1.0 時的速度 [m/s]（surge 0.3 → 0.3 m/s，2026-12-12 實機的 DVL 量到的）
FRONT = CameraConfig('front', 'front_frame', '/front/camera_info')
BOTTOM = CameraConfig('bottom', 'bottom_frame', '/bottom/camera_info', mount_pitch=-90.0)


class World:
    def __init__(self, gate_xy=(6.0, 0.0), yaw=0.0, min_range=1.0, max_range=20.0, has_gate=True,
                 max_depth=10.0):
        self.x = self.y = self.u = self.v = self.depth = 0.0
        self.yaw = yaw
        self.gate_xy = gate_xy
        self.min_range, self.max_range, self.has_gate = min_range, max_range, has_gate
        self.max_depth = max_depth  # 池子的深度（測試「到不了目標深度」用）
        self.cross_y = None         # 通過門的平面時，相對門中心的橫向位置
        self.cross_back_y = None    # 往回（x 變小）穿過門的平面時，相對門中心的橫向位置
        self.surged_blind = False   # 還沒看過門就前進過

    def detect(self):
        """這一幀每台相機的偵測：{frame_id: [(label, score, u, v, w, h)]}。
        鍵也可以是 (frame_id, 來源)，來源同 Perception.on_detections 的 source。"""
        seen = self.see()
        return {FRONT.frame_id: [] if seen is None else [('gate', 0.9, seen[0], CY, seen[1], seen[1] * 0.6)]}

    def see(self):
        """目前位置看到的門框 → (中心 u, 寬 px)，看不到回傳 None。"""
        if not self.has_gate:
            return None
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        px = []
        for side in (-0.5, 0.5):
            dx, dy = self.gate_xy[0] - self.x, self.gate_xy[1] + side * GATE_W - self.y
            fwd, right = dx * c + dy * s, -dx * s + dy * c
            if not self.min_range <= fwd <= self.max_range:
                return None
            px.append(CX + FX * right / fwd)
        left, right = max(0.0, min(px)), min(float(W), max(px))
        if right - left < 8:
            return None
        return (left + right) / 2, right - left

    def step(self, cmd):
        rate = max(-60.0, min(60.0, 2.0 * wrap(cmd.target_yaw - self.yaw)))
        self.yaw = wrap(self.yaw + rate * DT)
        self.depth += (min(cmd.target_depth, self.max_depth) - self.depth) * DT / 3.0
        self.u += (SPEED * cmd.surge - self.u) * DT / 1.5
        self.v += (SPEED * cmd.sway - self.v) * DT / 1.5
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        x0 = self.x
        self.x += (self.u * c - self.v * s) * DT
        self.y += (self.u * s + self.v * c) * DT
        if x0 < self.gate_xy[0] <= self.x:
            self.cross_y = self.y - self.gate_xy[1]
        elif self.cross_y is not None and x0 > self.gate_xy[0] >= self.x:
            self.cross_back_y = self.y - self.gate_xy[1]


DRUM_D, DRUM_H = 0.6, 0.3
FILL_D = (0.06, 0.09, 0.13, 0.19, 0.28, 0.375, 0.5)     # 圓圈直徑 / 畫面寬（tools/cv/drum_cv.py 的 FILL_SIZES）


def blue_fills(off, r):
    """畫面中央各個圓圈裡藍色的比例，偵測的格式。off：藍 drum 的圓心離畫面中央幾 px；r：它的半徑 [px]。"""
    out = []
    for size in FILL_D:
        q = size * W / 2
        if off >= q + r:
            a = 0.0
        elif off <= abs(q - r):
            a = min(1.0, (r / q) ** 2)
        else:
            c1 = math.acos((off * off + q * q - r * r) / (2 * off * q))
            c2 = math.acos((off * off + r * r - q * q) / (2 * off * r))
            tri = 0.5 * math.sqrt((-off + q + r) * (off + q - r) * (off - q + r) * (off + q + r))
            a = (q * q * c1 + r * r * c2 - tri) / (math.pi * q * q)
        out.append(('blue_fill', a, CX, CY, 2 * q, 2 * q))
    return out


class DrumWorld(World):
    """池底（floor 深）有一個 drum（直徑 60 cm、高 30 cm），沒有門。

    前視相機：drum 中心投影到畫面，太近（< 0.3 m）或出畫面就看不到。
    底部相機：光軸朝下、焦距 fxb（預設水平視角 70°），畫面上方 = 船頭、右方 = 右舷；drum 口的中心在畫面內就看得到。
    """
    fxb = FXB

    def __init__(self, drum_xy=(6.0, 0.5), floor=2.0, label='blue_drum', **kw):
        super().__init__(has_gate=False, **kw)
        self.drum_xy, self.floor, self.label = drum_xy, floor, label

    def detect(self):
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        dx, dy = self.drum_xy[0] - self.x, self.drum_xy[1] - self.y
        fwd, right = dx * c + dy * s, -dx * s + dy * c
        out = {FRONT.frame_id: [], BOTTOM.frame_id: [], (BOTTOM.frame_id, 'mat'): blue_fills(math.inf, 1.0)}
        down = self.floor - DRUM_H / 2 - self.depth
        if fwd > 0.3:
            u, v, w = CX + FX * right / fwd, CY + FX * down / fwd, FX * DRUM_D / fwd
            if 0 <= u <= W and 0 <= v <= H:
                out[FRONT.frame_id].append((self.label, 0.9, u, v, w, w * DRUM_H / DRUM_D))
        h = self.floor - DRUM_H - self.depth          # 相機到 drum 口
        if h > 0.1:
            u, v, w = CX + self.fxb * right / h, CY - self.fxb * fwd / h, self.fxb * DRUM_D / h
            if self.label == 'blue_drum':
                out[(BOTTOM.frame_id, 'mat')] = blue_fills(math.hypot(u - CX, v - CY), w / 2)
            if 0 <= u <= W and 0 <= v <= H:
                out[BOTTOM.frame_id].append((self.label, 0.9, u, v, w, w))
        return out


FLARE_SIZE, ORANGE_SIZE = 0.8, 1.5
HULL_HALF_H = 0.14      # 船身高約 28 cm（sim/models/orca_cam 的碰撞外框）


class FlareWorld(World):
    """池底（floor 深）立著紅黃藍 flare（高 80 cm）和橘色 flare（高 1.5 m），沒有門。

    flares：{label: (x, y)}。前視相機把整支桿子投影到畫面（框高 = 桿子上下緣，超出畫面的切掉），
    超過 max_range[label] 就看不到（模擬 detect_sweep：紅 4 m、黃藍 6 m、橘 8 m）。
    船中心離桿子 hit_r 以內、而且船底低於桿子頂端就撞到：紅黃藍的球掉（drops 依序記下；撞倒後預設還看得到，
    fallen_visible）；橘色記 orange_hit。
    orange_as：橘色 flare 被認成哪一類（例如 yellow_flare，模擬裡常見），預設 orange_flare。
    float_z：船浮著時中心在水面下多深（模擬 0.21 m）；self.depth 是深度讀數（從浮著的位置歸零），實際深度要加它。
    """
    RANGE = {'red_flare': 4.0, 'yellow_flare': 6.0, 'blue_flare': 6.0, 'orange_flare': 8.0}

    def __init__(self, flares, orange_xy=None, floor=2.0, hit_r=0.3, orange_as='orange_flare',
                 max_range=None, float_z=0.2, fallen_visible=True, near=0.3, **kw):
        super().__init__(has_gate=False, **kw)
        self.near = near            # 前方比這個近 [m] 就偵測不到
        self.float_z = float_z      # 船浮在水面時中心（相機）已經在水面下這麼深；深度讀數從這裡歸零
        self.fallen_visible = fallen_visible    # 撞倒的 flare 還看得到（躺在原地；Gazebo 裡也是），但不會再撞掉
        self.flares = dict(flares)
        self.orange_xy, self.floor, self.hit_r, self.orange_as = orange_xy, floor, hit_r, orange_as
        self.range = {**self.RANGE, **(max_range or {})}
        self.down, self.drops, self.orange_hit = set(), [], False

    def poles(self, for_camera=False):
        out = [(lbl, xy, FLARE_SIZE, lbl) for lbl, xy in self.flares.items()
               if lbl not in self.down or (for_camera and self.fallen_visible)]
        if self.orange_xy is not None:
            out.append(('orange_flare', self.orange_xy, ORANGE_SIZE, self.orange_as))
        return out

    def detect(self):
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        dets = []
        for kind, (px, py), size, label in self.poles(for_camera=True):
            dx, dy = px - self.x, py - self.y
            fwd, right = dx * c + dy * s, -dx * s + dy * c
            if fwd < self.near or math.hypot(dx, dy) > self.range[kind]:
                continue
            u = CX + FX * right / fwd
            cam = self.depth + self.float_z
            top = CY + FX * (self.floor - size - cam) / fwd
            bot = CY + FX * (self.floor - cam) / fwd
            top, bot = max(0.0, top), min(float(H), bot)
            if not 0 <= u <= W or bot - top < 5:
                continue
            w = max(3.0, FX * (0.15 if kind == 'orange_flare' else 0.043) / fwd)
            dets.append((label, 0.9, u, (top + bot) / 2, w, bot - top))
        return {FRONT.frame_id: dets}

    def step(self, cmd):
        super().step(cmd)
        for kind, (px, py), size, _ in self.poles():
            if self.depth + self.float_z + HULL_HALF_H < self.floor - size:     # 船底比桿子頂端高：從上面過去
                continue
            if math.hypot(px - self.x, py - self.y) <= self.hit_r:
                if kind == 'orange_flare':
                    self.orange_hit = True
                else:
                    self.down.add(kind)
                    self.drops.append(kind)


class Done:
    def __init__(self, value):
        self.value = value

    def done(self):
        return True

    def result(self):
        return self.value


class Harness:
    """把 World 接到行為樹與 TaskRunner。spec：read() 的結果或 YAML 路徑。"""

    def __init__(self, world, spec, telemetry=True, limits=None, odom=None):
        self.world = world
        self.t = 0.0
        self.telemetry = telemetry      # False：飛控停止回報深度、航向（測試資料中斷）
        self.vehicle = VehicleState()
        self.perception = Perception([FRONT, BOTTOM])
        # ROS 的 camera_info.k 是 numpy 陣列：換算出來的 offset、方位是 numpy 的數字，比較的結果是 np.bool_
        self.perception.on_camera_info('front', W, H, np.array([FX, 0, CX, 0, FX, CY, 0, 0, 1], float))
        fxb = getattr(self.world, 'fxb', FXB)
        self.perception.on_camera_info('bottom', W, H, np.array([fxb, 0, CX, 0, fxb, CY, 0, 0, 1], float))
        self.dropper_holding = True
        self.drop_xy = None             # 放球時船（電磁鐵）的位置
        self.dropper_cmds = []          # /ball_dropper/command 發過的值（DropBall confirm: false）
        self.flare_order = ''           # 「水下通訊」收到的 flare 順序
        self.logs = []
        # 推算位置的參數跟這個平面模型一致（推力 1.0 → SPEED m/s、一階延遲 1.5 秒、沒有死區），
        # 測的是怎麼用推算的位置，不是推算的誤差；odom 可以換成有誤差的
        self.runner = TaskRunner(Shaper(limits or Limits()), log=self.logs.append,
                                 localizer=Localizer(odom or OdomConfig(speed_surge=SPEED, speed_sway=SPEED,
                                                                        deadband=0.0, tau=1.5)))
        self.mode, self.armed = 'MANUAL', False
        self.frames = []                # 還在路上的偵測：(送達時間, 拍攝時間, frame_id, 偵測)
        self.trace = []                 # (t, 正在跑的執行器名稱, 送出的 Command)
        self.snap = self.snapshot()
        ctx = self.ctx = Context(runner=self.runner, snapshot=lambda: self.snap,
                      zero=lambda: Done((True, '歸零')), zero_here=self.vehicle.zero_here,
                      dropper=self.set_hold, dropper_cmd=self.dropper_cmds.append,
                      interactive=False, log=self.logs.append)
        self.root = build(spec if isinstance(spec, dict) else read(spec), ctx)
        self.status = None

    def set_hold(self, hold):
        if not hold:
            if self.dropper_holding:
                self.drop_xy = (self.world.x, self.world.y)
            self.dropper_holding = False
        return Done((True, '吸住' if hold else '放開'))

    def snapshot(self):
        v, now = self.vehicle, self.t
        return Snapshot(now=now, connected=True, armed=v.armed, mode=v.mode, zeroed=v.zeroed,
                        depth=v.depth(now), heading=v.heading(now), adapter_alive=True,
                        telemetry_ok=v.fresh(now),
                        cameras_ready=frozenset(self.perception.intrinsics), detections_t=now,
                        frames=self.perception.snapshot(), last_seen=dict(self.perception.last_seen),
                        dropper_holding=self.dropper_holding, flare_order=self.flare_order,
                        pose=self.runner.loc.pose, flare_map=self.runner.loc.flare_map())

    def sense(self, n):
        w = self.world
        if n % 5 == 0 and self.telemetry:                 # 4 Hz 遙測
            yaw_enu = -math.radians(w.yaw)
            self.vehicle.on_rel_alt(self.t, -w.depth)
            self.vehicle.on_orientation(self.t, 0.0, 0.0, math.sin(yaw_enu / 2), math.cos(yaw_enu / 2))
        if n % 5 == 0:
            self.vehicle.on_state(self.t, True, self.armed, self.mode)
        if n % 2 == 0:                                    # 10 Hz 相機
            for frame_id, dets in w.detect().items():
                self.frames.append((self.t + 0.15, self.t, frame_id, dets))
        while self.frames and self.frames[0][0] <= self.t:
            _, stamp, frame_id, dets = self.frames.pop(0)
            frame_id, source = frame_id if isinstance(frame_id, tuple) else (frame_id, '')
            extra = {'source': source} if source else {}
            self.perception.on_detections(stamp, frame_id, dets, self.vehicle.heading_at, **extra)

    def run(self, max_s=300.0):
        n = 0
        while self.t < max_s and (self.status is None or self.runner.mode == Mode.FINISH and self.armed):
            self.sense(n)
            self.snap = self.snapshot()
            if n % 2 == 0 and self.status is None:        # 行為樹 10 Hz
                self.root.tick_once()
                if self.root.status in (py_trees.common.Status.SUCCESS, py_trees.common.Status.FAILURE):
                    self.status = self.root.status
                    if self.runner.mode != Mode.IDLE:
                        self.runner.finish()
            out = self.runner.step(self.snap)              # TaskRunner 20 Hz
            cmd = Command(target_depth=0.0, target_yaw=self.world.yaw)
            if out is not None:
                self.mode = 'ALT_HOLD' if out.mode == 'DEPTH_HOLD' else out.mode
                if out.arm == 'ARM' and self.mode != 'MANUAL':
                    self.armed = True
                elif out.arm == 'DISARM':
                    self.armed = False
                task = self.runner.running()
                self.trace.append((self.t, task.name if task else '', out.cmd))
                if self.armed and self.mode != 'MANUAL':
                    # 目標航向是相對歸零時的航向；「飛控」跟 adapter 一樣加回歸零時的世界航向
                    yaw_zero = -math.degrees(self.vehicle.yaw0) if self.vehicle.yaw0 is not None else 0.0
                    cmd = dataclasses.replace(out.cmd, target_yaw=wrap(out.cmd.target_yaw + yaw_zero))
                    if self.mode == 'STABILIZE':        # 不定深，浮在水面
                        cmd = dataclasses.replace(cmd, target_depth=0.0)
            if cmd.surge > 0 and not self.perception.last_seen:
                self.world.surged_blind = True
            self.world.step(cmd)
            self.t += DT
            n += 1
        return self.status

    # ---------- 給斷言用 ----------

    def task_order(self):
        names = [name for _, name, _ in self.trace if name]
        return [name for i, name in enumerate(names) if i == 0 or names[i - 1] != name]

    def segments(self):
        """[(執行器名稱, [(t, Command)])]：依序每一段連續跑同一個執行器的區段（同一種可以出現好幾段）。"""
        out = []
        for t, name, c in self.trace:
            if not name:
                continue
            if out and out[-1][0] == name:
                out[-1][1].append((t, c))
            else:
                out.append((name, [(t, c)]))
        return out

    def cmds(self, task):
        return [c for _, name, c in self.trace if name == task]
