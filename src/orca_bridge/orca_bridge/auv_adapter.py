#!/usr/bin/env python3
"""AuvControl → ArduSub：接收上層的 /auv_control，經 mavros 控制飛控。

- 6 自由度：以 20 Hz 持續送最後收到的那筆（MANUAL_CONTROL）。
  飛控在 MANUAL、或指令的模式是 MANUAL 時，一律送中位，推進器不出力。
- mode：跟飛控目前的模式不同就切換，沒切成功每秒重試。
- arm_command：收到 ARM／DISARM 且跟目前狀態不同時送一次。
- 定深：DEPTH_HOLD、已解鎖、use_depth_target 為 true 時送目標深度（SET_POSITION_TARGET_GLOBAL_INT）。
  use_depth_target 為 true 時 heave 一律當 0。
- 航向：DEPTH_HOLD、已解鎖、use_yaw_target 為 true 時送目標姿態（SET_ATTITUDE_TARGET），
  roll、pitch 保持水平，roll、pitch、yaw 的 effort 送 0。
- 目標深度、目標航向都是改變時立刻送，之後每秒重送（怕 UDP 掉封包；航向目標飛控只保留 5 秒）。
- 零點：呼叫 /auv_adapter/zero（std_srvs/srv/Trigger）時記下當下的深度和航向。
  剛下水、浮在水面時呼叫一次；沒歸零過就不送目標深度和目標航向。

深度來源（參數 depth_source，預設讀環境變數 ORCA_DEPTH_SOURCE，沒設就是 fc）：
- fc：飛控自己的深度計。DEPTH_HOLD = 飛控的 ALT_HOLD，定深、定向都是飛控做，上面寫的就是這個。
- dvl：飛控認不到深度計、切不進 ALT_HOLD 時用。深度讀 /dvl/depth（orca_dvl），DEPTH_HOLD 時飛控留在 STABILIZE，
  定深、定向由這裡算（depth_hold.py）：垂直推力 = 定深控制器的輸出，yaw = 航向誤差的比例控制，roll、pitch 送 0。
  對上層的介面（/auv_control、/auv_adapter/zero）不變。跟 fc 不一樣的地方：
    - DVL 的深度超過 0.6 秒沒更新：先用懸停推力撐 2 秒，再久就不出垂直推力（船慢慢浮上來），恢復後接著定深；
    - 還沒歸零時 use_depth_target、use_yaw_target 不生效：維持解鎖當下的深度，yaw 照 effort；
    - 每一步的 [目標深度（DVL 座標）, 估計深度, 要的下沉速度, 估計的下沉速度, 垂直推力, 積分項, 前進補償, 補償係數, 推力修正前的垂直推力,
      加速度偏差的估計, 有沒有在用 IMU（1／0）]
      發在 /auv_adapter/depth_hold（std_msgs/Float64MultiArray，調增益用）。
  增益在 config/auv_adapter.yaml（模擬另外疊 auv_adapter_sitl.yaml），由 bridge.sh 帶進來。

看門狗：超過 CMD_TIMEOUT_S 沒收到 /auv_control（上層當掉、被強制結束）就送中位，
不切模式、不上鎖，也不重送目標；在 ALT_HOLD 下就是停在原地維持深度（dvl 也一樣，維持當下的設定深度）。收到新指令就恢復。
停超過 CMD_DISARM_S 而且飛控還解鎖著，就送上鎖（每秒重試到上鎖為止），船浮上來：
AUV 獨自在水裡時沒有人能按 Ctrl-C，上層被強制結束（沒走收尾）時要靠這裡。
mavros 或 adapter 自己掛掉的話，由飛控的 FS_PILOT_INPUT（停送 MANUAL_CONTROL 3 秒就上鎖）接手。
還沒收到任何指令前只送中位，不動模式、不解鎖。
Ctrl-C 結束時送中位並上鎖。Ctrl-Z 也當成 Ctrl-C 處理。

前提：飛控 JS_GAIN_DEFAULT = 1.0（effort 1.0 才是全力），QGC 的 joystick 關閉。
用法：由 bridge.sh 與 mavros 一起啟動（deploy/*/compose.yaml 的 bridge 服務）
"""
import dataclasses
import math
import os
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from mavros_msgs.msg import AttitudeTarget, GlobalPositionTarget, ManualControl, RCOut, State
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, Float64MultiArray
from std_srvs.srv import Trigger
from orca_msgs.msg import AuvControl

from orca_bridge.depth_hold import (DepthHold, DepthHoldConfig, ThrustConfig, YawConfig, accel_down, clamp,
                                    linearize, thruster_offsets, yaw_effort)

RATE_HZ = 20          # MANUAL_CONTROL 的發送頻率；停送超過 FS_PILOT_TIMEOUT（3 秒）飛控會上鎖
RETRY_S = 1.0         # 模式沒切成功時，隔多久再送一次
TARGET_RESEND_S = 1.0
CMD_TIMEOUT_S = 0.5   # 上層都是 20 Hz 發送，連掉 10 筆才算逾時
CMD_DISARM_S = 5.0    # 停送多久、飛控還解鎖著就上鎖

MODE_NAMES = {
    AuvControl.MODE_MANUAL: 'MANUAL',
    AuvControl.MODE_STABILIZE: 'STABILIZE',
    AuvControl.MODE_DEPTH_HOLD: 'ALT_HOLD',
}


def effort(v):
    """限制在 [-1, 1]。NaN／inf 當 0，否則 min/max 會把 NaN 變成全力。"""
    if not math.isfinite(v):
        return 0.0
    return max(-1.0, min(1.0, v))


def wrap_deg(v):
    """換算到 [-180, 180)。"""
    return (v + 180.0) % 360.0 - 180.0


class Adapter(Node):
    def __init__(self):
        super().__init__('auv_adapter')
        self.cmd = None             # 最後收到的 AuvControl
        self.cmd_time = 0.0         # 收到 self.cmd 的時間（monotonic）
        self.stale = False          # 看門狗逾時中
        self.state = State()        # 飛控狀態（mode、armed）
        self.depth = None           # 飛控座標的深度，往下為正（零點是飛控開機時）
        self.yaw = None             # 目前航向，ROS 慣例（ENU）：rad，逆時針為正
        self.surface = None         # 歸零時的飛控深度
        self.yaw0 = None            # 歸零時的航向（ENU, rad）
        self.busy = {'mode': False, 'arm': False}   # 服務呼叫還沒回覆
        self.last_mode_try = 0.0
        self.last_disarm_try = 0.0  # 看門狗上鎖的上一次嘗試
        self.sent = {}              # 'depth'／'yaw' → (上次送的目標, 時間)

        self.depth_source = self.declare_parameter(
            'depth_source', os.environ.get('ORCA_DEPTH_SOURCE') or 'fc').value
        if self.depth_source not in ('fc', 'dvl'):
            raise ValueError(f'depth_source 要是 fc 或 dvl，不是「{self.depth_source}」')
        self.dvl = self.depth_source == 'dvl'
        # DEPTH_HOLD 對應的飛控模式：dvl 時飛控留在 STABILIZE，定深在這裡做
        self.hold_mode = 'STABILIZE' if self.dvl else 'ALT_HOLD'
        self.hold = DepthHold(self.declare_config('depth_hold', DepthHoldConfig()))
        self.yaw_cfg = self.declare_config('yaw_hold', YawConfig())
        self.thrust_cfg = self.declare_config('thrust', ThrustConfig())
        self.offsets, self.offsets_time = None, -math.inf     # 飛控加在垂直推進器上的偏移（修俯仰、橫滾）
        self.hold_active = False    # 上一步有沒有在定深（只為了印 log）

        self.pub = self.create_publisher(ManualControl, '/mavros/manual_control/send', 10)
        self.depth_pub = self.create_publisher(
            GlobalPositionTarget, '/mavros/setpoint_raw/global', 10)
        self.att_pub = self.create_publisher(AttitudeTarget, '/mavros/setpoint_raw/attitude', 10)
        self.arming = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode = self.create_client(SetMode, '/mavros/set_mode')

        self.create_subscription(AuvControl, '/auv_control', self.on_cmd, 10)
        self.create_subscription(State, '/mavros/state', self.on_state, qos_profile_sensor_data)
        if self.dvl:
            self.create_subscription(Float64, '/dvl/depth', self.on_dvl_depth, 10)
            self.hold_pub = self.create_publisher(Float64MultiArray, '~/depth_hold', 10)
            if self.thrust_cfg.enable:
                self.create_subscription(RCOut, '/mavros/rc/out', self.on_rc_out, qos_profile_sensor_data)
            self.get_logger().info('深度來源：DVL（/dvl/depth）。DEPTH_HOLD 時飛控留在 STABILIZE，定深、定向由 adapter 做')
        else:
            # rel_alt 是 EKF 融合深度計後的估測，向上為正
            self.create_subscription(Float64, '/mavros/global_position/rel_alt',
                                     self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Imu, '/mavros/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_service(Trigger, '~/zero', self.on_zero)
        self.create_timer(1.0 / RATE_HZ, self.on_timer)

    def declare_config(self, prefix, cfg):
        """dataclass 的每個欄位宣告成參數 <prefix>.<欄位>，預設值是 dataclass 的預設值。"""
        for field in dataclasses.fields(cfg):
            value = self.declare_parameter(f'{prefix}.{field.name}', getattr(cfg, field.name)).value
            setattr(cfg, field.name, value)
        return cfg

    # ---------- 訂閱與服務 ----------

    def on_cmd(self, msg):
        if self.cmd is None or msg.control_source != self.cmd.control_source:
            source = '鍵盤' if msg.control_source == AuvControl.SW_MANUAL else '自主程式'
            self.get_logger().info(f'控制來源：{source}')
        self.cmd = msg
        self.cmd_time = time.monotonic()
        if self.stale:
            self.stale = False
            self.get_logger().info('重新收到 /auv_control，恢復')
        # arm_command 是事件：只在收到的這一刻處理
        if msg.arm_command in (AuvControl.ARM, AuvControl.DISARM):
            want = msg.arm_command == AuvControl.ARM
            if want != self.state.armed and not self.busy['arm']:
                self.call(self.arming, CommandBool.Request(value=want), 'arm')

    def on_state(self, msg):
        self.state = msg

    def on_depth(self, msg):
        self.depth = -msg.data

    def on_dvl_depth(self, msg):
        self.hold.measure(time.monotonic(), msg.data)

    def on_rc_out(self, msg):
        if len(msg.channels) >= 4:
            self.offsets = thruster_offsets(msg.channels[:4], self.thrust_cfg)
            self.offsets_time = time.monotonic()

    def on_imu(self, msg):
        q = msg.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.dvl:    # 垂直加速度融合進深度、速度的估計（depth_hold.imu_w > 0 時才有作用）
            a = msg.linear_acceleration
            self.hold.accel(time.monotonic(), accel_down(q.w, q.x, q.y, q.z, a.x, a.y, a.z))

    def on_zero(self, request, response):
        if self.dvl:    # 用濾過的估計值當零點；DVL 沒在更新就不能歸零
            self.depth = self.hold.estimate(time.monotonic())[0]
        depth_topic = '/dvl/depth，DVL 有在量測嗎？' if self.dvl else '/mavros/global_position/rel_alt'
        missing = [name for name, v in ((f'深度（{depth_topic}）', self.depth),
                                        ('姿態（/mavros/imu/data）', self.yaw)) if v is None]
        if missing:
            response.success = False
            response.message = '還沒收到' + '、'.join(missing)
        else:
            self.surface = self.depth
            self.yaw0 = self.yaw
            self.sent.clear()
            response.success = True
            # 航向印成羅盤慣例：北 = 0°，順時針為正
            heading = wrap_deg(90.0 - math.degrees(self.yaw0)) % 360.0
            frame = 'DVL' if self.dvl else '飛控座標'
            response.message = (f'歸零：{frame}深度 {self.surface:.3f} m、'
                                f'航向 {heading:.1f}° 當作 0')
        self.get_logger().info(response.message)
        return response

    # ---------- 服務呼叫（非同步，等回覆時照樣送搖桿） ----------

    def call(self, client, request, what):
        if not client.service_is_ready():
            self.get_logger().warn(f'{client.srv_name} 還沒準備好，mavros 有在跑嗎？',
                                   throttle_duration_sec=2.0)
            return
        self.busy[what] = True
        future = client.call_async(request)
        future.add_done_callback(lambda f: self.on_done(what, request, f))

    def on_done(self, what, request, future):
        self.busy[what] = False
        result = future.result()
        if what == 'arm':
            ok = result is not None and result.success
            self.get_logger().info(('解鎖' if request.value else '上鎖') + ('成功' if ok else '失敗'))
        else:
            # mode_sent 只代表指令送出去了，實際模式看 /mavros/state
            ok = result is not None and result.mode_sent
            self.get_logger().info(f'切到 {request.custom_mode}：' + ('已送出' if ok else '失敗'))

    # ---------- 主迴圈 ----------

    def on_timer(self):
        now = time.monotonic()
        c = self.cmd
        if c is not None and now - self.cmd_time > CMD_TIMEOUT_S:
            if not self.stale:
                self.stale = True
                self.get_logger().warn(f'超過 {CMD_TIMEOUT_S} 秒沒收到 /auv_control，'
                                       f'送中位；{CMD_DISARM_S:.0f} 秒還沒恢復就上鎖')
            c = None
            if (now - self.cmd_time > CMD_DISARM_S and self.state.armed
                    and not self.busy['arm'] and now - self.last_disarm_try >= RETRY_S):
                self.last_disarm_try = now
                self.get_logger().warn(f'超過 {CMD_DISARM_S:.0f} 秒沒收到 /auv_control，上鎖')
                self.call(self.arming, CommandBool.Request(value=False), 'arm')
        self.pub.publish(self.manual_control(c, now))
        if c is None:
            return

        want_mode = self.hold_mode if c.mode == AuvControl.MODE_DEPTH_HOLD else MODE_NAMES.get(c.mode)
        if want_mode is None:
            self.get_logger().warn(f'未知的 mode {c.mode}，不切換', throttle_duration_sec=2.0)
        elif (self.state.connected and self.state.mode != want_mode
              and not self.busy['mode'] and now - self.last_mode_try >= RETRY_S):
            self.last_mode_try = now
            self.call(self.set_mode, SetMode.Request(custom_mode=want_mode), 'mode')

        if not self.dvl:    # dvl：目標不送給飛控，在 manual_control 裡換成推力
            self.update_target('depth', c.use_depth_target, c.target_depth, self.send_depth, now)
            self.update_target('yaw', c.use_yaw_target, wrap_deg(c.target_yaw), self.send_yaw, now)

    def holding(self):
        """目標深度、目標航向只在 ALT_HOLD 且已解鎖時有效：解鎖前 ALT_HOLD 會一直重設目標。"""
        return self.state.mode == 'ALT_HOLD' and self.state.armed

    def yaw_active(self, c):
        return c.use_yaw_target and self.holding() and self.yaw0 is not None

    # ---------- depth_source = dvl：定深、定向在這裡做 ----------

    def dvl_holding(self, c):
        """指令是 DEPTH_HOLD、飛控在 STABILIZE 而且已解鎖。"""
        return (c is not None and c.mode == AuvControl.MODE_DEPTH_HOLD
                and self.state.mode == 'STABILIZE' and self.state.armed)

    def dvl_hold(self, c, now, frozen=False):
        """→ (heave, yaw 或 None)。yaw 是 None 表示沒有在定向，yaw、roll、pitch 照 effort。
        frozen：看門狗逾時中，c 是最後一筆指令；維持當下的設定深度，不追目標、不定向。"""
        zeroed = self.surface is not None and self.yaw0 is not None
        if (c.use_depth_target or c.use_yaw_target) and not zeroed and not frozen:
            self.get_logger().warn('還沒歸零（/auv_adapter/zero），目標深度和目標航向不生效：維持當下的深度',
                                   throttle_duration_sec=2.0)
        if frozen or (c.use_depth_target and not zeroed):
            heave = self.hold.update(now)
        elif c.use_depth_target:
            heave = self.hold.update(now, target=self.surface + c.target_depth, surge=effort(c.surge))
        else:
            heave = self.hold.update(now, rate=effort(c.heave), surge=effort(c.surge))
        if heave is None:
            self.get_logger().warn('DVL 的深度沒有更新（/dvl/depth），不定深：垂直推力 0，船會往上浮',
                                   throttle_duration_sec=2.0)
            heave = 0.0
        else:
            want = heave
            if self.thrust_cfg.enable and time.monotonic() - self.offsets_time <= self.thrust_cfg.stale_s:
                heave = clamp(linearize(want, self.offsets, self.thrust_cfg), self.hold.cfg.max_effort)
            if self.hold.fresh(now):
                z, v = self.hold.estimate(now)
                self.hold_pub.publish(Float64MultiArray(data=[
                    self.hold.setpoint, z, self.hold.v_des, v, heave, self.hold.cfg.ki * self.hold.integral,
                    self.hold.ff, self.hold.k, want, self.hold.b, float(self.hold.imu_active(now))]))
        yaw = None
        if c.use_yaw_target and zeroed and not frozen and self.yaw is not None:
            heading = wrap_deg(-math.degrees(self.yaw - self.yaw0))
            yaw = yaw_effort(wrap_deg(wrap_deg(c.target_yaw) - heading), self.yaw_cfg)
        return heave, yaw

    def manual_control_dvl(self, c, now):
        """depth_source = dvl 時的 DEPTH_HOLD。回傳 None 表示不歸這裡管（別的模式），照一般的換算。"""
        frozen = c is None and self.cmd is not None     # 看門狗逾時：用最後一筆指令判斷是不是在定深
        last = self.cmd if frozen else c
        active = self.dvl_holding(last)
        if active != self.hold_active:
            self.hold_active = active
            self.get_logger().info('開始定深（DVL）' if active else '結束定深（DVL）')
        if not active:
            self.hold.reset()
            return None
        heave, yaw = self.dvl_hold(last, now, frozen)
        msg = ManualControl(x=0.0, y=0.0, z=500.0 + heave * 500.0, r=0.0)
        msg.enabled_extensions = 0b11
        if frozen:
            return msg
        msg.x = effort(c.surge) * 1000.0
        msg.y = effort(c.sway) * 1000.0
        if yaw is None:
            msg.r = effort(c.yaw) * 1000.0
            msg.s = effort(c.pitch) * 400.0
            msg.t = effort(c.roll) * 400.0
        else:
            msg.r = yaw * 1000.0
        return msg

    def manual_control(self, c, now=None):
        """AuvControl → MANUAL_CONTROL。MANUAL 時送中位。

        換算（ArduSub 4.7.2 joystick.cpp，JS_GAIN = 1.0）：
          x、y、r：RC = 1500 + 值 × 0.4，±1000 → 1100～1900
          z：0～1000，500 是中位
          s（pitch）、t（roll）：直接加在 1500 上，不乘增益，±400 就到 1100～1900
        """
        if self.dvl:
            msg = self.manual_control_dvl(c, time.monotonic() if now is None else now)
            if msg is not None:
                return msg
        msg = ManualControl(x=0.0, y=0.0, z=500.0, r=0.0)
        if (c is None or c.mode == AuvControl.MODE_MANUAL
                or self.state.mode not in ('STABILIZE', 'ALT_HOLD')):
            return msg
        if self.dvl and c.mode == AuvControl.MODE_DEPTH_HOLD:
            return msg      # DEPTH_HOLD 但還沒解鎖：中位（推進器本來也不出力）
        heave = 0.0 if c.use_depth_target else effort(c.heave)
        msg.x = effort(c.surge) * 1000.0
        msg.y = effort(c.sway) * 1000.0
        msg.z = 500.0 + heave * 500.0
        msg.enabled_extensions = 0b11   # bit 0 = s（pitch）、bit 1 = t（roll）有效
        if not self.yaw_active(c):      # 用目標航向時 roll、pitch、yaw 送 0（飛控本來也不看）
            msg.r = effort(c.yaw) * 1000.0
            msg.s = effort(c.pitch) * 400.0
            msg.t = effort(c.roll) * 400.0
        return msg

    def update_target(self, key, use, value, send, now):
        """目標改變時立刻送，之後每 TARGET_RESEND_S 秒重送。"""
        if not (use and self.holding()):
            self.sent.pop(key, None)
            return
        if self.surface is None:
            self.get_logger().warn('還沒歸零（/auv_adapter/zero），不送目標深度和目標航向',
                                   throttle_duration_sec=2.0)
            return
        if not math.isfinite(value):
            self.get_logger().warn(f'目標 {key} 是 {value}，不送', throttle_duration_sec=2.0)
            return
        last = self.sent.get(key)
        if last is not None and last[0] == value and now - last[1] < TARGET_RESEND_S:
            return
        self.sent[key] = (value, now)
        send(value)

    def send_depth(self, depth):
        msg = GlobalPositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_INT
        # ArduSub 在 ALT_HOLD 下只看 alt（向上為正），其他全部標成忽略
        msg.type_mask = (GlobalPositionTarget.IGNORE_LATITUDE | GlobalPositionTarget.IGNORE_LONGITUDE
                         | GlobalPositionTarget.IGNORE_VX | GlobalPositionTarget.IGNORE_VY
                         | GlobalPositionTarget.IGNORE_VZ | GlobalPositionTarget.IGNORE_AFX
                         | GlobalPositionTarget.IGNORE_AFY | GlobalPositionTarget.IGNORE_AFZ
                         | GlobalPositionTarget.IGNORE_YAW | GlobalPositionTarget.IGNORE_YAW_RATE)
        msg.altitude = -(self.surface + depth)
        self.depth_pub.publish(msg)

    def send_yaw(self, yaw_deg):
        """目標航向（相對歸零時，順時針為正）→ 水平姿態 + 航向的四元數。

        mavros 吃 ROS 慣例（ENU，逆時針為正），會自己轉成飛控的 NED，所以這裡用減的。
        ArduSub 在 ALT_HOLD 下只在 type_mask 第 6 位元（IGNORE_THRUST）為 1 時才收；
        thrust 要給 0，mavros 才不會因為沒設 thrust_scaling 把整則訊息丟掉。
        """
        yaw = self.yaw0 - math.radians(yaw_deg)
        msg = AttitudeTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.type_mask = (AttitudeTarget.IGNORE_ROLL_RATE | AttitudeTarget.IGNORE_PITCH_RATE
                         | AttitudeTarget.IGNORE_YAW_RATE | AttitudeTarget.IGNORE_THRUST)
        msg.orientation.w = math.cos(yaw / 2)
        msg.orientation.z = math.sin(yaw / 2)
        msg.thrust = 0.0
        self.att_pub.publish(msg)

    # ---------- 結束 ----------

    def shutdown(self):
        """送中位 0.5 秒後上鎖。"""
        self.cmd = None
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self.pub.publish(ManualControl(x=0.0, y=0.0, z=500.0, r=0.0))
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.arming.wait_for_service(timeout_sec=2.0):
            future = self.arming.call_async(CommandBool.Request(value=False))
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            ok = future.result() is not None and future.result().success
            print('上鎖' + ('成功' if ok else '失敗'))


def on_ctrl_z(signum, frame):
    # Ctrl-Z 預設會把程式暫停在背景，最後一筆指令會一直生效到飛控 failsafe。改成跟 Ctrl-C 一樣
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGTSTP, on_ctrl_z)
    # 不讓 rclpy 處理 Ctrl-C：它預設會先關掉 ROS，結束時的上鎖就送不出去
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Adapter()
    node.get_logger().info('auv_adapter 啟動，等 /auv_control')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('Ctrl-C')
    finally:
        node.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
