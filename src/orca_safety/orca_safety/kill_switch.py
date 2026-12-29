#!/usr/bin/env python3
"""kill switch：讀霍爾感測器（GPIO），磁鐵移開就讓飛控上鎖，船浮上來。

- 有磁鐵 = 正常運行，沒磁鐵 = kill。接線、讀值、斷線時的行為見 docs/hardware/kill-switch-hall.md。
- 以 50 Hz 讀 GPIO。kill 時只要飛控是解鎖的，就直接呼叫 /mavros/cmd/arming 上鎖，
  不經 auv_adapter；沒成功每秒重試，6 秒沒回覆也重送。kill 期間任務或鍵盤再解鎖，也會馬上被鎖回去。
- 磁鐵放回去不會自動解鎖：任務在飛控上鎖時就自己結束了（orca_mission），要重新啟動任務。
- 發布 /kill_switch（std_msgs/Bool，true = kill），10 Hz，狀態改變時立刻發。
  任務啟動前（WaitReady）會檢查：收不到或是 kill 就不開始。
- GPIO 打不開或讀取出錯時當成 kill，每 2 秒重試。
- disabled:=true（deploy/up.sh --no-kill-switch）：停用。不碰 GPIO、不上鎖，/kill_switch 固定發 false，任務、水池測試才肯開始；
  每 DISABLED_WARN_S 秒警告一次（錄影的 /rosout 也有）。拿開磁鐵不會停船，只在岸上用。

參數：chip（gpiochip0）、line（105 = J401 排針 Pin 29）、run_value（讀到這個值是正常運行，預設 0 = 有磁鐵）、
disabled（停用，預設 false）
用法：deploy/jetson/compose.yaml 的 kill_switch 服務。
執行中會佔住這條 GPIO，主機上的 gpioget 會回 Device or resource busy，要看讀值改看 /kill_switch。
"""
import math
import time

import gpiod
import rclpy
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool

READ_HZ = 50
PUBLISH_S = 0.1
RETRY_S = 1.0       # 上鎖沒成功，隔多久再送
REPLY_S = 6.0       # 送出去多久沒回覆就當成不會來了，重送（mavros 等飛控的 ACK 最多 5 秒，之後就會回失敗）
REOPEN_S = 2.0      # GPIO 出錯，隔多久重開
DISABLED_WARN_S = 30.0


class KillSwitch(Node):
    def __init__(self):
        super().__init__('kill_switch')
        self.chip_name = self.declare_parameter('chip', 'gpiochip0').value
        self.offset = self.declare_parameter('line', 105).value
        self.run_value = self.declare_parameter('run_value', 0).value
        self.disabled = self.declare_parameter('disabled', False).value

        self.chip = None
        self.line = None
        self.last_open_try = -math.inf
        self.killed = True          # 讀到 GPIO 之前當成 kill
        self.known = False          # 讀到過 GPIO 沒
        self.armed = False
        self.pending = None         # 還沒回覆的上鎖請求（future）
        self.last_disarm_try = -math.inf
        self.last_publish = -math.inf

        self.pub = self.create_publisher(Bool, '/kill_switch', 10)
        if self.disabled:
            self.killed = False
            self.create_timer(PUBLISH_S, self.on_disabled_timer)
            return
        self.arming = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.create_subscription(State, '/mavros/state', self.on_state, qos_profile_sensor_data)
        self.create_timer(1.0 / READ_HZ, self.on_timer)

    def on_disabled_timer(self):
        self.get_logger().warn('kill switch 停用中：拿開磁鐵不會停船。恢復：deploy/up.sh（不加 --no-kill-switch）',
                               throttle_duration_sec=DISABLED_WARN_S)
        self.publish()

    # ---------- GPIO ----------

    def open(self):
        self.last_open_try = time.monotonic()
        try:
            self.chip = gpiod.Chip(self.chip_name)
            self.line = self.chip.get_line(self.offset)
            # 不改 bias：保留腳位預設的下拉（斷線時的讀值依賴它）
            self.line.request(consumer='kill_switch', type=gpiod.LINE_REQ_DIR_IN)
            self.get_logger().info(f'GPIO {self.chip_name} line {self.offset} 已開啟，'
                                   f'讀到 {self.run_value} = 正常運行，其他 = kill')
        except OSError as e:
            self.close()
            self.get_logger().error(f'打不開 GPIO {self.chip_name} line {self.offset}：{e}，當成 kill',
                                    throttle_duration_sec=10.0)

    def close(self):
        if self.line is not None:
            try:
                self.line.release()
            except OSError:
                pass
        if self.chip is not None:
            self.chip.close()
        self.chip = self.line = None

    def read(self):
        """回傳是否 kill。GPIO 打不開或出錯都當成 kill。"""
        if self.line is None:
            if time.monotonic() - self.last_open_try < REOPEN_S:
                return True
            self.open()
            if self.line is None:
                return True
        try:
            return self.line.get_value() != self.run_value
        except OSError as e:
            self.get_logger().error(f'讀 GPIO 出錯：{e}，當成 kill，{REOPEN_S:.0f} 秒後重開')
            self.close()
            return True

    # ---------- 主迴圈 ----------

    def on_timer(self):
        killed = self.read()
        if killed != self.killed or not self.known:
            if killed:
                self.get_logger().warn('KILL：磁鐵移開（或 GPIO 讀不到），飛控解鎖著就上鎖')
            elif self.known:
                self.get_logger().info('解除 kill：磁鐵放上。不會自動解鎖，要重新啟動任務')
            else:
                self.get_logger().info('磁鐵在：正常運行')
            self.killed, self.known = killed, True
            self.publish()
        elif time.monotonic() - self.last_publish >= PUBLISH_S:
            self.publish()
        self.enforce()

    def publish(self):
        self.last_publish = time.monotonic()
        self.pub.publish(Bool(data=self.killed))

    def on_state(self, msg):
        self.armed = msg.armed
        if self.known:      # 剛啟動、還沒讀過 GPIO 時 killed 只是預設值；第一次 on_timer（20 ms 內）就會讀，讀不到也算 kill
            self.enforce()

    def enforce(self):
        """kill 而且飛控解鎖著就送上鎖；沒成功每 RETRY_S 秒重送。

        一次只等一個請求，免得 mavros 回得慢時愈排愈多。但不能一直等：mavros 在回覆之前當掉的話，
        這個 future 永遠不會完成，所以超過 REPLY_S 就放棄它、重送。
        """
        now = time.monotonic()
        if not (self.killed and self.armed) or now - self.last_disarm_try < RETRY_S:
            return
        if self.pending is not None:
            if now - self.last_disarm_try < REPLY_S:
                return
            self.get_logger().error(f'kill：上鎖送出 {REPLY_S:.0f} 秒沒有回覆（mavros 當掉或重開？），重送')
            self.arming.remove_pending_request(self.pending)
            self.pending = None
        self.last_disarm_try = now
        if not self.arming.service_is_ready():
            self.get_logger().error('kill 中但找不到 /mavros/cmd/arming，fc_adapter 有在跑嗎？',
                                    throttle_duration_sec=2.0)
            return
        self.get_logger().warn('kill：送上鎖')
        self.pending = self.arming.call_async(CommandBool.Request(value=False))
        self.pending.add_done_callback(self.on_disarm_done)

    def on_disarm_done(self, future):
        if future is not self.pending:      # 已經放棄、重送過的，回覆剛好在這時候到
            return
        self.pending = None
        result = future.result()
        if result is not None and result.success:
            self.get_logger().warn('kill：上鎖成功')
        else:
            self.get_logger().error(f'kill：上鎖失敗，{RETRY_S:.0f} 秒後重試')


def main():
    rclpy.init()
    node = KillSwitch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C、docker stop
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
