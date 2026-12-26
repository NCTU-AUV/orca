#!/usr/bin/env python3
"""即時顯示飛控磁力計的讀值，看 kill switch 的磁鐵、推進器電流會不會干擾磁力計。

每 0.5 秒印一行：kill switch 狀態、磁場向量（mavros 的機身座標：x 前、y 左、z 上，飛控的原始單位）、強度、
「磁力計航向」（只用水平分量算，船靜止水平時才有意義）、EKF 估的航向。
kill switch 狀態改變時另外標出來。Ctrl-C 結束。

判讀：
- 船不動、只滑動 kill switch：讀值或強度大跳 → 磁鐵會干擾磁力計。
- 磁鐵放上、用手把船轉 90°：磁力計航向幾乎不變 → 磁鐵蓋過了地磁。
- 磁鐵拿開、轉 90°：磁力計航向應該跟著轉約 90°、強度大致不變；強度也亂跳 → 磁力計校正有問題。

用法（Jetson，deploy/jetson，fc_adapter 在跑）：
  docker compose exec fc_adapter /entrypoint.sh python3 /orca/tools/hw_tests/mag_watch.py
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import Bool


class MagWatch(Node):
    def __init__(self):
        super().__init__('mag_watch')
        self.mag = None
        self.yaw = None
        self.kill = None
        self.base = None        # 第一筆讀值，之後顯示相對它的變化
        self.create_subscription(MagneticField, '/mavros/imu/mag', self.on_mag, qos_profile_sensor_data)
        self.create_subscription(Imu, '/mavros/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Bool, '/kill_switch', self.on_kill, 10)
        self.create_timer(0.5, self.show)
        print('kill    磁場 x、y、z（原始單位）        強度   變化   磁力計航向  EKF 航向')

    def on_mag(self, m):
        b = m.magnetic_field
        self.mag = (b.x, b.y, b.z)

    def on_imu(self, m):
        q = m.orientation
        yaw_enu = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.yaw = (90.0 - math.degrees(yaw_enu)) % 360.0     # 換成羅盤方位（北 0、順時針）

    def on_kill(self, m):
        if m.data != self.kill:
            if self.kill is not None:
                print(f'---------- kill switch：{"拿開磁鐵（kill）" if m.data else "放上磁鐵（正常）"} ----------')
            self.kill = m.data

    def show(self):
        if self.mag is None:
            print('收不到 /mavros/imu/mag（fc_adapter 有在跑嗎？）')
            return
        x, y, z = (v / 1e3 for v in self.mag)
        strength = math.sqrt(x * x + y * y + z * z)
        if self.base is None:
            self.base = (x, y, z)
        change = math.dist((x, y, z), self.base)
        heading = math.degrees(math.atan2(y, x)) % 360.0    # x 前、y 左：磁北在左邊就是船頭偏東
        kill = '---' if self.kill is None else ('kill' if self.kill else '正常')
        yaw = '  ---' if self.yaw is None else f'{self.yaw:5.0f}°'
        print(f'{kill:4s}  ({x:8.1f},{y:8.1f},{z:8.1f})  {strength:7.1f}  {change:6.1f}  '
              f'{heading:7.0f}°    {yaw}')


def main():
    rclpy.init()
    node = MagWatch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


main()
