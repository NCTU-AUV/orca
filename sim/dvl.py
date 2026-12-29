#!/usr/bin/env python3
"""模擬的 DVL 深度：把 SITL 的深度變成實機 orca_dvl 發的 /dvl/depth、/dvl/ok，給「深度來源是 DVL」的跑法在模擬裡測
（ORCA_DEPTH_SOURCE=dvl ./run.sh、./mission.sh；定深由 auv_adapter 做，見 src/orca_bridge/orca_bridge/depth_hold.py）。

- 來源是 /mavros/global_position/rel_alt（SITL 的模擬深度計經 EKF，向上為正）。照實機 DVL 的樣子送出去：
  8 Hz、延遲 0.1 秒、加 0.7 cm 的高斯雜訊（2026-12-12 實機靜置量到的），水面的讀值不是 0（實機壓力偏移 9.5 dbar 時約 0.72 m）。
- /sim/dvl/enable（std_msgs/Bool）發 false 就停止送（/dvl/ok 變 false），模擬 DVL 斷訊；發 true 恢復：
    ros2 topic pub --once /sim/dvl/enable std_msgs/msg/Bool '{data: false}'
- 只有模擬有。實機的 /dvl/* 由 orca_dvl 的 dvl_node 發。

環境變數：DVL_RATE（8）、DVL_NOISE（0.007 m）、DVL_DELAY（0.1 s）、DVL_OFFSET（0.72 m）
"""
import collections
import os
import random
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64

RATE = float(os.environ.get('DVL_RATE', '8'))
NOISE = float(os.environ.get('DVL_NOISE', '0.007'))
DELAY = float(os.environ.get('DVL_DELAY', '0.1'))
OFFSET = float(os.environ.get('DVL_OFFSET', '0.72'))
STALE_S = 0.5           # 這麼久沒收到 rel_alt（飛控沒連上）就不送


class SimDvl(Node):
    def __init__(self):
        super().__init__('sim_dvl')
        self.samples = collections.deque()      # (收到的時間, 深度)，留最近 DELAY 秒多一點
        self.enabled = True
        self.ok = None
        self.depth_pub = self.create_publisher(Float64, '/dvl/depth', 10)
        self.ok_pub = self.create_publisher(Bool, '/dvl/ok', 10)
        self.create_subscription(Float64, '/mavros/global_position/rel_alt', self.on_rel_alt,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, '/sim/dvl/enable', self.on_enable, 10)
        self.create_timer(1.0 / RATE, self.on_timer)
        self.get_logger().info(f'模擬的 DVL 深度：{RATE:g} Hz、雜訊 {NOISE * 100:.1f} cm、延遲 {DELAY:g} s、'
                               f'水面讀值 {OFFSET:g} m')

    def on_rel_alt(self, msg):
        now = time.monotonic()
        self.samples.append((now, OFFSET - msg.data))
        while len(self.samples) > 1 and self.samples[1][0] <= now - DELAY:
            self.samples.popleft()

    def on_enable(self, msg):
        if msg.data != self.enabled:
            self.enabled = msg.data
            self.get_logger().warn('恢復送 /dvl/depth' if msg.data else '停止送 /dvl/depth（模擬 DVL 斷訊）')

    def on_timer(self):
        now = time.monotonic()
        ok = self.enabled and bool(self.samples) and now - self.samples[-1][0] < STALE_S
        if ok:
            self.depth_pub.publish(Float64(data=max(0.0, self.samples[0][1] + random.gauss(0.0, NOISE))))
        if ok != self.ok:
            self.ok = ok
        self.ok_pub.publish(Bool(data=ok))


def main():
    rclpy.init()
    node = SimDvl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
