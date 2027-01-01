"""test_disarm.py 的子行程：跑真的 auv_adapter，可以指定在 rclpy 取訊息的當下送訊號給自己。

    python3 adapter_child.py <none 或訊號名稱> <觸發檔> [REPLY_S]

觸發檔出現之後，下一次取 /mavros/imu/data 時送一次。做法和理由同 src/orca_mission/test/mission_child.py：
取訊息時會呼叫 Imu.__init__，adapter 自己不會建立 Imu，所以在這裡送訊號 = 訊號落在取訊息的途中。
REPLY_S：改短的話，「沒回覆」的測試不用等很久。
"""
import os
import signal
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from sensor_msgs.msg import Imu  # noqa: E402

from orca_bridge import auv_adapter  # noqa: E402


def during_take(name, trigger):
    init = Imu.__init__
    fired = []

    def patched(self, **kwargs):
        if not fired and os.path.exists(trigger):
            fired.append(True)
            os.kill(os.getpid(), getattr(signal, name))
        init(self, **kwargs)
    Imu.__init__ = patched


if __name__ == '__main__':
    if len(sys.argv) > 2 and sys.argv[1] != 'none':
        during_take(sys.argv[1], sys.argv[2])
    if len(sys.argv) > 3:
        auv_adapter.REPLY_S = float(sys.argv[3])
    auv_adapter.main()
