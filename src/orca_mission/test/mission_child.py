"""test_interrupt.py 的子行程：跑真的 mission，可以指定在 rclpy 取訊息的當下送訊號或丟例外。

    python3 mission_child.py <動作> <觸發檔> <mission 的參數...>

動作：none、error（丟 RuntimeError），或訊號名稱（SIGINT、SIGTSTP、SIGTERM、SIGHUP、SIGQUIT，送給自己）。
觸發檔出現之後，下一次取 /mavros/imu/data 時做一次。

rclpy 取訊息時在 C 裡呼叫訊息類別的 __init__，Python 的訊號 handler 就可能在這裡面執行。mission 自己不會
建立 Imu，所以 Imu.__init__ 被呼叫 = 正在取訊息，用它把「訊號剛好落在這一刻」變成每次都發生。
"""
import os
import signal
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from sensor_msgs.msg import Imu  # noqa: E402

from orca_mission.node import main  # noqa: E402


def during_take(action, trigger):
    init = Imu.__init__
    fired = []

    def patched(self, **kwargs):
        if not fired and os.path.exists(trigger):
            fired.append(True)
            if action == 'error':
                raise RuntimeError('測試：取訊息時出錯')
            os.kill(os.getpid(), getattr(signal, action))
        init(self, **kwargs)
    Imu.__init__ = patched


if __name__ == '__main__':
    if sys.argv[1] != 'none':
        during_take(sys.argv[1], sys.argv[2])
    sys.exit(main(sys.argv[3:]))
