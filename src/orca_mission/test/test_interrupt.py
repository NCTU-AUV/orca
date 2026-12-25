"""中斷（Ctrl-C、Ctrl-Z、SIGTERM）和程式出錯時，mission 一定要送出 MANUAL＋DISARM。

跑真的 mission（子行程，mission_child.py）對一個假的飛控＋adapter，經過真的 ROS，所以要在 mission 容器裡跑；
缺套件的環境（例如 CI）整個檔案跳過。用獨立的 ROS_DOMAIN_ID、只走本機：這些測試會送解鎖，不能碰到真的 fc_adapter。
"""
import fcntl
import os
import signal
import subprocess
import sys
import termios
import threading
import time

import pytest

try:
    import orca_session.session  # noqa: F401
    import py_trees_ros  # noqa: F401
    import rclpy
    from mavros_msgs.msg import ManualControl, State
    from orca_msgs.msg import AuvControl
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Float64
    from std_srvs.srv import Trigger
    MISSING = ''
except ImportError as e:
    MISSING = str(e)

# 不用 pytest.importorskip：它在 import 時就丟 Skipped，裝了 ROS 的 launch_testing 外掛時會讓整個 test/ 都收集不到
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要在 mission 容器裡跑：{MISSING}')

DOMAIN = 60 + os.getpid() % 40
CHILD = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mission_child.py')
TREE = """
name: interrupt_test
root:
  type: Sequence
  name: 中斷測試
  children:
    - {type: WaitReady, name: 等就緒, timeout: 20}
    - {type: Confirm, name: 檢查清單, checklist: [測試]}
    - {type: Zero, name: 歸零}
    - {type: Arm, name: 解鎖, depth: 0.5}
    - {type: Hold, name: 停住, seconds: SECONDS}
"""


class FakeVehicle:
    """假的飛控＋adapter：照 /auv_control 切模式、解鎖、上鎖。深度解鎖時是目標深度，上鎖後浮上來
    （floats=False：留在水下）。

    state_period：/mavros/state 隔多久發一次。真的 mavros 收到飛控心跳才發，是 1 Hz；剛解鎖時一定是剛發過，
    也就是狀態最舊的情形。on_disarm：收到 DISARM 時怎樣，'ok' 上鎖、'ignore' 沒有上鎖、'lost' 跟飛控斷線。"""

    def __init__(self):
        self.armed, self.mode, self.depth, self.floats = False, 'MANUAL', 0.0, True
        self.connected, self.on_disarm = True, 'ok'
        self.state_period, self.state_t = 0.0, 0.0
        self.arm_events = []
        self.matched_t = None
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=DOMAIN)
        self.node = n = rclpy.create_node('fake_vehicle', context=self.context)
        self.state_pub = n.create_publisher(State, '/mavros/state', qos_profile_sensor_data)
        self.alt_pub = n.create_publisher(Float64, '/mavros/global_position/rel_alt', qos_profile_sensor_data)
        self.imu_pub = n.create_publisher(Imu, '/mavros/imu/data', qos_profile_sensor_data)
        self.stick_pub = n.create_publisher(ManualControl, '/mavros/manual_control/send', 10)
        n.create_subscription(AuvControl, '/auv_control', self.on_cmd, 10)
        n.create_service(Trigger, '/auv_adapter/zero', self.on_zero)
        n.create_timer(0.05, self.on_timer)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def on_zero(self, req, res):
        res.success, res.message = True, '歸零'
        return res

    def on_cmd(self, m):
        self.mode = 'ALT_HOLD' if m.mode == AuvControl.MODE_DEPTH_HOLD else 'MANUAL'
        if m.arm_command == AuvControl.ARM:
            self.armed, self.state_t = True, time.monotonic()
            self.arm_events.append('ARM')
        elif m.arm_command == AuvControl.DISARM:
            self.armed = self.on_disarm == 'ignore'
            self.connected = self.on_disarm != 'lost'
            self.arm_events.append('DISARM')
        if self.armed:
            self.depth = m.target_depth

    def on_timer(self):
        if not self.armed and self.floats:
            self.depth = 0.0
        if time.monotonic() - self.state_t >= self.state_period:
            self.state_t = time.monotonic()
            self.state_pub.publish(State(connected=self.connected, armed=self.armed, mode=self.mode))
        self.alt_pub.publish(Float64(data=-self.depth))
        imu = Imu()
        imu.orientation.w = 1.0
        self.imu_pub.publish(imu)
        # WaitReady 看到 MANUAL_CONTROL 就往下走，所以等 mission 收得到深度、姿態之後才開始送
        if self.alt_pub.get_subscription_count() and self.imu_pub.get_subscription_count():
            self.matched_t = self.matched_t or time.monotonic()
            if time.monotonic() - self.matched_t > 0.5:
                self.stick_pub.publish(ManualControl(z=500.0))

    def close(self):
        self.executor.shutdown()
        self.thread.join(5.0)
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)


class Mission:
    """子行程裡的 mission。tty=True：接在終端機上（檢查清單等 Enter、Ctrl-C 是打字元進去）。"""

    def __init__(self, folder, action='none', seconds=60, tty=False):
        self.trigger = folder / 'trigger'
        tree = folder / 'interrupt_test.yaml'
        tree.write_text(TREE.replace('SECONDS', str(seconds)), encoding='utf-8')
        cmd = [sys.executable, '-u', CHILD, action, str(self.trigger), str(tree), '--log-dir', str(folder)]
        self.text, self.master = '', None
        if tty:
            self.master, slave = os.openpty()
            self.proc = subprocess.Popen(cmd, stdin=slave, stdout=slave, stderr=slave, start_new_session=True,
                                         preexec_fn=lambda: fcntl.ioctl(0, termios.TIOCSCTTY, 0))
            os.close(slave)
            self.fd = self.master
        else:
            self.proc = subprocess.Popen(cmd + ['--no-checklist'], stdin=subprocess.DEVNULL,
                                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            self.fd = self.proc.stdout.fileno()
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        data = b''
        while True:
            try:
                chunk = os.read(self.fd, 4096)
            except OSError:         # 終端機的另一端關了
                return
            if not chunk:
                return
            data += chunk
            self.text = data.decode('utf-8', 'ignore')

    def wait_for(self, text, timeout=20.0):
        assert wait_until(lambda: text in self.text or self.proc.poll() is not None, timeout) \
            and text in self.text, f'沒等到「{text}」：\n{self.text}'

    def finish(self, timeout=20.0):
        code = self.proc.wait(timeout)
        self.thread.join(2.0)
        return code

    def close(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self.thread.join(2.0)
        if self.master is not None:
            os.close(self.master)
        else:
            self.proc.stdout.close()


def wait_until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


@pytest.fixture
def vehicle(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(DOMAIN))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.delenv('ORCA_KILL_SWITCH', raising=False)
    v = FakeVehicle()
    yield v
    v.close()


@pytest.fixture
def start(tmp_path):
    missions = []

    def start(**kw):
        missions.append(Mission(tmp_path, **kw))
        return missions[-1]
    yield start
    for m in missions:
        m.close()


def dive(vehicle, mission):
    """等到解鎖、下潛，行為樹跑到最後一個節點。"""
    mission.wait_for('--- Hold 開始')
    assert wait_until(lambda: vehicle.armed and vehicle.depth == 0.5, 5.0), mission.text


def check_disarmed(vehicle, mission):
    assert vehicle.arm_events == ['ARM', 'DISARM'], mission.text
    assert vehicle.mode == 'MANUAL' and not vehicle.armed
    assert '飛控已上鎖' in mission.text and '飛控沒有上鎖' not in mission.text


def test_normal_finish(vehicle, start):
    m = start(seconds=1)
    assert m.finish(40.0) == 0, m.text
    check_disarmed(vehicle, m)
    assert '已浮上水面' in m.text


@pytest.mark.parametrize('sig, why', [('SIGINT', 'Ctrl-C'), ('SIGTSTP', 'Ctrl-C'), ('SIGTERM', 'SIGTERM')])
def test_signal_while_rclpy_takes_a_message(vehicle, start, sig, why):
    """訊號落在 rclpy 取訊息的時候：handler 丟例外的話，node 的 callback group 會一直算在忙，
    之後 timer、訂閱都不再執行，DISARM 送不出去。"""
    m = start(action=sig)
    dive(vehicle, m)
    m.trigger.touch()
    assert m.finish() == 1, m.text
    assert f'中止：{why}' in m.text and 'Traceback' not in m.text, m.text
    check_disarmed(vehicle, m)
    # SIGTERM（docker stop 只給 10 秒）不等上浮
    assert ('等船浮上水面' in m.text) == (sig != 'SIGTERM'), m.text


def test_error_while_rclpy_takes_a_message(vehicle, start):
    """取訊息時真的出錯：那個 callback group 一樣卡住，收尾用的 timer、訂閱不能在裡面。"""
    m = start(action='error')
    dive(vehicle, m)
    m.trigger.touch()
    assert m.finish() == 1, m.text
    assert '中止：程式出錯：' in m.text, m.text
    check_disarmed(vehicle, m)


def test_second_ctrl_c_skips_surfacing(vehicle, start):
    vehicle.floats = False
    m = start()
    dive(vehicle, m)
    m.proc.send_signal(signal.SIGINT)
    m.wait_for('等船浮上水面')
    time.sleep(0.5)
    assert m.proc.poll() is None        # 第一次 Ctrl-C 不會連等上浮也跳過
    t0 = time.monotonic()
    m.proc.send_signal(signal.SIGINT)
    assert m.finish() == 1, m.text
    assert time.monotonic() - t0 < 5.0 and '不等上浮了' in m.text, m.text
    check_disarmed(vehicle, m)


def test_repeated_ctrl_c_still_disarms(vehicle, start):
    """急著連按 Ctrl-C：DISARM 還沒送出去之前不能離開收尾。"""
    m = start()
    dive(vehicle, m)
    m.proc.send_signal(signal.SIGINT)
    m.wait_for('中止：')
    m.proc.send_signal(signal.SIGINT)
    assert m.finish() == 1, m.text
    check_disarmed(vehicle, m)


def test_ctrl_c_at_checklist(vehicle, start):
    """在終端機上等 Enter 的時候按 Ctrl-C：馬上結束，沒有送過任何指令。"""
    m = start(tty=True)
    m.wait_for('>>> 都確認了按 Enter')
    time.sleep(0.3)
    os.write(m.master, b'\x03')
    assert m.finish(10.0) == 1, m.text
    assert '中止：Ctrl-C' in m.text and 'Traceback' not in m.text, m.text
    assert vehicle.arm_events == [] and vehicle.mode == 'MANUAL'


def interrupt_right_after_arm(vehicle, start):
    """飛控剛解鎖、/mavros/state 還是上鎖時中斷。"""
    vehicle.state_period = 1.0
    m = start()
    assert wait_until(lambda: vehicle.armed, 20.0), m.text
    m.proc.send_signal(signal.SIGINT)
    return m


def test_interrupt_right_after_arm(vehicle, start):
    m = interrupt_right_after_arm(vehicle, start)
    assert m.finish() == 1, m.text
    check_disarmed(vehicle, m)


@pytest.mark.parametrize('on_disarm', ['ignore', 'lost'])
def test_disarm_is_confirmed_by_a_new_state(vehicle, start, on_disarm):
    """DISARM 之前的狀態（還沒更新成解鎖）、斷線時 mavros 發的 armed=false，都不能當成已上鎖。"""
    vehicle.on_disarm = on_disarm
    m = interrupt_right_after_arm(vehicle, start)
    assert m.finish() == 1, m.text
    assert vehicle.arm_events == ['ARM', 'DISARM'], m.text
    assert '飛控沒有上鎖' in m.text and '飛控已上鎖' not in m.text, m.text


def test_repeated_ctrl_c_with_slow_state(vehicle, start):
    """連按 Ctrl-C 不等上鎖，但還是等到下一筆狀態（1 Hz）才說有沒有上鎖。"""
    vehicle.state_period = 1.0
    m = start()
    dive(vehicle, m)
    m.proc.send_signal(signal.SIGINT)
    m.wait_for('中止：')
    t0 = time.monotonic()
    m.proc.send_signal(signal.SIGINT)
    m.wait_for('飛控已上鎖')
    assert time.monotonic() - t0 < 2.5
    assert m.finish() == 1, m.text
    check_disarmed(vehicle, m)
