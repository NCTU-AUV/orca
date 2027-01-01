"""上鎖不能漏：auv_adapter 收到 DISARM、被停掉、上層停送指令時，一定要送出上鎖；bridge.sh 要等它上鎖才停 mavros。

跑真的 auv_adapter、bridge.sh（子行程）對一個假的 mavros，經過真的 ROS，所以要在容器裡跑（orca-mission 有 pytest），
缺套件的環境整個檔案跳過；CI 設 ORCA_REQUIRE_ROS_TESTS=1，缺套件就算失敗，免得這些測試默默沒跑。
用獨立的 ROS_DOMAIN_ID、只走本機：這些測試會送解鎖，不能碰到真的 fc_adapter。

    cd src/orca_bridge && python3 -m pytest test
"""
import os
import signal
import subprocess
import sys
import threading
import time

import pytest

try:
    import rclpy
    from mavros_msgs.msg import ManualControl, State
    from mavros_msgs.srv import CommandBool, SetMode
    from orca_msgs.msg import AuvControl
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    ARM, DISARM, NO_CHANGE = AuvControl.ARM, AuvControl.DISARM, AuvControl.ARM_NO_CHANGE
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)

# 不用 pytest.importorskip，理由見 src/orca_mission/test/test_interrupt.py
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要在 mission 容器裡跑：{MISSING}')

DOMAIN = 60 + os.getpid() % 40
HERE = os.path.dirname(os.path.abspath(__file__))
CHILD = os.path.join(HERE, 'adapter_child.py')
BRIDGE_SH = os.path.join(HERE, '..', 'scripts', 'bridge.sh')

# bridge.sh 用到的 ros2：pkg prefix 給測試的資料夾，run mavros 換成只記下「被停掉」時間的程式。
# mavros_dies 這個檔案存在時就自己結束（當掉）
ROS2 = """#!/bin/bash
[ "$1" = pkg ] && { echo "$FAKE"; exit; }
trap 'date +%s.%N > "$FAKE/mavros_stopped"; exit 143' TERM
echo $$ > "$FAKE/mavros_started"
until [ -e "$FAKE/mavros_dies" ]; do sleep 0.02; done
exit 1
"""


class FakeMavros:
    """假的 mavros＋飛控，同時當上層：self.sending 時以 20 Hz 送 /auv_control。

    /mavros/state 只在 send_state() 時發：真的 mavros 收到飛控心跳才發，1 Hz，這裡用「還沒發」重現狀態是舊的。
    解鎖／上鎖請求跟真的 mavros 一樣一次處理一個，每個花 self.delay 秒（等飛控回 ACK）。
    self.lost：收到請求，但什麼都沒做、也不回覆（mavros 在這時候當掉）。"""

    def __init__(self):
        self.armed, self.mode, self.delay, self.lost = False, 'ALT_HOLD', 0.0, False
        self.requests = []          # 解鎖／上鎖請求：(time.time(), True／False)
        self.mode_requests = []     # 切模式的請求：time.time()
        self.sticks = []            # MANUAL_CONTROL：(time.time(), 是不是中位)
        self.sending, self.arm_command, self.once = False, NO_CHANGE, True
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=DOMAIN)
        self.node = n = rclpy.create_node('fake_mavros', context=self.context)
        services, others = MutuallyExclusiveCallbackGroup(), ReentrantCallbackGroup()
        self.state_pub = n.create_publisher(State, '/mavros/state', qos_profile_sensor_data)
        self.imu_pub = n.create_publisher(Imu, '/mavros/imu/data', qos_profile_sensor_data)
        self.cmd_pub = n.create_publisher(AuvControl, '/auv_control', 10)
        n.create_subscription(ManualControl, '/mavros/manual_control/send', self.on_stick, 10,
                              callback_group=others)
        for service in (n.create_service(CommandBool, '/mavros/cmd/arming', self.on_arming, callback_group=services),
                        n.create_service(SetMode, '/mavros/set_mode', self.on_mode, callback_group=services)):
            self.can_lose(service)
        n.create_timer(0.05, self.on_timer, callback_group=others)
        self.executor = MultiThreadedExecutor(3, context=self.context)
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def can_lose(self, service):
        send = service.send_response
        service.send_response = lambda response, header: None if self.lost else send(response, header)

    def on_arming(self, req, res):
        self.requests.append((time.time(), req.value))
        time.sleep(self.delay)
        if not self.lost:
            self.armed = req.value
        res.success = True
        return res

    def on_mode(self, req, res):
        self.mode_requests.append(time.time())
        if not self.lost:
            self.mode = req.custom_mode
        res.mode_sent = True
        return res

    def on_stick(self, m):
        self.sticks.append((time.time(), (m.x, m.y, m.z, m.r) == (0.0, 0.0, 500.0, 0.0)))

    def on_timer(self):
        imu = Imu()
        imu.orientation.w = 1.0
        self.imu_pub.publish(imu)
        if self.sending:
            arm = self.arm_command
            if self.once:
                self.arm_command = NO_CHANGE
            self.cmd_pub.publish(AuvControl(control_source=AuvControl.SW_AUTO, mode=AuvControl.MODE_DEPTH_HOLD,
                                            arm_command=arm, surge=0.5))

    def send_state(self):
        self.state_pub.publish(State(connected=True, armed=self.armed, mode=self.mode))

    def values(self):
        return [v for _, v in self.requests]

    def close(self):
        self.executor.shutdown()
        self.thread.join(5.0)
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)


class Process:
    def __init__(self, cmd, env=None, **kw):
        self.text = ''
        self.proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, start_new_session=True,
                                     env={**os.environ, 'PYTHONUNBUFFERED': '1', **(env or {})}, **kw)
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        for line in self.proc.stdout:
            self.text += line.decode('utf-8', 'ignore')

    def finish(self, timeout):
        """等它結束 → 結束碼；時間到了還沒結束就失敗。"""
        try:
            code = self.proc.wait(timeout)
        except subprocess.TimeoutExpired:
            pytest.fail(f'{timeout} 秒還沒結束：\n{self.text}')
        self.thread.join(2.0)
        return code

    def close(self):
        try:
            os.killpg(self.proc.pid, signal.SIGKILL)    # bridge.sh 的背景程式也一起
        except ProcessLookupError:
            pass
        self.proc.wait()
        self.thread.join(2.0)
        self.proc.stdout.close()


def wait_until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


@pytest.fixture
def mavros(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(DOMAIN))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    m = FakeMavros()
    yield m
    m.close()


@pytest.fixture
def run():
    processes = []

    def run(*args, **kw):
        processes.append(Process(*args, **kw))
        return processes[-1]
    yield run
    for p in processes:
        p.close()


@pytest.fixture
def adapter(mavros, run, tmp_path):
    """→ 啟動 auv_adapter 的函式，回傳時它已經連上假的 mavros。signal_name：取訊息的途中收到的訊號。"""
    def start(signal_name='none', reply_s=6.0, **kw):
        p = run([sys.executable, CHILD, signal_name, str(tmp_path / 'trigger'), str(reply_s)], **kw)
        connected(mavros, p)
        return p
    return start


def connected(mavros, p):
    assert wait_until(lambda: mavros.sticks and mavros.cmd_pub.get_subscription_count()
                      and mavros.state_pub.get_subscription_count(), 15.0), p.text
    time.sleep(0.3)
    mavros.send_state()


def arm(mavros, p, state=True):
    """上層送 ARM，等飛控收到。state=False：/mavros/state 還沒更新，adapter 以為還是上鎖的。"""
    mavros.sending, mavros.arm_command = True, ARM
    assert wait_until(lambda: mavros.values() == [True], 5.0), p.text
    if state:
        assert wait_until(lambda: '解鎖成功' in p.text, 5.0), p.text
        mavros.send_state()
        time.sleep(0.2)


# ---------- 收到 DISARM ----------

def test_disarm_before_state_shows_armed(mavros, adapter):
    """飛控剛解鎖、/mavros/state 還沒更新時收到 DISARM（只有一筆）：不能因為狀態顯示上鎖就不送。"""
    p = adapter()
    arm(mavros, p, state=False)
    assert wait_until(lambda: '解鎖成功' in p.text, 5.0), p.text
    mavros.arm_command = DISARM
    assert wait_until(lambda: mavros.values() == [True, False], 1.0), p.text
    assert wait_until(lambda: '上鎖成功' in p.text, 1.0), p.text


def test_disarm_while_arm_is_pending(mavros, adapter):
    """解鎖請求還沒回覆時收到 DISARM：排在解鎖後面執行。"""
    mavros.delay = 1.0
    p = adapter()
    arm(mavros, p, state=False)
    assert '解鎖成功' not in p.text
    mavros.arm_command = DISARM
    assert wait_until(lambda: '上鎖成功' in p.text, 3.0), p.text
    assert mavros.values() == [True, False] and not mavros.armed


def test_continuous_disarm_does_not_pile_up(mavros, adapter):
    """上層一直送 DISARM：一次只有一個上鎖請求在等，不會愈排愈多。"""
    mavros.delay = 0.5
    p = adapter()
    mavros.once, mavros.sending, mavros.arm_command = False, True, DISARM
    time.sleep(2.0)
    mavros.sending = False
    time.sleep(1.5)
    assert 2 <= len(mavros.values()) <= 5 and not any(mavros.values()), p.text


# ---------- 看門狗 ----------

def test_watchdog(mavros, adapter):
    """上層停送：0.5 秒後送中位，5 秒後上鎖；搖桿指令從頭到尾 20 Hz。"""
    p = adapter()
    arm(mavros, p)
    time.sleep(0.5)
    mavros.sending = False
    t0 = time.time()
    assert wait_until(lambda: mavros.values() == [True, False], 7.0), p.text
    assert 4.8 < mavros.requests[-1][0] - t0 < 5.5
    pushing = [t for t, neutral in mavros.sticks if t0 - 0.4 < t and not neutral]
    assert pushing and 0.3 < pushing[-1] - t0 < 0.8
    assert 18 < len([t for t, _ in mavros.sticks if t0 < t < t0 + 5.0]) / 5.0 < 22


# ---------- mavros 沒有回覆 ----------

def gaps(times):
    return [b - a for a, b in zip(times, times[1:])]


def test_disarm_reply_lost(mavros, adapter):
    """上鎖的回覆掉了，上層還在送別的指令（看門狗不會動）：REPLY_S 之後重送，直到上鎖。"""
    p = adapter(reply_s=1.5)
    arm(mavros, p)
    mavros.lost, mavros.arm_command = True, DISARM
    assert wait_until(lambda: len(mavros.requests) == 4, 7.0), p.text
    assert mavros.values() == [True, False, False, False]
    assert all(1.3 < g < 2.1 for g in gaps([t for t, _ in mavros.requests[1:]])), mavros.requests
    mavros.lost = False
    assert wait_until(lambda: '上鎖成功' in p.text, 3.0), p.text
    mavros.send_state()
    count = len(mavros.requests)
    time.sleep(2.0)
    assert not mavros.armed and len(mavros.requests) == count, p.text     # 上鎖了就不再送


def test_watchdog_after_disarm_reply_lost(mavros, adapter):
    """上層的 DISARM 沒有回覆、之後上層就結束了：看門狗不能因為還在等那個回覆就不送。"""
    p = adapter()
    arm(mavros, p)
    mavros.lost, mavros.arm_command = True, DISARM
    assert wait_until(lambda: mavros.values() == [True, False], 2.0), p.text
    mavros.sending, mavros.lost = False, False
    assert wait_until(lambda: not mavros.armed and '上鎖成功' in p.text, 8.0), p.text
    # 上鎖後 /mavros/state 還沒更新（真的是 1 Hz），看門狗可能再送一次
    assert mavros.values()[:3] == [True, False, False] and not any(mavros.values()[3:]), p.text


def test_arm_after_reply_lost(mavros, adapter):
    """解鎖的回覆掉了：之後再按一次解鎖要送得出去。"""
    p = adapter(reply_s=1.0)
    mavros.lost = True
    arm(mavros, p, state=False)
    time.sleep(1.3)
    mavros.lost, mavros.arm_command = False, ARM
    assert wait_until(lambda: mavros.armed and '解鎖成功' in p.text, 2.0), p.text
    assert mavros.values() == [True, True]


def test_mode_reply_lost(mavros, adapter):
    """切模式的回覆掉了：REPLY_S 之後再切，不會停在原本的模式。"""
    p = adapter(reply_s=1.5)
    mavros.mode, mavros.lost = 'MANUAL', True
    mavros.send_state()
    time.sleep(0.2)
    mavros.sending = True
    assert wait_until(lambda: len(mavros.mode_requests) == 2, 5.0), p.text
    assert 1.3 < gaps(mavros.mode_requests)[0] < 2.1
    mavros.lost = False
    assert wait_until(lambda: mavros.mode == 'ALT_HOLD', 3.0), p.text


# ---------- 被停掉 ----------

def check_shutdown(p, mavros, code=0):
    assert p.finish(10.0) == code, p.text
    assert mavros.values()[-1] is False and not mavros.armed, p.text
    assert '上鎖成功' in p.text and '上鎖失敗' not in p.text and 'Traceback' not in p.text, p.text


@pytest.mark.parametrize('name', ['SIGINT', 'SIGTSTP', 'SIGTERM'])
def test_signal_while_rclpy_takes_a_message(mavros, adapter, tmp_path, name):
    """訊號落在 rclpy 取訊息的時候：handler 丟例外的話收不到上鎖的回覆，印「上鎖失敗」、以 RuntimeError 結束。"""
    p = adapter(name)
    arm(mavros, p)
    (tmp_path / 'trigger').touch()
    check_shutdown(p, mavros)


def test_sigint_ignored_by_parent(mavros, adapter):
    """bash 的背景程式一開始會忽略 SIGINT，Python 就不裝預設的 handler：adapter 要自己裝。"""
    p = adapter(preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))
    arm(mavros, p)
    p.proc.send_signal(signal.SIGINT)
    check_shutdown(p, mavros)
    assert 'Ctrl-C' in p.text


def test_shutdown_ignores_commands(mavros, adapter):
    """收尾時上層還在送推力、ARM：只能送中位，不能再解鎖。"""
    p = adapter()
    arm(mavros, p)
    p.proc.send_signal(signal.SIGINT)
    t0 = time.time()
    time.sleep(0.2)
    mavros.once, mavros.arm_command = False, ARM
    mavros.armed = False            # 收尾途中飛控自己上鎖（例如 kill switch）
    mavros.send_state()
    check_shutdown(p, mavros)
    assert mavros.values() == [True, False], p.text
    assert all(neutral for t, neutral in mavros.sticks if t > t0 + 0.15), p.text


# ---------- bridge.sh ----------

@pytest.fixture
def bridge(mavros, run, tmp_path):
    """→ 啟動 bridge.sh 的函式。ros2 是假的（見 ROS2），auv_adapter 是真的。"""
    def start():
        lib = tmp_path / 'lib' / 'orca_bridge'
        lib.mkdir(parents=True)
        for path, text in ((tmp_path / 'ros2', ROS2),
                           (lib / 'auv_adapter', f'#!/bin/bash\nexec {sys.executable} {CHILD}\n')):
            path.write_text(text, encoding='utf-8')
            path.chmod(0o755)
        return run(['bash', BRIDGE_SH, 'sitl'],
                   env={'FAKE': str(tmp_path), 'PATH': f'{tmp_path}:{os.environ["PATH"]}'})
    return start


def test_bridge_stop(mavros, bridge, tmp_path):
    """docker stop（SIGTERM）：馬上收尾、結束碼 0，上鎖之後才停 mavros。"""
    p = bridge()
    connected(mavros, p)
    arm(mavros, p)
    p.proc.send_signal(signal.SIGTERM)
    check_shutdown(p, mavros)
    assert float((tmp_path / 'mavros_stopped').read_text()) > mavros.requests[-1][0]


def test_bridge_exits_when_mavros_dies(mavros, bridge, tmp_path):
    """mavros 當掉：adapter 收尾之後 bridge.sh 要結束，容器的 restart 才會重開。"""
    p = bridge()
    connected(mavros, p)
    (tmp_path / 'mavros_dies').touch()
    assert p.finish(10.0) != 0, p.text


def test_bridge_exits_when_mavros_dies_at_startup(mavros, bridge, tmp_path):
    """mavros 一啟動就結束（例如設定檔錯誤），adapter 還在載入：停它的訊號不能不見。"""
    (tmp_path / 'mavros_dies').touch()
    assert bridge().finish(10.0) != 0


def test_bridge_exits_when_adapter_dies(mavros, bridge, tmp_path):
    p = bridge()
    connected(mavros, p)
    children = subprocess.check_output(['ps', '-o', 'pid=,args=', '--ppid', str(p.proc.pid)], text=True)
    pid = next(int(line.split()[0]) for line in children.splitlines() if 'adapter_child' in line)
    os.kill(pid, signal.SIGKILL)
    p.finish(10.0)
    assert (tmp_path / 'mavros_stopped').exists()
