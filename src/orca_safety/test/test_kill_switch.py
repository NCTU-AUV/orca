"""磁鐵拿掉一定要上鎖：上鎖失敗、mavros 不回覆、mavros 中途當掉，都要重送到上鎖為止，而且請求不能愈排愈多。

跑真的 kill_switch（子行程）對一個假的 mavros，經過真的 ROS；gpiod 是假的，不需要 GPIO。要在有 mavros_msgs 的容器裡跑，
缺套件的環境整個檔案跳過；CI 設 ORCA_REQUIRE_ROS_TESTS=1，缺套件就算失敗。
用獨立的 ROS_DOMAIN_ID、只走本機：這些測試會送上鎖，不能碰到真的 fc_adapter。

    cd src/orca_safety && python3 -m pytest test
"""
import os
import re
import signal
import subprocess
import sys
import threading
import time

import pytest

try:
    import rclpy
    from mavros_msgs.msg import State
    from mavros_msgs.srv import CommandBool
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)

# 不用 pytest.importorskip，理由見 src/orca_mission/test/test_interrupt.py
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要在有 mavros_msgs 的容器裡跑：{MISSING}')

DOMAIN = 60 + os.getpid() % 40
PACKAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
RETRY_S, REPLY_S = 1.0, 6.0     # kill_switch.py 的值

# 假的 gpiod：$FAKE/magnet 存在 = 有磁鐵（讀到 0），$FAKE/broken 存在 = 讀 GPIO 出錯
GPIOD = """import os
LINE_REQ_DIR_IN = 1


class Chip:
    def __init__(self, name): pass
    def get_line(self, offset): return self
    def request(self, consumer, type): pass
    def release(self): pass
    def close(self): pass

    def get_value(self):
        if os.path.exists(os.environ['FAKE'] + '/broken'):
            raise OSError('假的 GPIO 壞了')
        return 0 if os.path.exists(os.environ['FAKE'] + '/magnet') else 1
"""
# 跑真的 kill_switch。REPLY_S 可以改短：要看好幾次「沒回覆」的測試才不用等很久。READ_HZ 可以改慢：第一次讀 GPIO 會變晚
# 之後的參數（--ros-args …）rclpy.init() 自己會從 sys.argv 讀
CHILD = ('import sys; from orca_safety import kill_switch as k; '
         'k.REPLY_S, k.READ_HZ = float(sys.argv[1]), float(sys.argv[2]); k.main()')


class FakeMavros:
    """假的 mavros＋飛控，/mavros/state 每 0.1 秒發一次（真的是 1 Hz）。

    上鎖請求跟真的 mavros 一樣一次處理一個，每個花 self.delay 秒。
    self.reply：'ok' 上鎖、回成功；'fail' 沒上鎖、回失敗；'lost' 沒上鎖、不回覆。"""

    def __init__(self, armed=False):
        self.armed, self.reply, self.delay = armed, 'ok', 0.0
        self.requests = []          # 解鎖／上鎖請求：(time.monotonic(), True／False)
        self.kill = None            # 最後收到的 /kill_switch
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = n = rclpy.create_node('fake_mavros', context=self.context)
        services, others = MutuallyExclusiveCallbackGroup(), ReentrantCallbackGroup()
        self.state_pub = n.create_publisher(State, '/mavros/state', qos_profile_sensor_data)
        n.create_subscription(Bool, '/kill_switch', self.on_kill, 10, callback_group=others)
        self.service = n.create_service(CommandBool, '/mavros/cmd/arming', self.on_arming, callback_group=services)
        self.send_response = self.service.send_response
        self.service.send_response = self.on_response
        n.create_timer(0.1, self.send_state, callback_group=others)
        self.executor = MultiThreadedExecutor(3, context=self.context)
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def on_kill(self, msg):
        self.kill = msg.data

    def on_arming(self, req, res):
        delay = self.delay
        self.requests.append((time.monotonic(), req.value))
        time.sleep(delay)
        res.success = self.reply == 'ok'
        if res.success:
            self.armed = req.value
        return res

    def on_response(self, response, header):
        if self.reply != 'lost':
            self.send_response(response, header)

    def send_state(self):
        self.state_pub.publish(State(connected=True, armed=self.armed, mode='ALT_HOLD'))

    def times(self):
        return [t for t, _ in self.requests]

    def gaps(self):
        t = self.times()
        return [b - a for a, b in zip(t, t[1:])]

    def close(self):
        self.executor.shutdown()
        self.thread.join(5.0)
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)


class Process:
    def __init__(self, cmd, env):
        self.text = ''
        self.proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     env={**os.environ, 'PYTHONUNBUFFERED': '1', **env})
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        for line in self.proc.stdout:
            self.text += line.decode('utf-8', 'ignore')

    def close(self):
        self.proc.kill()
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
def ros_env(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(DOMAIN))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')


@pytest.fixture
def mavros(ros_env):
    """→ 開一個假的 mavros 的函式。"""
    opened = []

    def start(**kw):
        opened.append(FakeMavros(**kw))
        return opened[-1]
    yield start
    for m in opened:
        m.close()


@pytest.fixture
def run(ros_env):
    processes = []

    def run(cmd, **env):
        processes.append(Process(cmd, env))
        return processes[-1]
    yield run
    for p in processes:
        p.close()


@pytest.fixture
def magnet(tmp_path):
    (tmp_path / 'magnet').touch()
    return tmp_path / 'magnet'


@pytest.fixture
def switch(run, tmp_path, magnet):
    """→ 啟動 kill_switch 的函式（磁鐵在）。"""
    def start(reply_s=REPLY_S, read_hz=50, args=()):
        (tmp_path / 'gpiod.py').write_text(GPIOD, encoding='utf-8')
        path = [str(tmp_path), PACKAGE, os.environ.get('PYTHONPATH', '')]
        return run([sys.executable, '-c', CHILD, str(reply_s), str(read_hz), *args], FAKE=str(tmp_path), PYTHONPATH=os.pathsep.join(path))
    return start


def connected(m, p):
    """等 kill_switch 連上（收得到狀態、找得到服務、讀到磁鐵在），飛控再解鎖。"""
    assert wait_until(lambda: m.kill is False and m.state_pub.get_subscription_count(), 15.0), p.text
    time.sleep(0.3)
    m.armed = True
    time.sleep(0.3)
    assert m.requests == [], p.text


def pull(magnet):
    """拿掉磁鐵 → 拿掉的時間。"""
    t = time.monotonic()
    magnet.unlink()
    return t


# ---------- 上鎖 ----------

def test_disarm_on_kill(mavros, switch, magnet):
    """磁鐵在就不動飛控；一拿掉馬上上鎖，上鎖之後不再送；kill 期間再解鎖，再鎖回去。"""
    m = mavros()
    p = switch()
    connected(m, p)
    t = pull(magnet)
    assert wait_until(lambda: m.requests, 3.0), p.text
    assert m.requests[0][0] - t < 0.5 and m.requests[0][1] is False, p.text
    assert wait_until(lambda: m.kill is True and '上鎖成功' in p.text, 2.0), p.text
    time.sleep(RETRY_S + 0.5)
    assert len(m.requests) == 1 and not m.armed, p.text

    t = time.monotonic()
    m.armed = True
    assert wait_until(lambda: len(m.requests) == 2 and not m.armed, 3.0), p.text
    assert m.requests[1][0] - t < 0.6, p.text


def test_gpio_error_is_kill(mavros, switch, tmp_path):
    m = mavros()
    p = switch()
    connected(m, p)
    (tmp_path / 'broken').touch()
    assert wait_until(lambda: not m.armed and m.kill is True, 3.0), p.text


def test_start_while_armed(mavros, switch):
    """任務中 kill_switch 重開、磁鐵在：第一次讀到 GPIO 之前先收到「已解鎖」，不能當成 kill 把船上鎖。"""
    m = mavros(armed=True)
    p = switch(read_hz=1)
    assert wait_until(lambda: m.kill is False, 15.0), p.text
    time.sleep(0.3)
    assert m.requests == [] and m.armed, p.text


def test_magnet_back(mavros, switch, magnet):
    """磁鐵放回去：不再送上鎖，也不會自己解鎖；再拿掉一次照樣馬上上鎖。"""
    m = mavros()
    p = switch()
    connected(m, p)
    pull(magnet)
    assert wait_until(lambda: not m.armed, 3.0), p.text
    magnet.touch()
    assert wait_until(lambda: m.kill is False, 2.0), p.text
    m.armed = True
    time.sleep(RETRY_S + 0.5)
    assert len(m.requests) == 1 and m.armed, p.text
    t = pull(magnet)
    assert wait_until(lambda: not m.armed, 3.0), p.text
    assert m.requests[1][0] - t < 0.5 and not any(v for _, v in m.requests), p.text


def test_disabled(mavros, switch, magnet):
    """停用：磁鐵不在也一直回報正常、不上鎖，而且要警告；不是 True 就照常上鎖。"""
    magnet.unlink()
    m = mavros(armed=True)
    p = switch(args=('--ros-args', '-p', 'disabled:=true'))
    assert wait_until(lambda: m.kill is False, 15.0), p.text
    time.sleep(RETRY_S + 0.5)
    assert m.armed and m.requests == [] and m.kill is False, p.text
    assert 'kill switch 停用中' in p.text, p.text


def test_disabled_false(mavros, switch, magnet):
    """compose 平常傳的是 disabled:=false：照常上鎖。"""
    m = mavros()
    p = switch(args=('--ros-args', '-p', 'line:=112', '-p', 'disabled:=false'))
    connected(m, p)
    pull(magnet)
    assert wait_until(lambda: not m.armed and m.kill is True, 3.0), p.text


# ---------- 沒成功 ----------

def test_retry_after_failure(mavros, switch, magnet):
    """mavros 回失敗：每秒重送，到上鎖為止。"""
    m = mavros()
    p = switch()
    connected(m, p)
    m.reply = 'fail'
    pull(magnet)
    assert wait_until(lambda: len(m.requests) == 3, 5.0), p.text
    assert all(RETRY_S - 0.2 < g < RETRY_S + 0.6 for g in m.gaps()), m.gaps()
    m.reply = 'ok'
    assert wait_until(lambda: not m.armed and '上鎖成功' in p.text, 3.0), p.text


def test_service_missing(mavros, switch, magnet):
    """kill 時 mavros 已經不在：服務回來之後就上鎖。"""
    m = mavros()
    p = switch()
    connected(m, p)
    m.close()
    time.sleep(0.5)
    pull(magnet)
    assert wait_until(lambda: '找不到 /mavros/cmd/arming' in p.text, 3.0), p.text
    m = mavros(armed=True)
    assert wait_until(lambda: not m.armed and m.requests, 5.0), p.text


def test_slow_reply_does_not_pile_up(mavros, switch, magnet):
    """mavros 還在等飛控的 ACK（最多 5 秒）：等它回覆，不再送第二個。"""
    m = mavros()
    p = switch()
    connected(m, p)
    m.delay = 3.0
    pull(magnet)
    assert wait_until(lambda: m.requests, 3.0), p.text
    m.delay = 0.0
    assert wait_until(lambda: '上鎖成功' in p.text, 5.0), p.text
    assert p.text.split('上鎖成功')[0].count('送上鎖') == 1, p.text


def test_no_reply(mavros, switch, magnet):
    """mavros 一直不回覆：每 REPLY_S 秒放棄、重送一個，不會愈送愈密；開始回覆就上鎖。"""
    m = mavros()
    p = switch(reply_s=1.5)
    connected(m, p)
    m.reply = 'lost'
    pull(magnet)
    assert wait_until(lambda: len(m.requests) == 3, 6.0), p.text
    assert all(1.3 < g < 2.1 for g in m.gaps()), m.gaps()
    m.reply = 'ok'
    assert wait_until(lambda: not m.armed and '上鎖成功' in p.text, 3.0), p.text


def test_late_reply(mavros, switch, magnet):
    """放棄之後回覆才到：不能當成重送的那個已經回覆了，否則會愈送愈密。"""
    m = mavros()
    p = switch(reply_s=1.5)
    connected(m, p)
    m.reply, m.delay = 'fail', 2.0
    pull(magnet)
    assert wait_until(lambda: p.text.count('kill：送上鎖') == 3, 6.0), p.text
    sent = [float(t) for t in re.findall(r'\[(\d+\.\d+)\] \[kill_switch\]: kill：送上鎖', p.text)]
    assert len(sent) == 3 and all(b - a > 1.4 for a, b in zip(sent, sent[1:])), p.text
    m.reply, m.delay = 'ok', 0.0
    assert wait_until(lambda: not m.armed and '上鎖成功' in p.text, 5.0), p.text


def test_mavros_killed_before_reply(mavros, run, switch, magnet):
    """收到請求、還沒回覆的 mavros 被 kill -9，換一個新的，飛控還解鎖著：REPLY_S 之後要對新的重送。"""
    old = run([sys.executable, os.path.abspath(__file__)])
    p = switch()
    assert wait_until(lambda: '已解鎖' in old.text, 15.0), old.text + p.text
    time.sleep(0.3)
    t = pull(magnet)
    assert wait_until(lambda: '收到請求 False' in old.text, 3.0), old.text + p.text
    old.proc.send_signal(signal.SIGKILL)
    m = mavros(armed=True)
    assert wait_until(lambda: not m.armed, REPLY_S + 3.0), p.text
    assert REPLY_S - 0.5 < m.requests[0][0] - t < REPLY_S + 1.0, p.text
    assert wait_until(lambda: '上鎖成功' in p.text, 1.0), p.text

    # 之後照常：放回磁鐵、解鎖、再拿掉，馬上上鎖
    magnet.touch()
    assert wait_until(lambda: m.kill is False, 2.0), p.text
    m.armed = True
    time.sleep(RETRY_S + 0.2)
    count = len(m.requests)
    t = pull(magnet)
    assert wait_until(lambda: not m.armed, 3.0), p.text
    assert m.requests[count][0] - t < 0.5, p.text


if __name__ == '__main__':      # test_mavros_killed_before_reply 的子行程：收到請求就卡住，等著被 kill -9
    fake = FakeMavros()
    fake.delay = 60.0
    wait_until(lambda: fake.kill is False, 60.0)
    fake.armed = True
    print('已解鎖', flush=True)
    wait_until(lambda: fake.requests, 60.0)
    print('收到請求', fake.requests[0][1], flush=True)
    fake.thread.join()
