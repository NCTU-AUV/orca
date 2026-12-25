"""鍵盤操控、水池測試收尾時說的「飛控已上鎖」要是真的；不管怎麼中斷，DISARM 都要送出去。
鍵盤操控還沒連上時按的 Enter，連上後不能解鎖。

前半用工具自己的節點和 finish()、step()，後半跑整支程式（子行程）再送訊號。都是對一個假的飛控，經過真的 ROS，
所以要在 mission 容器裡跑（有 pytest、pygame）；缺套件的環境整個檔案跳過，設了 ORCA_REQUIRE_ROS_TESTS=1（CI）就當成錯誤。
在 repo 根目錄（容器沒有網路，碰不到真的 fc_adapter）：

    docker run --rm --init --network none -v "$PWD:/repo:ro" -w /repo/tools orca-mission python3 -m pytest -p no:cacheprovider tests
"""
import fcntl
import os
import pty
import signal
import subprocess
import sys
import termios
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'teleop'), os.path.join(HERE, '..', 'pool_tests')]

try:
    import keyboard
    import rclpy
    import water_common
    from mavros_msgs.msg import ManualControl, State
    from orca_msgs.msg import AuvControl
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)

# 不用 pytest.importorskip，理由見 src/orca_mission/test/test_interrupt.py
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要在 mission 容器裡跑：{MISSING}')

DOMAIN = 60 + os.getpid() % 40


class FakeVehicle:
    """假的飛控＋adapter。/mavros/state 跟真的 mavros 一樣 1 Hz。
    on_disarm：收到 DISARM 時怎樣，'ok' 上鎖、'ignore' 沒有上鎖、'lost' 跟飛控斷線（mavros 會發 armed=false）。"""

    def __init__(self, node, on_disarm):
        self.on_disarm, self.armed, self.connected = on_disarm, False, True
        self.commands = []
        self.state_t = 0.0
        self.mode = 'ALT_HOLD'
        self.pub = node.create_publisher(State, '/mavros/state', qos_profile_sensor_data)
        # 佇列開大：測試機忙的時候這個行程會超過 0.5 秒沒輪到，只留 10 筆的話 DISARM 那一筆會被後面的擠掉
        node.create_subscription(AuvControl, '/auv_control', self.on_cmd, 1000)
        node.create_timer(0.02, self.on_timer)

    def on_cmd(self, m):
        self.commands.append((m.mode, m.arm_command))
        self.mode = 'STABILIZE' if m.mode == AuvControl.MODE_STABILIZE else 'ALT_HOLD'
        if m.arm_command == AuvControl.ARM:
            self.armed = True
        if m.arm_command == AuvControl.DISARM:
            self.armed = self.on_disarm == 'ignore'
            self.connected = self.on_disarm != 'lost'

    def on_timer(self):
        if time.monotonic() - self.state_t >= 1.0:
            self.send_state()

    def send_state(self):
        self.state_t = time.monotonic()
        self.pub.publish(State(connected=self.connected, armed=self.armed, mode=self.mode))


def make_keyboard(tmp_path):
    t = keyboard.Teleop('test')
    return t, lambda: keyboard.finish(t)


def make_pool_test(tmp_path):
    t = water_common.Tester('test', str(tmp_path / 'log.csv'))
    return t, t.finish


@pytest.fixture(params=['keyboard', 'pool_test'])
def finish(request, monkeypatch, tmp_path, capsys):
    """→ 函式 (on_disarm, seen)：飛控解鎖著開始收尾，回傳 (印出的文字, 花的秒數, 假飛控)。
    seen=False：剛解鎖，工具看到的狀態還是上鎖的。"""
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init(domain_id=DOMAIN)
    executor = SingleThreadedExecutor()

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    def run(on_disarm, seen):
        node = rclpy.create_node('fake_vehicle')
        vehicle = FakeVehicle(node, on_disarm)
        t, do_finish = {'keyboard': make_keyboard, 'pool_test': make_pool_test}[request.param](tmp_path)
        for n in (node, t):
            executor.add_node(n)
        threading.Thread(target=spin, daemon=True).start()
        assert water_common.wait_until(lambda: t.state is not None and t.pub.get_subscription_count(), 10.0)
        vehicle.armed = True
        vehicle.state_t = time.monotonic()      # 狀態剛發過，下一筆在 1 秒後
        if seen:
            vehicle.send_state()
            assert water_common.wait_until(t.armed, 1.0)
        assert t.armed() == seen
        capsys.readouterr()
        t0 = time.monotonic()
        do_finish()
        return capsys.readouterr().out, time.monotonic() - t0, vehicle
    yield run
    executor.shutdown()
    rclpy.shutdown()


@pytest.mark.parametrize('seen', [True, False])
def test_disarmed(finish, seen):
    text, seconds, vehicle = finish('ok', seen)
    assert '飛控已上鎖' in text and '沒有上鎖' not in text
    assert not vehicle.armed and seconds < 2.5
    assert [a for _, a in vehicle.commands].count(AuvControl.DISARM) == 1
    assert {m for m, _ in vehicle.commands} == {AuvControl.MODE_MANUAL}


@pytest.mark.parametrize('on_disarm', ['ignore', 'lost'])
@pytest.mark.parametrize('seen', [True, False])
def test_not_disarmed(finish, on_disarm, seen):
    """DISARM 之前的舊狀態、斷線時的 armed=false 都不能當成已上鎖。"""
    text, seconds, _ = finish(on_disarm, seen)
    assert '飛控沒有上鎖' in text and '已上鎖' not in text
    assert 4.5 < seconds < 6.0


# ---------- 鍵盤操控：還沒連上時按的 Enter、空白鍵 ----------

@pytest.fixture
def teleop(monkeypatch):
    """→ (press, connect, vehicle)：鍵盤操控開著，飛控還沒連線、adapter 還沒在跑。
    press(鍵名)：按一下，再跑幾格主迴圈；connect()：兩個都上線，主迴圈跑到開始發送之後。"""
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    rclpy.init(domain_id=DOMAIN)
    pygame = keyboard.pygame
    pygame.display.init()
    node, t, ui = rclpy.create_node('fake_vehicle'), keyboard.Teleop('test'), keyboard.UI(0.3)
    vehicle = FakeVehicle(node, 'ok')
    vehicle.connected = False
    sticks = node.create_publisher(ManualControl, '/mavros/manual_control/send', 10)
    node.create_timer(0.02, lambda: vehicle.connected and sticks.publish(ManualControl()))
    executor = SingleThreadedExecutor()
    for n in (node, t):
        executor.add_node(n)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    def steps(n=5):
        """跑 n 格。已經在發送的話，等假飛控全部收到。"""
        received = len(vehicle.commands)
        for _ in range(n):
            assert keyboard.step(t, ui, 0.25)
        if ui.started:
            assert water_common.wait_until(lambda: len(vehicle.commands) >= received + n, 5.0)

    def press(key):
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=getattr(pygame, f'K_{key}'), mod=0))
        steps()

    def connect():
        vehicle.connected = True
        assert water_common.wait_until(lambda: t.connected() and t.adapter_alive(), 5.0)
        steps()
        assert ui.started

    try:
        # 先確定兩邊互相收得到，「沒送」才不會只是還沒接上
        assert water_common.wait_until(lambda: t.state is not None and t.pub.get_subscription_count(), 10.0)
        steps()
        yield press, connect, vehicle
    finally:
        executor.shutdown()
        spinner.join(2.0)
        pygame.display.quit()
        rclpy.shutdown()


def arm_commands(vehicle):
    return [a for _, a in vehicle.commands if a != AuvControl.ARM_NO_CHANGE]


@pytest.mark.parametrize('keys, sent', [
    (['RETURN'], []),
    (['SPACE'], ['DISARM']),
    (['RETURN', 'SPACE'], ['DISARM']),
], ids=lambda v: '+'.join(v) or 'none')
def test_keys_while_waiting(teleop, keys, sent):
    """等連線時按的 Enter 作廢，不能連上後才解鎖；空白鍵的上鎖要留著，連上後送一次。"""
    press, connect, vehicle = teleop
    for key in keys:
        press(key)
    assert vehicle.commands == []
    connect()
    assert arm_commands(vehicle) == [getattr(AuvControl, a) for a in sent]
    assert not vehicle.armed


def test_enter_after_connecting(teleop):
    """連上之後按 Enter 照樣解鎖，ARM 只送一次；等連線時按過也一樣。"""
    press, connect, vehicle = teleop
    press('RETURN')
    connect()
    vehicle.commands.clear()
    press('RETURN')
    assert arm_commands(vehicle) == [AuvControl.ARM]
    assert vehicle.armed


# ---------- 整支程式：正常結束、被中斷 ----------

CHILD_DOMAIN = 10 + os.getpid() % 40    # 加上第幾種情況；跟上面的 DOMAIN 不重疊
POOL_TEST = f"""
import sys
sys.path.insert(0, {os.path.join(HERE, '..', 'pool_tests')!r})
import water_common


def body(t):
    if not t.dive(0.1):
        return False
    t.hold(float(sys.argv[1]), '定深')


water_common.run('test', body)
"""
KEYBOARD = [os.path.join(HERE, '..', 'teleop', 'keyboard.py'), '--run-name', 'test']
INT, HUP = signal.SIGINT, signal.SIGHUP
# 名稱 → (工具, [(離上一個訊號幾秒, 訊號)])。連按兩次的間隔：DISARM 送出去之前、剛送出去、等飛控確認的時候
CASES = {f'{tool} {name}': (tool, signals) for tool in ('pool_test', 'keyboard') for name, signals in {
    'Ctrl-C': [(0, INT)],
    'Ctrl-C 兩次 5 ms': [(0, INT), (0.005, INT)],
    'Ctrl-C 兩次 30 ms': [(0, INT), (0.03, INT)],
    'Ctrl-C 兩次 300 ms': [(0, INT), (0.3, INT)],
    'Ctrl-Z 再 Ctrl-C': [(0, signal.SIGTSTP), (0.03, INT)],
    'Ctrl-反斜線': [(0, signal.SIGQUIT)],
    'SIGTERM': [(0, signal.SIGTERM)],
    'SIGHUP': [(0, HUP)],
}.items()}
CASES['pool_test 跑完'] = ('pool_test', [])
# 沒有深度計的兩支。MAGNET：拿開 kill switch 的磁鐵，飛控被上鎖。等 1.5 秒：/mavros/state 是 1 Hz，工具要先看到解鎖
MAGNET = 'magnet'
CASES.update({f'{tool} {name}': (tool, [(1.5 if sig == MAGNET else 0, sig)]) for tool in ('water_dive', 'water_qual') for name, sig in {
    'Ctrl-C': INT, 'SIGTERM': signal.SIGTERM, '拿開磁鐵': MAGNET}.items()})


class Child:
    """一支工具的子行程，加上它自己的假飛控（各用一個 ROS_DOMAIN_ID，才能同時跑）。"""

    def __init__(self, domain, tool, seconds, log_dir, killed=False, **popen):
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('fake_vehicle', context=self.context)
        self.vehicle = FakeVehicle(self.node, 'ok')
        sticks = self.node.create_publisher(ManualControl, '/mavros/manual_control/send', 10)
        self.node.create_timer(0.05, lambda: sticks.publish(ManualControl()))
        attitude = self.node.create_publisher(Imu, '/mavros/imu/data', qos_profile_sensor_data)
        self.node.create_timer(0.05, lambda: attitude.publish(Imu()))
        self.killed = killed            # None：沒有 kill switch
        kill = self.node.create_publisher(Bool, '/kill_switch', 10)
        self.node.create_timer(0.1, lambda: self.killed is None or kill.publish(Bool(data=self.killed)))
        self.node.create_service(Trigger, '/auv_adapter/zero', self.on_zero)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.spinner = threading.Thread(target=self.executor.spin, daemon=True)
        self.spinner.start()
        self.tool = tool
        args = {'pool_test': ['-c', POOL_TEST, str(seconds)], 'keyboard': KEYBOARD}.get(
            tool, [os.path.join(HERE, '..', 'pool_tests', f'{tool}.py'), '--countdown', '1'])
        self.proc = subprocess.Popen(
            [sys.executable, '-u', *args], **popen,
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1', ORCA_LOG_DIR=str(log_dir),
                     SDL_VIDEODRIVER='dummy'))

    @staticmethod
    def on_zero(_req, res):
        res.success = True
        return res

    def disarms(self):
        return [a for _, a in self.vehicle.commands].count(AuvControl.DISARM)

    def wait_armed(self):
        """水池測試自己解鎖；鍵盤操控的解鎖要按鍵，這裡等它開始發指令之後直接當成解鎖了。"""
        assert water_common.wait_until(lambda: self.vehicle.commands or self.proc.poll() is not None, 30.0)
        if self.tool == 'keyboard':
            self.vehicle.armed = True
        assert water_common.wait_until(lambda: self.vehicle.armed or self.proc.poll() is not None, 10.0)
        time.sleep(0.2)

    def close(self):
        self.proc.kill()
        self.proc.wait()
        self.executor.shutdown()
        self.spinner.join(2.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


def run_case(i, name, log_dir):
    tool, signals = CASES[name]
    c = Child(CHILD_DOMAIN + i, tool, 60 if signals else 0.5, log_dir,
              stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        c.proc.stdin.write(b'\n')       # 檢查清單的 Enter
        c.proc.stdin.flush()
        if signals:
            c.wait_armed()
        for delay, sig in signals:
            time.sleep(delay)
            if sig == MAGNET:
                c.killed, c.vehicle.armed = True, False
            else:
                c.proc.send_signal(sig)
        text = c.proc.communicate(timeout=30)[0].decode()
        return dict(armed=c.vehicle.armed, disarms=c.disarms(), confirmed='飛控已上鎖' in text,
                    returncode=c.proc.returncode), text
    finally:
        c.close()


@pytest.fixture(scope='module')
def results(tmp_path_factory):
    """每種情況要 4～5 秒，大部分在等，所以同時跑。"""
    log_dir = tmp_path_factory.mktemp('children')
    with ThreadPoolExecutor(9) as pool:
        jobs = {name: pool.submit(run_case, i, name, log_dir / str(i)) for i, name in enumerate(CASES)}
        return {name: job.exception() or job.result() for name, job in jobs.items()}


@pytest.mark.parametrize('name', CASES)
def test_always_disarms(results, name):
    """怎麼結束都要：DISARM 一次、確認上鎖、結束碼 0（沒有 abort、沒有 traceback）。"""
    if isinstance(results[name], Exception):
        raise results[name]
    got, text = results[name]
    assert got == dict(armed=False, disarms=1, confirmed=True, returncode=0), text
    assert ('結束：拿開磁鐵，kill switch 上鎖' in text) == (MAGNET in [s for _, s in CASES[name][1]]), text


def test_kill_switch_needed(tmp_path):
    """磁鐵沒放上、kill switch 沒在跑：不解鎖，什麼指令都不送。"""
    def run(i, killed):
        c = Child(CHILD_DOMAIN + len(CASES) + 1 + i, 'water_qual', 0, tmp_path / str(i), killed=killed,
                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        try:
            return c.proc.communicate(b'\n', timeout=40)[0].decode(), c.vehicle.commands
        finally:
            c.close()
    with ThreadPoolExecutor(2) as pool:
        (off, off_commands), (missing, missing_commands) = pool.map(run, range(2), (True, None))
    assert '不解鎖：kill switch 讀到 kill' in off and not off_commands
    assert '收不到 /kill_switch' in missing and not missing_commands


@pytest.mark.parametrize('tool', ['pool_test', 'keyboard'])
def test_terminal_closed(tool, tmp_path):
    """關掉終端機：收到 SIGHUP，而且之後寫 stdout 會丟 OSError。DISARM 還是要送出去。"""
    master, slave = pty.openpty()
    c = Child(CHILD_DOMAIN + len(CASES), tool, 60, tmp_path, stdin=slave, stdout=slave, stderr=slave,
              start_new_session=True, preexec_fn=lambda: fcntl.ioctl(0, termios.TIOCSCTTY, 0))
    os.close(slave)
    try:
        os.write(master, b'\n')
        c.wait_armed()
        assert c.proc.poll() is None
        os.close(master)
        c.proc.wait(30)
        assert not c.vehicle.armed and c.disarms() == 1
    finally:
        c.close()
