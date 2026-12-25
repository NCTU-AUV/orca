"""Mac 的遙控視窗接上 keyboard.py 之後：按鍵對得上，視窗斷線、卡住、關掉時船會停下來、上鎖。

跑真的 keyboard.py（經過 box/teleop_remote.py），對一個假的視窗和假的飛控。改了 keyboard.py 的畫面、按鍵，
或 box/teleop_remote.py 之後跑，在 repo 根目錄（容器沒有網路，碰不到跑著的模擬）：

    docker run --rm --init --network none -v "$PWD:/repo:ro" -v "$PWD/src:/opt/orca_ws/src:ro" -w /repo/deploy/mac \\
      orca-mission python3 -m pytest -p no:cacheprovider tests
"""
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from mavros_msgs.msg import ManualControl, State
from orca_msgs.msg import AuvControl
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'box'))
import teleop_remote  # noqa: E402

REMOTE = os.path.join(HERE, '..', 'box', 'teleop_remote.py')
TELEOP = os.path.join(HERE, '..', '..', '..', 'tools', 'teleop')
W, S, D, R, Q, ENTER, SPACE, TWO = 13, 1, 2, 15, 12, 36, 49, 19      # macOS 的按鍵碼


def wait_until(ok, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if ok():
            return True
        time.sleep(0.01)
    return False


class Window:
    """假的 host/teleop_window.m。"""

    def __init__(self, lag=0.0):
        self.server = socket.create_server(('127.0.0.1', 0))
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)     # test_window_stops_reading 才塞得滿
        self.address = '127.0.0.1:%d' % self.server.getsockname()[1]
        self.focus, self.keys, self.picture = True, set(), None
        self.beating = self.reading = True
        self.lag = lag                      # 送出去之前在路上卡多久
        self.shown, self.received = 0, []   # 收到幾張畫面、各在什麼時候
        self.reporting = True               # 回報 shown
        self.queue = []
        self.lock = threading.Lock()
        self.sock = None
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        self.sock, _ = self.server.accept()
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=self.read, daemon=True).start()
        beat = 0.0
        try:
            while True:
                now = time.monotonic()
                if self.beating and now - beat >= 0.05:
                    beat = now
                    self.send()
                with self.lock:
                    while self.queue and self.queue[0][0] + self.lag <= now:
                        self.sock.sendall(self.queue.pop(0)[1])
                time.sleep(0.005)
        except OSError:
            pass

    def read(self):
        try:
            data = b''
            while True:
                if not self.reading:
                    time.sleep(0.05)
                    continue
                got = self.sock.recv(65536)
                if not got:
                    return
                *lines, data = (data + got).split(b'\n')
                for line in filter(None, lines):
                    self.picture = json.loads(line)
                    self.received.append(time.monotonic())
                    if self.reporting:
                        self.shown += 1
        except OSError:
            pass

    def send(self, **extra):
        # 時鐘的起點故意跟容器差很多
        message = dict(t=time.monotonic() + 1e5, focus=self.focus, keys=sorted(self.keys), shown=self.shown, **extra)
        with self.lock:
            self.queue.append((time.monotonic(), json.dumps(message).encode() + b'\n'))

    def press(self, key, ctrl=False, late=0.0):
        self.keys.add(key)
        self.send(down=key, ctrl=ctrl, late=late)

    def release(self, key):
        self.keys.discard(key)
        self.send()

    def tap(self, key, **kwargs):
        self.press(key, **kwargs)
        self.release(key)

    def text(self):
        return ' '.join(op[-1] for op in self.picture['ops'] if op[0] == 'text') if self.picture else ''


class Rig:
    """keyboard.py 的子行程、假視窗、假飛控。"""

    def __init__(self, domain):
        self.window = Window()
        self.commands, self.armed = [], False       # [(時間, AuvControl)]
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('fake_vehicle', context=self.context)
        self.state = self.node.create_publisher(State, '/mavros/state', qos_profile_sensor_data)
        sticks = self.node.create_publisher(ManualControl, '/mavros/manual_control/send', 10)
        self.node.create_subscription(AuvControl, '/auv_control', self.on_cmd, 1000)
        self.node.create_timer(0.05, lambda: sticks.publish(ManualControl()))
        self.node.create_timer(0.1, lambda: self.state.publish(
            State(connected=True, armed=self.armed, mode='STABILIZE')))
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.spinner = threading.Thread(target=self.executor.spin, daemon=True)
        self.spinner.start()
        path = os.pathsep.join([TELEOP, os.environ.get('PYTHONPATH', '')])
        self.proc = subprocess.Popen(
            [sys.executable, '-u', REMOTE, '--gain', '0.5'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1', PYTHONPATH=path,
                     ORCA_WINDOW=self.window.address))

    def on_cmd(self, m):
        self.commands.append((time.monotonic(), m))
        if m.arm_command != AuvControl.ARM_NO_CHANGE:
            self.armed = m.arm_command == AuvControl.ARM

    def last(self):
        return self.commands[-1][1]

    def count(self, arm_command):
        return [m.arm_command for _, m in self.commands].count(arm_command)

    def start(self):
        """等它開始發指令，切 STABILIZE、解鎖。"""
        assert wait_until(lambda: self.commands, 30.0)
        self.window.tap(TWO)
        self.window.tap(ENTER)
        assert wait_until(lambda: self.armed and self.last().mode == AuvControl.MODE_STABILIZE, 2.0)

    def output(self):
        return self.proc.communicate(timeout=15)[0]

    def close(self):
        self.proc.kill()
        self.proc.wait()
        self.executor.shutdown()
        self.spinner.join(2.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


@pytest.fixture
def rig(request):
    r = Rig(10 + (os.getpid() + request.session.items.index(request.node)) % 80)
    try:
        r.start()
        yield r
    finally:
        r.close()


def assert_disarmed(rig):
    text = rig.output()
    assert '飛控已上鎖' in text, text
    assert not rig.armed and rig.count(AuvControl.DISARM) == 1 and rig.proc.returncode == 0, text


def test_keys_move_the_vehicle(rig):
    w = rig.window
    w.press(W)
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)
    w.press(D)
    assert wait_until(lambda: (rig.last().surge, rig.last().sway) == (0.5, 0.5), 0.3)
    w.release(W)
    w.press(S)
    assert wait_until(lambda: rig.last().surge == -0.5, 0.3)
    w.release(S)
    w.release(D)
    w.press(R)
    assert wait_until(lambda: (rig.last().surge, rig.last().sway, rig.last().heave) == (0.0, 0.0, 0.5), 0.3)
    w.release(R)
    assert wait_until(lambda: rig.last().heave == 0.0, 0.3)
    w.press(Q)                                  # Q 是轉向，Ctrl+Q 才是結束
    assert wait_until(lambda: rig.last().yaw == -0.5, 0.3)
    w.release(Q)
    w.tap(Q, ctrl=True)
    assert_disarmed(rig)


def test_picture(rig):
    w = rig.window
    assert wait_until(lambda: 'mode -> STABILIZE' in w.text() or 'arm requested' in w.text(), 1.0)
    assert w.picture['size'] == [640, 430]
    assert wait_until(lambda: w.picture['caption'] == 'Orca Teleop - STABILIZE ARMED', 1.0)
    assert 'W / S' in w.text() and 'GAIN      0.50' in w.text()
    # 字寬照 pygame 的 DejaVu Sans Mono 16：一個字 10 px
    assert all(op[4] == 10 * len(op[-1]) for op in w.picture['ops'] if op[0] == 'text')


def test_focus_lost(rig):
    """失去焦點就停；焦點回來後，要先放開才會再出力。"""
    w = rig.window
    w.press(W)
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)
    w.focus = False
    assert wait_until(lambda: rig.last().surge == 0.0, 0.3)
    assert wait_until(lambda: 'FOCUS LOST' in w.text(), 0.3)
    w.focus = True
    time.sleep(0.5)
    assert rig.last().surge == 0.0 and 'release all movement keys' in w.text()
    w.release(W)
    time.sleep(0.2)
    w.press(W)
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)


def test_pictures_stuck_on_the_way(rig):
    """經 ssh 通道時，塞住的畫面會在 sshd 排隊，這裡看不出來：視窗沒說收到就不能一直送，不然會看到好幾秒前的狀態。"""
    w = rig.window
    time.sleep(0.5)
    t0 = time.monotonic()
    time.sleep(1.0)
    assert len([t for t in w.received if t > t0]) > 15              # 平常 20 Hz
    w.reporting = False
    time.sleep(0.3)
    n = len(w.received)
    time.sleep(1.0)
    assert len(w.received) == n and len(w.received) - w.shown <= 3  # 只有幾張在路上
    w.press(W)                                                      # 操控不受影響
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)
    w.shown, w.reporting = len(w.received), True
    assert wait_until(lambda: len(w.received) > n + 5, 1.0)


def test_window_closed(rig):
    rig.window.press(W)
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)
    rig.window.sock.shutdown(socket.SHUT_RDWR)
    assert_disarmed(rig)


def test_window_hangs(rig):
    """視窗沒有回應但連線沒斷（拔網路線也是這樣）：0.5 秒停下來，5 秒上鎖。期間照樣 20 Hz 發指令。"""
    w = rig.window
    w.press(W)
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)
    w.beating = False
    t0 = time.monotonic()
    assert wait_until(lambda: rig.last().surge == 0.0, 1.0)
    assert 0.3 < time.monotonic() - t0 < 0.8
    assert wait_until(lambda: not rig.armed, 6.0)
    assert 4.5 < time.monotonic() - t0 < 5.8
    times = [t for t, _ in rig.commands if t > t0]
    assert max(b - a for a, b in zip(times, times[1:])) < 0.3
    assert '沒收到視窗的按鍵狀態' in rig.output()


def test_late_keys(rig):
    """網路塞住：訊息一直有來，但都是舊的。不能照舊的按鍵出力，遲到的解鎖不算，上鎖算。"""
    w = rig.window
    w.press(W)
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)
    w.lag = 2.0
    assert wait_until(lambda: rig.last().surge == 0.0, 1.0)
    w.tap(SPACE)
    assert wait_until(lambda: not rig.armed, 3.0)
    arms = rig.count(AuvControl.ARM)
    w.tap(ENTER)
    time.sleep(2.5)
    assert {m.surge for t, m in rig.commands if t > time.monotonic() - 2.0} == {0.0}
    w.release(W)
    w.lag = 0.0                                 # 通了：現在按的才算
    time.sleep(0.5)
    assert rig.count(AuvControl.ARM) == arms and not rig.armed
    w.tap(ENTER)
    assert wait_until(lambda: rig.armed, 0.5)


def test_late_quit(rig):
    rig.window.lag = 2.0
    time.sleep(1.0)
    rig.window.tap(Q, ctrl=True)
    assert_disarmed(rig)


def test_keys_held_up_in_the_window(rig):
    """連線正常，但視窗自己晚了才收到按鍵（拖視窗邊框時）：解鎖不算，上鎖算，而且不影響按著的鍵。"""
    w = rig.window
    w.tap(SPACE, late=6.0)
    assert wait_until(lambda: not rig.armed, 0.5)
    w.tap(ENTER, late=1.0)
    time.sleep(0.5)
    assert not rig.armed and rig.count(AuvControl.ARM) == 1
    w.press(W, late=6.0)
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)


def test_slow_from_the_start():
    """一開始就慢的連線看不出延遲有多少，不能開始。"""
    window = Window(lag=1.0)
    out = subprocess.run([sys.executable, REMOTE], env=dict(os.environ, ORCA_WINDOW=window.address),
                         capture_output=True, text=True, timeout=10)
    assert out.returncode == 1 and '連線太慢' in out.stderr


def test_window_stops_reading(rig):
    """視窗不收畫面：指令照樣 20 Hz，按鍵照樣有用。"""
    w = rig.window
    w.reading = False
    t0 = time.monotonic()
    time.sleep(6.0)
    w.press(W)
    assert wait_until(lambda: rig.last().surge == 0.5, 0.3)
    times = [t for t, _ in rig.commands if t > t0]
    assert max(b - a for a, b in zip(times, times[1:])) < 0.3
    assert len(times) > 0.8 * 20 * 6


def test_every_key_is_mapped():
    """keyboard.py 用到的鍵，teleop_remote.py 都要認得。"""
    text = open(os.path.join(TELEOP, 'keyboard.py'), encoding='utf-8').read()
    # K_PLUS：美式鍵盤的 + 是 Shift 加 =，pygame 給的是 K_EQUALS
    used = set(re.findall(r'pygame\.(K_\w+)', text)) - {'K_PLUS'}
    mapped = teleop_remote.KEYS.values()
    assert {name for name in used if getattr(teleop_remote.pygame, name) not in mapped} == set()
