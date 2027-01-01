"""中斷（Ctrl-C、Ctrl-Z、Ctrl-\\、終端機關掉、SIGTERM）、程式出錯、飛控自己上鎖時，mission 一定要送出 MANUAL＋DISARM；
stdout 或 CSV 寫不出去、別的程式也在送 /auv_control 時該怎樣，還有 /session/marker 的標記，也在這裡測。

跑真的 mission（子行程，mission_child.py）對一個假的飛控＋adapter，經過真的 ROS，所以要在 mission 容器裡跑；
缺套件的環境整個檔案跳過，但 ORCA_REQUIRE_ROS_TESTS=1（CI 有設）時缺套件就是錯誤：上鎖的路徑只有這裡在測，
不能沒跑到還顯示通過。用獨立的 ROS_DOMAIN_ID、只走本機：這些測試會送解鎖，不能碰到真的 fc_adapter。
"""
import fcntl
import json
import os
import signal
import subprocess
import sys
import termios
import threading
import time

import pytest

try:
    from orca_session.session import MARKER_QOS, MARKER_TOPIC
    import py_trees_ros  # noqa: F401
    import rclpy
    from mavros_msgs.msg import ManualControl, State
    from orca_msgs.msg import AuvControl
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Imu
    from std_msgs.msg import Bool, Float64, String
    from std_srvs.srv import Trigger
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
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
    - {type: WaitReady, name: 等就緒, cameras: [bottom], timeout: 20}
    - {type: Confirm, name: 檢查清單, checklist: [測試]}
    - {type: Zero, name: 歸零}
    - {type: Arm, name: 解鎖, depth: 0.5}
    - {type: Hold, name: 停住, seconds: SECONDS}
"""


class FakeVehicle:
    """假的飛控＋adapter：照 /auv_control 切模式、解鎖、上鎖。深度解鎖時是目標深度，上鎖後浮上來
    （floats=False：留在水下）。

    state_period：/mavros/state 隔多久發一次。真的 mavros 收到飛控心跳才發，是 1 Hz；剛解鎖時一定是剛發過，
    也就是狀態最舊的情形。on_disarm：收到 DISARM 時怎樣，'ok' 上鎖、'ignore' 沒有上鎖、'lost' 跟飛控斷線。
    底部相機跟 Jetson 上一樣還沒校正，camera_info 全是 0。telemetry=False：不發深度、姿態。
    kill：/kill_switch 發的值（None 不發）。status：最後一筆 /mission/status。"""

    def __init__(self):
        self.armed, self.mode, self.depth, self.floats = False, 'MANUAL', 0.0, True
        self.connected, self.on_disarm = True, 'ok'
        self.state_period, self.state_t = 0.0, 0.0
        self.telemetry, self.kill = True, None
        self.arm_events, self.status = [], {}
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=DOMAIN)
        self.node = n = rclpy.create_node('fake_vehicle', context=self.context)
        self.state_pub = n.create_publisher(State, '/mavros/state', qos_profile_sensor_data)
        self.alt_pub = n.create_publisher(Float64, '/mavros/global_position/rel_alt', qos_profile_sensor_data)
        self.imu_pub = n.create_publisher(Imu, '/mavros/imu/data', qos_profile_sensor_data)
        self.stick_pub = n.create_publisher(ManualControl, '/mavros/manual_control/send', 10)
        self.kill_pub = n.create_publisher(Bool, '/kill_switch', 10)
        self.camera_pub = n.create_publisher(CameraInfo, '/bottom_camera/camera_info', qos_profile_sensor_data)
        n.create_subscription(AuvControl, '/auv_control', self.on_cmd, 10)
        n.create_subscription(String, '/mission/status', lambda m: setattr(self, 'status', json.loads(m.data)), 10)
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
        if self.telemetry:
            self.alt_pub.publish(Float64(data=-self.depth))
            imu = Imu()
            imu.orientation.w = 1.0
            self.imu_pub.publish(imu)
        if self.kill is not None:
            self.kill_pub.publish(Bool(data=self.kill))
        self.camera_pub.publish(CameraInfo())
        self.stick_pub.publish(ManualControl(z=500.0))

    def close(self):
        self.executor.shutdown()
        self.thread.join(5.0)
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)


class Mission:
    """子行程裡的 mission。tty=True：接在終端機上（檢查清單等 Enter、Ctrl-C 是打字元進去）。
    nohup=True：像 nohup 那樣啟動（不理 SIGHUP）。args：另外給 mission 的參數。"""

    def __init__(self, folder, action='none', seconds=60, tty=False, nohup=False, args=()):
        self.trigger = folder / 'trigger'
        tree = folder / 'interrupt_test.yaml'
        tree.write_text(TREE.replace('SECONDS', str(seconds)), encoding='utf-8')
        cmd = [sys.executable, '-u', CHILD, action, str(self.trigger), str(tree), '--log-dir', str(folder), *args]
        self.text, self.master, self.hung_up = '', None, False
        if tty:
            self.master, slave = os.openpty()
            self.proc = subprocess.Popen(cmd, stdin=slave, stdout=slave, stderr=slave, start_new_session=True,
                                         preexec_fn=lambda: fcntl.ioctl(0, termios.TIOCSCTTY, 0))
            os.close(slave)
            self.fd = self.master
        else:
            self.proc = subprocess.Popen(cmd + ['--no-checklist'], stdin=subprocess.DEVNULL,
                                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         preexec_fn=(lambda: signal.signal(signal.SIGHUP, signal.SIG_IGN))
                                         if nohup else None)
            self.fd = self.proc.stdout.fileno()
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        data = b''
        while not self.hung_up:
            try:
                chunk = os.read(self.fd, 4096)
            except OSError:         # 終端機的另一端關了
                return
            if not chunk:
                return
            data += chunk
            self.text = data.decode('utf-8', 'ignore')

    def hang_up(self):
        """讀輸出的這一端不見了：mission 之後寫 stdout、stderr 都會失敗；終端機的話還會收到 SIGHUP。"""
        self.hung_up = True
        self.thread.join(5.0)       # mission 每 0.5 秒印一行，讀到下一行就停
        assert not self.thread.is_alive()
        if self.master is not None:
            os.close(self.master)
            self.master = None
        else:
            self.proc.stdout.close()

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
        elif self.proc.stdout is not None:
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


def listen_markers(vehicle, n=2):
    """像 recorder、marker_log 那樣訂閱標記。回傳 n 個列表，各是一個訂閱者收到的內容。"""
    got = [[] for _ in range(n)]
    for lines in got:
        vehicle.node.create_subscription(String, MARKER_TOPIC, lambda m, lines=lines: lines.append(m.data), MARKER_QOS)
    return got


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
    assert m.text.count('相機 bottom 沒校正') == 1 and '標稱視角 120°' in m.text, m.text


def test_marks_every_step(vehicle, start):
    """標記：開始、每換一個步驟一筆、結束，都有 run 的名稱（slice.sh --match 靠它找整次任務）。"""
    got = listen_markers(vehicle)
    m = start(seconds=1, args=['--run-name', 'run1'])
    assert m.finish(40.0) == 0, m.text
    for lines in got:
        assert lines[0].startswith('mission: run1 開始（') and lines[-1].startswith('mission: run1 結束：完成'), lines
        steps = [x.partition(' → ')[2] for x in lines[1:-1]]
        assert all(x.startswith('mission: run1 → ') for x in lines[1:-1]), lines
        assert steps == ['等就緒', '歸零', '解鎖', '停住'], lines       # 檢查清單沒等人就過了，不算一個步驟


def test_start_marker_waits_for_slow_recorder(vehicle, start, tmp_path, monkeypatch):
    """真船（有場次）：recorder、marker_log 過了 2 秒才接上，開始的標記還是兩邊都收得到。
    2026-12-30 在 Jetson 上只等 1 秒，兩邊都漏掉。"""
    (tmp_path / 'current').write_text('20261230_195536\n')
    monkeypatch.setenv('ORCA_SESSIONS_DIR', str(tmp_path))
    m = start(args=['--run-name', 'run1'])
    m.wait_for('記錄到 ')
    time.sleep(2.0)
    got = listen_markers(vehicle)
    dive(vehicle, m)
    for lines in got:
        assert lines and lines[0].startswith('mission: run1 開始（'), (lines, m.text)
    m.proc.send_signal(signal.SIGINT)
    assert m.finish() == 1, m.text
    check_disarmed(vehicle, m)


@pytest.mark.parametrize('sig, why', [('SIGINT', 'Ctrl-C'), ('SIGTSTP', 'Ctrl-C'), ('SIGTERM', 'SIGTERM'),
                                      ('SIGHUP', 'Ctrl-C'), ('SIGQUIT', 'Ctrl-C')])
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


def test_nohup_ignores_hangup(vehicle, start):
    """nohup 啟動的：終端機關了照樣跑完。"""
    m = start(seconds=1, nohup=True)
    m.wait_for('--- Hold 開始')
    m.proc.send_signal(signal.SIGHUP)
    assert m.finish() == 0, m.text
    check_disarmed(vehicle, m)


def test_dead_stdout_does_not_stop_disarm(vehicle, start):
    """終端機關了（或接的 tee、head 結束了）：任務照跑，之後中斷照樣上鎖。print 在收尾途中丟例外的話，
    mission 會沒送 DISARM 就結束。"""
    m = start()
    dive(vehicle, m)
    m.hang_up()
    assert not wait_until(lambda: m.proc.poll() is not None, 1.5)       # 這段時間至少印過兩行
    assert vehicle.armed
    m.proc.send_signal(signal.SIGTERM)
    m.finish()
    assert vehicle.arm_events == ['ARM', 'DISARM'] and vehicle.mode == 'MANUAL' and not vehicle.armed


def test_terminal_closed(vehicle, start):
    """任務中把終端機視窗關掉、ssh 斷線：收到 SIGHUP，同時 stdout、stderr 都寫不出去，照樣上鎖。"""
    m = start(tty=True)
    m.wait_for('>>> 都確認了按 Enter')
    os.write(m.master, b'\n')
    dive(vehicle, m)
    m.hang_up()
    assert m.finish() == 1
    assert vehicle.arm_events == ['ARM', 'DISARM'] and vehicle.mode == 'MANUAL' and not vehicle.armed


def test_full_disk_does_not_stop_mission(vehicle, start, tmp_path):
    """CSV 寫不進去（磁碟滿了）：說一次，任務照跑，收尾照常等上浮。"""
    (tmp_path / 'full.csv').symlink_to('/dev/full')
    m = start(args=['--run-name', 'full'])
    dive(vehicle, m)
    m.wait_for('CSV 寫不進去')          # 約 4 秒後 8 KB 的緩衝滿了才真的寫
    assert not wait_until(lambda: m.proc.poll() is not None, 0.5) and vehicle.armed, m.text
    m.proc.send_signal(signal.SIGINT)
    assert m.finish() == 1, m.text
    check_disarmed(vehicle, m)
    assert '已浮上水面' in m.text and 'Traceback' not in m.text and m.text.count('CSV 寫不進去') == 1, m.text


def test_waits_for_telemetry_and_sole_control(vehicle, start):
    """收不到深度、航向，或還有別的程式（遙控、水池測試）在送 /auv_control：說出原因、不解鎖，都好了才開始。"""
    vehicle.telemetry = False
    other = vehicle.node.create_publisher(AuvControl, '/auv_control', 10)
    m = start()
    missing = lambda: vehicle.status.get('feedback', '')    # noqa: E731
    assert wait_until(lambda: '收不到深度或航向' in missing() and '還有別的程式在送 /auv_control' in missing(), 20.0), \
        (missing(), m.text)
    vehicle.telemetry = True
    assert wait_until(lambda: '收不到深度或航向' not in missing(), 5.0) and '還有別的程式' in missing(), missing()
    assert vehicle.arm_events == [], m.text
    vehicle.node.destroy_publisher(other)
    dive(vehicle, m)
    m.proc.send_signal(signal.SIGTERM)
    assert m.finish() == 1, m.text
    check_disarmed(vehicle, m)


def test_vehicle_disarmed_midway(vehicle, start):
    """飛控在流程中自己上鎖（failsafe）：整個任務結束，不會再解鎖、也不會繼續送指令。"""
    m = start()
    dive(vehicle, m)
    vehicle.armed = False
    assert m.finish(10.0) == 1, m.text
    assert '飛控在流程中上鎖了' in m.text, m.text
    check_disarmed(vehicle, m)


def test_kill_switch_midway(vehicle, start, monkeypatch):
    """磁鐵移開：/kill_switch 變 True，飛控接著被 kill_switch 節點上鎖。"""
    monkeypatch.setenv('ORCA_KILL_SWITCH', '1')
    vehicle.kill = False
    m = start()
    dive(vehicle, m)
    vehicle.kill = True
    time.sleep(0.3)                     # 讓 mission 先收到 kill，再收到上鎖
    vehicle.armed = False
    assert m.finish(10.0) == 1, m.text
    assert 'kill switch 觸發' in m.text, m.text
    check_disarmed(vehicle, m)


def test_second_ctrl_c_skips_surfacing(vehicle, start):
    vehicle.floats = False
    m = start()
    dive(vehicle, m)
    m.proc.send_signal(signal.SIGINT)
    m.wait_for('等船浮上水面')
    # 等的時候 /mission/status 也要跟著更新，不能停在上鎖之前（那時決定要不要靠近船就是看它）
    assert wait_until(lambda: vehicle.status['runner'] == 'FINISH' and not vehicle.status['armed']
                      and vehicle.status['fc_mode'] == 'MANUAL', 3.0), vehicle.status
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


def test_broken_yaml_param_is_reported(vehicle, capsys):
    """-p 的值不是合法的 YAML：說載入失敗，不是一串 traceback。"""
    from orca_mission.node import main
    assert main(['gate_pass', '-p', 'depth=[1']) == 2
    assert '載入失敗' in capsys.readouterr().err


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
