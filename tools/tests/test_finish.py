"""鍵盤操控、水池測試收尾時說的「飛控已上鎖」要是真的。

用工具自己的節點和 finish() 對一個假的飛控，經過真的 ROS，所以要在 mission 容器裡跑（有 pytest、pygame）；
缺套件的環境整個檔案跳過。在 repo 根目錄（容器沒有網路，碰不到真的 fc_adapter）：

    docker run --rm --init --network none -v "$PWD:/repo:ro" -w /repo/tools orca-mission python3 -m pytest -p no:cacheprovider tests
"""
import os
import sys
import threading
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'teleop'), os.path.join(HERE, '..', 'pool_tests')]

try:
    import keyboard
    import rclpy
    import water_common
    from mavros_msgs.msg import State
    from orca_msgs.msg import AuvControl
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    MISSING = ''
except ImportError as e:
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
        self.pub = node.create_publisher(State, '/mavros/state', qos_profile_sensor_data)
        node.create_subscription(AuvControl, '/auv_control', self.on_cmd, 10)
        node.create_timer(0.02, self.on_timer)

    def on_cmd(self, m):
        self.commands.append((m.mode, m.arm_command))
        if m.arm_command == AuvControl.DISARM:
            self.armed = self.on_disarm == 'ignore'
            self.connected = self.on_disarm != 'lost'

    def on_timer(self):
        if time.monotonic() - self.state_t >= 1.0:
            self.send_state()

    def send_state(self):
        self.state_t = time.monotonic()
        self.pub.publish(State(connected=self.connected, armed=self.armed, mode='ALT_HOLD'))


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
