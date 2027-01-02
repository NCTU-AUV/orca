"""deploy/jetson/checks.py（持續檢查設備）：拔掉哪個就要說哪個，插回去要自己好。

對假的設備，經過真的 ROS。跑法、缺套件時的處理同 test_finish.py；在 repo 根目錄：

    docker run --rm --init --network none -v "$PWD:/repo:ro" -w /repo/tools orca-mission python3 -m pytest -p no:cacheprovider tests/test_checks.py
"""
import os
import shutil
import subprocess
import sys
import threading
import time

import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')

try:
    import orca_mission  # noqa: F401  checks.py 要用
    import rclpy
    from mavros_msgs.msg import ManualControl, State
    from orca_mission.perception import FILL_LABEL
    from orca_msgs.msg import AuvControl
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Imu
    from std_msgs.msg import Bool, Float64
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要在 mission 容器裡跑：{MISSING}')

DOMAIN = 100 + os.getpid() % 40         # test_finish.py 用 60～99
K = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]


class FakeBoat:
    """假的設備，每個都一直在發。off：拔掉的。
    mat：綠墊偵測（drum_cv.py --mat-only）的影像是幾秒前拍的；None 是沒在跑，平常沒有。"""

    def __init__(self, node):
        self.node, self.off, self.magnet, self.mat, self.count = node, set(), True, None, 0
        self.bucket = False         # 底部的桶子模型有在跑（沒看到桶子，發空的）
        pub, sensor = node.create_publisher, qos_profile_sensor_data
        self.state = pub(State, '/mavros/state', sensor)
        self.alt = pub(Float64, '/mavros/global_position/rel_alt', sensor)
        self.imu = pub(Imu, '/mavros/imu/data', sensor)
        self.manual = pub(ManualControl, '/mavros/manual_control/send', 10)
        self.front = pub(CameraInfo, '/camera/camera/color/camera_info', sensor)
        self.bottom = pub(CameraInfo, '/bottom_camera/camera_info', sensor)
        self.detections = pub(Detection2DArray, '/detections', 10)
        self.mat_detections = pub(Detection2DArray, '/detections/mat', 10)
        self.bucket_detections = pub(Detection2DArray, '/detections/bucket', 10)
        self.kill = pub(Bool, '/kill_switch', 10)
        self.dropper = pub(Bool, '/ball_dropper/holding',
                           QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.dropper.publish(Bool(data=True))       # 跟真的一樣，狀態改變才發
        node.create_timer(0.1, self.on_timer)

    def on_timer(self):
        self.count += 1
        if 'fc' not in self.off:
            if self.count % 10 == 0:
                self.state.publish(State(connected=True))
            self.alt.publish(Float64())
            self.imu.publish(Imu())
            self.manual.publish(ManualControl())
        if 'front' not in self.off:
            self.front.publish(CameraInfo(width=640, height=480, k=K))
        if 'bottom' not in self.off:
            self.bottom.publish(CameraInfo(width=640, height=480))      # 還沒校正，用標稱視角
        if 'detector' not in self.off:
            self.detections.publish(Detection2DArray())
        if self.bucket:
            empty = Detection2DArray()
            empty.header.frame_id = 'bottom_camera_optical_frame'
            empty.header.stamp = self.node.get_clock().now().to_msg()
            self.bucket_detections.publish(empty)
        if self.mat is not None:
            self.mat_detections.publish(self.blue_fill())
        if 'kill' not in self.off:
            self.kill.publish(Bool(data=not self.magnet))

    def blue_fill(self):
        """底部畫面中央的藍色比例。還沒到 drum 上方，所以是 0。"""
        box = Detection2D()
        box.bbox.center.position.x, box.bbox.center.position.y = 320.0, 240.0
        box.bbox.size_x = box.bbox.size_y = 200.0
        box.results.append(ObjectHypothesisWithPose())
        box.results[0].hypothesis.class_id = FILL_LABEL
        msg = Detection2DArray(detections=[box])
        msg.header.frame_id = 'bottom_camera_optical_frame'
        msg.header.stamp = (self.node.get_clock().now() - Duration(seconds=self.mat)).to_msg()
        return msg


class Checks:
    def __init__(self, folder):
        self.path = str(folder / 'checks.py')
        shutil.copy(os.path.join(ROOT, 'deploy', 'jetson', 'checks.py'), self.path)
        self.env = {**os.environ, 'ROS_DOMAIN_ID': str(DOMAIN), 'ROS_LOCALHOST_ONLY': '1', 'ORCA_KILL_SWITCH': '1',
                    'ORCA_CHECKS_SOCKET': str(folder / 'sock'),
                    'ORCA_TREES_DIR': os.path.join(ROOT, 'src', 'orca_mission', 'trees'),
                    'ORCA_MISSION_CONFIG_DIR': os.path.join(ROOT, 'src', 'orca_mission', 'config')}
        self.log = open(folder / 'log', 'w+')
        self.proc = subprocess.Popen([sys.executable, self.path, 'serve'], env=self.env,
                                     stdout=self.log, stderr=subprocess.STDOUT)

    def __call__(self, *args):
        """→ (結束碼, 輸出)"""
        r = subprocess.run([sys.executable, self.path, *args], env=self.env, text=True, timeout=60,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        return r.returncode, r.stdout

    def until(self, want, *args, limit=10.0):
        """一直問，直到輸出是 want（函式）要的。回傳最後一次的 (結束碼, 輸出)"""
        deadline = time.monotonic() + limit
        while True:
            code, out = self(*args)
            if want(out) or time.monotonic() > deadline:
                assert want(out), out
                return code, out
            time.sleep(0.1)


@pytest.fixture(scope='module')
def world(tmp_path_factory):
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=DOMAIN)
    node = rclpy.create_node('fake_boat', context=context)
    boat = FakeBoat(node)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin)
    thread.start()
    checks = Checks(tmp_path_factory.mktemp('checks'))
    yield boat, checks
    checks.proc.terminate()
    stopped = checks.proc.wait(timeout=10)
    rclpy.shutdown(context=context)
    thread.join()
    assert stopped in (0, -15)


@pytest.fixture
def boat(world):
    boat, checks = world
    checks.until(lambda out: out == '', 'show', limit=30)
    yield boat, checks
    boat.off.clear()
    boat.magnet, boat.mat, boat.bucket = True, None, False


def test_all_good(boat):
    _, checks = boat
    code, out = checks('wait')
    assert code == 0 and '設備就緒：飛控、kill switch、前相機、偵測' in out and '注意' not in out
    for tree in 'gate_pass', 'drop_ball', 'qual_video', 'flare_hit':
        assert checks('task', tree) == (0, ''), tree
    assert '船頭正對門' in checks('checklist', 'gate_pass')[1]


@pytest.mark.parametrize('off, name, needed', [
    ('fc', '飛控', '飛控沒連線'), ('front', '前相機', '相機 front'),
    ('detector', '偵測', '/detections'), ('kill', 'kill switch', '/kill_switch')])
def test_unplugged_then_back(boat, off, name, needed):
    """收到過、後來斷線的也要發現。"""
    fake, checks = boat
    fake.off.add(off)
    checks.until(lambda out: name in out, 'show')
    code, out = checks('task', 'gate_pass')
    assert code == 1 and needed in out
    assert checks('ok', name)[0] == 1
    fake.off.clear()
    checks.until(lambda out: out == '', 'show')
    assert checks('task', 'gate_pass') == (0, '')


def test_magnet_off(boat):
    """磁鐵沒放上：設備是好的，但是任務不能開始。"""
    fake, checks = boat
    fake.magnet = False
    code, out = checks.until(lambda out: out, 'task', 'gate_pass')
    assert code == 1 and '磁鐵沒放上' in out
    assert checks('show')[1] == ''


def test_optional_device(boat):
    """底部相機沒接：提醒，照樣能過門，不能投球。"""
    fake, checks = boat
    fake.off.add('bottom')
    checks.until(lambda out: '底部相機' in out, 'show')
    code, out = checks('wait')
    assert code == 0 and '注意，底部相機：沒有畫面' in out
    assert checks('task', 'gate_pass')[0] == 0
    code, out = checks('task', 'drop_ball')
    assert code == 1 and '相機 bottom' in out


def test_color_check(boat):
    """投球開了顏色確認：綠墊偵測沒在跑就不能開始，開了就可以，停掉又不行。"""
    fake, checks = boat
    command = 'task', 'drop_ball', '-p', 'fill_min=0.8'
    code, out = checks(*command)
    assert code == 1 and '收不到底部的藍色比例' in out
    fake.mat = 0.1
    assert checks.until(lambda out: out == '', *command) == (0, '')
    fake.mat = None
    checks.until(lambda out: '收不到底部的藍色比例' in out, *command)
    fake.mat = 30.0             # 相機的時鐘慢了：任務不收，這裡也不能說好了
    time.sleep(0.5)
    code, out = checks(*command)
    assert code == 1 and '收不到底部的藍色比例' in out
    assert checks('task', 'drop_ball') == (0, '')


def test_bucket_detector(boat):
    """drop_ball_bucket：底部的桶子模型沒在跑就不能開始；有在跑、還沒看到桶子就可以。"""
    fake, checks = boat
    code, out = checks('task', 'drop_ball_bucket')
    assert code == 1 and '收不到底部的桶子模型' in out
    fake.bucket = True
    assert checks.until(lambda out: out == '', 'task', 'drop_ball_bucket') == (0, '')
    assert checks('task', 'drop_ball') == (0, '')


def test_no_camera(boat):
    """up.sh --no-camera：相機、偵測都沒有也算就緒，飛控還是要好。"""
    fake, checks = boat
    fake.off.update(('front', 'bottom', 'detector'))
    checks.until(lambda out: '前相機' in out and '偵測' in out and '底部相機' in out, 'show')
    code, out = checks('wait', '--no-camera')
    assert code == 0 and '設備就緒：飛控、kill switch' in out and '相機' not in out and '偵測' not in out


def test_other_controller(boat):
    fake, checks = boat
    pub = fake.node.create_publisher(AuvControl, '/auv_control', 10)
    code, out = checks.until(lambda out: out, 'task', 'gate_pass')
    assert code == 1 and '還有別的程式在送 /auv_control' in out
    fake.node.destroy_publisher(pub)
    checks.until(lambda out: out == '', 'task', 'gate_pass')


def test_bad_arguments(boat):
    _, checks = boat
    code, out = checks('checklist', 'gate_pass', '-p', 'nope=1')
    assert code == 2 and 'nope' in out
    assert checks('task', 'no_such_tree')[0] == 2
    assert checks('task', 'gate_pass', '-p', 'depth=0.5')[0] == 0        # 上面的錯誤不影響它繼續跑


def test_reload_when_code_changed(boat):
    """update.sh 換了程式：下一次問的時候自己重新載入，照樣有答案。"""
    _, checks = boat
    with open(checks.path, 'a') as f:
        f.write('\n# 新版\n')
    assert '船頭正對門' in checks('checklist', 'gate_pass')[1]
    checks.log.seek(0)
    assert '程式改過了，重新載入' in checks.log.read()
    checks.until(lambda out: out == '', 'show', limit=30)
    assert checks.proc.poll() is None
