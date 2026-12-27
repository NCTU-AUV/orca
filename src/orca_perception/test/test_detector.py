"""偵測節點：真的節點、真的 topic，模型換成假的（每台相機的影像亮度不同，框的位置跟著亮度變）。

要有 ROS（rclpy、sensor_msgs、vision_msgs），缺的環境整個檔案跳過；CI 設 ORCA_REQUIRE_ROS_TESTS=1，缺套件就算失敗。
用獨立的 ROS_DOMAIN_ID：這些測試會往相機的 topic 發假影像，不能碰到船上在跑的系統。
"""
import json
import os
import sys
import time

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import String
    from vision_msgs.msg import Detection2DArray

    from orca_perception import detector as module
    from orca_perception.rfdetr_trt import Detections
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)

# 不用 pytest.importorskip，理由見 src/orca_mission/test/test_interrupt.py
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要有 ROS：{MISSING}')

DOMAIN = 60 + os.getpid() % 40
CAMERAS = {'front': ('/camera/camera/color/image_raw', '/detections/image', 40),
           'bottom': ('/bottom_camera/image_raw', '/detections/bottom_image', 200)}


class FakeModel:
    """框的 x1 是影像的亮度：哪一台相機的影像弄混了，框就不對。"""
    class_names = ['a', 'b']
    stages = (0.001, 0.020, 0.0005)

    def predict(self, rgb, threshold):
        assert rgb.flags['C_CONTIGUOUS'] and rgb.dtype == np.uint8 and rgb.shape == (48, 64, 3)
        self.seen = rgb[0, 0].tolist()
        v = float(rgb[0, 0, 0])
        return Detections(np.array([[v, 10, v + 20, 30]], np.float32), np.array([1]), np.array([0.75], np.float32))


@pytest.fixture
def ros(monkeypatch):
    model = FakeModel()
    monkeypatch.setattr(module, 'load_model', lambda weights: model)
    rclpy.init(domain_id=DOMAIN)
    node, peer = module.Detector(), rclpy.create_node('peer')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)

    def until(condition, seconds=10.0):
        end = time.monotonic() + seconds
        while not condition() and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)
        return condition()

    yield node, peer, model, until
    node.annotator.close()
    node.destroy_node()
    peer.destroy_node()
    rclpy.shutdown()


def image(node, camera, value, encoding='rgb8', step=None):
    m = Image()
    m.header.frame_id, m.header.stamp = camera, node.get_clock().now().to_msg()
    m.height, m.width, m.encoding, m.step = 48, 64, encoding, step or 64 * 3
    m.data = bytes([value]) * (m.step * m.height)
    return m


def test_two_cameras(ros):
    """兩台相機共用一個 /detections，header 跟影像一樣；畫框的 JPEG 各發各的，header 也一樣。"""
    node, peer, _, until = ros
    got, jpegs, pubs = {}, {}, {}
    peer.create_subscription(Detection2DArray, '/detections', lambda m: got.update({m.header.frame_id: m}), 10)
    for name, (topic, annotated, _) in CAMERAS.items():
        pubs[name] = peer.create_publisher(Image, topic, 1)
        peer.create_subscription(CompressedImage, annotated + '/compressed',
                                 lambda m, name=name: jpegs.update({name: m}), 1)
    assert until(lambda: all(p.get_subscription_count() for p in pubs.values())
                 and all(node.count_subscribers(a + '/compressed') for _, a, _ in CAMERAS.values())
                 and node.pub_det.get_subscription_count())
    sent = {name: image(peer, name, value) for name, (_, _, value) in CAMERAS.items()}
    for name, m in sent.items():
        pubs[name].publish(m)
    assert until(lambda: len(got) == len(jpegs) == 2)
    for name, (_, _, value) in CAMERAS.items():
        assert got[name].header == jpegs[name].header == sent[name].header
        d, = got[name].detections
        assert (d.bbox.center.position.x, d.bbox.center.position.y) == (value + 10, 20)
        assert (d.bbox.size_x, d.bbox.size_y) == (20, 20)
        assert (d.results[0].hypothesis.class_id, d.results[0].hypothesis.score) == ('b', 0.75)
        bgr = cv2.imdecode(np.frombuffer(jpegs[name].data, np.uint8), cv2.IMREAD_COLOR)
        assert bgr.shape == (48, 64, 3) and abs(int(bgr[45, 2].mean()) - value) < 12      # 沒畫到的角落是原圖
        assert '1' in node.stats[name].line(1.0) and node.stats[name].n == 1


def low_and_high(rgb, threshold):
    """一根桿子兩個框：分數 0.75 和 0.2，跟真的模型一樣只給超過門檻的。"""
    score = np.array([0.75, 0.2], np.float32)
    keep = score > threshold
    return Detections(np.array([[20, 5, 30, 45]] * 2, np.float32)[keep], np.array([1, 0])[keep], score[keep])


def test_raw_has_low_scores_and_colours(ros):
    """/detections/raw 多了分數低的框和顏色；/detections 還是只有超過 threshold 的。底部相機沒有 raw。"""
    node, peer, model, until = ros
    model.predict, node.names = low_and_high, ['red_flare', 'gate']
    plain, raw = [], []
    peer.create_subscription(Detection2DArray, '/detections', plain.append, 10)
    peer.create_subscription(String, '/detections/raw', raw.append, 10)
    pub = peer.create_publisher(Image, CAMERAS['front'][0], 1)
    assert until(lambda: pub.get_subscription_count() and node.pub_det.get_subscription_count()
                 and node.pub_raw.get_subscription_count())
    sent = image(peer, 'front', 128)
    sent.data = bytes([200, 100, 50]) * (64 * 48)                          # 三個數字不同：R、B 弄反了看得出來
    pub.publish(sent)
    assert until(lambda: plain and raw)
    node.on_image(image(node, 'bottom', 200), (node.pub_det, node.pub_det))
    assert until(lambda: len(plain) == 2) and not until(lambda: len(raw) > 1, 0.3)
    assert [d.results[0].hypothesis.class_id for d in plain[0].detections] == ['gate']
    rec = json.loads(raw[0].data)
    assert rec['frame_id'] == 'front'
    assert rec['stamp'] == pytest.approx(sent.header.stamp.sec + sent.header.stamp.nanosec / 1e9, abs=1e-5)
    gate, pole = rec['boxes']
    assert gate == ['gate', 0.75, 25.0, 25.0, 10.0, 40.0, None]             # 門不量顏色
    assert pole[:6] == ['red_flare', 0.2, 25.0, 25.0, 10.0, 40.0]
    assert pole[6] == pytest.approx([(v / 255) ** 2.2 for v in (200, 100, 50)], abs=1e-3)


def test_colour_error_does_not_stop_detection(ros):
    """量顏色壞掉，偵測照發。"""
    node, peer, _, until = ros
    tried, got = [], []

    def raw_record(*args):
        tried.append(1)
        raise RuntimeError('boom')

    node.raw_record = raw_record
    peer.create_subscription(Detection2DArray, '/detections', got.append, 10)
    peer.create_subscription(String, '/detections/raw', lambda m: None, 10)
    pub = peer.create_publisher(Image, CAMERAS['front'][0], 1)
    assert until(lambda: pub.get_subscription_count() and node.pub_det.get_subscription_count()
                 and node.pub_raw.get_subscription_count())
    for n in (1, 2):
        pub.publish(image(peer, 'front', 40))
        assert until(lambda: len(got) == n and len(tried) == n)


def test_annotation_error_does_not_stop_detection(ros):
    """畫框壞掉（這裡讓它一定出錯），偵測照發，下一張照樣試著畫。"""
    node, peer, _, until = ros
    drawn = []

    def draw(rgb, det):
        drawn.append(1)
        raise RuntimeError('boom')

    node.draw = draw
    got = []
    peer.create_subscription(Detection2DArray, '/detections', got.append, 10)
    peer.create_subscription(CompressedImage, '/detections/image/compressed', lambda m: None, 1)
    pub = peer.create_publisher(Image, CAMERAS['front'][0], 1)
    assert until(lambda: pub.get_subscription_count() and node.pub_det.get_subscription_count()
                 and node.count_subscribers('/detections/image/compressed'))
    for n in (1, 2):
        pub.publish(image(peer, 'front', 40))
        assert until(lambda: len(got) == n and len(drawn) == n)


def test_bgr_and_padded_rows(ros):
    """bgr8 要換成 RGB 才給模型；每列後面有補白的影像要去掉補白。沒人看畫框的影像就不畫。"""
    node, _, model, _ = ros
    jobs = []
    node.annotator.put = lambda *job: jobs.append(job)
    m = image(node, 'front', 0, 'bgr8', step=64 * 3 + 8)
    m.data = (bytes([10, 20, 30]) * 64 + bytes(8)) * 48
    node.on_image(m, (node.pub_det, node.pub_det))
    assert model.seen == [30, 20, 10] and not jobs


def test_annotator_keeps_only_the_newest_per_camera():
    done, block = [], module.threading.Event()

    def work(name, n):
        block.wait(5)
        done.append((name, n))

    a = module.Annotator(work, pytest.fail)
    a.put('front', 'front', 0)
    while a.jobs:                           # 第一張被拿去做、卡在 block
        time.sleep(0.001)
    for n in range(1, 5):
        a.put('front', 'front', n)
        a.put('bottom', 'bottom', n)
    block.set()
    end = time.monotonic() + 5
    while len(done) < 3 and time.monotonic() < end:
        time.sleep(0.001)
    a.close()
    assert done[0] == ('front', 0) and sorted(done[1:]) == [('bottom', 4), ('front', 4)]
    assert not a.thread.is_alive()
