"""前視影像不能無聲無息地斷掉：cam_bridge 收到看不懂的訊息要重連；cam_relay 在網路卡住之後不能送出一大串舊影像。

- cam_bridge：跑真的節點（子行程），接一個假的 relay（TCP），經過真的 ROS。缺套件的環境跳過；
  設 ORCA_REQUIRE_ROS_TESTS=1 時缺套件就算失敗。用獨立的 ROS_DOMAIN_ID、只走本機。
- cam_relay：真的 Server，pyrealsense2 和相機是假的。緩衝區的行為是 Linux 的，在容器裡跑。

    cd src/orca_cam_bridge && python3 -m pytest test
"""
import json
import os
import socket
import struct
import subprocess
import sys
import threading
import time
import types

import pytest

try:
    import cv2
    import numpy as np
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from sensor_msgs.msg import CompressedImage, Image
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)

# 不用 pytest.importorskip，理由見 src/orca_mission/test/test_interrupt.py
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要在有 ROS、OpenCV 的容器裡跑：{MISSING}')

DOMAIN = 60 + os.getpid() % 40
PACKAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
RELAY_DIR = os.path.join(PACKAGE, '../../deploy/rpi-relay')
INFO = {'type': 'info', 'size': 0, 'width': 64, 'height': 48, 'fps': 15, 'fx': 60.0, 'fy': 60.0, 'ppx': 32.0, 'ppy': 24.0,
        'distortion_model': 'plumb_bob', 'coeffs': [0.0] * 5, 'device': 'fake', 'serial': '0', 'usb': '3.2'}


def wait_until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


# ---------- cam_bridge ----------

class FakeRelay:
    """假的 cam_relay：每個連線送 info，再以 30 Hz 送影像。第一個連線送完 5 幀之後送一則 bad。"""

    def __init__(self, bad):
        self.bad, self.connections, self.running = bad, 0, True
        image = np.random.default_rng(0).integers(0, 256, (48, 64, 3), np.uint8)
        self.jpeg = cv2.imencode('.jpg', image)[1].tobytes()
        self.server = socket.create_server(('127.0.0.1', 0))
        self.port = self.server.getsockname()[1]
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self):
        while self.running:
            try:
                conn, _ = self.server.accept()
            except OSError:         # close()
                return
            self.connections += 1
            try:
                with conn:
                    self.send(conn, dict(INFO, server_time=time.time()))
                    n = 0
                    while self.running:
                        if self.connections == 1 and n == 5:
                            self.send(conn, *self.bad)
                        now = time.time()
                        self.send(conn, {'type': 'color', 'seq': n, 'stamp': now, 'sent': now, 'size': len(self.jpeg)},
                                  self.jpeg)
                        n += 1
                        time.sleep(1 / 30)
            except OSError:         # 對方斷線
                pass

    def send(self, conn, header, payload=b''):
        h = json.dumps(header).encode()
        conn.sendall(struct.pack('>I', len(h)) + h + payload)

    def close(self):
        self.running = False
        self.server.shutdown(socket.SHUT_RDWR)
        self.server.close()
        self.thread.join(5.0)


@pytest.mark.parametrize('bad', [
    ({'type': 'color', 'seq': 5, 'sent': 0.0, 'size': 1}, b'x'),
    ({'type': 'color', 'seq': 5, 'stamp': 0.0, 'sent': 0.0, 'size': 0},),
], ids=['no_stamp', 'empty_payload'])
def test_reconnect_after_bad_message(monkeypatch, bad):
    """看不懂的訊息：重連，影像繼續。壓縮影像就是 relay 送來的 JPEG，一個 byte 都不差。"""
    monkeypatch.setenv('ROS_DOMAIN_ID', str(DOMAIN))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    relay = FakeRelay(bad)
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('viewer', context=context)
    images, jpegs = [], []      # 收到時是第幾個連線；JPEG 內容
    topic = '/camera/camera/color/image_raw'
    node.create_subscription(Image, topic, lambda m: images.append(relay.connections), 10)
    node.create_subscription(CompressedImage, f'{topic}/compressed', lambda m: jpegs.append(m.data.tobytes()), 10)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    bridge = subprocess.Popen(
        [sys.executable, '-m', 'orca_cam_bridge.cam_bridge', '--ros-args', '-p', 'host:=127.0.0.1',
         '-p', f'port:={relay.port}'], stdin=subprocess.DEVNULL,
        env={**os.environ, 'PYTHONPATH': os.pathsep.join([PACKAGE, os.environ.get('PYTHONPATH', '')])})
    try:
        assert wait_until(lambda: images.count(2) >= 10 and len(jpegs) >= 10, 15.0), (relay.connections, len(images))
        assert set(jpegs) == {relay.jpeg}
        assert bridge.poll() is None
    finally:
        bridge.kill()
        bridge.wait()
        relay.close()
        executor.shutdown()
        thread.join(5.0)
        node.destroy_node()
        rclpy.try_shutdown(context=context)


# ---------- cam_relay ----------

class FakeCamera:
    """50 Hz、每幀 45 KB。內容不重要，拍攝時間在 stamp。"""

    def __init__(self):
        self.cond = threading.Condition()
        self.frame, self.info, self.info_version, self.captured = None, None, -1, 0
        self.running = True
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        seq = 0
        while self.running:
            seq += 1
            with self.cond:
                self.frame = (seq, time.time(), b'x' * 45000)
                self.cond.notify_all()
            time.sleep(0.02)


def recv_exact(sock, n):
    data = b''
    while len(data) < n:
        part = sock.recv(n - len(data))
        assert part, '連線斷了'
        data += part
    return data


def read_stamp(sock):
    header = json.loads(recv_exact(sock, struct.unpack('>I', recv_exact(sock, 4))[0]))
    recv_exact(sock, header['size'])
    return header['stamp']


def test_relay_does_not_queue_old_frames(monkeypatch):
    """筆電端 2 秒沒收：恢復之後只能剩幾幀舊的，其餘直接丟掉。"""
    monkeypatch.setitem(sys.modules, 'pyrealsense2', types.ModuleType('pyrealsense2'))
    monkeypatch.syspath_prepend(RELAY_DIR)
    import cam_relay
    with socket.create_server(('127.0.0.1', 0)) as s:
        port = s.getsockname()[1]
    cam = FakeCamera()
    threading.Thread(target=cam_relay.Server(cam, port).serve, daemon=True).start()
    client = socket.socket()
    client.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)      # 只看送出端排了多少
    client.settimeout(5.0)
    try:
        assert wait_until(lambda: client.connect_ex(('127.0.0.1', port)) == 0, 5.0)
        for _ in range(5):
            read_stamp(client)
        time.sleep(2.0)
        resumed = time.time()
        old = 0
        while read_stamp(client) < resumed:
            old += 1
        assert old <= 10, f'{old} 幀舊影像'
    finally:
        cam.running = False
        client.close()
