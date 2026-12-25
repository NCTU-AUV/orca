#!/usr/bin/env python3
"""Mac 的 object_detector 容器：偵測節點就是 orca_perception/detector.py，只把模型換成 macOS 上的推論服務。

節點的 topic、參數、畫框、佇列行為全部是原本的程式；detector.py 改了，這裡直接跟著變。
推論服務是 host/infer_server.py（Mac 的 GPU），協定見它的檔頭。
"""
import json
import os
import socket
import struct
import time
from types import SimpleNamespace

import numpy as np
from orca_perception import detector

ADDR = ('host.docker.internal', int(os.environ.get('ORCA_MAC_INFER_PORT', '5791')))


class RemoteModel:
    """介面同 detector.TorchModel：predict(rgb, threshold)、class_names。斷線會自己重連。"""

    def __init__(self, _weights=None):
        self.connect()

    def connect(self):
        waiting = False
        while True:
            try:
                self.sock = socket.create_connection(ADDR, 5)
                self.sock.settimeout(30)
                self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.file = self.sock.makefile('rb')
                self.class_names = self.read()['class_names']
                return
            except OSError as e:
                if not waiting:
                    print(f'等 macOS 上的推論服務（{e}）', flush=True)
                    waiting = True
                time.sleep(1)

    def read(self):
        head = self.file.read(4)
        data = self.file.read(struct.unpack('>I', head)[0]) if len(head) == 4 else b''
        if not data:
            raise ConnectionError('推論服務斷線')
        return json.loads(data)

    def predict(self, rgb, threshold):
        h, w = rgb.shape[:2]
        while True:
            try:
                self.sock.sendall(struct.pack('>IIf', h, w, threshold) + rgb.tobytes())
                r = self.read()
                break
            except OSError as e:
                print(f'{e}，重連', flush=True)
                self.connect()
        return SimpleNamespace(xyxy=np.array(r['xyxy'], np.float32).reshape(-1, 4),
                               class_id=np.array(r['class_id'], int),
                               confidence=np.array(r['confidence'], np.float32))


detector.load_model = RemoteModel

if __name__ == '__main__':
    detector.main()
