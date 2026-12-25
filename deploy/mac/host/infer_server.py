#!/usr/bin/env python3
"""RF-DETR 推論服務（macOS，Mac 的 GPU）：偵測節點跑在容器裡，推論送到這裡算。

    infer_server.py <權重.pth>

模型、版本、前後處理都跟 orca_perception 的 TorchModel（Linux 筆電）一樣，用 rfdetr 的 predict()，差別是裝置（mps）
和半精度（fp16，Jetson 的 TensorRT engine 也是）。fp16 約快一倍；跟 fp32、CPU 比，類別相同、框差 0.04 px 以內、
分數差 0.002 以內（2026-12-25，模擬的前視、底部畫面）。rfdetr 的 model.inference(dtype=float16) 沒有比較快，
框卻差到 0.3 px，不用。
TCP 127.0.0.1:5791。連上先送 class_names；之後一問一答：
    問  >IIf 高、寬、threshold，接著 高*寬*3 bytes 的 RGB
    答  >I 長度，接著 JSON {"xyxy": [[x1, y1, x2, y2], ...], "class_id": [...], "confidence": [...]}
由 supervisor.py 啟動。權重檔換過的話，偵測節點下次連上來時結束，supervisor 會重開、載入新的。
"""
import json
import os
import socket
import struct
import sys
import threading

import numpy as np
import torch
from PIL import Image
from rfdetr import RFDETRLarge

PORT = int(os.environ.get('ORCA_MAC_INFER_PORT', '5791'))
DEVICE = os.environ.get('ORCA_MAC_DEVICE', 'mps')       # cpu：對照結果用
HALF = DEVICE == 'mps' and os.environ.get('ORCA_MAC_FP32', '0') != '1'
MAX_PIXELS = 4096 * 4096


def read_exact(f, n):
    data = f.read(n)
    if len(data) != n:
        raise ConnectionError('連線斷了')
    return data


def reply(conn, obj):
    data = json.dumps(obj).encode()
    conn.sendall(struct.pack('>I', len(data)) + data)


def stamp():
    s = os.stat(sys.argv[1])
    return s.st_mtime_ns, s.st_size


def main():
    loaded = stamp()
    model = RFDETRLarge(pretrain_weights=sys.argv[1], num_classes=8, device=DEVICE)
    lock = threading.Lock()

    def predict(image, threshold):
        with lock, torch.autocast(DEVICE, torch.float16, enabled=HALF):
            return model.predict(image, threshold=threshold)

    predict(Image.new('RGB', (640, 480)), 0.5)      # 第一次推論要編 shader，先做掉

    def serve(conn):
        with conn, conn.makefile('rb') as f:
            try:
                reply(conn, {'class_names': list(model.class_names)})
                while True:
                    h, w, threshold = struct.unpack('>IIf', read_exact(f, 12))
                    if not 0 < h * w <= MAX_PIXELS:
                        raise ValueError(f'影像大小不對：{w}x{h}')
                    rgb = np.frombuffer(read_exact(f, h * w * 3), np.uint8).reshape(h, w, 3)
                    det = predict(Image.fromarray(rgb), threshold)
                    reply(conn, {'xyxy': det.xyxy.tolist(), 'class_id': det.class_id.tolist(),
                                 'confidence': det.confidence.tolist()})
            except (OSError, ValueError) as e:
                print(f'偵測節點離線：{e}', flush=True)

    server = socket.create_server(('127.0.0.1', PORT))
    print(f'infer_server 就緒（{DEVICE}，{"fp16" if HALF else "fp32"}），127.0.0.1:{PORT}', flush=True)
    while True:
        conn, _ = server.accept()
        if stamp() != loaded:
            print('權重檔換過了，重新載入', flush=True)
            os._exit(0)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=serve, args=(conn,), daemon=True).start()


if __name__ == '__main__':
    main()
