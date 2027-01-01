"""把模型（或畫圓的方法）跑在一份答案檔的每張圖上，存下找到的圓。

  python detect.py <checkpoint.pth 或 circlefit.py> <truth.json> <輸出.json> [--red 0.45]

--red：先把紅色調暗再偵測。我們的底部相機現在把藍桶拍成紫色（另外處理中），這個選項模擬顏色修好之後的畫面。
"""
import argparse
import importlib.util
import json
import os
import time

import cv2
import numpy as np

CLASSES = ['blue_drum', 'red_drum', 'ball']


def model(path):
    import unclip                                   # noqa: F401
    from PIL import Image
    from rfdetr import RFDETRSmall
    m = RFDETRSmall(pretrain_weights=os.path.abspath(path), num_classes=3)

    def find(bgr):
        d = m.predict(Image.fromarray(bgr[..., ::-1]), threshold=.05)
        return [dict(cls=CLASSES[int(c)], center=[float(b[0] + b[2]) / 2, float(b[1] + b[3]) / 2], radius=float(b[2] - b[0] + b[3] - b[1]) / 4,
                     half=[float(b[2] - b[0]) / 2, float(b[3] - b[1]) / 2], score=float(s)) for b, c, s in zip(d.xyxy, d.class_id, d.confidence)
                if int(c) < len(CLASSES)]                             # 模型多一個沒在用的類別（背景），偶爾會冒出來
    return find


if __name__ == '__main__':
    a = argparse.ArgumentParser()
    a.add_argument('method')
    a.add_argument('truth')
    a.add_argument('out')
    a.add_argument('--red', type=float, default=1.)
    a = a.parse_args()
    if a.method.endswith('.py'):
        spec = importlib.util.spec_from_file_location('circle', a.method)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        find = mod.find
    else:
        find = model(a.method)
    res, ms = {}, []
    for im in json.load(open(a.truth))['images']:
        I = cv2.imread(os.path.join(os.path.dirname(os.path.abspath(a.truth)), im['file']))           # 相對路徑從答案檔的位置算
        assert I is not None and I.shape[:2] == (im['h'], im['w']), im['file']
        I = np.clip(I * np.array((1, 1, a.red)), 0, 255).astype(np.uint8)
        t = time.perf_counter()
        res[im['file']] = [dict(d, center=[float(v) for v in d['center']], radius=float(d['radius']), score=float(d['score'])) for d in find(I)]
        ms.append(1e3 * (time.perf_counter() - t))
    json.dump(dict(method=a.method, red=a.red, ms=float(np.median(ms)), found=res), open(a.out, 'w'))
    print(a.out, len(res), '張，每張中位數', round(float(np.median(ms)), 1), 'ms')
