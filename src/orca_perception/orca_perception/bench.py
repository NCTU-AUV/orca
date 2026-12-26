"""量 TensorRT 推論每一段的時間，和佔多少 CPU。在 Jetson 上跑，不需要相機。

    cd deploy/jetson
    docker compose stop object_detector          # 不要兩個程式搶 GPU
    docker compose run --rm object_detector ros2 run orca_perception bench
    docker compose start object_detector

照相機的節奏（預設每秒 30 張，等於兩台 15 fps）一張一張推論，每種設定各跑幾秒，一行一種：
  前處理、GPU、後處理   各段的中位數 [ms]。GPU 含影像送進去、結果拿出來
  合計、最慢 5%         一張圖從頭到尾 [ms]。要在 1000 / fps 以內，兩台相機才不會丟幀
  CPU                  推論這個程式平均用掉幾 % 的一個核心（不含收影像、畫框）

設定：
  等 GPU   睡：GPU 算完再叫醒 CPU（偵測節點用的）。轉：CPU 原地空轉等
  cv      OpenCV 用幾條執行緒（偵測節點用 1）
"""

import argparse
import glob
import subprocess
import sys
import time

import cv2
import numpy as np

SETTINGS = [('睡', 1), ('睡', 2), ('睡', 4), ('轉', 1)]      # （等 GPU, cv 執行緒）
WARMUP = 10


def load_images(pattern):
    """參考影像縮成相機的大小（640×480）。沒有就用雜訊，時間一樣，只是框不出東西。"""
    images = [cv2.cvtColor(cv2.resize(cv2.imread(f), (640, 480)), cv2.COLOR_BGR2RGB) for f in sorted(glob.glob(pattern))]
    return images or [np.random.default_rng(0).integers(0, 256, (480, 640, 3), np.uint8)]


def measure(model, images, seconds, fps, threshold=0.4):
    """照 fps 的節奏推論 → (每張各段的時間 N×3 [s]、CPU 佔一個核心的比例)。"""
    for i in range(WARMUP):
        model.predict(images[i % len(images)], threshold)
    rows = []
    start, cpu = time.perf_counter(), time.process_time()
    for i in range(max(1, int(seconds * fps))):
        time.sleep(max(0.0, start + i / fps - time.perf_counter()))
        model.predict(images[i % len(images)], threshold)
        rows.append(model.stages)
    return np.array(rows), (time.process_time() - cpu) / (time.perf_counter() - start)


def line(name, rows, cpu):
    total = rows.sum(axis=1)
    pre, gpu, post = np.median(rows, axis=0) * 1000
    return (f'{name}  前處理 {pre:5.1f}  GPU {gpu:5.1f}  後處理 {post:4.1f}  合計 {np.median(total) * 1000:5.1f}  '
            f'最慢 5% {np.percentile(total, 95) * 1000:5.1f} ms  CPU {cpu * 100:3.0f}%')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('onnx', nargs='?', default='/model/rfdetr-large.onnx')
    ap.add_argument('--images', default='/images/*.[jp][pn]g')
    ap.add_argument('--seconds', type=float, default=10.0, help='每種設定跑幾秒')
    ap.add_argument('--fps', type=float, default=30.0, help='每秒幾張（兩台相機加起來）')
    ap.add_argument('--one', nargs=2, metavar=('等', 'cv'), help='只跑這一種設定')
    args = ap.parse_args()

    if not args.one:                # 等 GPU 的方式一個程式只能設一次，所以每種設定各開一個程式
        for wait, threads in SETTINGS:
            subprocess.run([sys.executable, '-m', 'orca_perception.bench', args.onnx, '--images', args.images,
                            '--seconds', str(args.seconds), '--fps', str(args.fps), '--one', wait, str(threads)],
                           check=True)
        return

    from orca_perception.rfdetr_trt import TrtModel, engine_path
    wait, threads = args.one[0], int(args.one[1])
    cv2.setNumThreads(threads)
    model = TrtModel(engine_path(args.onnx), spin=wait == '轉')
    rows, cpu = measure(model, load_images(args.images), args.seconds, args.fps)
    print(line(f'等 GPU：{wait}  cv {threads}', rows, cpu), flush=True)


if __name__ == '__main__':
    main()
