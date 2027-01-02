"""RF-DETR 的 TensorRT 推論（Jetson 用）：只需要 numpy、OpenCV、TensorRT、cuda-python，不需要 torch、rfdetr。

模型的檔案（都在 ml/rfdetr/weights/，容器裡掛在 /model）：
    rfdetr-large.onnx         筆電上用 ml/rfdetr/export_onnx.sh 從 .pth 匯出
    rfdetr-large.json         匯出時一起寫的：類別名稱、輸入解析度
    rfdetr-large.<GPU>.trt<版本>.fp16.engine
                              在 Jetson 上用 build_engine（本檔的 main）從 ONNX 轉的。引擎只能在同一種 GPU、
                              同一版 TensorRT 上用，所以檔名帶這兩個；換了就會重轉

前後處理照 rfdetr 1.12 的 predict()（rfdetr/export/_runtime/preprocess.py、decode.py），
結果跟 PyTorch 版一樣（差異只在 FP16 的數值誤差），驗證用 ml/rfdetr/check_export.py：
- 前處理：RGB → [0,1] → 雙線性縮放到模型解析度（像素中心對齊、不抗鋸齒，同 cv2.INTER_LINEAR）→ ImageNet 正規化
- 輸出：dets（Q×4，正規化的 cx cy w h）、labels（Q×C，各類別的 logit）
- 後處理：每個類別各自 sigmoid（不是 softmax），Q×C 個（框, 類別）攤平取前 300 名，再留分數 > threshold 的，
  框換算回原圖像素。類別索引超過類別名稱數量的（訓練時沒用到的空類別）丟掉
"""
import argparse
import json
import os
import re
import sys
import time
from dataclasses import dataclass

import cv2
import numpy as np

MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)
NUM_SELECT = 300
# 每個灰階值（0～255）正規化後是多少，三個通道各一張表：(x / 255 - MEAN) / STD
NORM = (np.arange(256, dtype=np.float32) / (255.0 * STD)[:, None] - (MEAN / STD)[:, None]).astype(np.float32)


@dataclass
class Detections:
    """跟 supervision.Detections 一樣的三個欄位，detector.py 兩種後端共用同一段程式。"""
    xyxy: np.ndarray        # N×4，原圖像素
    class_id: np.ndarray    # N，class_names 的索引
    confidence: np.ndarray  # N


def preprocess(rgb, height, width, out=None):
    """uint8 RGB（H×W×3）→ 1×3×height×width 的 float32。給 out（一樣的形狀）就直接寫進去，不另外配置。

    先查表正規化再縮放：正規化是線性的，跟先縮放再正規化只差 float32 的捨入（1e-6 以下，一個灰階是 0.017），
    但是在比較小的原圖上做，而且每個通道直接縮放到輸出的位置，記憶體搬動量約是原本的五分之一。
    """
    if out is None:
        out = np.empty((1, 3, height, width), np.float32)
    plane = np.empty(rgb.shape[:2], np.float32)
    for c, channel in enumerate(cv2.split(rgb)):
        cv2.LUT(channel, NORM[c], plane)
        cv2.resize(plane, (width, height), out[0, c], interpolation=cv2.INTER_LINEAR)
    return out


def decode(boxes, logits, width, height, threshold, num_classes, clip=True):
    """一張圖的模型輸出（boxes Q×4、logits Q×C）→ Detections。width、height 是原圖大小。
    clip：把框切到畫面內（同 rfdetr）。底部的桶子模型（ml/bottom_bucket）不能切：桶子超出畫面時，切過的框中心不是圓心。"""
    logits = logits.astype(np.float32)
    scores = 1.0 / (1.0 + np.exp(-np.clip(logits, -88, 88)))
    flat = scores.reshape(-1)
    top = np.flatnonzero(flat > threshold)            # 先挑過門檻的再排，通常只剩幾個
    top = top[np.lexsort((top, -flat[top]))][:NUM_SELECT]   # 分數由高到低，同分時索引小的在前（同 rfdetr）
    query, cls = np.divmod(top, scores.shape[1])
    keep = cls < num_classes
    query, cls, conf = query[keep], cls[keep], flat[top][keep]
    cx, cy, w, h = boxes[query].astype(np.float32).T
    scale = np.array([width, height, width, height], np.float32)
    xyxy = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], axis=1) * scale
    return Detections(np.clip(xyxy, 0, scale) if clip else xyxy, cls.astype(np.int64), conf)


def load_meta(onnx_or_engine):
    """模型旁邊的 .json（類別名稱、解析度；clip: false 是框不切到畫面內，沒寫就是要切）。引擎的檔名是 <模型>.<GPU>.trt<版本>.fp16.engine，往回找 <模型>.json。"""
    base = re.sub(r'(\.[^./]+)*\.(onnx|engine)$', '', onnx_or_engine)
    with open(base + '.json') as f:
        return json.load(f)


# ---------- TensorRT ----------

def _cudart():
    try:
        from cuda.bindings import runtime as cudart     # cuda-python 12.8 起
    except ImportError:
        from cuda import cudart
    return cudart


def _check(result):
    err, *rest = result
    if int(err) != 0:
        raise RuntimeError(f'CUDA error {err}')
    return rest[0] if len(rest) == 1 else rest


class TrtModel:
    """載入 TensorRT 引擎，predict(rgb, threshold) → Detections。輸入、輸出的位置在建立時配置一次，之後重複用。

    spin：等 GPU 算完的時候 CPU 要不要原地空轉。CUDA 的預設在 Orin 上可能是空轉（官方文件：看電源模式決定），
    每一幀都白白佔住一個核心二十幾毫秒，所以預設改成睡著等，GPU 算完再叫醒。兩種差多少用 bench 量。
    stages：最近一次 predict() 各段花的時間 [s]（前處理、GPU（含資料進出）、後處理），偵測節點印在紀錄裡。
    """

    def __init__(self, engine_path, spin=False):
        import tensorrt as trt
        self.cudart = cudart = _cudart()
        flag = cudart.cudaDeviceScheduleSpin if spin else cudart.cudaDeviceScheduleBlockingSync
        err, = cudart.cudaSetDeviceFlags(flag)
        if int(err) != 0:                   # 只影響 CPU 用量，不影響結果：設不了就照預設跑
            print(f'cudaSetDeviceFlags 失敗（CUDA error {err}），等 GPU 的方式照預設', file=sys.stderr)
        meta = load_meta(engine_path)
        self.class_names = list(meta['class_names'])
        self.clip = meta.get('clip', True)
        self.logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, 'rb') as f:
            self.engine = trt.Runtime(self.logger).deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f'{engine_path} 載入失敗（TensorRT 版本或 GPU 跟轉檔時不同？刪掉重轉）')
        self.context = self.engine.create_execution_context()
        self.stream = _check(cudart.cudaStreamCreate())
        self.host, self.device = {}, {}
        self.inputs, self.outputs = [], []
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            shape = tuple(self.engine.get_tensor_shape(name))
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            self.host[name] = np.empty(shape, dtype)
            self.device[name] = _check(cudart.cudaMalloc(self.host[name].nbytes))
            self.context.set_tensor_address(name, self.device[name])
            (self.inputs if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT else self.outputs).append(name)
        if len(self.inputs) != 1:
            raise RuntimeError(f'預期一個輸入，引擎有 {self.inputs}')
        self.input = self.inputs[0]
        _, _, self.height, self.width = self.host[self.input].shape
        self.out_boxes = next(n for n in self.outputs if 'dets' in n)
        self.out_logits = next(n for n in self.outputs if 'labels' in n)
        self.stages = (0.0, 0.0, 0.0)

    def infer(self, x):
        """前處理好的輸入 → (boxes Q×4, logits Q×C)。"""
        cudart = self.cudart
        h2d, d2h = cudart.cudaMemcpyKind.cudaMemcpyHostToDevice, cudart.cudaMemcpyKind.cudaMemcpyDeviceToHost
        inp = self.host[self.input]
        if x is not inp:
            np.copyto(inp, x, casting='same_kind')
        _check(cudart.cudaMemcpyAsync(self.device[self.input], inp.ctypes.data, inp.nbytes, h2d, self.stream))
        if not self.context.execute_async_v3(self.stream):
            raise RuntimeError('TensorRT 推論失敗')
        for name in self.outputs:
            out = self.host[name]
            _check(cudart.cudaMemcpyAsync(out.ctypes.data, self.device[name], out.nbytes, d2h, self.stream))
        _check(cudart.cudaStreamSynchronize(self.stream))
        return self.host[self.out_boxes][0], self.host[self.out_logits][0]

    def predict(self, rgb, threshold):
        t0 = time.perf_counter()
        inp = self.host[self.input]
        x = preprocess(rgb, self.height, self.width, inp if inp.dtype == np.float32 else None)
        t1 = time.perf_counter()
        boxes, logits = self.infer(x)
        t2 = time.perf_counter()
        det = decode(boxes, logits, rgb.shape[1], rgb.shape[0], threshold, len(self.class_names), self.clip)
        self.stages = (t1 - t0, t2 - t1, time.perf_counter() - t2)
        return det


def engine_path(onnx_path):
    """這台機器、這版 TensorRT 對應的引擎檔名。"""
    import tensorrt as trt
    cudart = _cudart()
    prop = _check(cudart.cudaGetDeviceProperties(0))
    gpu = f'sm{prop.major}{prop.minor}'
    return re.sub(r'\.onnx$', '', onnx_path) + f'.{gpu}.trt{trt.__version__}.fp16.engine'


def build_engine(onnx_path, out_path):
    """ONNX → FP16 TensorRT 引擎。Orin NX 上要幾分鐘。先寫到暫存檔，成功才改名，中斷不會留下壞檔。"""
    import tensorrt as trt
    logger = trt.Logger(trt.Logger.INFO)
    builder = trt.Builder(logger)
    network = builder.create_network(0)
    parser = trt.OnnxParser(network, logger)
    if not parser.parse_from_file(onnx_path):
        errors = '\n'.join(str(parser.get_error(i)) for i in range(parser.num_errors))
        raise RuntimeError(f'ONNX 解析失敗：\n{errors}')
    config = builder.create_builder_config()
    config.set_flag(trt.BuilderFlag.FP16)
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 4 << 30)
    t0 = time.time()
    plan = builder.build_serialized_network(network, config)
    if plan is None:
        raise RuntimeError('引擎建立失敗，看上面 TensorRT 的訊息')
    tmp = out_path + '.tmp'
    with open(tmp, 'wb') as f:
        f.write(plan)
    os.replace(tmp, out_path)
    print(f'{out_path}（{os.path.getsize(out_path) >> 20} MiB，{time.time() - t0:.0f} 秒）')


def main():
    """build_engine：ONNX 轉成這台的 TensorRT 引擎，已經有就略過。印出引擎路徑（最後一行）。"""
    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument('onnx', nargs='?', default='/model/rfdetr-large.onnx')
    ap.add_argument('--force', action='store_true', help='已經有引擎也重轉')
    args = ap.parse_args()
    if not os.path.exists(args.onnx):
        sys.exit(f'找不到 {args.onnx}：先在筆電上跑 ml/rfdetr/export_onnx.sh，再 deploy/update.sh')
    out = engine_path(args.onnx)
    if args.force or not os.path.exists(out):
        print(f'轉 TensorRT 引擎：{args.onnx} → {out}（要幾分鐘）', file=sys.stderr)
        build_engine(args.onnx, out)
    print(out)


if __name__ == '__main__':
    main()
