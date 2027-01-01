# RF-DETR（SAUVC 物件偵測）

RF-DETR Large（DINOv2 small windowed backbone，輸入解析度 704），8 類。`fetch_weights.sh` 指定的是 **v3**（2026-12-31 訓練完，Release [`rfdetr-v3`](https://github.com/NCTU-AUV/orca/releases/tag/rfdetr-v3)），做法見 [v3/HANDOFF.md](v3/HANDOFF.md)。v2 把我們自己的資格門認成兩根橘色 flare，所以換掉。

v3 還沒做完驗收：去掉紅色的測試圖上，橘色 flare 的 mAP@50 是 0.833，比 v2 的 0.876 低。下面除了寫明 v3 的，都是 v2（2026-11-07 在 Colab A100 上訓練）的紀錄。

v3 已經訓練完，還沒通過驗收，見 [v3/HANDOFF.md](v3/HANDOFF.md)。

## 類別

`gate`、`qualification_gate`、`orange_flare`、`red_flare`、`yellow_flare`、`blue_flare`、`red_drum`、`blue_drum`

## 結果（v2，valid）

最佳 epoch 13：mAP@50 0.867、mAP@50:95 0.631。分數在第 3 個 epoch 左右就到平台。test 集的 mAP@50 是 0.814，見[輸入解析度](#輸入解析度)。

## 檔案

| 路徑 | 內容 |
|---|---|
| `fetch_weights.sh` | 從 GitHub Releases（tag `rfdetr-v3`）下載 `checkpoint_best_total.pth` 到 `weights/`，並檢查 sha256 |
| `export_onnx.sh` | 匯出 ONNX 給 Jetson 轉 TensorRT（`weights/rfdetr-large.onnx`、`.json`），並跟 PyTorch 版比對（`check_export.py`）。見 [docs/jetson.md](../../docs/jetson.md#偵測tensorrt) |
| `check_export.py` | 比對 ONNX／TensorRT 跟 PyTorch 版的偵測結果 |
| `config/training_config.json` | 完整的訓練與模型設定，含 `class_names` |
| `config/hparams.yaml`、`config/run_config.json` | 訓練參數 |
| `config/metrics.csv` | 每個 epoch 的指標 |
| `notebook/train_rfdetr_v2.ipynb` | 訓練、評估、視覺化、匯出 ONNX（Colab，資料從 Google Drive 讀取；輸出已清掉） |

## 資料集

約 1.8 GB，不放進 repo，在隊上 Google Drive 的 `SAUVC_RFDETR/`。Roboflow COCO 格式，`train/`、`valid/`、`test/` 各自有影像和 `_annotations.coco.json`。train 25,220 筆（真實影像約 84%、合成約 11%），valid、test 只有真實影像，按來源影片切分。

## Jetson Orin NX 實測（2026-11-26）

ONNX（`model.export()`，輸入 `[1,3,704,704]`，輸出 `dets [1,300,4]`、`labels [1,300,9]`）→ `trtexec --fp16` 建 engine，接 D435i 640×480 量 300 幀：

| 功耗模式 | GPU 時脈 | GPU 推論（trtexec） | 每幀總時間（前處理＋推論＋後處理） |
|---|---|---|---|
| 25W | 408 MHz | 48.6 ms | 60 ms（約 16 fps，相機 30 fps 時會跳幀） |
| MAXN + `jetson_clocks` | 918 MHz | 21.8 ms | 28 ms |

- 跟 `predict()` 比對：`labels` 前 8 個通道就是 `class_names` 的順序，第 9 個是「沒有物體」，直接丟掉；前處理是直接縮放成 704×704（不補邊）、ImageNet mean/std。官方照片上類別一致、框差不到 1 px、分數差不到 0.02。
- 25W 模式把 GPU 鎖在 408 MHz，一定要切 MAXN（`sudo nvpmodel -m 0`）並跑 `sudo jetson_clocks`。這台目前刷的不是 Super 版，沒有 40W／MAXN_SUPER（1173 MHz）。
- 匯出 ONNX 只需要 CPU 版 torch；PyPI 的 aarch64 torch 會拉 CUDA 13 的套件，在 Jetson 上用不到。
- 前視相機固定 15 fps（見 [docs/architecture.md](../../docs/architecture.md#幀率)）。
- 上面是 `~/rfdetr_jetson/` 的獨立腳本量的。repo 裡的 Jetson 版（`deploy/jetson`，TensorRT Python API、numpy 前後處理）見 [docs/jetson.md](../../docs/jetson.md#偵測tensorrt)。

## 輸入解析度

同一份權重不用重新訓練，匯出時可以指定比較小的輸入（`export_onnx.sh 640`），GPU 要算的格子變少。**目前船上用的還是 704**；下面是 2026-12-26 在 Mac 上比的結果，Jetson 上的時間還沒量。

| 輸入邊長 | 格子數 | test 的 mAP50 | 有框到的柱子（919 根） | 沒有柱子卻有框 | Mac 上的時間 | Orin 的 GPU 時間（照格子數估） |
|---|---|---|---|---|---|---|
| 704 | 1936 | 0.814 | 97.0% | 79 | 53 ms | 21.8 ms（實測） |
| 640 | 1600（−17%） | 0.815 | 97.6% | 73 | 46 ms | 約 18 ms |
| 608 | 1444（−25%） | 0.814 | 97.1% | 72 | 42 ms | 約 16 ms |
| 576 | 1296（−33%） | 0.818 | 97.0% | 78 | 39 ms | 約 15 ms |

- 資料：`test/` 全部 1794 張真實影像，門檻 0.4。「有框到」是任何一種 flare 的框就算，顏色認錯也算；顏色也要對的話，四種大小依序是 88.0%、88.2%、87.9%、88.0%。框寬 6 px 以下的細柱（37 根）：704 框到 33 根、640 框到 34 根，顏色也對的都是 23 根。
- 先把影像縮成船上相機的 640×480 再跑一次，結論一樣：只有 704 找到的 2 根、只有 640 找到的 6 根。
- 真正匯出的 640 ONNX（FP32，Jetson 的前後處理程式）在 260 張、407 根柱子上跟 PyTorch 的 640 版找到的一樣。
- 三亞水下影片 180 幀：極遠的柱子（框寬 < 6 px）在 640 分數略低，過門檻的框 53 個，704 是 65 個；其他差不多。
- 相機是 640×480，所以 640 時水平方向一個像素都沒少；576 會比相機影像還窄。先試 640。
- 換的方法：筆電上 `ml/rfdetr/export_onnx.sh 640`（Mac 用 `deploy/mac/export_onnx.sh 640`），再 `deploy/update.sh`（問到模型時輸入 `m`）、`deploy/up.sh`，Jetson 會自己重轉引擎、跟 640 的 PyTorch 版比對。換回來就不帶 640 再跑一次。量速度見 [docs/jetson.md](../../docs/jetson.md#量偵測的速度)。

## 在本機跑

ROS 節點見 `src/orca_perception`，用 `deploy/laptop` 的 `object_detector` 服務啟動。不經 ROS 直接用：

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install "rfdetr==1.12.0"     # 跟訓練時同版本
```

要 Python 3.10 以上。Mac 內建的太舊，不用自己裝：`deploy/setup.sh` 已經裝好同一版，用 `deploy/mac/py.sh` 代替 `python3`。

```python
from rfdetr import RFDETRLarge
from PIL import Image
model = RFDETRLarge(pretrain_weights="weights/checkpoint_best_total.pth", num_classes=8)
det = model.predict(Image.open("某張圖.jpg").convert("RGB"), threshold=0.4)
# det.class_id 是 model.class_names 的 0 起算索引
```
