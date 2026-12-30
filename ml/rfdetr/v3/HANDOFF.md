# RF-DETR v3 訓練交接

2026-12-30。訓練在 Colab 跑完 15 輪中的 2 輪後暫停，改在另一台電腦接著跑。照這份做就能從第 3 輪繼續，不用從頭來。

## 現在的狀態

- 目標：v2 認不出我們自己的資格門，常把門的兩根柱子當成兩根橘色 flare。v3 用修正過的標籤，加上 6,000 張 Blender 合成圖重新訓練。
- 已完成 2 / 15 輪。每輪結束時在驗證集（valid）上的分數：

| | loss | AP50:95 | AP50 | 資格門 AP50:95 | 橘 flare AP50:95 |
|---|---|---|---|---|---|
| v2（舊模型） | | 44.9 | 66.4 | 61.7 | 23.9 |
| 第 1 輪 | 4.43 | 72.6 | 96.5 | 74.7 | 53.0 |
| 第 2 輪 | 3.71 | 73.9 | 96.5 | 78.1 | 59.1 |

- 還沒做：第 3～15 輪、訓練後的驗收、匯出到 Jetson。船上現在用的還是 v2。

## 需要的電腦

- NVIDIA 顯示卡，建議顯示記憶體 16 GB 以上；12 GB 可以試（程式會自動用小一點的 batch）。只有 CPU 或 Mac 不建議，Mac M6 要跑 28 小時以上。
- 硬碟空間約 16 GB：資料約 7 GB（下載和解開時），15 輪的存檔約 9 GB。
- Python 3.10 以上，建議 3.12。Linux 和 Windows 都可以。**這幾支程式目前只在 Mac 上實際試跑過，Linux 和 Windows 還沒試過**，所以正式訓練前一定要先跑第 4 步的小測試。訓練設定跟 Colab 上那次一樣。

剩下 13 輪要多久（含每輪的驗證）：

| 顯示卡 | 時間 | |
|---|---|---|
| L4（24 GB） | 約 6 小時 15 分 | Colab 上量的 |
| T4（16 GB） | 約 19 小時 | 由量到的速度推算 |
| 其他 | 開始後看進度條的速度 | 沒量過 |

## 步驟

### 1. 拿程式

```bash
git clone -b feat/rfdetr-v3-training https://github.com/NCTU-AUV/orca.git
cd orca/ml/rfdetr/v3
```

### 2. 安裝

Linux：

```bash
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
```

Windows（PowerShell）。一定要先裝 CUDA 版的 torch，直接 `pip install` 會裝到不能用顯示卡的版本：

```powershell
py -3.12 -m venv .venv
.venv\Scripts\Activate.ps1
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu132
pip install -r requirements.txt
```

確認顯示卡抓得到，要印出 `True`：

```bash
python -c "import torch; print(torch.cuda.is_available(), torch.__version__)"
```

印出 `False` 時先更新 NVIDIA 驅動。舊的顯示卡（GTX 10 系列以前）或驅動不能更新時，Linux 和 Windows 都改裝 CUDA 12.6 版：

```bash
pip install --force-reinstall torch torchvision --index-url https://download.pytorch.org/whl/cu126
```

### 3. 下載資料和存檔（約 2.8 GB）

```bash
python get_data.py
```

不用登入。會檢查每個檔案的 sha256，最後要看到「影像 33,529 張……缺 0 張」。中途斷線就再跑一次。

### 4. 小測試（幾分鐘）

```bash
python train.py --smoke
```

用 160 張圖從第 2 輪的存檔接著跑一小輪，寫到 `runs/smoke/`，不會動到正式的存檔。看到「完成」就代表環境沒問題。它印出的分數只來自 24 張圖，不用理會。測完可以刪掉 `runs/smoke/`。

### 5. 正式訓練

```bash
python train.py
```

一開始要看到「從 checkpoint_1.ckpt 開始，跑到第 15 輪」。檔名從 0 算，`checkpoint_1` 就是第 2 輪結束。

- 顯示記憶體不夠（`CUDA out of memory`）：加 `--batch 2`，再不行 `--batch 1`。等效 batch 固定是 16，不會改變訓練方式，只是變慢。
- Windows 卡在讀資料或記憶體不夠：加 `--workers 2`。
- 停掉（Ctrl-C、關機、斷電）之後再跑同一行就會接著跑，最多損失當時那一輪。
- 電腦不要設成自動睡眠。遠端連線請用 `tmux`，不然斷線時訓練會跟著停。

### 6. 看進度

另開一個終端機（一樣先啟用 `.venv`）：

```bash
python plot.py --watch
```

每 3 分鐘更新 `runs/full/progress.png`：進度、預計完成時間、loss、AP、每一類的 AP。loss 和 AP 每跑完一輪才有新的點。

正常的樣子：loss 慢慢下降；第 13 輪學習率降低，loss 會再掉一段。loss 變成 `nan`，或 AP50 掉到 80 以下，就停下來查。

## 跑完之後

1. 最好的模型是 `runs/full/checkpoint_best_total.pth`（約 135 MB）。先備份。
2. 跟 v2 比：

   ```bash
   python evaluate.py
   ```

   會列出每一類的分數，比 v2 差的那行會標出來。三組資料：`valid`、`test`、`testnored`（把 test 的紅色去掉，模擬水下紅色消失）。
3. 把 `checkpoint_best_total.pth` 傳回原本那台 Mac 做最後驗收。驗收要用我們自己 2026-12-29 在泳池錄的影像，裡面有拍到人，所以沒有放上來。

### 驗收標準（全部通過才換掉 v2）

- 自己的錄影 b、c 兩段：兩根柱子都看得到的畫面（118 張＋65 張），90 % 以上要框到資格門。v2 在 b 段是 0 %。
- 修正過的 `test`：每一類都不能比 v2 差。
- `testnored`：不能比 v2 差。
- 橘色 flare 不能被認成紅、黃、藍 flare。

沒通過就繼續用 v2。模型最晚 2027-02-12 左右定案（比賽是 2027-02-24～27）。

## 資料

| 清單 | 筆數 | 框數 | 內容 |
|---|---|---|---|
| `train_6000.json` | 31,633 | 59,987 | 修正過的 v2 資料 24,226、轉斜或裁切過的真實資格門 1,407、Blender 合成圖 6,000 |
| `valid.json` | 1,648 | 3,321 | 只有真實影像 |
| `test.json` | 1,754 | 3,277 | 只有真實影像 |

- 所有影像放在同一個資料夾 `data/pool/`，共 33,529 張；清單是 COCO 格式。有些影像在訓練清單裡出現兩次，是刻意加重。
- 類別 id：1 `gate`、2 `qualification_gate`、3 `orange_flare`、4 `red_flare`、5 `yellow_flare`、6 `blue_flare`、7 `red_drum`、8 `blue_drum`。0 是 Roboflow 的上層類別，不使用。
- 資格門的標法：框住整個門；只看得到一根柱子、看不到橫桿時不標。
- **2026-12-29 自己的錄影不在訓練資料裡**，只拿來驗收。不要加進去訓練，不然驗收就沒有意義。
- 來源是公開的 Roboflow、GitHub 等資料集，授權沒有逐一確認；MantaClaus 那批沒有授權聲明。

## 訓練設定

在 `train.py` 裡，接著跑時不要改：RF-DETR Large 1.12.0、704×704、15 輪、學習率 1e-4（encoder 1.5e-4）、第 13 輪起降低、等效 batch 16、seed 0。一輪 1,978 步，共 29,670 步。

選 6,000 張合成圖的原因：先各跑 4 輪比過 3,000 和 6,000 張。資格門 AP50:95 是 78.6 和 84.6，單獨一根柱子被誤認成橘 flare 的比例是 19.3 % 和 15.9 %（v2 是 77 %）。代價是橘 flare 的 AP50:95 稍低（64.5 和 60.0）。

## 檔案

| 檔案 | 用途 |
|---|---|
| `get_data.py`、`assets.json` | 下載、檢查、解開。檔案放在 Release [`rfdetr-v3-data`](https://github.com/NCTU-AUV/orca/releases/tag/rfdetr-v3-data) |
| `train.py` | 訓練、接著訓練、小測試 |
| `plot.py` | 進度圖 |
| `evaluate.py`、`baseline_v2.json` | 算分數，跟 v2 比 |
| `data/`、`runs/` | 下載的資料、訓練結果，不會進 git |

已經有檔案在隨身碟時，用 `python get_data.py --from 資料夾` 就不用下載。
