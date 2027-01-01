# 底部相機桶子模型交接

2027-01-01。SAUVC 2027 投球任務用：從底部相機的一張畫面，輸出每個桶子的**圓心 x、y（可以在畫面外）和半徑**。用 Blender 合成圖訓練，真照片只拿來考試。

## 現在的狀態

- 圖已經算好：訓練 6,825 張、驗證 310 張。後面的 5,000 張變化比較多（素面池底、多種墊子、雜物、多個桶子、只露出一小段、傾斜、混濁的水）。
- **第一個模型 `v2_40`**：從船上 v2 的權重開始，只用前 1,825 張，40 輪。
- **第二個模型 `v2_6k`**：一樣從 v2 開始，用全部 6,825 張，24 輪。2027-01-01 在桌機（AMD RX 9060 XT）練完。檔案是 Release 上的 `v2_6k_checkpoint_best_total.pth`、`v2_6k_metrics.csv`、`v2_6k_run_config.json`，`get_data.py` 不會下載，要自己抓。
- 還沒做：從官方權重開始的對照組（步驟 4 的第二行）。
- 還沒有任何東西裝上船，`orca_ws` 的程式也沒改。

成績。「找到」= 圓心和半徑的誤差都在半徑的 15 % 以內。「畫圓」是不用訓練的傳統方法（`eval/circlefit.py`），當作比較的對象。門檻：`v2_6k` 0.21、`v2_40` 0.26、畫圓 0.31：

| | 桶子數 | `v2_6k` 找到 | `v2_40` 找到 | 畫圓找到 |
|---|---|---|---|---|
| 合成驗證題 `val.json` | 182 | **93 %** | 90 % | 84 % |
| 我們的真照片 `own.json` | 130 | **87 %** | 82 % | 84 % |
| ．圓心在畫面內 | 59 | 86 % | **97 %** | 76 % |
| ．圓心在畫面外 | 71 | 87 % | 69 % | **90 %** |
| ．圓心誤差（中位數，占半徑） | | 7 % | 7 % | **3 %** |
| ．沒桶子的 30 張裡誤報 | | 2 張 | **0 張** | 2 張 |
| 別隊的照片（很多拍得很斜） | 64 | 還沒考（照片只在原本那台 Mac） | 25 % | 28 % |

- `v2_6k` 比 `v2_40` 好的地方：圓心在畫面外的桶子多找到很多；真照片上沒有再把藍桶認成紅桶（`v2_40` 有 5 次，都是底部相機把藍色拍成紫色造成的，先用 `--red .45` 把紅色調暗就全部認對）。相機偏色會另外處理。
- **退步的地方：圓心在畫面內的桶子從 97 % 掉到 86 %**，原因還沒查。
- 真照片只有 130 個桶子，`v2_6k` 整體只比 `v2_40` 多找到 7 個，比畫圓多 3～4 個，差距不算穩。
- 圓心誤差沒有改善：合成驗證題是 3 %，真照片還是 7 %，合成圖和真照片仍有落差。
- 半徑偏小的問題只在合成圖上解決了：半徑超過 520 px 的桶子，合成驗證題幾乎不偏（小 0.4 %），真照片還是小 7 %。
- 還是建議和畫圓一起用：桶口清楚時用畫圓，看不清楚時用模型。真照片上至少有一個方法找得到的桶子，`v2_6k` 加畫圓是 93 %，`v2_40` 加畫圓是 95 %。

## 需要的電腦

- NVIDIA 顯示卡，建議顯示記憶體 16 GB 以上。Mac 可以評分，不建議訓練。
- AMD 顯示卡（Linux）要裝 ROCm 版的 PyTorch，裝法和兩個環境變數見 [v3 的交接](https://github.com/NCTU-AUV/orca/blob/main/ml/rfdetr/v3/HANDOFF.md#2-安裝)。RX 9060 XT 上完整跑過（Python 3.14、ROCm 7.2），**一定要加 `--batch 4`**，見步驟 4。Windows 還沒試過。
- 硬碟空間約 5 GB，Python 3.12 或 3.13。

24 輪的時間：RX 9060 XT 實際跑了 1 小時 50 分（`--batch 4`）；L4 推算約 1.6 小時（上次 1,825 張 40 輪實際是 41.5 分鐘）。

## 步驟

### 1. 拿程式、安裝

```bash
git clone https://github.com/NCTU-AUV/orca.git
cd orca/ml/bottom_bucket
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
```

Windows 要先裝 CUDA 版的 torch，見 v3 的交接。

### 2. 下載圖和模型（約 620 MB）

```bash
python get_data.py
```

不用登入。最後要看到「訓練 6825 張，驗證 310 張」。中途斷線就再跑一次。

### 3. 小測試

```bash
python train/test_unclip.py data/coco_mini
python train/train.py data/coco_mini out/smoke --weights data/v2small.pth --epochs 1 --batch 4
```

第一行最後要看到「通過」，第二行要看到「DONE」（用 22 張圖練一輪，Mac 上約 1 分鐘，分數不用理會，`out/smoke` 可以刪掉）。第一行沒過就不要訓練：代表超出畫面的框被切掉了，練出來的圓心會錯。

### 4. 訓練

```bash
python train/train.py data/coco out/v2_6k --weights data/v2small.pth --epochs 24
python train/train.py data/coco out/coco_6k --epochs 24
```

第一行從我們的 v2 開始，已經跑完，就是 `v2_6k`。第二行從官方權重開始，用來比較哪個起點好，還沒跑。

- RX 9060 XT 要加 `--batch 4`：每秒約 25 張。batch 8 只有約 6 張，預設的 16 更慢，65 秒內量不到結果。
- 顯示記憶體不夠：加 `--batch 8`，再不行 `--batch 4`。程式會自動累積到 16 張才更新一次。
- **中斷了不能接著跑**，要刪掉那個輸出資料夾重來。電腦不要自動睡眠，遠端連線用 `tmux`。
- 進度在 `out/v2_6k/metrics.csv`，看 `val/ema_mAP_50_95`。`v2_6k` 第 1 輪是 0.65，第 12 輪 0.84，最後的第 24 輪 0.87，是最高的一輪。`v2_40` 大約在第 25 輪後停在 0.85，但那次的驗證圖少了 120 張較難的，不能直接比。

### 5. 評分

先用合成驗證題決定門檻，再考真照片（以 `v2_6k` 為例，換別的模型就改檔名）：

```bash
python train/detect.py out/v2_6k/checkpoint_best_total.pth data/val.json out/v2_6k_val.json
python train/score.py data/val.json out/v2_6k_val.json --best
```

把印出的門檻填進最後一行的 `0.21`。`0.31` 是畫圓的門檻，不用改：

```bash
python train/detect.py out/v2_6k/checkpoint_best_total.pth data/real_own/own.json out/v2_6k_own.json
python train/detect.py eval/circlefit.py data/real_own/own.json out/circle_own.json
python train/score.py data/real_own/own.json out/v2_6k_own.json out/circle_own.json --thr 0.21 0.31
```

要看的是：「找到」有沒有超過 `v2_6k` 的 87 %、圓心在畫面內的有沒有回到 `v2_40` 的 97 %、圓心誤差有沒有比 7 % 小。想確認環境沒問題，可以先拿 `data/v2_40.pth` 跑一次，門檻用 `0.26`，應該得到上面表格的數字。

### 6. 把模型交回來

把 `out/<名字>/` 的 `checkpoint_best_total.pth`、`metrics.csv`、`run_config.json` 傳回來，或放上同一個 Release（檔名前面加上 `v2_6k_` 之類，不要蓋掉舊的）。`.pth` 不進 git。

## 不要做的事

- **真照片不能拿去訓練或調參數**，門檻也只能用合成驗證題決定，不然考試就不準了。
- 不要用 rfdetr 內建的擴增（`aug_config`）或別的版本的 rfdetr。1.12.0 有四個地方會把框切到畫面內，`train/unclip.py` 是照這一版改的。之後偵測、轉檔也都要先 `import unclip`。
- 同一批圖不能混用兩版產生器，新算的圖放新的資料夾。
- 試過沒有用的：讓解碼器只看框裡看得到的部分（合成驗證題 67 %，不改是 74 %）。

## 用 Colab 訓練（不是必要）

需要已登入的 [Colab CLI](https://github.com/googlecolab/google-colab-cli)（`colab`），在 Mac 或 Linux 上執行：

```bash
colab/pack.sh
GPUS="L4 A100 T4" colab/run.sh 40 "[('v2_6k','--weights v2small.pth --epochs 24')]" 9
```

`40` 是最多排幾分鐘，`9` 是最多跑幾小時。會自動排機器、上傳、訓練、下載，最後關機。結果在 `colab/out/`。跑的電腦要一直醒著，不然練完不會關機，會一直扣點數。同一個帳號一次只能開一台 GPU。

## 再算更多圖（不是必要）

Blender 要裝在另一個 Python 3.13 環境：

```bash
pip install -r render/requirements.txt
python render/scene.py <輸出資料夾> r 600000 100 32
```

依序是種類、第一個編號、張數、取樣數。種類 `r` 是任意場景、`s` 是單一桶子、`e` 是沒有桶子。編號 600000 以前和 900000 以後的用過了，請避開。Mac M6 同時開三個程序每分鐘約 30 張。改過產生器就跑 `render/check_labels.py r 900 14`，確認標註還是準的。

## 各個檔案

- `render/scene.py`、`camera.py`：產生合成圖和標註。
- `train/unclip.py`：讓框可以超出畫面，擴增也在裡面。`make_coco.py`：整理成 COCO 格式。`from_v2.py`：把 v2（Large）改成 Small 的起點。
- `eval/circlefit2.py`：畫圓的另一版，多用船的俯仰和橫搖。在 764 個合成桶子上找到 86 %，原版 84 %。
- 合成圖和模型在 Release [`bottom-bucket-data`](https://github.com/NCTU-AUV/orca/releases/tag/bottom-bucket-data)。

沒有放上來的：84 張別隊的測試照片（版權不是我們的）和原始錄影。這兩樣只在原本那台 Mac 上。

## 裝上船以前

這些會動到大家共用的程式，還沒改，動手前先討論：

- `orca_ws` 的 `decode()` 會把框切到畫面內，圓心在畫面外時會算錯。
- 底部相機量起來水平視角約 38 度，而且轉了約 45 度（船頭在畫面右上角），但 `orca.yaml` 寫的是 120 度和 0 度。投球的程式現在假設畫面上方是船頭。還沒有實際量過相機確認。
- 匯出程式只支援 Large；第二個偵測器會跟現在的共用同一個 topic。
