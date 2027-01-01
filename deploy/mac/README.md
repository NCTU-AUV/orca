# 在 Mac（Apple 晶片）上開發

**日常操作（鍵盤、任務、看畫面、收工）用 `deploy/` 底下的指令就好，跟 Ubuntu 一樣**，見 [README 的「日常指令」](../../README.md#日常指令)。這裡寫的是模擬在 Mac 上怎麼跑，以及開發用的工具（分析資料、跑測試）。

只要操作 Jetson 的話，直接看[從 Mac 操作 Jetson](#從-mac-操作-jetson)，不用安裝模擬。

文件裡的指令後面常接 `# 說明`。macOS 的 zsh 預設不把它當註解，整行貼上會出錯，先跑一次這行，再開新的終端機：

```bash
printf '\nsetopt interactivecomments\n' >> ~/.zshrc
```

模擬跟 Ubuntu 上的 `deploy/sim` 是同一套東西：同一份 `src/`、同一份 Dockerfile、同一套指令。差別只在要用 GPU 的三樣改在 macOS 原生跑，因為 Docker 容器用不到 Mac 的 GPU：

```
macOS 原生（Metal）                         OrbStack 容器（Linux arm64，跟 Jetson 同架構）
  Gazebo（畫面、物理）    ── gz-transport ──  相機橋接、裁判、放球
  ArduSub SITL           ── MAVLink ───────  mavproxy → mavros → auv_adapter
  RF-DETR 推論（MPS）     ── TCP ───────────  object_detector、行為樹、rosbag、Foxglove
```

Linux、Jetson 的跑法不受影響：Mac 專用的程式都在這個資料夾。[`env.sh`](env.sh) 先載入 `deploy/sim/env.sh`，再換掉不一樣的幾個動作（起 macOS 上的程式、開視窗、看畫面）。外面只多了一處：從 Mac 遙控 Jetson 時，`deploy/jetson/env.sh` 會在 Jetson 上掛 `deploy/mac/box`，所以 `update.sh` 不能排除它。`deploy/` 的指令都要能用 macOS 內建的 bash 3.2、BSD 工具跑。

## 第一次

1. 裝 [OrbStack](https://orbstack.dev/download)（Docker），打開它。
2. 沒有編譯器的話：`xcode-select --install`。
3. 安裝原生的部分（約 4 分鐘，6 GB，全部裝在 `deploy/mac/.native`、`.pixi`，不動系統）。它會先檢查缺什麼，問過才裝：

```bash
deploy/setup.sh
```

第一次開模擬時還會 build 容器的映像（約 11 GB，要上網）。

之後不用自己更新：`git pull` 之後有相關的檔案變了，下次開模擬時會自動補裝、重編，並重開 macOS 上的程式。只用 `py.sh`、`export_onnx.sh`、`detect_sweep.sh` 的話不會：`git pull` 之後自己跑一次 `deploy/mac/install.sh --if-changed`，沒變就馬上結束。

## 日常

在 repo 根目錄跑。選項、環境變數跟 [Ubuntu 的模擬](../../docs/sim/README.md) 完全一樣，紀錄也一樣在 `deploy/sim/logs/`。

```bash
deploy/up.sh sim                                               # 只開模擬
deploy/teleop.sh sim                                           # 鍵盤操控
deploy/mission.sh sim smoke_test --world pool                  # 動作測試，約 1 分鐘
deploy/mission.sh sim gate_pass_yaw --seed 7                   # 決賽場地過門
deploy/mission.sh sim drop_ball --start drum                   # 投球
deploy/down.sh sim                                             # 全部關掉（含 macOS 上的 Gazebo、推論服務）
SEED=7 sim/tests/referee_check.sh sauvc_final.sdf              # 裁判驗收
QUICK=1 PROPS=gate,q_gate tools/sim_detect/detect_sweep.sh     # 偵測驗證：多遠、什麼角度偵測得到
deploy/mac/test.sh src/orca_mission/test/test_units.py         # 跑單一測試檔，不到一秒
deploy/mac/check.sh                                            # push 之前：跑一遍 CI
```

看畫面：Foxglove 開 `ws://localhost:8765`（開模擬時會一起起來），影像選 `/detections/image/compressed`。3D 場景是 macOS 原生的 Gazebo 視窗，不要的話加 `--no-gui`。關掉視窗不影響模擬；想再看就再跑一次 `deploy/up.sh sim`，只會補開視窗，模擬不會重來。

其他文件裡的指令，照這樣換：

| 文件裡寫的 | 在 Mac 上 |
|---|---|
| `docker compose …`（在 `deploy/sim/` 底下） | `deploy/mac/compose.sh …`，在哪個資料夾跑都可以，例如 `deploy/mac/compose.sh logs -f simulator` |
| `python3 tools/…`、`python3 ml/…` | `deploy/mac/py.sh tools/…`。NumPy、SciPy、Matplotlib、OpenCV、pymavlink、PyTorch 都裝好了 |
| `ml/rfdetr/export_onnx.sh` | `deploy/mac/export_onnx.sh [輸入邊長]`（約 20 秒，不用 Docker）。換了權重才跑：匯出過 Jetson 就會重轉引擎，要幾分鐘 |

模擬跑著時 Mac 不會自己睡著（螢幕照常關），但闔上螢幕還是會睡。跑其他很久的指令，前面加 `caffeinate -i`。

### 鍵盤操控

`deploy/teleop.sh sim`，按鍵見 [README 的「鍵盤操控」](../../README.md#鍵盤操控)。

操控的程式就是容器裡的 `keyboard.py`，跟 Linux、實機同一支。只有畫面和按鍵經 TCP 接到 macOS 的視窗，不用 XQuartz：

```
容器  keyboard.py ── box/teleop_remote.py（代替 pygame 的畫面、按鍵） ── TCP ── host/teleop_window.m  macOS
```

- 按鍵認的是位置，開著中文輸入法也能用。按住 Cmd 時全部放開。
- 視窗沒回應 0.5 秒停止出力，5 秒上鎖；關掉視窗馬上上鎖。同時只能開一個，行為樹在跑時也不能開。
- 視窗第一次跑、改過之後會自動編譯，不用重跑安裝。
- `keyboard.py` 的畫面、按鍵改過之後，跑 [`tests/test_teleop_remote.py`](tests/test_teleop_remote.py)（指令在檔頭，約 30 秒，要先開過一次模擬才有映像）。CI 不跑這個。

### 調 drum 的偵測參數（`tools/cv/drum_cv.py`）

它的滑桿視窗要 X11，Mac 上沒有。模擬跑著時用 `--headless`，結果用 Foxglove 看；單張圖不用開模擬：

```bash
deploy/mac/compose.sh run --rm gui_tools python3 /orca/tools/cv/drum_cv.py --headless
deploy/mac/py.sh tools/cv/drum_cv.py --image docs/sim/reference/arena-2027.png --no-gui --out drum.jpg
```

## 從 Mac 操作 Jetson

先照 [docs/jetson.md](../../docs/jetson.md#筆電連得到-jetson每台筆電一次) 設好 `orin` 這個名稱。不用安裝模擬，也不用開 OrbStack（遙控的視窗第一次要編譯，沒有編譯器的話先 `xcode-select --install`）。

指令見 [README 的「日常指令」](../../README.md#日常指令)，跟 Ubuntu 一樣。Mac 上不同的只有：

- 鍵盤操控的視窗跟模擬的是同一個，不要自己用 `ssh -X`（要裝 XQuartz）。`keyboard.py` 在 Jetson 上跑，經 ssh 通道連回來，錄影、收尾、上鎖都跟從 Ubuntu 操控一樣。
- 換過權重時用 `deploy/mac/export_onnx.sh` 匯出（這支要安裝模擬），再 `deploy/update.sh`，問到模型時輸入 `m`。
- 網路慢的時候畫面會變得不順，但不會看到舊的狀態；按鍵照樣有效。
- 同時只能開一個。斷線後馬上再開的話，會等上一次收尾完（最多 60 秒）；上一次的飛控紀錄（`.BIN`）就不會自動拉，之後用 `deploy/fc_logs.sh fetch <場次>` 補拉。
- 網路斷了：0.5 秒停止出力，5 秒上鎖。這是 Jetson 自己判斷的，不用等 ssh 發現斷線。
- 已經用假的飛控、真的 ssh 測過上鎖、斷線、重連，**還沒接過真的 Jetson**。第一次請先不裝槳、在岸上試。

舊機體（筆電＋RPi，`old`）在 Mac 上不支援，要用 Ubuntu 筆電。

## push 之前

改的時候用 `deploy/mac/test.sh` 跑相關的測試檔就好，它用 `orca-mission` 映像，改了 `src/` 不用重 build。

`deploy/mac/check.sh` 直接讀 [`.github/workflows/build.yml`](../../.github/workflows/build.yml)，在 `ros:humble` 容器裡同時跑每一步，約 2～3 分鐘（最久的是中斷、上鎖的測試，照真實時間等）；要有網路，每一步會自己裝套件。另外加跑 CI 沒有的 Mac 部分：遙控視窗、macOS 上的程式、`deploy/` 的指令（用 macOS 內建的 bash）。

- 用 `git worktree` 開的資料夾可以直接跑 `check.sh`（會跳過 macOS 上的程式那一步）、`test.sh`；模擬要在裝好的那一份跑。
- 新的 ROS、Python 相依加在 `docker/` 的 Dockerfile，不要只裝在 Mac 上。`pixi.toml` 只放 Mac 原生那三樣和 `tools/` 要用的東西。
- 改 `docker/perception-x86.Dockerfile`、`docker/perception-jetson.Dockerfile`、`gpus`、X11、`trtexec` 相關的東西，Mac 上測不到，要在 Ubuntu 或 Jetson 上確認。
- Mac 上通過不代表可以下水：實機仍照原本的流程在 Jetson 上測。

## 跟 Linux 不同的地方

| | Ubuntu 筆電 | Mac |
|---|---|---|
| Gazebo | apt 的 Gazebo Harmonic，x86，OpenGL | conda-forge 的 Gazebo Harmonic，arm64，Metal |
| ArduSub | `docker/sim.Dockerfile` 的 `ARDUPILOT_TAG` | 同一個 tag，用 clang 編 |
| 偵測 | PyTorch CUDA | PyTorch MPS、fp16（Jetson 也是 fp16），同一份權重、同版 rfdetr。`ORCA_MAC_FP32=1 deploy/up.sh sim` 改回 fp32（要先 `deploy/down.sh sim`） |
| `object_detector` 映像 | `orca-perception` | `orca-base` + [`box/detector_remote.py`](box/detector_remote.py)：節點是同一支 `detector.py`，只把模型換成遠端 |
| 鍵盤操控（模擬） | `gui_tools` 直接開 X11 視窗 | 同一支 `keyboard.py`，視窗是 macOS 原生的 |
| 鍵盤操控（Jetson） | 視窗經 `ssh -X` 轉回來 | 同上，經 ssh 通道 |
| `view.sh sim` | 直接開影像視窗 | 用 Foxglove 看 |
| 偵測驗證 `detect_sweep.sh` | 推論在容器裡，CUDA | 拍攝在容器裡用 CPU 算圖，推論在 macOS 上用 GPU |
| `rqt_image_view`（`gui_tools`） | 有 | 沒有（要 X11），用 Foxglove 看 |

## 驗收紀錄

2026-12-25，Apple M6（12 核、32 GB）、macOS 27.3.1、OrbStack：

| 項目 | 結果 |
|---|---|
| `smoke_test`（空池） | 成功，含起模擬 56 秒 |
| `SEED=7 gate_pass_yaw -p depth=1.0`（決賽） | 穿過門 +15、碰觸 0 次、flare 順序 Y-B-R，跟 [Linux 的紀錄](../../docs/sim/world-2027.md)一致 |
| `START=drum drop_ball`（決賽） | 3 次都投進藍 drum（+30）。改用 fp16 之前（偵測約 10 fps、延遲 135 ms）失敗過一次：在 ±5 cm 來回擺，60 秒內對不準 |
| `gate_pass`（資格賽） | 去程、回程都穿過門、碰觸 0 次、裁判 2／2 分。要有 `23121a0`（浮力體改圓柱）：之前船一出發會掉到 0.3 m 又浮起來，裁判就判定結束，0 分 |
| 偵測 | 約 15 fps、推論 50 ms、拍到畫面到發出結果約 70 ms（Jetson 是 23～25 fps、39 ms） |
| 權重在 MPS 與 CPU 的結果 | 類別相同；框差 fp32 0.01 px、fp16 0.04 px 以內 |
| 碰撞（修正過浮力的船模型）：同一組推力，macOS、Linux arm64、Linux x86 | 停下的位置差 1 cm 以內，接觸次數差 1% 以內 |
| `referee_check.sh`（有 `23121a0`、`c8515b7`） | 資格賽 13／13、決賽 seed 7 39／39。沒有這兩個修正時，決賽有 8 項失敗、`set_pose` 逾時中斷 |

## 檔案

| 檔案 | 內容 |
|---|---|
| `env.sh` | 模擬在 Mac 上不一樣的動作：開關 supervisor、查 OrbStack 內部網段的 IP、開視窗。由 `deploy/` 的指令載入 |
| `install.sh`、`pixi.toml`、`pixi.lock` | 安裝原生環境，`deploy/setup.sh` 會呼叫；版本鎖定 |
| `check.sh`、`test.sh` | push 之前跑一遍 CI；快速跑單一測試檔 |
| `py.sh`、`compose.sh` | 代替 `python3`、`docker compose` |
| `export_onnx.sh` | 匯出 ONNX，用 macOS 上的 PyTorch |
| `window.sh` | 編譯、打開遙控視窗 |
| `compose.yaml` | 疊在 `deploy/sim/compose.yaml` 上，只寫不同的地方 |
| `host/supervisor.py` | 在 macOS 上常駐：`simulator` 容器連進來就開 Gazebo、ArduSub，斷線就關 |
| `host/infer_server.py` | 在 macOS 上常駐：RF-DETR 推論 |
| `host/teleop_window.m`、`.plist` | 遙控視窗，`window.sh` 編譯、打開 |
| `host/OCRA.ttf` | 遙控視窗紅色橫幅的字型（OCR-A，John Sauter，公有領域，取自 Debian 的 `fonts-ocr-a` 1.0-12） |
| `box/` | 掛進容器的程式：`simulator.py`（代替 `sim/start.sh`）、`detector_remote.py`、`teleop_remote.py` |
| `tests/` | 遙控視窗的測試（`test_teleop_remote.py`，容器裡跑）、macOS 上程式的測試（`check_native.py`） |
| `plugins/hide_ogre_window.m` | 藏掉開 Gazebo 視窗時多跳出來的空白視窗，原因見檔頭 |
| `plugins/inet_ntoa.c` | 修掉 Gazebo 在 macOS 上跑幾分鐘後一直噴網路錯誤的問題，原因見檔頭 |
| `COLCON_IGNORE` | 讓 `colcon build` 不要把 `plugins/` 當成 ROS 套件 |

## 排錯

| 狀況 | 處理 |
|---|---|
| `連不到 Docker` | 打開 OrbStack |
| `unrecognized option` `--info`，或找不到 `deploy/mac` | 這個分支比 Mac 移植舊，先把 `main` 合併進來 |
| 等不到飛控、裁判沒反應 | `deploy/down.sh sim` 再重跑；看 `deploy/mac/.native/supervisor.log`、`deploy/mac/compose.sh logs simulator` |
| `UDP 10317 被佔用` | 有別的容器在用 Gazebo 的埠：`deploy/down.sh sim`，或停掉那個容器 |
| `git` 說沒同意 Xcode 授權 | 裝了 Xcode.app 之後要跑一次 `sudo xcodebuild -license`。這裡的腳本不受影響 |
| 偵測變慢 | Gazebo 和推論共用同一顆 GPU，CPU 也要留給 OrbStack；關掉其他吃資源的程式 |
| 任務莫名逾時 | 任務的逾時照真實時間算，電腦太忙時模擬會變慢（CAD 計算吃掉 9 核時只剩 0.57 倍速，`smoke_test` 轉向逾時）。看 Gazebo 視窗右下角的百分比，要接近 100% |
