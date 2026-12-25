# 在 Mac（Apple 晶片）上開發

跑模擬、遙控 Jetson、分析資料、跑測試，都在這個資料夾。只要操作 Jetson 的話，直接看[從 Mac 操作 Jetson](#從-mac-操作-jetson)，不用安裝任何東西。

文件裡的指令後面常接 `# 說明`。macOS 的 zsh 預設不把它當註解，整行貼上會出錯，先跑一次這行，再開新的終端機：

```bash
printf '\nsetopt interactivecomments\n' >> ~/.zshrc
```

模擬跟 Ubuntu 上的 `deploy/sim` 是同一套東西：同一份 `src/`、同一份 Dockerfile、同一支 `mission.sh`。差別只在要用 GPU 的三樣改在 macOS 原生跑，因為 Docker 容器用不到 Mac 的 GPU：

```
macOS 原生（Metal）                         OrbStack 容器（Linux arm64，跟 Jetson 同架構）
  Gazebo（畫面、物理）    ── gz-transport ──  相機橋接、裁判、放球
  ArduSub SITL           ── MAVLink ───────  mavproxy → mavros → auv_adapter
  RF-DETR 推論（MPS）     ── TCP ───────────  object_detector、行為樹、rosbag、Foxglove
```

Linux、Jetson 的跑法不受影響：Mac 專用的程式都在這個資料夾，外面只多了兩處：`deploy/jetson/teleop.sh` 的 `ORCA_WINDOW`（給 `jetson_teleop.sh` 用，會在 Jetson 上掛 `deploy/mac/box`，所以 `sync.sh` 不能排除它），和 `deploy/sim/seed.sh` 擋住直接在 Mac 上跑。會直接在筆電上跑的那幾支（`deploy/jetson` 的 `sync.sh`、`pull.sh`、`view.sh`、`slice.sh`，`ml/rfdetr` 的 `fetch_weights.sh`）則改成 macOS 內建的 bash 3.2、BSD 工具也能跑。

## 第一次

1. 裝 [OrbStack](https://orbstack.dev/download)（Docker），打開它。
2. 沒有編譯器的話：`xcode-select --install`。
3. 安裝原生的部分（約 4 分鐘，6 GB，全部裝在 `deploy/mac/.native`、`.pixi`，不動系統）：

```bash
deploy/mac/setup.sh
```

第一次跑 `mission.sh`、`run.sh` 時還會 build 容器的映像（約 11 GB，要上網）。

之後不用自己更新：`git pull` 之後有相關的檔案變了，下次開模擬時會自動補裝、重編，並重開 macOS 上的程式。只用 `py.sh`、`export_onnx.sh`、`detect_sweep.sh` 的話不會：`git pull` 之後自己跑一次 `deploy/mac/setup.sh --if-changed`，沒變就馬上結束。

## 日常

以下在 `deploy/mac/` 底下執行。參數、環境變數（`WORLD`、`SEED`、`START`、`RECORD`、`UNDERWATER`…）跟 [`deploy/sim`](../../docs/sim/README.md) 完全一樣，紀錄也一樣在 `deploy/sim/logs/`。

```bash
WORLD=orca_pool.sdf ./mission.sh smoke_test                            # 動作測試，約 1 分鐘
SEED=7 WORLD=sauvc_final.sdf ./mission.sh gate_pass_yaw -p depth=1.0   # 決賽場地過門
START=drum WORLD=sauvc_final.sdf ./mission.sh drop_ball                # 投球
./run.sh                                                               # 只起模擬
./teleop.sh                                                            # 鍵盤操控，先起模擬再另開終端機跑
SEED=7 ./referee_check.sh sauvc_final.sdf                              # 裁判驗收
QUICK=1 PROPS=gate,q_gate ./detect_sweep.sh                            # 偵測驗證：多遠、什麼角度偵測得到
./test.sh src/orca_mission/test/test_units.py                          # 跑單一測試檔，不到一秒
./check.sh                                                             # push 之前：跑一遍 CI
./down.sh                                                              # 全部關掉（含 macOS 上的 Gazebo、推論服務）
```

看畫面：Foxglove 開 `ws://localhost:8765`（`mission.sh`、`run.sh` 會一起起來），影像選 `/detections/image/compressed`。要看 3D 場景就加 `GUI=1`，會開 macOS 原生的 Gazebo 視窗。關掉視窗不影響模擬；想再看就再跑一次同樣的 `GUI=1 … ./run.sh`，只會補開視窗，模擬不會重來。`WORLD`、`SEED`、`START` 要跟跑著的一樣（沒給 `WORLD` 時，`mission.sh` 是 `sauvc_qual.sdf`、`run.sh` 是 `orca_pool.sdf`），不然模擬會重開。任務跑到一半時不要用：裁判會重開，分數重算。

其他文件裡的指令，照這樣換：

| 文件裡寫的 | 在 Mac 上 |
|---|---|
| `cd deploy/sim`、`docker compose …` | `deploy/mac/compose.sh …`，在哪個資料夾跑都可以，例如 `deploy/mac/compose.sh logs -f simulator` |
| `python3 tools/…`、`python3 ml/…` | `deploy/mac/py.sh tools/…`。NumPy、SciPy、Matplotlib、OpenCV、pymavlink、PyTorch 都裝好了 |
| `ml/rfdetr/export_onnx.sh` | `deploy/mac/export_onnx.sh`（約 20 秒，不用 Docker）。換了權重才跑：匯出過 Jetson 就會重轉引擎，要幾分鐘 |
| `docker compose run --rm gui_tools python3 /orca/tools/teleop/keyboard.py` | `deploy/mac/teleop.sh` |

模擬跑著時 Mac 不會自己睡著（螢幕照常關），但闔上螢幕還是會睡。跑其他很久的指令，前面加 `caffeinate -i`。

### 鍵盤操控

一個終端機跑 `GUI=1 ./run.sh`，另一個跑 `./teleop.sh`。視窗開了之後依序按 `Z` 歸零、`2`（STABILIZE）或 `3`（DEPTH_HOLD）、`Enter` 解鎖；MANUAL 模式推進器不出力。其他按鍵見 [`keyboard.py`](../../tools/teleop/keyboard.py) 檔頭。

操控的程式就是容器裡的 `keyboard.py`，跟 Linux、實機同一支。只有畫面和按鍵經 TCP 接到 macOS 的視窗，不用 XQuartz：

```
容器  keyboard.py ── box/teleop_remote.py（代替 pygame 的畫面、按鍵） ── TCP ── host/teleop_window.m  macOS
```

- 按鍵認的是位置，開著中文輸入法也能用。按住 Cmd 時全部放開。
- 視窗沒回應 0.5 秒停止出力，5 秒上鎖；關掉視窗馬上上鎖。同時只能開一個，行為樹在跑時也不能開。
- 視窗第一次跑、改過之後會自動編譯，不用重跑 `setup.sh`。
- `keyboard.py` 的畫面、按鍵改過之後，跑 [`tests/test_teleop_remote.py`](tests/test_teleop_remote.py)（指令在檔頭，約 30 秒，要先跑過一次 `./mission.sh` 才有映像）。CI 不跑這個。

### 調 drum 的偵測參數（`tools/cv/drum_cv.py`）

它的滑桿視窗要 X11，Mac 上沒有。模擬跑著時用 `--headless`，結果用 Foxglove 看；單張圖不用開模擬：

```bash
deploy/mac/compose.sh run --rm gui_tools python3 /orca/tools/cv/drum_cv.py --headless
deploy/mac/py.sh tools/cv/drum_cv.py --image docs/sim/reference/arena-2027.png --no-gui --out drum.jpg
```

## 從 Mac 操作 Jetson

先照 [docs/jetson.md](../../docs/jetson.md#筆電連得到-jetson每台筆電一次) 設好 `orin` 這個名稱。以下不用跑過 `setup.sh`，也不用開 OrbStack（遙控的視窗第一次要編譯，沒有編譯器的話先 `xcode-select --install`）：

| 要做什麼 | 指令 |
|---|---|
| 程式同步到 Jetson | `deploy/jetson/sync.sh`（換過權重的話，先跑 `deploy/mac/export_onnx.sh`，這支要跑過 `setup.sh`） |
| 開工、任務、中止、收工 | `ssh -t orin` 進去之後，跟 [README 的「Jetson」](../../README.md#jetsonauv-獨自跑)一樣 |
| 鍵盤遙控 | `deploy/mac/jetson_teleop.sh`，**不要**用 `ssh -X … teleop.sh`（要裝 XQuartz） |
| 看畫面 | `deploy/jetson/view.sh`，Foxglove 開 `ws://localhost:8765` |
| 拉場次紀錄 | `deploy/jetson/pull.sh`，只要最近一次的話加 `latest` |

`jetson_teleop.sh` 的視窗跟模擬的是同一個。`keyboard.py` 在 Jetson 上跑，經 ssh 通道連回來，錄影、收尾、上鎖都跟原本的 `teleop.sh` 一樣。第一次用之前要先 `sync.sh`，Jetson 上的映像不用重 build。

- 網路慢的時候畫面會變得不順，但不會看到舊的狀態；按鍵照樣有效。
- 同時只能開一個。斷線後馬上再開的話，會等上一次收尾完（最多 60 秒）；上一次的飛控紀錄（`.BIN`）就不會自動拉，之後在 Jetson 上用 `./fc_logs.sh fetch <場次>` 補拉。
- 網路斷了：0.5 秒停止出力，5 秒上鎖。這是 Jetson 自己判斷的，不用等 ssh 發現斷線。
- 已經用假的飛控、真的 ssh 測過上鎖、斷線、重連，**還沒接過真的 Jetson**。第一次請先不裝槳、在岸上試。

`deploy/laptop`（筆電＋RPi 的舊機體）在 Mac 上不支援，要用 Ubuntu 筆電。

## push 之前

改的時候用 `./test.sh` 跑相關的測試檔就好，它用 `orca-mission` 映像，改了 `src/` 不用重 build。

`./check.sh` 直接讀 [`.github/workflows/build.yml`](../../.github/workflows/build.yml)，在 `ros:humble` 容器裡同時跑每一步，約 2～3 分鐘（最久的是中斷、上鎖的測試，照真實時間等）；要有網路，每一步會自己裝套件。另外加跑 CI 沒有的 Mac 部分：遙控視窗、macOS 上的程式、筆電上跑的腳本。

- 用 `git worktree` 開的資料夾可以直接跑 `check.sh`（會跳過 macOS 上的程式那一步）、`test.sh`；模擬要在跑過 `setup.sh` 的那一份跑。
- 新的 ROS、Python 相依加在 `docker/` 的 Dockerfile，不要只裝在 Mac 上。`pixi.toml` 只放 Mac 原生那三樣和 `tools/` 要用的東西。
- 改 `docker/perception-x86.Dockerfile`、`docker/perception-jetson.Dockerfile`、`gpus`、X11、`trtexec` 相關的東西，Mac 上測不到，要在 Ubuntu 或 Jetson 上確認。
- Mac 上通過不代表可以下水：實機仍照原本的流程在 Jetson 上測。

## 跟 Linux 不同的地方

| | Ubuntu 筆電 | Mac |
|---|---|---|
| Gazebo | apt 的 Gazebo Harmonic，x86，OpenGL | conda-forge 的 Gazebo Harmonic，arm64，Metal |
| ArduSub | `docker/sim.Dockerfile` 的 `ARDUPILOT_TAG` | 同一個 tag，用 clang 編 |
| 偵測 | PyTorch CUDA | PyTorch MPS、fp16（Jetson 也是 fp16），同一份權重、同版 rfdetr。`ORCA_MAC_FP32=1 ./mission.sh` 改回 fp32（要先 `./down.sh`） |
| `object_detector` 映像 | `orca-perception` | `orca-base` + [`box/detector_remote.py`](box/detector_remote.py)：節點是同一支 `detector.py`，只把模型換成遠端 |
| 鍵盤操控 | `gui_tools` 直接開 X11 視窗 | `./teleop.sh`，同一支 `keyboard.py`，視窗是 macOS 原生的 |
| Jetson 遙控 | `ssh -X … teleop.sh` | `./jetson_teleop.sh`，Jetson 上跑的是同一支 `teleop.sh` |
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
| `setup.sh`、`pixi.toml`、`pixi.lock` | 安裝原生環境；版本鎖定 |
| `mission.sh`、`referee_check.sh`、`run.sh`、`teleop.sh`、`down.sh`、`check.sh` | 上面的指令。前兩個呼叫 `deploy/sim` 的同名腳本 |
| `detect_sweep.sh`、`export_onnx.sh` | 偵測驗證、匯出 ONNX，推論改用 macOS 上的 PyTorch |
| `jetson_teleop.sh`、`window.sh` | 遙控 Jetson；編譯、打開遙控視窗（`teleop.sh` 也用） |
| `py.sh`、`compose.sh`、`test.sh` | 代替 `python3`、`docker compose`；快速跑測試 |
| `common.sh` | 共用：PATH、`COMPOSE_FILE`、查 OrbStack 內部網段的 IP、開關 supervisor |
| `compose.yaml` | 疊在 `deploy/sim/compose.yaml` 上，只寫不同的地方 |
| `host/supervisor.py` | 在 macOS 上常駐：`simulator` 容器連進來就開 Gazebo、ArduSub，斷線就關 |
| `host/infer_server.py` | 在 macOS 上常駐：RF-DETR 推論 |
| `host/teleop_window.m`、`.plist` | 遙控視窗，`window.sh` 編譯、打開 |
| `host/OCRA.ttf` | 遙控視窗紅色橫幅的字型（OCR-A，John Sauter，公有領域，取自 Debian 的 `fonts-ocr-a` 1.0-12） |
| `box/` | 掛進容器的程式：`simulator.py`（代替 `sim/start.sh`）、`detector_remote.py`、`teleop_remote.py` |
| `tests/` | 遙控視窗的測試（`test_teleop_remote.py`，容器裡跑）、macOS 上程式的測試（`check_native.py`） |
| `plugins/hide_ogre_window.m` | 藏掉 `GUI=1` 時多跳出來的空白視窗，原因見檔頭 |
| `plugins/inet_ntoa.c` | 修掉 Gazebo 在 macOS 上跑幾分鐘後一直噴網路錯誤的問題，原因見檔頭 |
| `COLCON_IGNORE` | 讓 `colcon build` 不要把 `plugins/` 當成 ROS 套件 |

## 排錯

| 狀況 | 處理 |
|---|---|
| `連不到 Docker` | 打開 OrbStack |
| `unrecognized option` `--info`，或找不到 `deploy/mac` | 這個分支比 Mac 移植舊，先把 `main` 合併進來 |
| 等不到飛控、裁判沒反應 | `./down.sh` 再重跑；看 `deploy/mac/.native/supervisor.log`、`deploy/mac/compose.sh logs simulator` |
| `UDP 10317 被佔用` | 有別的容器在用 Gazebo 的埠：`./down.sh`，或停掉那個容器 |
| `git` 說沒同意 Xcode 授權 | 裝了 Xcode.app 之後要跑一次 `sudo xcodebuild -license`。這裡的腳本不受影響 |
| 偵測變慢 | Gazebo 和推論共用同一顆 GPU，CPU 也要留給 OrbStack；關掉其他吃資源的程式 |
| 任務莫名逾時 | 任務的逾時照真實時間算，電腦太忙時模擬會變慢（CAD 計算吃掉 9 核時只剩 0.57 倍速，`smoke_test` 轉向逾時）。`GUI=1` 時看視窗右下角的百分比，要接近 100% |
