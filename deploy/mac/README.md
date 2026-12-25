# 在 Mac（Apple 晶片）上跑模擬

跟 Ubuntu 上的 `deploy/sim` 是同一套東西：同一份 `src/`、同一份 Dockerfile、同一支 `mission.sh`。差別只在要用 GPU 的三樣改在 macOS 原生跑，因為 Docker 容器用不到 Mac 的 GPU：

```
macOS 原生（Metal）                         OrbStack 容器（Linux arm64，跟 Jetson 同架構）
  Gazebo（畫面、物理）    ── gz-transport ──  相機橋接、裁判、放球
  ArduSub SITL           ── MAVLink ───────  mavproxy → mavros → auv_adapter
  RF-DETR 推論（MPS）     ── TCP ───────────  object_detector、行為樹、rosbag、Foxglove
```

Linux、Jetson 的跑法不受影響。這個資料夾以外，只有 `deploy/jetson` 的 `sync.sh`、`pull.sh` 為了能在 Mac 上跑調整過（rsync 的選項）。

## 第一次

1. 裝 [OrbStack](https://orbstack.dev/download)（Docker），打開它。
2. 沒有編譯器的話：`xcode-select --install`。
3. 安裝原生的部分（約 4 分鐘，5 GB，全部裝在 `deploy/mac/.native`、`.pixi`，不動系統）：

```bash
deploy/mac/setup.sh
```

`pixi.toml`、`docker/sim.Dockerfile` 的 ArduPilot 版本改過之後再跑一次，只會重做有變的部分。

## 日常

以下在 `deploy/mac/` 底下執行。參數、環境變數（`WORLD`、`SEED`、`START`、`RECORD`、`UNDERWATER`…）跟 [`deploy/sim`](../../docs/sim/README.md) 完全一樣，紀錄也一樣在 `deploy/sim/logs/`。

```bash
WORLD=orca_pool.sdf ./mission.sh smoke_test                            # 動作測試，約 1 分鐘
SEED=7 WORLD=sauvc_final.sdf ./mission.sh gate_pass_yaw -p depth=1.0   # 決賽場地過門
START=drum WORLD=sauvc_final.sdf ./mission.sh drop_ball                # 投球
./run.sh                                                               # 只起模擬
SEED=7 ./referee_check.sh sauvc_final.sdf                              # 裁判驗收
./check.sh                                                             # push 之前：跑一遍 CI
./down.sh                                                              # 全部關掉（含 macOS 上的 Gazebo、推論服務）
```

看畫面：Foxglove 開 `ws://localhost:8765`（`mission.sh`、`run.sh` 會一起起來），影像選 `/detections/image/compressed`。要看 3D 場景就加 `GUI=1`，會開 macOS 原生的 Gazebo 視窗。

自己下 `docker compose` 指令時，先 `source deploy/mac/common.sh`（設好 `COMPOSE_FILE` 與 IP，bash、zsh 都可以）。

## push 之前

`./check.sh` 直接讀 [`.github/workflows/build.yml`](../../.github/workflows/build.yml)，在 `ros:humble` 容器裡同時跑每一步，約 2～3 分鐘（最久的是中斷、上鎖的測試，照真實時間等）；要有網路，每一步會自己裝套件。

- 新的 ROS、Python 相依加在 `docker/` 的 Dockerfile，不要只裝在 Mac 上。`pixi.toml` 只放 Mac 原生那三樣的東西。
- 改 `docker/perception-x86.Dockerfile`、`docker/perception-jetson.Dockerfile`、`gpus`、X11、`trtexec` 相關的東西，Mac 上測不到，要在 Ubuntu 或 Jetson 上確認。
- Mac 上通過不代表可以下水：實機仍照原本的流程在 Jetson 上測。

## 跟 Linux 不同的地方

| | Ubuntu 筆電 | Mac |
|---|---|---|
| Gazebo | apt 的 Gazebo Harmonic，x86，OpenGL | conda-forge 的 Gazebo Harmonic，arm64，Metal |
| ArduSub | `docker/sim.Dockerfile` 的 `ARDUPILOT_TAG` | 同一個 tag，用 clang 編 |
| 偵測 | PyTorch CUDA | PyTorch MPS、fp16（Jetson 也是 fp16），同一份權重、同版 rfdetr。`ORCA_MAC_FP32=1 ./mission.sh` 改回 fp32（要先 `./down.sh`） |
| `object_detector` 映像 | `orca-perception` | `orca-base` + [`box/detector_remote.py`](box/detector_remote.py)：節點是同一支 `detector.py`，只把模型換成遠端 |
| 鍵盤操控、`rqt_image_view`（`gui_tools`） | 有 | 沒有（要 X11），用 Foxglove 看 |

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
| `mission.sh`、`referee_check.sh`、`run.sh`、`down.sh`、`check.sh` | 上面的指令。前兩個呼叫 `deploy/sim` 的同名腳本 |
| `common.sh` | 共用：PATH、`COMPOSE_FILE`、查 OrbStack 內部網段的 IP、開關 supervisor |
| `compose.yaml` | 疊在 `deploy/sim/compose.yaml` 上，只寫不同的地方 |
| `host/supervisor.py` | 在 macOS 上常駐：`simulator` 容器連進來就開 Gazebo、ArduSub，斷線就關 |
| `host/infer_server.py` | 在 macOS 上常駐：RF-DETR 推論 |
| `box/` | 掛進容器的程式：`simulator.py`（代替 `sim/start.sh`）、`detector_remote.py` |
| `plugins/hide_ogre_window.m` | 藏掉 `GUI=1` 時多跳出來的空白視窗，原因見檔頭 |
| `COLCON_IGNORE` | 讓 `colcon build` 不要把 `plugins/` 當成 ROS 套件 |

## 排錯

| 狀況 | 處理 |
|---|---|
| `連不到 Docker` | 打開 OrbStack |
| 等不到飛控、裁判沒反應 | `./down.sh` 再重跑；看 `deploy/mac/.native/supervisor.log`、`docker compose logs simulator` |
| `UDP 10317 被佔用` | 有別的容器在用 Gazebo 的埠：`./down.sh`，或停掉那個容器 |
| `git` 說沒同意 Xcode 授權 | 裝了 Xcode.app 之後要跑一次 `sudo xcodebuild -license`。這裡的腳本不受影響 |
| 偵測變慢 | Gazebo 和推論共用同一顆 GPU，CPU 也要留給 OrbStack；關掉其他吃資源的程式 |
| 任務莫名逾時 | 任務的逾時照真實時間算，電腦太忙時模擬會變慢（CAD 計算吃掉 9 核時只剩 0.57 倍速，`smoke_test` 轉向逾時）。`GUI=1` 時看視窗右下角的百分比，要接近 100% |
