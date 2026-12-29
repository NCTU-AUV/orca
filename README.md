# orca

NCTU-AUV 參加 SAUVC（Singapore AUV Challenge）的自主水下載具 **Orca** 的軟體。控制、感知、模擬、模型訓練、飛控參數、部署設定都放在這一個 repo。

```
前視／底部相機 ──> cam_bridge／realsense2_camera ──> orca_perception ──> /detections ──┐
                                                                                     v
                                                   orca_mission（行為樹，py_trees）
                                                                                     │ /auv_control
                                                                                     v
                    ArduSub（AET-H743）<── mavros <── orca_bridge（auv_adapter）
                    姿態、定深內迴路、推力分配
```

姿態與定深的閉迴路、推力分配都交給飛控上的 ArduSub。上層（ROS 2 Humble）只送六自由度 effort、目標深度、目標航向，介面是 [`orca_msgs/AuvControl`](src/orca_msgs/msg/AuvControl.msg)。整體設計見 [docs/architecture.md](docs/architecture.md)。

## 日常指令

需求：Linux、Docker（含 compose plugin）、NVIDIA 驅動與 NVIDIA Container Toolkit，主機不用裝 ROS。第一次使用（RPi 端的設定、需求細節）和這裡沒列的指令見[文件](#文件)。

每個區塊從 repo 根目錄開始，照順序貼就能跑。實機與模擬的 `fc_adapter` 都綁 UDP 14551，不能同時跑。

### Jetson（AUV 獨自跑）

新機體用。程式在筆電上改，同步到 Jetson 跑；第一次設定見 [docs/jetson.md](docs/jetson.md)。

```bash
deploy/jetson/sync.sh                    # 筆電：程式同步到 Jetson（改了程式就要跑）
ssh -t orin                              # 進 Jetson，以下在 Jetson 上
cd ~/workspace/orca/deploy/jetson
./up.sh                                  # 開工：開場次、起服務、開始全程錄影，等飛控、相機、偵測就緒
./mission.sh                             # 過門（gate_pass）：列檢查清單、按 Enter，背景倒數 5 秒後開始（船要先在水裡放好）
./mission.sh gate_pass_yaw --delay 90    # 換一棵樹、倒數 90 秒（倒數時才拔線、放船下水）
./mission.sh gate_pass -p depth=0.5      # -p 覆寫樹的參數
./mission.sh qual_video                  # 拍資格影片：倒數 30 秒後開始，直走 5 m → 順時針轉 180° → 回 2 m → 停在水下等按 kill switch；不用相機
./mission.sh drop_ball                   # 投球：從看得到藍 drum 的地方出發（4～5 m 內），對準後放球
./mission.sh drop_test                   # 水下放球測試：下潛、停、放球，不用相機
./mission.sh flare_hit                   # 撞柱：從投完球的位置（藍 drum 正上方）出發，照水下通訊的順序撞，收不到用 R-Y-B
./stop.sh                                # 中止任務：上鎖，船浮上來
docker logs -f orca-mission              # 看任務的輸出（重新連上之後）
./mark.sh 第2趟                           # 插一筆標記
./down.sh                                # 收工：場次收尾再全部關掉
```

在筆電上（repo 根目錄），另開終端機：

```bash
ssh -X -t orin workspace/orca/deploy/jetson/teleop.sh   # 鍵盤遙控：開遙控就開始錄 rosbag、關掉就停止錄影並拉飛控 .BIN；視窗經 ssh 轉回筆電，網路線要接著
deploy/jetson/view.sh                    # 轉埠，Foxglove 開 ws://localhost:8765 看即時畫面（影像開 .../compressed）
deploy/jetson/pull.sh                    # 場次紀錄拉回筆電的 deploy/jetson/logs/session/
```

拔線後沒辦法中止，只能靠樹的逾時和 kill switch（拿掉磁鐵）。任務結束、逾時、出錯都會上鎖，船浮上來。

- 投球（`drop_ball`、`drop_test`）預設不等放球機構回報：放球時在 `/ball_dropper/command` 發 `false`，發完就當成放了。有 `ball_dropper` 回報時加 `-p confirm_drop=true`，開始前會等它回報吸住、放球後確認放開。
- 撞柱的搜尋路線、範圍（`legs_first`、`arena_origin`、`arena_bounds`）照決賽場地寫的。在自己的水池單獨跑要改，例如 `-p arena_origin=[0,0] -p arena_bounds=[-2,2,-0.5,7] -p "legs_first=[[0,5],[90,4],[-90,8]]"`（船頭朝 +y、右舷 +x，單位 m），見 [flare_hit.yaml](src/orca_mission/trees/flare_hit.yaml)。
- 拍影片的距離是推算的，實機還沒校正，下水量過再調 `-p out_m=… -p back_m=…`。按完 kill switch 先 `./stop.sh`，再把 kill switch 恢復。

### RPi（暫時：遙控與水池測試）

飛控插在 RPi 上，只做鍵盤遙控、水池測試和紀錄，沒有相機、偵測、行為樹。QGC 照舊經 RPi 的 mavproxy 連飛控，可以同時開著。第一次設定見 [docs/rpi.md](docs/rpi.md)。

```bash
deploy/rpi/sync.sh                       # 筆電：程式同步到 RPi、順便對時（改了程式就要跑）
deploy/rpi/sync.sh --time                # 筆電：只對時（RPi 重開機後，開場次前）
ssh -t rpi                               # 進 RPi，以下在 RPi 上
cd ~/workspace/orca/deploy/rpi
./up.sh                                  # 開工：開場次、起服務、開始全程錄影，等飛控就緒
./pool_test.sh water_depth               # 定深測試；其他測試見 docs/rpi.md
./pool_test.sh water_heading             # 轉向測試
./mark.sh 第2趟                           # 插一筆標記
./down.sh                                # 收工：場次收尾（拉飛控 .BIN、轉 CSV）再全部關掉
```

在筆電上（repo 根目錄），另開終端機：

```bash
ssh -X -t rpi workspace/orca/deploy/rpi/teleop.sh       # 鍵盤遙控：開遙控就開始錄影、關掉就收尾場次並拉飛控 .BIN；網路線要接著
deploy/rpi/view.sh                       # 轉埠，Foxglove 開 ws://localhost:8765 看即時遙測
deploy/rpi/pull.sh                       # 場次紀錄拉回筆電的 deploy/rpi/logs/session/
```

### 實機（筆電＋RPi）

舊機體用：ROS 跑在筆電，RPi 轉接相機和飛控。

```bash
cd deploy/laptop
./up.sh                                  # 開工：開場次、起服務、開始全程錄影，等飛控、相機、偵測就緒
docker compose exec fc_adapter bash -ic 'ros2 topic echo --once --qos-durability volatile /mavros/state'   # 上岸檢查飛控，要看到 connected: true
./mission.sh                             # 過門（gate_pass），解鎖前列檢查清單、等 Enter
./mission.sh gate_pass_yaw               # 過門：下潛後先轉 yaw 對準門，再鎖航向
./mission.sh gate_pass -p depth=0.5 -p pass_s=6   # -p 覆寫樹的參數
./teleop.sh                              # 鍵盤遙控：開遙控就開始錄 rosbag、關掉就停止錄影（場次收尾），按鍵見 tools/teleop/keyboard.py 檔頭
./mark.sh 第2趟 surge 0.4                 # 插一筆標記（錄進 rosbag 和場次的 markers.csv）
./down.sh                                # 收工：場次收尾再全部關掉，不要直接 docker compose down
```

任何時候 Ctrl-C 都會上鎖，船浮上來。

電磁鐵吸放的岸上測試（在 Jetson 上、repo 根目錄，不經 ROS，步驟見 [檔頭](tools/hw_tests/magnet.py)）：

```bash
python3 tools/hw_tests/magnet.py --pin 31
```

推進器逐顆測試（在 RPi 或 Jetson 上、repo 根目錄，不經 ROS）：[motor_test.py](tools/hw_tests/motor_test.py) 走飛控 USB 的 if02，別跟 `fc_logs` 同時跑；轉馬達期間會暫停 `kill_switch`、`fc_adapter`。不帶參數只檢查、不解鎖，說明見 [檔頭](tools/hw_tests/motor_test.sh)：

```bash
tools/hw_tests/motor_test.sh                     # 唯讀：馬達→輸出對應、解鎖狀態、電壓
tools/hw_tests/motor_test.sh --motors 1-8        # 解鎖，M1→M8 依序以 1550 µs 轉 2 秒，再上鎖
```

### 模擬

```bash
cd deploy/sim
./mission.sh                             # 過門（gate_pass），資格賽場地；起模擬、等就緒、錄 rosbag、跑行為樹一次做完
./mission.sh gate_pass_yaw               # 過門：下潛後先轉 yaw 對準門，再鎖航向
./mission.sh gate_pass -p depth=0.5 -p pass_s=6   # -p 覆寫樹的參數
WORLD=sauvc_final.sdf ./mission.sh       # 決賽主場地
START=drum WORLD=sauvc_final.sdf ./mission.sh drop_ball   # 投球：從藍 drum 前方 4 m 出發
START=drop WORLD=sauvc_final.sdf ./mission.sh flare_hit   # 撞柱：從投完球的位置（藍 drum 正上方）出發
GUI=0 ./mission.sh                       # 不開 Gazebo 視窗
./run.sh                                 # 只起模擬（空池），手動操控用；前景執行，Ctrl-C 結束
WORLD=sauvc_qual.sdf ./run.sh            # 只起模擬，有門、相機與偵測
docker compose --profile vision down     # 全部關掉（只打 docker compose down 不會停相機和偵測）
```

每次 `./mission.sh` 都會重開 `simulator`，船回到出發位置。

### 跑的時候（實機、模擬都一樣）

另開終端機，在 `deploy/laptop` 或 `deploy/sim` 底下：

```bash
xhost +SI:localuser:root                 # 開視窗的工具要先跑一次；模擬的 run.sh、mission.sh 開 Gazebo 視窗時已經跑過
docker compose run --rm gui_tools python3 /orca/tools/teleop/keyboard.py   # 模擬的鍵盤操控（實機用 teleop.sh，才會先開始錄影）
docker compose run --rm gui_tools ros2 run rqt_image_view rqt_image_view /detections/image   # 看畫好偵測框的畫面，左上的下拉選單可以換影像
docker compose --profile mission run --rm mission py-trees-tree-watcher    # 看行為樹每個節點的狀態
docker compose logs -f fc_adapter        # mavros、auv_adapter 的輸出
```

- 同一時間只能有一個程式發 `/auv_control`：行為樹、鍵盤擇一。
- QGroundControl 開著就會自動連上（UDP 14550），joystick 要關掉，否則跟 mavros 的搖桿指令打架。

### 紀錄

- **實機**：`deploy/laptop/logs/session/<場次>/`，一次下水（`./up.sh` 到 `./down.sh`）一個資料夾，全程 rosbag、標記、行為樹的 CSV、飛控參數都在裡面。詳見 [docs/laptop-rpi-relay.md](docs/laptop-rpi-relay.md#紀錄)。
- **模擬**：`deploy/sim/logs/`，`./mission.sh` 每跑一次，在 `mission/`（CSV）、`bag/`（rosbag）、`referee/`（裁判的事件）各留一份，名稱都是 `<樹>_<時間>`。詳見 [docs/sim/README.md](docs/sim/README.md#紀錄)。
- rosbag 用 [Foxglove](https://foxglove.dev) 開 `.mcap`，layout 在 [`tools/foxglove/orca_mission_v2.json`](tools/foxglove/orca_mission_v2.json)。

## 文件

| 要看什麼 | 文件 |
|---|---|
| Jetson：第一次設定、TensorRT、任務怎麼在背景跑、實測數字、踩過的坑 | [docs/jetson.md](docs/jetson.md) |
| RPi（暫時：遙控與水池測試）：第一次設定、水池測試、時鐘、kill switch、跟 QGC 共用飛控 | [docs/rpi.md](docs/rpi.md) |
| 實機（筆電＋RPi）：RPi 端的設定、啟動與收工流程、紀錄，以及不常用的指令（水池測試、切片、飛控 `.BIN`） | [docs/laptop-rpi-relay.md](docs/laptop-rpi-relay.md) |
| 模擬：需求、世界、服務，不常用的指令（隨機佈局、水下效果、水池測試）、驗收、排錯 | [docs/sim/README.md](docs/sim/README.md) |
| SAUVC 2027 的場地、道具、計分、偵測驗證的結果 | [docs/sim/world-2027.md](docs/sim/world-2027.md) |
| 行為樹：架構、怎麼寫一棵樹、參數 | [src/orca_mission/README.md](src/orca_mission/README.md) |
| 自己寫上層控制：以 20 Hz 發 `/auv_control`（欄位見 [`AuvControl.msg`](src/orca_msgs/msg/AuvControl.msg) 的註解），下水時呼叫 `/auv_adapter/zero` 歸零 | [docs/architecture.md](docs/architecture.md) |
| 不經 ROS 直接跑偵測模型、重新訓練、匯出 ONNX | [ml/rfdetr/README.md](ml/rfdetr/README.md) |
| 改飛控參數：實機改完存回 `real.parm`，影響控制的參數同步到 `sitl.parm` | [firmware/ardusub/README.md](firmware/ardusub/README.md) |
| 舊的計畫書、需求書（已完成，只留參考） | [docs/archive/](docs/archive/) |

## 資料夾

| 路徑 | 內容 |
|---|---|
| `src/` | ROS 2 package（colcon workspace） |
| `src/orca_msgs/` | 自訂介面。所有 package 都依賴它，改介面時相關程式在同一個 commit 一起改 |
| `src/orca_bridge/` | `/auv_control` → mavros → ArduSub；mavros 設定依連線方式分成 `rpi_relay`、`sitl`、`serial` |
| `src/orca_cam_bridge/` | 接收 RPi 轉出的相機影像，發布成跟 `realsense2_camera` 一樣的 topic（只有 RPi 轉接時用） |
| `src/orca_perception/` | 物件偵測節點（RF-DETR），前視、底部相機共用一個模型；筆電用 PyTorch，Jetson 用 TensorRT |
| `src/orca_mission/` | 行為樹決策層：任務流程寫在 `trees/*.yaml`（旁邊有產生出來的流程圖 `.md`），見 [README](src/orca_mission/README.md) |
| `src/orca_safety/` | 安全節點。目前只有 kill switch（`kill_switch`）：讀霍爾感測器（GPIO），磁鐵移開就讓飛控上鎖，只在 Jetson 上跑 |
| `src/orca_actuators/` | 致動器：放球的電磁鐵（`ball_dropper`，Jetson 40-pin GPIO），見 [README](src/orca_actuators/README.md) |
| `src/orca_dvl/` | DVL（Nortek DVL1000）的驅動（`dvl_node`）：底部追蹤資料 → `/dvl/depth`（壓力換算的深度）等，只在 Jetson 上跑，見 [README](src/orca_dvl/README.md) |
| `src/orca_session/` | 場次紀錄的共用部分：紀錄放哪裡、標記（`/session/marker`、`markers.csv`）、飛控參數快照、rosbag 切片。實機的 `deploy/laptop/*.sh` 透過 [`deploy/common.sh`](deploy/common.sh) 使用 |
| `sim/` | Gazebo 世界與模型、自寫的 gz 外掛、SITL 啟動腳本 |
| `firmware/ardusub/` | 飛控參數：實機快照、SITL |
| `ml/` | 模型訓練的 notebook、設定、下載權重的腳本。權重放在 GitHub Releases，資料集不放進 repo |
| `docker/` | 各 image 的 Dockerfile |
| `deploy/` | 每種跑法一個資料夾：compose 與機器上的服務設定。`deploy/common.sh` 是各跑法的腳本共用的函式（等待就緒、場次） |
| `tools/` | 水池測試腳本、鍵盤操控（`teleop/keyboard.py`）、系統辨識（`sysid/`）、CAD 轉模擬網格（`cad/`）、假的 DVL（`dvl/`）等不屬於 ROS package 的工具 |
| `docs/` | 架構、操作、排錯紀錄；`docs/archive/` 是已完成的計畫書、需求書 |

之後會加的 package（用到時再建）：`orca_safety` 再加漏水、電池、節點看門狗；`orca_localization`、`orca_description`（URDF、TF）、`orca_bringup`（同一台機器上多個節點的 launch）。

## 開發

```bash
cd src/orca_mission
python3 -m pytest test                   # 行為樹測試：含用簡化模型跑完整過門的情境，CI 也會跑；要有 py_trees（或在 mission 容器裡跑）
```

- `src/` 會掛進容器，而且 workspace 用 `--symlink-install` build，改 `.py` 之後重開該服務就生效。改了 `.msg`、`package.xml`、`setup.py` 或 Dockerfile 才要 `docker compose build`。
- 同一台電腦上的 ROS 節點都用 `ROS_LOCALHOST_ONLY=1`。要跟別的 ROS 系統隔開（例如同時有人在跑），設不同的 `ROS_DOMAIN_ID`。

## 授權

[Apache-2.0](LICENSE)
