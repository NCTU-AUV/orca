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

Mac（Apple 晶片）、Ubuntu 筆電都用同一套，都在 `deploy/` 底下。電腦是哪一種由腳本自己判斷；**沒寫 `sim` 就是操作真船**，一開始會印出「現在操作的是：…」。

| 要做什麼 | 真船（Jetson） | 模擬 |
|---|---|---|
| 先把容器開起來（不錄影、船不會動） | `deploy/up.sh` | `deploy/up.sh sim`（會開 Gazebo） |
| 鍵盤操控 | `deploy/teleop.sh` | `deploy/teleop.sh sim` |
| 自己跑任務 | `deploy/mission.sh gate_pass` | `deploy/mission.sh sim gate_pass` |
| 中止、上鎖，船浮上來 | `deploy/stop.sh` | `deploy/stop.sh sim` |
| 看畫面 | `deploy/view.sh` | `deploy/view.sh sim` |
| 紀錄拉回來、放在哪裡 | `deploy/logs.sh` | `deploy/logs.sh sim` |
| 收工，全部關掉 | `deploy/down.sh` | `deploy/down.sh sim` |
| 把這台的程式更新到船上 | `deploy/update.sh` | 不用 |
| 現在是什麼狀態 | `deploy/status.sh` | `deploy/status.sh sim` |

- `up.sh` 可以不跑：`teleop.sh`、`mission.sh` 發現沒開會自己開。先跑的好處是船放下水之前就知道哪裡沒接好，之後開始任務也快。錄影從鍵盤或任務開始時才開始。
- 真船 `up.sh` 起來之後，設備（飛控、kill switch、相機、偵測、放球機構）會一直在背景檢查，隨時用 `deploy/status.sh` 看。`mission.sh` 直接看結果，馬上就能按 Enter；這個任務要用的還沒好、中途斷線都會印出來，好了才能啟動。
- 新電腦先跑 `deploy/setup.sh`，它會檢查缺什麼、告訴你怎麼裝。
- 每一支加 `--help` 都有完整的用法，不會真的做事。
- 舊機體（筆電＋RPi）把 `sim` 換成 `old`，只能在 Ubuntu 筆電上，例如 `deploy/teleop.sh old`。
- `ssh` 進 Jetson 之後直接跑也可以，操作的就是它自己。只有鍵盤操控、看畫面要在筆電上跑，因為船上沒有螢幕。
- 真船沒接相機時，`up.sh`、`teleop.sh` 加 `--no-camera`：不起相機和偵測，也不等它們。
- 岸上測試不想放磁鐵時，先跑 `deploy/up.sh --no-kill-switch` 停用 kill switch，**拿開磁鐵不會停船**。再跑一次 `deploy/up.sh` 就恢復，下水前一定要做，見 [docs/jetson.md](docs/jetson.md#停用-kill-switch)。
- 船在 `~/.ssh/config` 裡不叫 `orin` 的話，前面加 `JETSON=<名稱>`。

給人跑的只有 `deploy/` 這一層。底下的 `jetson/`、`laptop/`、`sim/`、`mac/` 是各環境不一樣的部分（`env.sh`、`compose.yaml`、紀錄），`lib/` 是共用的，不用直接跑。以前放在那幾個資料夾裡的指令都拿掉了，換成：

| 以前 | 現在 |
|---|---|
| `deploy/jetson/` 的 `up.sh`、`mission.sh`、`teleop.sh`、`stop.sh`、`down.sh`… | `deploy/` 的同名指令，在 Jetson 上或在筆電上跑都可以。`up.sh` 不再錄影，要的話加 `--record` |
| `deploy/jetson/sync.sh`、`pull.sh` | `deploy/update.sh`、`deploy/logs.sh all` |
| `deploy/laptop/` 的 | `deploy/` 的同名指令後面加 `old` |
| `deploy/sim/run.sh`、`mission.sh` | `deploy/up.sh sim`、`deploy/mission.sh sim`；`WORLD=`、`SEED=`、`START=` 改成 `--world`、`--seed`、`--start`（原本的寫法也還能用） |
| `deploy/sim/referee_check.sh`、`detect_sweep.sh` | `sim/tests/referee_check.sh`、`tools/sim_detect/detect_sweep.sh` |

目前在 Mac 上跑過真的模擬；Ubuntu 筆電和真的 Jetson 只用假的連線測過，**第一次接真船請先不裝槳、在岸上試**。

### 鍵盤操控

```bash
deploy/teleop.sh sim                     # 模擬：自己開 Gazebo（資格賽場地）、等飛控就緒，再開視窗
deploy/teleop.sh sim --world pool        # 換場地：pool 空池、qual 資格賽、final 決賽
deploy/teleop.sh                         # 真船：起服務、開始錄影，再開視窗；網路線要接著
deploy/teleop.sh --gain 0.4              # 一開始的力道（預設 0.3）
```

視窗裡：`Z` 歸零 → `3` 定深（或 `2` 穩定姿態）→ `Enter` 解鎖。`W`/`S` 前後、`A`/`D` 左右、`Q`/`E` 轉向、`R`/`F` 上下，空白鍵上鎖，`-`/`=` 調力道（一次 5%）。`1` MANUAL 模式推進器不出力。其他按鍵見 [`keyboard.py`](tools/teleop/keyboard.py) 檔頭。

關掉視窗就會上鎖；真船同時停止錄影、拉飛控紀錄。模擬會留著，下次幾秒就接上。

### 自己跑任務

```bash
deploy/mission.sh gate_pass              # 過門：列檢查清單、按 Enter，倒數 60 秒後開始；倒數時拔線、放船下水
deploy/mission.sh gate_pass_yaw --delay 90   # 過門，下潛後先轉頭找門、平移到門前面；倒數 90 秒
deploy/mission.sh gate_pass -p depth=0.5     # -p 覆寫任務的參數，可以寫很多次
deploy/mission.sh avoid_test             # 只測避障，不過門：船頭朝紅色柱子、離約 3 m 出發，擋路就繞過去，繞完上浮；整趟往前約 4 m
deploy/mission.sh qual_video             # 拍資格影片：直走 5 m → 順時針轉 180° → 回 2 m → 停在水下等按 kill switch；不用相機
deploy/mission.sh drop_ball              # 投球：轉頭找藍 drum（看不到就往前走再找），對準後直接開過去放球
deploy/mission.sh drop_ball_bucket       # 投球，底部相機用桶子模型對準圓心：從過門之後的位置出發，看不到藍桶就先去綠墊左右平移找
deploy/mission.sh bucket_hold_test       # 測底部相機的對準，小桶（寬 17 cm）、潛 10 cm：從盆子正上方開始，維持對準 3 分鐘（-p hold_s=…），用手推開看它回不回得來；不放球
deploy/mission.sh bucket_hold_test_big   # 同上，大桶（寬 38 cm）、不下潛，浮在水面
deploy/mission.sh drop_test              # 水下放球測試：下潛、停、放球，不用相機
deploy/mission.sh flare_hit              # 撞柱：從投完球的位置（藍 drum 正上方）出發，照水下通訊的順序撞，收不到用 R-Y-B
deploy/mission.sh flare_single           # 撞柱測試，只撞一支：離 flare 約 2 m（認得到柱子的距離內）出發，轉頭找、往前走並轉 yaw 把柱子放在畫面中間，離開畫面後再往前 6 秒（-p ram_s=…）；不管顏色，橘色也撞，-p flare=red_flare 只撞紅的
deploy/mission.sh flare_single_avoid     # 同上，但只撞紅黃藍；途中橘色柱子擋路就繞過去，再重新轉頭找柱子。下水建議加 -p flare=red_flare 或 blue_flare（橘色可能被認成黃的）

deploy/mission.sh sim gate_pass                    # 模擬，資格賽場地；每次船都回到出發位置，會錄 rosbag
deploy/mission.sh sim drop_ball --start drum       # 模擬，決賽場地，從藍 drum 前方 4 m 出發
deploy/mission.sh sim drop_ball_bucket --start before_drop   # 模擬，決賽場地，從綠墊前方 5.5 m 出發
deploy/mission.sh sim flare_hit --start drop       # 模擬，決賽場地，從投完球的位置出發
deploy/mission.sh sim flare_single --start flare   # 模擬，決賽場地，從一支 flare 旁邊 1.8 m 出發
deploy/mission.sh sim flare_single_avoid --start flare_avoid -p flare=yellow_flare   # 模擬，離黃色 flare 4 m 出發，橘色搬到中間擋路
deploy/mission.sh sim gate_pass --world final --seed 7   # 決賽場地的隨機佈局，同一個數字佈局一樣
deploy/mission.sh sim smoke_test --world pool      # 動作測試，空池
```

**中止**：Ctrl-C，或另一個終端機跑 `deploy/stop.sh`。兩種都會上鎖，船浮上來。真船拔掉網路線之後兩種都沒用，任務會繼續跑，只能靠任務的逾時和 kill switch（拿掉磁鐵）。任務結束、逾時、出錯都會自己上鎖。

- 投球（`drop_ball`、`drop_test`）預設不等放球機構回報：放球時在 `/ball_dropper/command` 發 `false`，發完就當成放了。有 `ball_dropper` 回報時加 `-p confirm_drop=true`，開始前會等它回報吸住、放球後確認放開。
- 撞柱的搜尋路線、範圍（`legs_first`、`arena_origin`、`arena_bounds`）照決賽場地寫的。在自己的水池單獨跑要改，例如 `-p arena_origin=[0,0] -p arena_bounds=[-2,2,-0.5,7] -p "legs_first=[[0,5],[90,4],[-90,8]]"`（船頭朝 +y、右舷 +x，單位 m）；池深不是 2 m 時，還要改 [orca.yaml](src/orca_mission/config/orca.yaml) 的 `odometry.floor`，深度用 `-p depth=…` 調。見 [flare_hit.yaml](src/orca_mission/trees/flare_hit.yaml)。
- 拍影片的距離是推算的，實機還沒校正，下水量過再調 `-p out_m=… -p back_m=…`。按完 kill switch 先 `deploy/stop.sh`，再把 kill switch 恢復。

### 更新船上的程式

程式在筆電上改，不要直接在 Jetson 上改。`deploy/update.sh` 會先列出船上哪些檔案會被蓋掉、刪掉，輸入 `y` 才更新；紀錄不會動。偵測模型不會跟著換：船上的跟這台的不一樣時會列出各是哪一版，輸入 `m` 才換成這台的。開遙控、跑任務時發現船上的程式跟這台不一樣，也會先提醒。

### 不常用的

只有真船用得到（舊機體後面加 `old`），一樣在筆電上或在 Jetson 上跑都可以：

| 指令 | 做什麼 |
|---|---|
| `deploy/mark.sh 第2趟` | 在正在錄的紀錄裡插一筆標記 |
| `deploy/slice.sh --match <標記的文字>` | 從場次的 rosbag 切出一段（在筆電上先 `deploy/logs.sh`） |
| `deploy/fc_logs.sh list` | 飛控 SD 卡上的 `.BIN`：列出、補拉、轉 CSV。平常收尾時會自己做 |
| `deploy/pool_test.sh water_depth` | 水池測試腳本，先 `deploy/up.sh --record` |
| `deploy/qgc.sh enable` | 岸上的 QGC 經 Wi-Fi 連飛控（只有 Jetson） |
| `deploy/autostart.sh enable` | Jetson 開機自動起服務（只有 Jetson） |

- 同一時間只能有一個程式控制船：任務、鍵盤擇一。同一台筆電上，模擬和舊機體不能同時開（都綁 UDP 14551）。
- QGroundControl 開著就會自動連上模擬和舊機體（UDP 14550），joystick 要關掉，否則跟 mavros 的搖桿指令打架。真船要先 `deploy/qgc.sh enable` 一次，見 [docs/jetson.md 的「QGC」](docs/jetson.md#qgc)。
- 沒有深度計（或它壞了）也要下水時，有兩支水池測試，說明見 [docs/jetson.md](docs/jetson.md#沒有深度計的水池測試)。
- 舊機體上岸檢查飛控，在 `deploy/laptop` 底下，要看到 `connected: true`：`docker compose exec fc_adapter bash -ic 'ros2 topic echo --once --qos-durability volatile /mavros/state'`

在 `deploy/laptop` 或 `deploy/sim` 底下（Mac 把 `docker compose` 換成 `deploy/mac/compose.sh`）：

```bash
docker compose --profile mission run --rm mission py-trees-tree-watcher    # 看行為樹每個節點的狀態
docker compose logs -f fc_adapter        # mavros、auv_adapter 的輸出
```

電磁鐵吸放的岸上測試（在 Jetson 上、repo 根目錄，不經 ROS，步驟見 [檔頭](tools/hw_tests/magnet.py)）：

```bash
python3 tools/hw_tests/magnet.py --pin 31
```

推進器逐顆測試（在 Jetson 上、repo 根目錄，不經 ROS）：走飛控 USB 的 if02，別跟 `fc_logs` 同時跑。不帶參數只檢查、不解鎖。**轉的時候會暫停 `kill_switch` 和 `fc_adapter`，這段時間 kill switch 沒有作用**，只在岸上用；有任務、鍵盤操控、水池測試在跑就不做。說明見 [檔頭](tools/hw_tests/motor_test.sh)：

```bash
tools/hw_tests/motor_test.sh                     # 唯讀：馬達→輸出對應、解鎖狀態、電壓
tools/hw_tests/motor_test.sh --motors 1-8        # 解鎖，M1→M8 依序以 1550 µs 轉 2 秒，再上鎖
```

### 紀錄

- **真船（Jetson）**：`deploy/logs.sh` 拉回這台電腦的 `deploy/jetson/logs/session/<場次>/`，內容跟下面的舊機體一樣。加 `all` 是全部，不加是最近的一次。
- **舊機體**：`deploy/laptop/logs/session/<場次>/`，一次下水（開工到收工）一個資料夾，全程 rosbag、標記、行為樹的 CSV、飛控參數都在裡面。詳見 [docs/laptop-rpi-relay.md](docs/laptop-rpi-relay.md#紀錄)。
- **模擬**：`deploy/sim/logs/`，`deploy/mission.sh sim` 每跑一次，在 `mission/`（CSV）、`bag/`（rosbag）、`referee/`（裁判的事件）各留一份，名稱都是 `<樹>_<時間>`。詳見 [docs/sim/README.md](docs/sim/README.md#紀錄)。
- rosbag 用 [Foxglove](https://foxglove.dev) 開 `.mcap`，layout 在 [`tools/foxglove/orca_mission_v2.json`](tools/foxglove/orca_mission_v2.json)。

## 文件

| 要看什麼 | 文件 |
|---|---|
| Jetson：第一次設定、TensorRT、任務怎麼在背景跑、實測數字、踩過的坑 | [docs/jetson.md](docs/jetson.md) |
| 實機（筆電＋RPi）：RPi 端的設定、啟動與收工流程、紀錄，以及不常用的指令（水池測試、切片、飛控 `.BIN`） | [docs/laptop-rpi-relay.md](docs/laptop-rpi-relay.md) |
| 模擬：需求、世界、服務，不常用的指令（隨機佈局、水下效果、水池測試）、驗收、排錯 | [docs/sim/README.md](docs/sim/README.md) |
| Mac（Apple 晶片）：安裝、跑模擬、鍵盤操控（模擬、Jetson）、分析工具、測試 | [deploy/mac/README.md](deploy/mac/README.md) |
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
| `src/orca_session/` | 場次紀錄的共用部分：紀錄放哪裡、標記（`/session/marker`、`markers.csv`）、飛控參數快照、rosbag 切片。真船的指令透過 [`deploy/lib/session.sh`](deploy/lib/session.sh) 使用 |
| `sim/` | Gazebo 世界與模型、自寫的 gz 外掛、SITL 啟動腳本 |
| `firmware/ardusub/` | 飛控參數：實機快照、SITL |
| `ml/` | 模型訓練的 notebook、設定、下載權重的腳本。權重放在 GitHub Releases，資料集不放進 repo |
| `docker/` | 各 image 的 Dockerfile |
| `deploy/` | 日常指令（`up.sh`、`teleop.sh`、`mission.sh`…），所有環境共用同一套 |
| `deploy/lib/` | 指令共用的部分：判斷環境（[`target.sh`](deploy/lib/target.sh)，架構寫在檔頭）、容器、場次、連到船上 |
| `deploy/jetson/`、`laptop/`、`sim/`、`mac/` | 每個環境一個資料夾：`env.sh`（這個環境怎麼起、怎麼遙控、怎麼跑任務）、`compose.yaml`、紀錄。要改某個環境的行為就改它的 `env.sh` |
| `tools/` | 水池測試腳本、鍵盤操控（`teleop/keyboard.py`）、系統辨識（`sysid/`）、CAD 轉模擬網格（`cad/`）等不屬於 ROS package 的工具 |
| `docs/` | 架構、操作、排錯紀錄；`docs/archive/` 是已完成的計畫書、需求書 |

之後會加的 package（用到時再建）：`orca_safety` 再加漏水、電池、節點看門狗；`orca_localization`、`orca_description`（URDF、TF）、`orca_bringup`（同一台機器上多個節點的 launch）。

## 開發

測試在 mission 容器裡跑（容器沒有網路，碰不到真的 `fc_adapter`）。`-w` 是 package 的資料夾，最後的 `test` 是裡面的測試資料夾：

```bash
docker run --rm --init --network none -v "$PWD:/repo:ro" -v "$PWD/src:/opt/orca_ws/src:ro" \
  -w /repo/src/orca_mission orca-mission python3 -m pytest -p no:cacheprovider test
```

- 有測試的：`src/orca_mission`（行為樹，含用簡化模型跑完整的任務）、`src/orca_bridge`（`auv_adapter`、`bridge.sh` 的上鎖）、`src/orca_safety`（kill switch）、`src/orca_session`（場次紀錄）、`src/orca_perception`（偵測的前處理）、`src/orca_cam_bridge`（RPi 轉接的影像斷線重連），以及 `tools`（鍵盤操控、水池測試收尾時的上鎖確認，測試資料夾是 `tests`）。`sim/tests/` 的見 [docs/sim/README.md](docs/sim/README.md#驗收與偵測驗證)，`deploy/` 指令的見 [`test_scripts.sh`](deploy/tests/test_scripts.sh) 檔頭。
- CI（[`build.yml`](.github/workflows/build.yml)）每次 push 都會跑這些，加上所有 `.py`、`.sh` 的語法。自己的電腦上缺 ROS 套件的測試會跳過，CI 上算失敗。Mac 上用 `deploy/mac/test.sh <測試檔>` 跑單一測試，push 之前用 `deploy/mac/check.sh` 跑一遍 CI 的步驟。
- `src/` 會掛進容器，而且 workspace 用 `--symlink-install` build，改 `.py` 之後重開該服務就生效。改了 `.msg`、`package.xml`、`setup.py` 或 Dockerfile 才要 `docker compose build`。
- 同一台電腦上的 ROS 節點都用 `ROS_LOCALHOST_ONLY=1`。要跟別的 ROS 系統隔開（例如同時有人在跑），設不同的 `ROS_DOMAIN_ID`。

## 授權

[Apache-2.0](LICENSE)
