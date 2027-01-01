# 筆電跑 ROS、RPi 轉接（舊機體）

ROS 2 節點全部跑在筆電，RPi 不跑 ROS，只負責把相機和飛控「接出來」。舊機體（CUAV V5）用這個做法；新機體的主電腦是 Jetson，見 [jetson.md](jetson.md)。

```
             RPi（不跑 ROS）                         筆電（deploy/laptop，ROS 2 Humble）
 D435i ─USB─> cam-relay  ──TCP 5600（筆電主動連）──> cam_bridge ─> /camera/camera/color/image_raw
                                                                       └> detector ─> /detections
 CUAV V5 ─USB─> mavproxy ──UDP 14560（udpin，筆電主動送）──> fc_adapter（mavros + auv_adapter）
                 └> bcast-relay → QGC（14550 廣播，不變）
```

兩條連線都由筆電發起，筆電不用開防火牆。筆電與 RPi 之間是 100 Mbps 的 USB 網卡，所以影像在 RPi 上先壓成 JPEG。

## RPi 端（只要做一次）

在筆電上執行，`rpi` 是 `~/.ssh/config` 裡 RPi 的名稱（可用 `RPI_HOST` 改）。`RPI_HOST` 只給 ssh 用，`front_camera` 連相機的位址另外用 `RPI_ADDR` 改（預設 10.42.0.1）；飛控的位址寫在 [`mavros_rpi_relay.yaml`](../src/orca_bridge/config/mavros_rpi_relay.yaml) 的 `fcu_url`，RPi 換了位址時兩個都要改：

```bash
cd deploy/rpi-relay
./deploy.sh                    # 放上 fc_logs.py，安裝 cam-relay 並設成開機自動跑（取代 realsense-web）
./deploy.sh fc-logs            # 只放上 fc_logs.py（拉飛控 .BIN 用），不動 cam-relay
./deploy.sh revert             # 改回 realsense-web
scp mavproxy-udpin.sh rpi: && ssh -t rpi sudo bash mavproxy-udpin.sh   # mavproxy 加 udpin 14560（要 sudo）
```

| 檔案 | 內容 |
|---|---|
| `cam_relay.py` | pyrealsense2 讀彩色影像 → JPEG → TCP。通訊協定寫在檔頭 |
| `cam-relay.service` | RPi 的使用者層級服務，跟 `realsense-web.service` 互斥（搶同一台相機） |
| `deploy.sh` | 部署 cam-relay、fc_logs.py |
| `mavproxy-udpin.sh` | 在 mavproxy.service 加 `--out=udpin:0.0.0.0:14560`，會先備份 unit |
| [`tools/fc_logs/fc_logs.py`](../tools/fc_logs/fc_logs.py) | 列出、下載飛控 SD 卡上的 `.BIN`（MAVFTP）。`deploy.sh` 複製到 RPi 的 `~/workspace/fc-logs/`，用 mavproxy-venv 的 pymavlink，筆電的 `down.sh`、`fc_logs.sh` 經 ssh 呼叫。Jetson 也用同一支（見 [jetson.md](jetson.md#飛控的-bin)） |

RPi 上 mavproxy.service 的三個輸出：`udp:127.0.0.1:14570` 給 bcast-relay（QGC），`udpin:0.0.0.0:14560` 給筆電的 mavros，`udp:127.0.0.1:14551` 原本給 RPi 上的 mavros（容器已停用），現在給 `fc_logs.py` 用。同一時間只能有一個程式綁 14551。

遙測頻率不在 RPi 設：mavproxy 沒給 `--streamrate`，預設每 15 秒對飛控送一次 `REQUEST_DATA_STREAM` 要 4 Hz，但飛控設了 `MAV1_OPTIONS 4`，會忽略它（見「紀錄」的「遙測頻率」）。

## 筆電端

日常的指令（鍵盤、任務、中止、看畫面、收工）在 [README 的「日常指令」](../README.md#日常指令)，用 `deploy/` 底下那幾支、後面寫 `old`，例如 `deploy/up.sh old`。這份文件裡的 `up.sh`、`mission.sh`、`down.sh` 都是指它們。不常用的：

```bash
ml/rfdetr/fetch_weights.sh                 # 下載偵測模型權重（沒有權重時 up.sh 也會自己下載）
deploy/up.sh old --build                   # 不管指紋，全部重 build；映像有變的容器重開
deploy/up.sh old --record                  # 起服務，順便開始錄影。跑水池測試之前用
deploy/pool_test.sh old water_depth        # 水池測試：定深，預設 0.15 → 0.20 → 0.10 m；深度可以接在後面，例如 water_depth 0.1 0.2
deploy/pool_test.sh old water_heading      # 水池測試：定深 0.15 m，航向 90 → 0 → −90 → 0°；角度可以接在後面，例如 water_heading 45 0
deploy/pool_test.sh old water_mission      # 水池測試：下潛到 0.30 m、鎖航向停 15 秒、上鎖（直走、轉 180° 暫時註解掉了，見下面）
deploy/slice.sh old --match gate_pass_20261120_101500   # 從場次的 rosbag 切出一次任務（mission.sh 結束時會印出這行）
deploy/fc_logs.sh old csv                  # 把這個場次的飛控 .BIN 轉成帶 ROS 時間的 CSV（down.sh 會自動做；見「飛控的 DataFlash」）
deploy/fc_logs.sh old est                  # 估每顆推進器的推力、電流、轉速（down.sh 會自動做；見「飛控的 DataFlash」）
```

直接用 `docker compose` 的在 `deploy/laptop/` 底下跑：

```bash
docker compose up -d front_camera object_detector   # 只跑影像與偵測（飛控沒接時）
docker compose logs -f object_detector     # 每 5 秒印 fps 與延遲
docker compose run --rm gui_tools ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw   # 相機的原始影像
```

- 水池測試腳本是 `tools/pool_tests/water_*.py`，要先 `deploy/up.sh old --record`。開頭會列檢查清單、歸零（以浮在水面時的深度與航向為 0），CSV 寫進場次資料夾。目標深度的上限 0.50 m（`water_common.py` 的 `MAX_DEPTH`）只是軟體的限制，不是池深，池子比較淺時要自己給小一點的深度。
- `water_mission.py` 的直走、轉 180°、走回來在 `body()` 裡註解掉了。要打開的話，先看 `FORWARD_S`（每段 10 秒）跟池子的長度合不合。
- 中止水池測試：Ctrl-C；關掉終端機也會中止、上鎖。
- 鍵盤操控時按 M 插標記。
- 上岸檢查飛控時（不要解鎖），QGC 也要同時連得上。README 的指令加了 `--qos-durability volatile`，不加的話，印出來的可能是幾秒前的舊狀態（見「踩過的坑」）。

### 啟動與收工流程（`up.sh`、`mission.sh`、`down.sh`）

- `up.sh`：沒有權重就先下載 → 映像不存在或過期才 build → 起 `front_camera`、`object_detector`、`fc_adapter`、`marker_log` → 等飛控連線（60 秒）、相機（60 秒）、偵測（300 秒）。已經在跑、映像沒換的容器不重開，mavros 的連線不會斷。不錄影、不起 `mission`。
- `up.sh --record`：除了上面的，再決定場次（見「紀錄」）、起 `recorder`，等開始錄影（30 秒）→ 新場次的話拍飛控參數快照（順便檢查失聯上鎖、推力大小那幾個參數，不對會印警告，不擋）、記下飛控 SD 卡上已有的 `.BIN`、插「場次開始」標記。`mission.sh`、`teleop.sh` 會自己先做這一步。
- 「過期」是指映像的 `orca.build-hash` label 跟 [`docker/build-hash.sh`](../docker/build-hash.sh) 現在算出來的不同：改了 Dockerfile、`package.xml`、`setup.py`、msg，或 `src/` 新增、刪除、改名檔案才會重 build；改 `.py`、樹的 yaml 不會（`src/` 掛進容器，重跑任務就生效）。要強制重 build 用 `up.sh --build`。
- 模擬跟實機共用映像，build 時也會蓋上同樣的指紋，跑過模擬再回來跑實機不會白 build。
- `mission.sh [樹] [-p 變數=值 ...]`：先做 `up.sh --record`（已經有場次就沿用）→ 跑行為樹（列檢查清單、等 Enter）→ 樹結束、上鎖、船浮上水面 → 印出切出這次任務的指令。開始、結束都會插標記。
- `down.sh`：場次收尾（插「場次結束」標記、停 `recorder` 並確認每個 bag 都有收尾 → 各容器的終端輸出存成 `containers.log` → 拍結束時的飛控參數快照 → 記下收尾方式、刪掉 `current`）→ 拉這個場次的飛控 `.BIN`、算飛控時間對照（見「飛控的 DataFlash」）→ `docker compose down`（所有 profile）。
- 改了 `compose.yaml` 要套用到已經在跑的容器：`docker compose up -d <服務>`。

## 紀錄

一次下水的全部紀錄放在一個場次（session）資料夾：第一次 `mission.sh`（或 `up.sh --record`）開始，`down.sh` 結束。中間不管跑行為樹、水池測試，還是只在岸上調東西，rosbag 都在錄。例外是鍵盤遙控：`teleop.sh` 開遙控時開始（或沿用）場次，關掉遙控就停止錄影、場次收尾（容器不關），所以一次遙控一個場次。

路徑都在 `deploy/laptop/logs/session/` 底下，`current` 是目前場次的名稱（場次名稱是開始時間）：

| 路徑 | 內容 | 誰寫的 |
|---|---|---|
| `<場次>/bag_<時間>/` | 全程 rosbag（MCAP），每 5 分鐘一個 `.mcap`。recorder 每次啟動（包括出錯後自動重開）開一個新資料夾 | `recorder` |
| `<場次>/markers.csv` | 標記：時間、來源、內容 | `marker_log` |
| `<場次>/mission/<樹>_<時間>.csv` | 行為樹的紀錄（20 Hz） | `mission.sh` |
| `<場次>/pool_tests/<腳本>_<時間>.csv` | 水池測試腳本的紀錄（5 Hz） | `pool_test.sh` |
| `<場次>/info/start.txt`、`git.txt`、`git.diff` | 開始時間、主機、開機 ID；開始時的 commit、`git status`、未提交的修改 | 開場次時 |
| `<場次>/info/fc_params_start.parm`、`fc_params_end.parm` | 開始、結束時的飛控參數，格式同 `firmware/ardusub/real.parm`，可以直接 diff | 開場次時、`down.sh` |
| `<場次>/info/fc_logs_start.txt`、`fc_logs_end.txt` | 開始、拉檔時飛控 SD 卡上的 `.BIN`（編號 大小），用來判斷哪些是這個場次的 | 開場次時、`down.sh` |
| `<場次>/info/fc_time.csv` | 飛控開機時間 → ROS 時間的對照 | `down.sh`（`orca_session fc_time`） |
| `<場次>/fc_logs/<編號>.BIN` | 這個場次的飛控 DataFlash | `down.sh` |
| `<場次>/fc_logs/<編號>/<類型>.csv` | `.BIN` 轉成的 CSV，多一欄 `ros_time` | `down.sh`，或 `fc_logs.sh csv` |
| `<場次>/fc_logs/<編號>/thrusters.csv` | 每顆推進器的推力、電流、轉速（估計，見「每顆推進器」） | `down.sh`，或 `fc_logs.sh est` |
| `<場次>/info/closed.txt` | 怎麼收尾的 | `down.sh`，或下一次開始錄影時補救 |
| `<場次>/containers.log` | 各容器的終端輸出 | `down.sh` |
| `<場次>/slices/<名稱>/` | 切出來的片段 | `slice.sh` |

這個版本之前的紀錄留在原處（`logs/bag/`、`logs/mission/`、`logs/fc_adapter/`，更早的在 `logs/bridge/`），不會搬動。

### 場次的開始與結束

- 開始錄影這一步會重複做（`mission.sh` 每次都做）。已經有場次、`recorder` 還在錄，就沿用。
- 沒有場次就開新的：記開始資訊和程式版本，起服務後拍參數快照、插「場次開始」標記。
- 沒用 `down.sh` 收尾（直接 `docker compose down`、重開機、斷電）的話，下一次開始錄影時會看到 `current` 還在，但 `recorder` 沒在錄（或開機 ID 不同），就先補做還能補的：停止錄影、確認 bag 收尾，飛控連上後補拍結束時的參數快照，寫進 `closed.txt`，再開新場次。容器的終端輸出這時已經沒了。
- 重開機後，`recorder`、`marker_log`（`restart: unless-stopped`）會自己起來，繼續錄進原本的場次，直到下一次開始錄影時把它收掉、開新場次。

### rosbag 錄什麼

- 除了未壓縮的影像（`sensor_msgs/Image`）和用不到的影像格式（`.../theora`、`.../compressedDepth`）以外的全部 topic：mavros、`/auv_control`、`/detections`、`/mission/status`、`/session/marker`、`/rosout`（節點的 log，包括鍵盤操控的模式切換、解鎖、歸零、GAIN 變化），以及原始 MAVLink（`/uas1/mavlink_source`）。
- 相機錄兩路 JPEG：RPi 送來的原始 JPEG（`/camera/camera/color/image_raw/compressed`，不重新壓縮），以及畫好框的 JPEG（`/detections/image/compressed`）。估計約 9 GB／小時：兩路 JPEG 實測每秒約 1.3 MB 和 1.1 MB（相機 30 fps 時），其他 topic 很小。相機改成 15 fps 後兩路 JPEG 約減半，估計約 5 GB／小時，還沒實測。
- 要改錄哪些 topic 看 `compose.yaml` 的 `recorder`。
- mavros 的遙測（姿態、IMU、深度、馬達輸出、電池）是 20 Hz（見下面的「遙測頻率」）。bag 拿來看全貌、找段落、對照影像；系統辨識的主要資料是飛控的 DataFlash（`.BIN`）。

### 遙測頻率

- 由飛控參數決定：USB 通道（SERIAL0 = MAV1）的 `MAV1_RAW_SENS`、`EXT_STAT`、`RC_CHAN`、`POSITION`、`EXTRA1`、`EXTRA2`、`EXTRA3` 都是 20，加上 `MAV1_OPTIONS 4`（忽略 `REQUEST_DATA_STREAM`）。模擬的 `sitl.parm` 也一樣。
- 為什麼不在 RPi 的 mavproxy 設：mavproxy 每 15 秒對飛控送一次 `REQUEST_DATA_STREAM`（沒給 `--streamrate` 就是 4 Hz），QGC 連上時也會送它自己的頻率，mavproxy 照樣轉給飛控，最後送的那個生效。讓飛控忽略這些請求，頻率就只有一個來源，也跟著 `real.parm` 進版本控制。
- `MAV1_*` 只在飛控開機時套用（或收到 `REQUEST_DATA_STREAM` 時改掉）。實機改參數時先送了一次 `REQUEST_DATA_STREAM(ALL, 20)` 讓它當下生效，再設 `MAV1_OPTIONS`；開機時套用的路徑用 SITL 驗證過。
- `SET_MESSAGE_INTERVAL`（`COMMAND_LONG`）不受 `MAV1_OPTIONS` 影響，目前沒有程式送它。要調整頻率改參數，不要另外送請求。
- 實測（2026-11-19，實機）：bag 裡的 `/mavros/imu/data`、`imu/data_raw`、`rc/out`、`imu/static_pressure`、`battery`、`global_position/rel_alt` 從 4.07 Hz 變成 20.00 Hz；RPi 上直接收到的每種訊息都是 20.0 Hz。SITL 開機後 19.9 Hz。
- 例外：mavros 拉飛控參數的時候（開場次時的參數快照，約 10 秒），飛控會先送參數，遙測降到約 5 Hz。結束時的快照在停止錄影之後，不影響 bag。

### 標記

- 標記發到 `/session/marker`（`std_msgs/String`，內容是「來源: 文字」），會錄進 bag，同時由 `marker_log` 寫進 `markers.csv`。
- 來源：
  - `deploy/mark.sh old <文字>`。
  - 鍵盤操控按 M，內容是編號 `#1`、`#2`…；開始、結束也各一筆，開頭是 `teleop_<時間>`。
  - 行為樹和水池測試：開始一筆，帶程式版本（commit 前 7 碼，有未提交的修改加 `+dirty`）；結束一筆，帶結果。行為樹另外每換一個步驟一筆，例如 `gate_pass_20261120_101500 → 下潛`。
  - 場次開始、場次結束。
- 容器裡沒有 `.git`，程式版本是主機上的腳本算好傳進去的。所以水池測試要用 `deploy/pool_test.sh` 跑，直接 `docker compose exec` 跑的話，標記裡的版本是「未知」。

### 看紀錄、切片

- 用 [Foxglove](https://foxglove.dev) 開 `.mcap`，layout 用 [`tools/foxglove/orca_mission_v2.json`](../tools/foxglove/orca_mission_v2.json)。
- 只要某一段（例如一次任務）就先切出來：`deploy/slice.sh old --match <文字>` 從 `markers.csv` 找含這段文字的標記，從第一筆切到最後一筆（前後各多 2 秒），存成 `<場次>/slices/<名稱>/` 底下一個獨立的 `.mcap`。
  - 給行為樹的 run 名稱（`<樹>_<時間>`，`mission.sh` 結束時會印出整行指令）就是整次任務。
  - 只要任務裡的一個步驟：`deploy/slice.sh old --match 'gate_pass_20261120_101500 → 下潛' --duration 10`，從進入這個步驟開始切 10 秒。步驟的名稱和時間看 `markers.csv`。
  - 其他用法：`deploy/slice.sh old --match 'keyboard: #3' --duration 60`、`deploy/slice.sh old --start 10:15 --end 10:18:30`。不是目前場次的話，場次名稱放第一個參數。
  - 範圍裡有超過 1 秒沒有任何訊息的區間（斷電、recorder 重開）會列出來，切片照樣產生。
  - 正在錄的 `.mcap` 最後幾秒還在緩衝區、沒寫進檔案，切到「剛剛」會被拒絕，等一下或收工後再切。確定只要到目前為止的部分就加 `--partial`。
- 回放：先 `deploy/down.sh old`，再到 `deploy/laptop/` 跑 `docker compose run --rm gui_tools ros2 bag play /sessions/<場次>/slices/<名稱>`（`gui_tools` 把 `logs/session/` 掛在 `/sessions`）。

### 飛控的 DataFlash（`.BIN`）

飛控自己寫在 SD 卡上的紀錄：姿態、IMU、馬達輸出、控制器內部。頻率比遙測高，也不會因為網路掉封包而缺資料，系統辨識主要用它。

**記錄什麼、多快**（`LOG_BITMASK 176127`，2026-11-19 實機實測）：

| 訊息 | 頻率 | 說明 |
|---|---|---|
| `ATT`、`ANG`、`RATE`、`AHR2`、`XKF*` | 25 Hz | bit 0（ATTITUDE_FAST）讓 ATT、RATE 從 10 Hz 變 25 Hz，不是 loop rate |
| `IMU` | 每顆 25 Hz，記 3 顆 | `I` 欄區分。bit 18（IMU_FAST）可以到 400 Hz，log 會變約 2.4 倍，目前不開 |
| `RCOU`、`MOTB`、`CTUN`、`BAT` | 10 Hz | ArduSub 的 RCOU 固定 10 Hz，沒有更快的選項；bag 的 `/mavros/rc/out` 是 20 Hz |
| `BARO` | 每顆 10 Hz，記 2 顆 | |

- 檔案大小：解鎖期間約 47 KB/s，解鎖 1 小時約 170 MB。
- `LOG_DISARMED 0`：只記解鎖期間，以及上鎖後的 15 秒（ArduPilot 固定會多記這段）。
- `LOG_FILE_DSRMROT 1`：上鎖時關檔，每次解鎖一個新的 `.BIN`。設成 0 的話，飛控沒重開機時會一直寫同一個檔，每次收工都要重拉。
- ArduSub 4.7.2 寫的 `RATE` 的 `TimeUS` 一律是 0。它跟 `ATT` 在同一次呼叫裡寫，`bin_time.py` 改用前一筆 `ATT` 的時間。
- 解鎖那一刻才開檔，所以第一次解鎖的 `ARM`（ArmState 1）有時沒寫進去，用 `MSG` 的「Arming motors」。

**拉回場次資料夾**（`down.sh` 第 2 步，或 `fc_logs.sh fetch`）：

- 筆電 ssh 到 RPi，RPi 上的 `fc_logs.py` 經 mavproxy 的 14551 用 MAVFTP 下載，再 `scp` 回 `<場次>/fc_logs/`，大小對得上才刪掉 RPi 上的暫存檔。飛控要上鎖。
- 哪些是這個場次的：開場次時記下 SD 卡上已有的檔（`info/fc_logs_start.txt`），收工時拉「開始時沒有的，或開始時就有但變大了」的檔。
- 下載前先等要拉的檔大小 2 秒內不變（上鎖後 15 秒內飛控還在寫），最多等 30 秒。
- 速度（2026-11-19 實測，飛控 USB → RPi）：MAVFTP（burst 239 bytes）18.5 MB 約 43 秒，約 420 KiB/s；`LOG_REQUEST_DATA` 約 374 KiB/s。兩種方式下載的檔逐位元組相同。解鎖 1 小時的紀錄約 7 分鐘。
- 沒選的做法：`LOG_REQUEST_DATA` 經 mavros 收發（`/uas1/mavlink_sink`、`mavlink_source`）不用動 RPi，但映像要加 pymavlink，而且每秒幾千筆 ROS 訊息；MAVLink 後端（mavproxy 的 `dataflash_logger` 即時收）要改 mavproxy.service，網路忙時會掉資料；拔 SD 卡要開艙。
- 下載時 mavproxy 會把傳檔的封包也轉給 mavros、QGC，無害；`down.sh` 在停止錄影之後才拉，不會錄進 bag。
- 手動：`deploy/fc_logs.sh old list` 列出飛控上的檔，`deploy/fc_logs.sh old fetch [場次] [編號...]` 拉指定的檔（場次沒收尾、`down.sh` 沒拉成功時用）。也可以用 QGC 的 Analyze Tools → Log Download。

**對時**（`info/fc_time.csv`）：

- 船上沒有 GPS，飛控也沒有 RTC，`.BIN` 只有開機後的微秒數 `TimeUS`。bag 錄了飛控的原始 MAVLink（`/uas1/mavlink_source`），其中 `ATTITUDE.time_boot_ms` 跟 `TimeUS` 是同一個時鐘，mavros 收到時又蓋上 ROS 時間。`orca_session fc_time` 取兩者的差（時鐘偏移 + 傳輸延遲），每 10 秒取最小值（延遲最小的），再做直線擬合，得到偏移和時鐘漂移：`ros_time = offset_s + (1 + drift_ppm × 1e-6) × TimeUS / 1e6`。飛控重開機時分段。
- 不用改飛控參數：`BRD_RTC_TYPES` 加上 MAVLink 的話，飛控解鎖期間不更新 RTC（`.BIN` 偏偏只記解鎖期間），時間也只能往前調。
- 實測（2026-11-19，實機，兩個場次）：擬合殘差 ±0.6 ms 以內，飛控時鐘比筆電快 2.9～3.4 ppm（1 小時約 12 ms，所以要擬合斜率）。`.BIN` 的 6 次解鎖、上鎖換算成 ROS 時間後，都落在 mavros 送出 `COMMAND_LONG` 到收到 `COMMAND_ACK` 之間（區間寬 6～53 ms），比收到 ACK 早 0.2～7.5 ms。誤差上限是那個區間，實際約 1 ms（最小單程延遲）。
- 轉成 CSV：`deploy/fc_logs.sh old csv [場次] [--types ATT,RCOU|all] [--bin 00000015.BIN]`，輸出 `<場次>/fc_logs/<編號>/<類型>.csv`，第一欄是 `ros_time`，可以直接跟 bag、`markers.csv` 對照。在 orca-base 映像裡跑（要 pymavlink），工具是 [`tools/fc_logs/bin_time.py`](../tools/fc_logs/bin_time.py)。預設只輸出這個場次期間的資料。`down.sh` 拉完 `.BIN`、算完對時後會自動轉（預設的訊息類型）。

**每顆推進器**（`fc_logs/<編號>/thrusters.csv`，[`tools/fc_logs/thruster_est.py`](../tools/fc_logs/thruster_est.py)）：

- 電變是 Blue Robotics Basic ESC，只吃 PWM、不回傳轉速、電流、溫度，所以用估的：`RCOU` 的 C1～C8（每顆實際收到的 PWM）加上 `BAT` 的電壓，查 T200 的官方性能表（[`tools/fc_logs/t200_performance.csv`](../tools/fc_logs/t200_performance.csv)，PWM 每 4 µs、10～20 V 每 2 V，兩個方向線性內插），得到每顆的推力（N）、電流（A）、轉速（RPM；推力、轉速反轉為負）。10 Hz，跟 `RCOU` 一樣。
- C1～C8 是 ArduSub 的 motor 1～8（`SERVO1～8_FUNCTION` 33～40），在船上的位置見 `sim/models/orca/model.sdf`。
- **是估計，不是量測**：表是推進器固定不動、水不流、穩態時量的。船在走時實際推力、電流比較小，PWM 突然變化時馬達還沒跟上；電壓是飛控量的，到電變前還有線上的壓降。同一列有 `BAT` 量到的總電流（`curr_meas_a`）和估的 8 顆總和（`curr_est_a`），兩者的差是準不準的參考（量到的還包含接同一顆電池的其他用電）。跑完會印每顆的平均、最大電流、最大推力，以及兩個總電流的平均。
- 性能表由 [`tools/fc_logs/t200_table.py`](../tools/fc_logs/t200_table.py) 從 Blue Robotics 的 xlsx 轉出（xlsx 不進 repo），推力欄跟模擬用的 `sim/models/orca/t200_bollard.csv` 一致（轉的時候會比對）。
- 用 SITL 驗證過（2026-12-05）：查表內插（格點、PWM 和電壓的中點、範圍外）正確；SITL 開電池監測、前進再轉向的 `.BIN`，前進時 4 顆水平推進器 1780 µs、11.5 V 估出各約 20 N、7.1 A，倒轉的推力、轉速為負。實機的 `.BIN` 還沒跑過。

### 磁碟

- 估計約 9 GB／小時（相機 30 fps 時；15 fps 估計約 5 GB／小時）。筆電還有約 528 GB，一次下水 3 小時的話大約夠 19 個場次（15 fps 約 35 個）。
- 不自動刪除。快滿之前把場次資料夾搬到外接硬碟，確認搬過去的檔打得開，再刪掉筆電上的。`logs/` 底下有容器以 root 寫的檔案，刪除要 `sudo`。

### 模擬的錄法不一樣

模擬（`deploy/sim`）目前還是一次任務錄一個 bag（`deploy/sim/logs/bag/`），沒有場次，標記不會寫成 `markers.csv`（bag 裡還是有 `/session/marker`）。場次相關的腳本（[`deploy/lib/session.sh`](../deploy/lib/session.sh)、[`src/orca_session`](../src/orca_session)）寫成跟跑法無關，之後要統一實機和模擬的格式時，模擬可以直接用。

## 實測數字（2026-11-12）

當時 `cam_relay.py` 是 30 fps。2026-11-26 起預設改成 15 fps（原因見 [architecture.md 的「幀率」](architecture.md#幀率)），下面的 fps 會變成約一半，頻寬也約減半；延遲不受影響。改完還沒重測。

- `cam_bridge`：29 fps，約 3 Mbit/s（640×480 JPEG 品質 80），拍攝到筆電收到約 3 ms。`camera_info` 內參 fx ≈ 606、cx ≈ 320。D435i 要接在 RPi 的 USB 3。
- `detector`（筆電 RTX 4050，FP32）：約 27 fps，推論 37 ms，拍攝到 `/detections` 約 60 ms。

## 踩過的坑

- **`ros2 topic echo --once /mavros/state` 印出舊的狀態**：mavros 用 TRANSIENT_LOCAL 發 `/mavros/state`，新的訂閱者會先收到保留的幾筆舊訊息，`--once` 印的是最舊的那筆（例如上鎖後還印出 `armed: true`）。要看現況加 `--qos-durability volatile`，或在程式裡訂閱、等下一筆。
- **容器之間看得到 topic 卻收不到資料**：Fast DDS 在同一台機器上走 `/dev/shm`，容器各自有 `/dev/shm`。compose 的 ROS 服務都設了 `ipc: host`。
- **推論比相機慢時延遲越積越多**：`qos_profile_sensor_data` 的佇列深度是 5，會排出約 150 ms 的延遲。detector 改用 best effort、深度 1，只處理最新一幀。
- **節點類別不能有叫 `handle` 的方法**：會蓋掉 rclpy 的 `Node.handle`，建構時報 `AttributeError: __enter__`。
- **RF-DETR 的 `class_id`** 是 `model.class_names` 的 0 起算索引；資料集 COCO 標註的 category id 是 1 起算（0 是上層類別 `sauvc-objects`）。
- **rfdetr 會把 setuptools 升到新版**，新版在 colcon build ament_python 時失敗。perception 的 Dockerfile 在另一個 stage build workspace。

## 風險

- 控制要經過這條 USB 網卡和筆電，斷線時只能靠 ArduSub 的 failsafe。飛控參數（[`cuav-v5.parm`](../firmware/ardusub/archive/cuav-v5.parm)、[`real.parm`](../firmware/ardusub/real.parm) 都一樣）：3 秒沒有搖桿指令就上鎖（`FS_PILOT_INPUT 2`、`FS_PILOT_TIMEOUT 3`），5 秒沒有地面站心跳就上鎖（`FS_GCS_ENABLE 2`、`FS_GCS_TIMEOUT 5`）。但中間的 mavproxy 自己會送心跳，後者在這個跑法不會動作，實際上只有前者（見 [architecture.md 的「分層」](architecture.md#分層)）。沒有在實機上斷線測過的紀錄。
- RPi 上原本的 mavros 容器停用後，`water_*.py` 改在筆電的 fc_adapter 容器裡跑。
