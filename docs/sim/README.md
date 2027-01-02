# Orca 模擬：ArduSub SITL + Gazebo

在電腦上跑一套跟實機相同的控制鏈，行為樹、實機的測試程式（`water_depth.py`、`water_heading.py` 等）都不必修改就能對模擬執行：

```
Gazebo（泳池 + Orca）⇄ ArduSub 4.7.2（SITL）→ mavproxy → mavros → auv_adapter.py → /auv_control
```

飛控韌體、飛控參數、mavros 設定、adapter 程式都與實機相同；船的物理（推進器、浮力、阻力）由 Gazebo 模擬。

| 要看什麼 | 文件 |
|---|---|
| 日常指令（跑任務、鍵盤、看畫面、全部關掉） | [README 的「日常指令」](../../README.md#日常指令) |
| 這份：需求、世界、服務、所有指令與環境變數、紀錄、改設定、排錯 | 本頁 |
| SAUVC 2027 場地（Rulebook 2027.3.2）：道具、隨機佈局、出發位置、計分事件、放球、水下畫面、偵測驗證結果 | [world-2027.md](world-2027.md) |
| 開發中遇到的坑與原因 | [notes.md](notes.md) |
| 最初的設計與規格 | [archive/sim-plan.md](../archive/sim-plan.md) |

`deploy/…`、`tools/…`、`sim/…` 開頭的指令在 repo 根目錄跑；`docker compose …` 在 `deploy/sim/` 底下跑。Mac 不能直接用 `docker compose`，換成 `deploy/mac/compose.sh …`（在哪裡跑都可以）。

## 目錄

- [需求](#需求)
- [世界](#世界)、[服務](#服務)
- [跑行為樹（`mission.sh`）](#跑行為樹missionsh)、[只起模擬（`up.sh`）](#只起模擬upsh)、[環境變數](#環境變數)
- [跑實機的測試程式](#跑實機的測試程式)、[執行中常用的操作](#執行中常用的操作)
- [驗收與偵測驗證](#驗收與偵測驗證)
- [紀錄](#紀錄)、[改設定](#改設定)
- [同時跑、佔用的埠、QGroundControl](#同時跑佔用的埠qgroundcontrol)
- [排錯](#排錯)、[已知問題與限制](#已知問題與限制)
- [檔案](#檔案)、[之後要加東西](#之後要加東西)

## 需求

以下是 Linux 的，Mac（Apple 晶片）見 [`deploy/mac`](../../deploy/mac/README.md)。`deploy/setup.sh` 會檢查這台缺什麼。

| 項目 | 說明 |
|---|---|
| 系統 | Linux（在 Ubuntu 24.04 上驗證過），桌面已登入（GUI 要 X 或 XWayland） |
| 顯示卡 | NVIDIA，驅動已裝好（`nvidia-smi` 能用）。`simulator` 服務設了 `gpus: all`，不開 GUI 也要有 |
| Docker | Docker Engine + compose v2，目前使用者在 `docker` 群組 |
| NVIDIA Container Toolkit | 讓容器用 GPU。`docker info` 的 Runtimes 要有 `nvidia`（或裝了 `nvidia-container-runtime-hook`），開模擬時會檢查 |
| 硬碟 | `orca-sim`、`orca-base` 合計約 5 GB（3.8 GB、2.7 GB，其中 1.2 GB 是共用的 `ros:humble` 基底）；有相機的世界另外要 `orca-perception`（約 12 GB）、`orca-mission`（2.7 GB，大部分跟 `orca-base` 共用） |
| 網路 | 第一次 build 要下載 Ubuntu、ROS、Gazebo 套件並編譯 ArduSub。12 核的筆電上約 8 分鐘（不含下載） |

主機上不需要裝 ROS、Gazebo 或 ArduPilot。QGroundControl 是選用的。第一次跑會 build image、下載偵測模型權重，要等比較久。

## 世界

用 `--world` 選，也可以直接寫 `sim/worlds/` 底下的檔名。沒寫是資格賽；有 `--seed` 或 `--start` 的話是決賽。

| 世界（`--world`） | 內容 | 船的出發位置 | 相機、偵測 | 計分 |
|---|---|---|---|---|
| `qual`＝`sauvc_qual.sdf` | SAUVC 2027 資格賽：50 × 25 m 泳池、三條資格賽道。約 9.6 m 外是自水面吊掛 1 m 的資格賽門（偏右 0.2 m），池底在門那裡約 1.62 m | 第 2 道的起點標記，船尾貼著牆、船頭朝門 | 有 | 資格賽 |
| `final`＝`sauvc_final.sdf` | SAUVC 2027 決賽主場地：約 10.8 m 外是立在 2 m 池底的導航門（高 1.5 m），還有橘色 flare、紅／黃／藍 flare、綠墊與四個 drum、Surfacing Square，船底掛著一顆球 | 起始區中心、水面，船頭朝導航門 | 有 | 決賽 |
| `pool`＝`orca_pool.sdf` | 舊的空池（25 × 16 m、深 1.6 m），沒有道具，給動作測試用 | 原點 | 沒有 | 沒有（只記下潛、出發這類一般事件） |

決賽主場地還可以換佈局、換出發位置（`up.sh sim`、`teleop.sh sim`、`mission.sh sim` 都可以加，也可以一起用），細節見 [world-2027.md](world-2027.md#擺放與比賽會隨機的東西)：

| 選項 | 作用 |
|---|---|
| `--seed <數字>`／`--seed random` | 隨機佈局（門、flare 的位置、藍 drum 與 pinger 在哪、flare 順序）。同一個數字佈局一樣；`random` 隨機挑一個並印出來 |
| `--start drop` | 從投完球的位置出發：藍 drum 正上方的水面，球已經拿掉，當作導航已經完成（一開始就發 `/comms/flare_order`）。給 `flare_hit` |
| `--start drum` | 從投球前的位置出發：藍 drum 前方 4 m 的水面、船頭正對 drum，球還吸在船上，導航一樣當作已經完成。給 `drop_ball` |
| `--start before_drop` | 同 `drum`，但在更後面：綠墊前方 5.5 m。給 `drop_ball_bucket`、`drop_ball_mat`，也可以拿來跟 `drop_ball` 比較 |
| `--start flare` | 離一支紅黃藍 flare 1.8 m 的水面，flare 在正左或正右方固定佈局是黃的，在正右方，球已經拿掉，導航當作已經完成。給 `flare_single`。有些隨機佈局沒有適合的位置，會請你換 seed |
| `--start flare_avoid` | 離一支黃或藍 flare 4 m 的水面（正左或正右方），橘色 flare 搬到中間、離船 2.2 m、偏 0.35 m。不符合比賽規則的擺法，只給 `flare_single_avoid` 測避障。要撞哪支會印在終端機，用 `-p flare=…` 指定。有些隨機佈局沒有適合的位置，會請你換 seed |

產生的世界檔在 `sim/worlds/generated/`（不進 git），由 [`tools/sim/start_at.py`](../../tools/sim/start_at.py)、[`tools/sim/layout.py`](../../tools/sim/layout.py) 產生。換了出發位置時，樹有 `arena_origin` 變數的話 `mission.sh` 會自動帶上這次的位置。

- 每個世界的原點都是船的出發位置（水面 z = 0，往下為負，船頭 +x）。道具的擺放、尺寸、計分事件見 [world-2027.md](world-2027.md)。
- 有道具的世界，船都是 `models/orca_cam`：`models/orca` 原封不動併入，多一顆前視相機（640×480、15 Hz、水平視角 55.7°，跟實機 D435i 彩色的 `camera_info` 一致）、一顆朝下的底部相機（640×480、10 Hz、水平視角 40°，2027-01-01 起，照實機錄影估的約 38°；影像上方 = 船頭），以及碰撞外框（只用來判斷碰撞，不算浮力）。指令看世界檔有沒有 `model://orca_cam` 決定要不要起相機和偵測。

## 服務

| 服務 | 內容 | 什麼時候起 |
|---|---|---|
| `simulator` | Gazebo 泳池與 Orca、ArduSub SITL、mavproxy（MAVLink 轉送到 UDP 14550 給 QGC、UDP 14551 給 mavros） | 都會 |
| `fc_adapter` | mavros 與 `auv_adapter.py`，跟實機用同一個 image，只差 mavros 設定（`mavros_sitl.yaml`） | 都會 |
| `sim_referee` | 模擬裁判（[`sim/referee.py`](../../sim/referee.py)）：碰撞、過門、掉球、上浮 → `/sim/referee/events`、分數。只有模擬有，任務程式不要訂閱 | 都會 |
| `sim_dropper` | 放球機構（[`sim/gz_dropper_bridge.py`](../../sim/gz_dropper_bridge.py)），跟實機 `ball_dropper` 同一套介面：`/ball_dropper/command`（`std_msgs/Bool`，`false` = 放開，不回覆）、`/ball_dropper/set_hold`（`std_srvs/SetBool`，同上）、`/ball_dropper/holding` → Gazebo 放開掛在船底的球。只有 `sauvc_final.sdf` 有球；放掉就吸不回去，要跟 `simulator` 一起重開 | 都會 |
| `sim_cameras` | Gazebo 前視、底部相機 → ROS 影像（[`sim/gz_camera_bridge.py`](../../sim/gz_camera_bridge.py)），topic 跟實機一樣：`/camera/camera/color/image_raw`、`camera_info`，底部 `/bottom_camera/image_raw`、`camera_info`。另外發池邊相機的 JPEG `/poolside_camera/image/compressed`（只給人看）。轉之前做水下成像的後處理（[`sim/underwater.py`](../../sim/underwater.py)）。不需要 `ros_gz`（`vision` profile） | 有相機的世界 |
| `object_detector` | 跟實機同一個 RF-DETR 節點，兩台相機輪流推論 → `/detections`、畫好框的影像（`vision` profile） | 有相機的世界 |
| `bucket_detector` | 底部相機的桶子模型（`ml/bottom_bucket` 的 v2_6k）→ `/detections/bucket`、畫好圓的 `/detections/bucket_image/compressed`（`bucket` profile） | 跑 `drop_ball_bucket` |
| `stable_boxes` | 穩定的偵測框 → `/detections/stable`，會錄進 rosbag，任務程式不讀（[說明](../../src/orca_mission/README.md#穩定的偵測框)）（`vision` profile） | 有相機的世界 |
| `recorder` | rosbag（MCAP）（`record` profile） | `mission.sh` |
| `mission` | 行為樹（`mission` profile），一次性容器，跑完就刪 | `mission.sh` |
| `gui_tools` | 鍵盤操控、看畫面等臨時工具（`tools` profile），用 `docker compose run --rm` 開 | `teleop.sh`、`view.sh`，或自己開 |
| `sim_sweep`、`detect_eval` | 偵測驗證的拍照與推論（`sweep` profile） | `detect_sweep.sh` |

## 跑行為樹（`mission.sh`）

```bash
deploy/mission.sh sim                                        # 過門（gate_pass），資格賽場地
deploy/mission.sh sim gate_pass -p depth=0.5 -p pass_s=20    # -p 覆寫樹的參數
deploy/mission.sh sim smoke_test --world pool                # 動作測試，空池，不需要相機
deploy/mission.sh sim gate_pass_yaw --seed 7                 # 決賽主場地的隨機佈局
deploy/mission.sh sim drop_ball --start drum                 # 投球：從藍 drum 前方 4 m 出發
deploy/mission.sh sim flare_hit --start drop                 # 撞柱：從投完球的位置出發（可以加 --seed）
deploy/mission.sh sim flare_single --start flare             # 只撞一支：從 flare 旁邊 1.8 m 出發
deploy/mission.sh sim flare_single_avoid --start flare_avoid -p flare=yellow_flare   # 只撞一支、橘色在中間擋路
```

不開 Gazebo 視窗加 `--no-gui`，不錄影加 `--no-record`，其他開關見[環境變數](#環境變數)。只印樹的結構、不執行（在 `deploy/sim/` 底下）：

```bash
docker compose --profile mission run --rm mission mission gate_pass --print-tree
```

| 樹 | 內容 | 在模擬裡怎麼跑 |
|---|---|---|
| `gate_pass`（預設） | 過門：航向從解鎖起就鎖住（歸零時的船頭方向），對準只用 sway 平移 | 資格賽（預設）。決賽的導航門要 `-p depth=1.0`（預設 0.3 會從橫桿上方過去，見 [world-2027.md](world-2027.md#驗收紀錄)） |
| `gate_pass_yaw` | 過門：下潛後原地轉 yaw 找門，找到後轉回歸零時的航向鎖住，往門那邊 sway 平移到門正前方、接近、盲走過門就上浮（沒有 U-turn）；找不到門就往前走一段再找；看到橘色 flare 擋路就繞過 | 決賽（預設深度 1.0 m，照池深 2 m 訂的）。資格賽門要 `-p depth=0.3`，較淺的池子約設「池深 − 1.0」 |
| `avoid_test` | 避障測試，不找門、不過門：下潛 → 直走，看到紅色柱子擋路就繞過，再接續直走（總共 3 秒，不含避障）→ 上浮，整趟往前約 4 m | **現在只閃紅色柱子，下面兩個佈局擋路的是橘色 flare，不會繞**（以下是改之前、閃橘色時的結果）。<br>`--seed 278`：橘色 flare 在船前 3.0 m、偏右 0.24 m。2027-01-01 用現在的預設值跑一次：往左繞過，沒碰到，最近 1.91 m，整趟往前 3.4 m（模擬的船比實機慢，繞完時離 flare 還差 0.25 m，接續直走才超過）。<br>`--seed 93`：橘色 flare 在船前 5.1 m、偏右 0.15 m，正好擋路（別的佈局不一定擋，不擋就不會繞）。2027-01-01 跑 3 次（直走、`avoid_pass_s` 都是 15 秒；一次改成接續直走之前，一次加 `-p avoid_see_width=0.05` 晚一點才繞）：都往左繞過，沒碰到，船中心離 flare 最近 1.98～1.99 m；接續時前後兩段直走是 0.2 + 14.7 秒、11.2 + 3.8 秒；但 `Dodge` 結束時船中心只超過 flare 約 0.3 m（推力 0.3 在模擬約 0.25 m/s），`gate_pass_yaw` 這時會開始往門平移 |
| `smoke_test` | 動作測試：下潛 → 右轉 90° → 往前 → 轉回 0° → 浮上 → 上鎖 | `--world pool`，不需要相機 |
| `qual_video` | 資格影片：下潛 → 直走約 5 m → 順時針轉 180° → 往回約 2 m → 停在水下等 kill switch。距離用推算位置 | 資格賽（預設），不需要相機 |
| `drop_ball` | 投球：找藍 drum（轉頭、靠綠墊帶路）→ 前視轉頭對準 → 開過去，船頭跟著 drum，前視看不到才鎖住航向 → 底部相機看到 → 停在正上方 → 放球（`-p fill_min=0.8`：放球前再確認中央是藍色，預設關閉）。綠墊和藍色比例由 `mat_detector` 服務（`drum_cv.py --mat-only`）發到 `/detections/mat`，`mission.sh` 會一起開 | `--start drum` |
| `drop_ball_mat` | 投球：前視先對準綠墊、走到上方，再左右平移用底部相機找 drum。給傳統 CV（`tools/cv/drum_cv.py`）用的，RF-DETR 沒有綠墊（`target_mat`）這一類 | `--start before_drop`。要另開終端機跑 `drum_cv.py`（用法見它的檔頭）。`mission.sh` 會起 RF-DETR，兩個預設都發到 `/detections`、會混在一起，要停掉 `object_detector` |
| `drop_ball_bucket` | 投球，底部用桶子模型：找藍桶（轉頭、靠綠墊帶路，再左右平移掃）→ 開過去，前視看得到時一直修 yaw → 前視看不到之後才看底部相機 → 對準圓心、連續 2 秒才放球。`mission.sh` 會一起開 `bucket_detector`。Mac 的模擬還不能跑 | `--start before_drop`。加 `-p min_score=1.01` 讓前視認不出藍桶，只測平移掃描。2027-01-01～02 固定佈局、`--seed 7` 各跑兩趟（直接開過去、平移掃描），4 趟球都進藍桶，放球前圓心誤差 2～5 cm。球在桶裡滾，有時船浮出水面後才停，裁判會記 `after_end`、不加分 |
| `drop_test` | 水下放球測試：下潛、停、放球，不需要相機 | `--world final`（只有它有球） |
| `flare_hit` | 撞柱：照 `/comms/flare_order` 的順序撞紅黃藍 flare。撞法跟 `flare_single` 一樣（往前走，同時轉 yaw 把柱子放在畫面正中間 → 柱子離開畫面後再往前 6 秒，不估距離），但只撞這次決定的顏色，橘色擋在前面就停下來 | `--start drop`。2026-12-30 固定佈局和 `--seed 1`～`8` 各跑一次（seed 7 重跑過）：6 組三支都撞到，其中 5 組順序正確，250～500 秒。seed 3、5、8 各有一支沒撞到卻記成撞過，見 [notes.md](notes.md) |
| `flare_single` | 撞柱測試，只撞一支：原地轉 yaw 找 → 往前走，同時轉 yaw 把柱子放在畫面正中間 → 柱子離開畫面後再往前 6 秒（`-p ram_s=…`）→ 上浮。不估距離、不管顏色（橘色也撞，碰到的話裁判程式會判 abort） | `--start flare`（它不會走過去找，從 1.8 m 出發）。2026-12-30 各跑一次：固定佈局的黃、`--seed 8` 的紅（`ram_s=5`）、`--seed 1` 的藍，三支的球都撞掉。從 3.5 m 出發時紅的兩次都找不到（分數在 0.5 門檻上下） |
| `flare_single_avoid` | 撞柱測試，只撞一支、途中會避障：撞法跟 `flare_single` 一樣，但只撞紅黃藍；橘色 flare 擋路就往旁邊讓開、直走過去，再重新轉 yaw 找柱子 | `--start flare_avoid`，用 `-p flare=…` 指定終端機印的那支。2027-01-01 跑 4 趟（`avoid_pass_s` 是當時的預設 6 秒，現在是 2 秒），球都撞掉、沒碰到橘色：固定佈局的黃（往右繞）、`--seed 1` 的藍（在左邊，往左繞）、`--seed 5` 的藍（往右繞），以及 `--start flare` 沒有橘色擋路（沒有繞）。繞的 3 趟都只繞 1 次，從離開出發位置到撞到都不到 1 分鐘 |

樹寫在 `src/orca_mission/trees/<樹>.yaml`，旁邊的 `<樹>.md` 是流程圖。`-p` 能覆寫的參數就是 YAML 裡 `vars` 的那些。樹的寫法、節點見 [`src/orca_mission`](../../src/orca_mission/README.md)。

`mission.sh` 一個指令做完這些：

1. 沒有權重就先下載 → build image。
2. 起 `fc_adapter`、`sim_dropper`（有相機的世界加 `sim_cameras`、`object_detector`、`stable_boxes`；任務要桶子模型的再加 `bucket_detector`）。
3. 重開 `simulator` 與 `sim_referee`：船回到水面、出發位置，從 0 分開始。
4. 等 EKF 對準、飛控連線、偵測都就緒。
5. 開始錄 rosbag，用 `mission` 服務跑行為樹（`--no-checklist`）。
6. 樹結束（含 Ctrl-C）、上鎖、船浮上水面後停止錄影，印出裁判的事件。

- 每次執行都會重開 `simulator`（用 `up.sh sim` 先開好的也一樣），其他服務沿用已經在跑的（省掉 mavros、偵測模型重新載入的時間）。要重跑就再執行一次。
- 任何時候 Ctrl-C：上鎖、船浮上來。rosbag 錄到船浮上水面（最多等 30 秒，再按一次 Ctrl-C 不等）。
- 跑完服務繼續跑，全部關掉用 `deploy/down.sh sim`（`docker compose down` 不會停相機和偵測）。
- 模擬裡 surge 0.2 約 0.16 m/s、0.3 約 0.29 m/s（用實機的 DVL 速度校正過，見 [notes.md](notes.md#船的動力參數2026-12-28)）。`gate_pass.yaml` 的 `pass_s` 預設 16 秒，盲走約 2.5 m；太短會停在門下、沒有穿過去，行為樹照樣回報 SUCCESS，要看裁判的 `gate_passed`。

## 只起模擬（`up.sh`）

手動操控、跑實機的測試程式用。在背景跑，開好才回來：

```bash
deploy/up.sh sim                      # 資格賽場地，有門、相機與偵測
deploy/up.sh sim --world pool         # 空池，不起相機和偵測，比較快
deploy/up.sh sim --world final        # 換場地：模擬會重開
deploy/down.sh sim                    # 全部關掉
```

- 已經開著、沒指定場地的話就沿用，船不會動。指定了 `--world`、`--seed` 或 `--start` 就照指定的場地起；跟開著的設定一樣時 compose 不會重開。
- 要讓船回到出發位置：`deploy/down.sh sim` 再開一次，或直接跑 `mission.sh`。
- 起之前會確認有 nvidia runtime、允許容器連到 X（`xhost +SI:localuser:root`）；有相機的世界先確認偵測權重在（沒有就下載）。Dockerfile 改過會重 build。
- 開好的條件是飛控 EKF 對準完成（`docker compose logs simulator` 出現 `MAG0 initial yaw alignment complete`）、mavros 連上，之後才能解鎖。

不經 `up.sh` 直接 `docker compose up -d` 也可以（只有 Ubuntu），預設是空池；`GUI=1` 時要先自己跑 `xhost +SI:localuser:root`，有相機的世界要加 `--profile vision`，而且沒有隨機佈局、換出發位置。

## 環境變數

平常用指令的選項就好。沒有選項的、要寫在自己的腳本裡時用環境變數，寫在指令前面，例如 `UNDERWATER=0 deploy/up.sh sim`：

| 變數 | 選項 | 預設 | 作用 |
|---|---|---|---|
| `WORLD` | `--world` | `sauvc_qual.sdf`；有 `SEED`、`START` 時是 `sauvc_final.sdf` | `sim/worlds/` 底下的世界檔，見[世界](#世界) |
| `SEED` | `--seed` | 不設 | 決賽主場地的隨機佈局（數字或 `random`） |
| `START` | `--start` | 不設 | 出發位置：`drop`（投完球）、`drum`（投球前）、`before_drop`（投球前、更遠）、`flare`（flare 旁邊）、`flare_avoid`（flare 旁邊，中間有橘色） |
| `GUI` | `--no-gui` | `1` | `0` 不開 Gazebo 視窗 |
| `RECORD` | `--no-record` | `1` | `0` 不錄 rosbag（只有 `mission.sh`） |
| `RECORD_TAIL` | | `8` | 樹結束、浮上水面後 rosbag 多錄幾秒（只有 `mission.sh`） |
| `UNDERWATER` | | `1` | `0` 關掉水下的樣子：世界裡的水面與水體霧、相機影像的後處理（乾淨明亮的畫面） |
| `UNDERWATER_STRENGTH` | | `1.0` | 相機影像水下效果的強度：0.5 更清澈、2 更混 |
| `DISPLAY`、`ROS_DOMAIN_ID` | | 主機的、`0` | 直接交給 `compose.yaml` |

模擬已經開著、沒指定場地時會沿用，`UNDERWATER` 這類設定不會生效：先 `deploy/down.sh sim`。

## 跑實機的測試程式

先 `deploy/up.sh sim --world pool`（空池就夠），再到 `deploy/sim/` 底下：

```bash
docker compose exec fc_adapter bash -ic 'python3 /orca/tools/pool_tests/water_depth.py'          # 定深 0.15 → 0.20 → 0.10 m
docker compose exec fc_adapter bash -ic 'python3 /orca/tools/pool_tests/water_depth.py 0.1 0.2'  # 自訂深度
docker compose exec fc_adapter bash -ic 'python3 /orca/tools/pool_tests/water_heading.py'        # 定深 0.15 m，航向 +90 → 0 → −90 → 0°
docker compose exec fc_adapter bash -ic 'python3 /orca/tools/pool_tests/water_heading.py 45 0'   # 自訂角度
docker compose exec fc_adapter bash -ic 'python3 /orca/tools/pool_tests/water_mission.py'        # 下潛到 0.30 m、鎖航向停 15 秒、上鎖（直走、轉 180° 在 body() 裡註解掉了）
docker compose exec fc_adapter bash -ic 'python3 /orca/tools/pool_tests/water_sysid.py'          # 校正模擬參數的固定動作（跟實機同一套，兩邊直接比）
```

- 程式開頭的檢查清單（繩子、kill switch 等）是給實機的，模擬裡直接按 Enter。auv_adapter 已經在容器裡跑著，不用另開。
- 程式會歸零（以船浮在水面時的深度、航向為 0），所以每次都在船浮著、上鎖時開始。上一個測試上鎖後，等幾秒讓船浮回水面。
- 同一時間只跑一支測試程式。兩支同時跑會互相切模式、解鎖、上鎖。
- 測試程式的目標深度上限是 0.50 m（`water_common.py` 的 `MAX_DEPTH`），是軟體的限制，不是池深；模擬的泳池深 1.6～2 m。
- 結果 CSV 在 `deploy/sim/logs/fc_adapter/`。
- `/auv_control` 的用法與各欄位意思見 [`AuvControl.msg`](../../src/orca_msgs/msg/AuvControl.msg) 的註解。

## 執行中常用的操作

模擬起來之後（`up.sh sim` 或 `mission.sh sim` 都可以），在 `deploy/sim/` 執行。ROS 指令借 `fc_adapter` 容器跑，所有服務都在同一個 ROS domain。鍵盤操控、看行為樹狀態見 [README 的「日常指令」](../../README.md#日常指令)。

| 要做什麼 | 指令 |
|---|---|
| 看相機畫面 | 畫好偵測框的：`deploy/view.sh sim`。原始影像：`docker compose run --rm gui_tools ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw`。topic 換成 `/bottom_camera/image_raw` 是底部相機，`/detections/image`、`/detections/bottom_image` 是畫好偵測框的畫面，視窗左上的下拉選單也能切換 |
| 即時看裁判的事件、分數 | `docker compose exec fc_adapter bash -ic 'ros2 topic echo /sim/referee/events'`（分數與狀態在 `/sim/referee/state`），或 `tail -f logs/referee/<名稱>.jsonl` |
| 重新計分（不重開模擬） | `docker compose exec fc_adapter bash -ic 'ros2 topic pub --once /sim/referee/reset std_msgs/msg/Empty'` |
| 放球（只有 `sauvc_final.sdf` 有球） | `docker compose exec fc_adapter bash -ic 'ros2 service call /ball_dropper/set_hold std_srvs/srv/SetBool "{data: false}"'` |
| 開關水下效果、調強度 | `docker compose exec fc_adapter bash -ic 'ros2 param set /sim_cameras underwater false'`；強度：`ros2 param set /sim_cameras underwater_strength 0.5`。只影響相機影像，世界裡的水面與水體霧要 `deploy/down.sh sim` 之後用 `UNDERWATER=0` 重開 |
| 船回到出發位置 | `deploy/down.sh sim` 再 `deploy/up.sh sim`，或直接再跑一次 `mission.sh sim`。只想搬船不重開，見[排錯](#排錯)的 `set_pose` |
| 單獨錄 rosbag | `BAG_NAME=名稱 docker compose --profile record up -d recorder`，停止用 `docker compose --profile record stop recorder`（送 SIGINT 讓它把檔案收尾，不要用 `down` 或 `kill`）。存在 `deploy/sim/logs/bag/<名稱>/` |
| 偵測的 fps 與推論時間 | `docker compose logs -f object_detector`（每 5 秒印一次） |

## 驗收與偵測驗證

**規則事件**（[`sim/tests/referee_check.sh`](../../sim/tests/referee_check.sh)）：每個世界各起一次模擬（不開視窗），用外力把船推去撞道具，檢查裁判發出的事件與分數，以及該擋住的有擋住、該撞得動的撞得動。細節見 [`sim/tests/referee_check.py`](../../sim/tests/referee_check.py)。

```bash
sim/tests/referee_check.sh                          # sauvc_final.sdf、sauvc_qual.sdf 都跑，約 6 分鐘
sim/tests/referee_check.sh sauvc_qual.sdf           # 只跑一個
SEED=7 sim/tests/referee_check.sh sauvc_final.sdf   # 隨機佈局
```

結果印在畫面上（每一項 PASS／FAIL），也存到 `deploy/sim/logs/referee/check_<世界>.json`；有 FAIL 時結束碼非 0。跑完會把 `simulator`、`sim_referee`、`sim_dropper` 停掉。

**偵測驗證**（[`tools/sim_detect/detect_sweep.sh`](../../tools/sim_detect/detect_sweep.sh)）：用現有的 RF-DETR 權重跑模擬畫面，量每個道具在多遠、什麼角度、什麼深度偵測得到，水下效果開與關各一輪。相機位姿是程式擺的（不用開船），每次跑結果一樣。不需要先起模擬。做法與上次的結果見 [world-2027.md](world-2027.md#偵測驗證)。

```bash
tools/sim_detect/detect_sweep.sh                         # 全部道具，約 1500 張影像，約 5 分鐘
QUICK=1 tools/sim_detect/detect_sweep.sh                 # 試跑：每個道具 3 個距離
PROPS=gate,q_gate tools/sim_detect/detect_sweep.sh       # 只跑這些道具（gate q_gate orange_flare flare_red flare_yellow flare_blue drum_red drum_blue surfacing_square）
UNDERWATER_STRENGTH=1.5 tools/sim_detect/detect_sweep.sh # 水下效果的強度（「開」那一輪）
RUN=名稱 tools/sim_detect/detect_sweep.sh                # 結果資料夾的名稱（預設 sweep_<時間>）
```

結果在 `deploy/sim/logs/detect/<RUN>/`：`summary.md`（報告，跑完會印出來）、`summary.json`、`results.csv`、`samples/`、`frames/`（影像，約 100 MB）。

- 比較兩次：`python3 tools/sim_detect/compare.py deploy/sim/logs/detect/<A> deploy/sim/logs/detect/<B>`
- 只重算推論、不重拍（例如換了權重；Mac 的指令見腳本檔頭）：`docker compose --profile sweep run --rm detect_eval python3 -u /orca/tools/sim_detect/evaluate.py /out/<RUN>`

**其他檢查**（`sim/tests/`）：`test_layout.py`（隨機佈局守規則）、`test_referee.py`（裁判的計分規則，Gazebo 的訊息用假的）這兩個不用模擬器，CI 會跑；`float_check.py`（浮力、靜置姿態）、`camera_ab_check.py`（水下效果開關的影像差異、`camera_info` 不變）。用法在各檔檔頭，上次的結果見 [world-2027.md 的驗收紀錄](world-2027.md#驗收紀錄)。

## 紀錄

`deploy/mission.sh sim` 每次執行的紀錄同名，`<樹>_<時間>`，都在 `deploy/sim/` 底下：

- `logs/mission/<樹>_<時間>.csv`：行為樹的紀錄（20 Hz）。
- `logs/bag/<樹>_<時間>/`：rosbag（MCAP），用 [Foxglove](https://foxglove.dev) 直接開裡面的 `.mcap`（mission 結束後不到 1 秒就收尾好）。錄了 mavros、`/auv_control`、`/detections`、`/mission/status`（目前的節點與回饋）、`/sim/referee/events`、`/rosout` 等全部 topic；**影像只錄畫好框的 JPEG**（`/detections/image/compressed`、`/detections/bottom_image/compressed`），相機的原始影像不錄。一次過門（約 30 秒）約 12 MB。錄影設定在 `compose.yaml` 的 `recorder` 服務。
- `logs/referee/<樹>_<時間>.jsonl`：裁判的事件，一行一則 JSON（過門、碰撞、扣分、上浮…，見 [world-2027.md](world-2027.md#事件與計分)），樹跑完會印出來。

**Foxglove 的 layout**：[`tools/foxglove/orca_mission_v2.json`](../../tools/foxglove/orca_mission_v2.json)（Foxglove 右上角的 layout 選單 → Import from file）。改了之後用 `python3 tools/foxglove/make_layout.py` 重新產生。

**池邊視角的 layout**：[`tools/foxglove/orca_sim_poolside.json`](../../tools/foxglove/orca_sim_poolside.json)，匯入方式一樣。左邊大圖是從泳池邊看進去的固定相機（`/poolside_camera/image/compressed`，決賽、資格賽場地都有，實機沒有），下面是行為樹節點和深度，右邊是前視、底部畫好框的影像。`mission.sh sim` 錄的 bag 直接有這個畫面，2026-12-31 加相機之前錄的沒有。要即時看，模擬開著時在 `deploy/sim/` 執行下面這行，Foxglove 開 `ws://localhost:8765`（Mac 用 `deploy/view.sh sim`）：

```bash
docker compose run --rm gui_tools ros2 launch foxglove_bridge foxglove_bridge_launch.xml address:=127.0.0.1 port:=8765
```

機位在世界檔 `model://poolside_cam` 的 `<pose>`（arena 座標，pitch 正的往下看），視角、解析度在 `sim/models/poolside_cam/model.sdf`。不想要的話，執行中可以關：`docker compose exec fc_adapter bash -ic 'ros2 param set /sim_cameras poolside false'`（2026-12-31 實測開、關時前視都是約 13 fps，不影響船上的相機）。

| 分頁 | 內容 |
|---|---|
| 即時 | 只用飛控、kill switch、相機的 topic：燈號、深度、姿態、航向、搖桿量、推進器 PWM、電池、log。Jetson 即時看（`deploy/view.sh`）和沒跑任務的 rosbag 都能用 |
| 過門 | 前視、底部畫好框的影像；行為樹節點／飛控模式／解鎖／有沒有看到門；各類別辨識物的偏移（前視每個類別的水平偏移、底部最高分的 x／y）、辨識分數、推力 |
| 飛控、log | 航向、深度、`/mavros/state`、`/rosout` |

`/mission/status` 是 JSON 字串，layout 裡帶的 User Script（`tools/foxglove/*.ts`）會把它和 `/detections` 拆成欄位。

**全部的紀錄位置**（都在 `deploy/sim/` 底下）：

| 位置 | 內容 |
|---|---|
| `logs/sim/ardusub/ardusub.out` | ArduSub 的終端機輸出 |
| `logs/sim/ardusub/logs/*.BIN` | 飛控的 DataFlash log（高頻姿態、控制器目標與出力），讀法見[排錯](#排錯) |
| `logs/sim/mavproxy/` | mavproxy 的 tlog |
| `logs/fc_adapter/*.csv` | 水池測試程式的紀錄 |
| `logs/mission/*.csv` | 行為樹的紀錄 |
| `logs/bag/<名稱>/` | rosbag（MCAP） |
| `logs/referee/*.jsonl` | 裁判的事件與分數（`mission.sh` 跑的跟 CSV 同名，其他用啟動時間）；`check_*.json` 是 `referee_check.sh` 的結果 |
| `logs/detect/<RUN>/` | `detect_sweep.sh` 的影像與結果（`summary.md`） |

`logs/` 底下的檔案由容器以 root 寫入，在 `deploy/sim/` 底下刪除要 `sudo rm -rf logs/*`，或借容器刪：`docker run --rm -v "$PWD/logs:/l" orca-sim bash -c 'rm -rf /l/*'`。

## 改設定

| 改了什麼 | 怎麼生效 |
|---|---|
| repo 的 `sim/` 底下的世界、模型、`start.sh`，或 `firmware/ardusub/sitl.parm` | `WORLD=<世界> docker compose up -d --force-recreate simulator sim_referee sim_dropper`（直接掛進容器，不用重 build）。三個要一起重開：球放掉就吸不回去，裁判要重新讀世界檔。不帶 `WORLD` 會換回空池 |
| `sim/plugins/` 底下的 gz 外掛（例如推力曲線 `thrust_curve`） | 重新 build `simulator` 的 image（外掛在 image 裡編譯）再重開它。`mission.sh` 每次都會 build，直接重跑就好 |
| `sim/referee.py`、`sim/gz_camera_bridge.py`、`sim/underwater.py`、`sim/gz_dropper_bridge.py` | `docker compose restart sim_referee`（或 `sim_cameras`、`sim_dropper`） |
| 道具的尺寸、顏色、池子的貼圖（`tools/sim/gen_assets.py` 產生的那些） | 改 `gen_assets.py`，`python3 tools/sim/gen_assets.py` 重新產生 |
| `tools/pool_tests/*.py` | 重新執行該程式 |
| `src/` 底下的 `.py`、mavros 設定 | `docker compose restart fc_adapter`（`src/` 掛進容器，不用重 build） |
| 行為樹 `trees/*.yaml`、`config/` | 下次 `mission.sh` 就生效。改了 YAML 要重新產生流程圖（見 [`src/orca_mission`](../../src/orca_mission/README.md#寫一棵樹)） |
| Dockerfile、`orca_msgs`、`package.xml`、`setup.py` | `docker compose build` 後再啟動（`mission.sh` 每次都會 build，沒改的話幾秒） |

飛控每次開機都從 `sitl.parm` 重新載入參數（不保留上次改的值）。執行中用 QGC 或 mavros 改的參數，重開 sim 就會消失；要保留就寫進 `firmware/ardusub/sitl.parm`（改實機參數的流程見 [firmware/ardusub](../../firmware/ardusub/README.md)）。

## 同時跑、佔用的埠、QGroundControl

- `up.sh sim`、`mission.sh sim`、`referee_check.sh` 用同一套容器，**一次只跑一個**。後兩個會重開 `simulator`；`referee_check.sh` 跑完還會把模擬停掉。
- `detect_sweep.sh` 自己起一個 gz server（另一個 gz partition），可以跟上面的同時跑，只是會搶 GPU。
- 同一時間只能有一個程式發 `/auv_control`（測試程式、鍵盤、行為樹擇一）。
- 所有服務都用 host network，佔用本機的 UDP 9002、14550、14551 與 TCP 5760～5763。同一台電腦不能同時跑另一套 ArduPilot SITL 或 mavros。
- **不能跟舊機體（`deploy/up.sh old`）同時跑**，指令會擋：兩邊的 `fc_adapter` 都綁 UDP 14551，同一個埠只會有一個程式收到封包，SITL 的 MAVLink 會送進接著實機的 mavros，mavros 會斷線。其他程式也不要綁 14551；要直接讀 MAVLink，就在 QGC 沒開的時候聽 14550。
- **QGroundControl**（選用）：在主機上開就會自動連上（UDP 14550），可以看姿態、模式、參數。**QGC 的 joystick 要關掉**：QGC 與 mavros 的 system id 都是 255，兩邊的搖桿指令會打架。

## 排錯

**常見狀況**

- **`mission.sh` 卡在「等偵測」**：第一次要載入模型，最多等 300 秒。逾時就看 `docker compose logs object_detector`；權重檔在 `ml/rfdetr/weights/checkpoint_best_total.pth`。
- **`mission.sh` 卡在「等飛控 EKF 對準」**：看 `docker compose logs simulator`。
- **鍵盤、`rqt_image_view` 的視窗開不起來**：主機跑一次 `xhost +SI:localuser:root`。
- **說找不到 nvidia runtime**：照它印的指令裝 NVIDIA Container Toolkit、設定 Docker（要 sudo）。
- **mavros 一直斷線**：多半是 UDP 14551 被別的程式搶了（例如舊機體的服務），見[同時跑](#同時跑佔用的埠qgroundcontrol)。

**Gazebo 指令**：在 `simulator` 容器裡執行（`docker compose exec simulator bash`，`GZ_PARTITION` 等環境變數已經設好）。`<世界>` 是世界檔名去掉 `.sdf`（`sauvc_qual`、`sauvc_final`、`orca_pool`）。

- **船的真實位姿**：`gz model -m orca -p`（位置 m，姿態 RPY rad，Gazebo 世界座標，原點是出發位置）。
- **把船搬到某個位姿**（不重開模擬）。船沒出力時會照浮力浮回水面，所以 z 只是起始值；`set_pose` 不會把速度歸零：

  ```bash
  gz service -s /world/sauvc_qual/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
    --timeout 2000 --req 'name: "orca", position: {x: 2, z: -0.3}'
  ```

- **推船（模擬被撞）**：`sauvc_qual.sdf`、`sauvc_final.sdf` 的世界檔已經載入 ApplyLinkWrench，直接送：

  ```bash
  # 沿世界 +x 推 20 N，持續到清除為止（改成 torque: {z: 40} 是繞 z 軸逆時針 40 N·m）
  gz topic -t /world/sauvc_qual/wrench/persistent -m gz.msgs.EntityWrench \
    -p 'entity: {name: "orca::base_link", type: LINK}, wrench: {force: {x: 20}}'
  gz topic -t /world/sauvc_qual/wrench/clear -m gz.msgs.Entity -p 'name: "orca::base_link", type: LINK'
  ```

  `orca_pool.sdf` 沒有載入，要先動態加。回應常常比逾時晚，但其實已經載入，不要重送（重送會載入第二份，力加倍）：

  ```bash
  gz service -s /world/orca_pool/entity/system/add --reqtype gz.msgs.EntityPlugin_V \
    --reptype gz.msgs.Boolean --timeout 3000 --req 'entity: {id: 1, type: WORLD},
    plugins: {name: "gz::sim::systems::ApplyLinkWrench", filename: "gz-sim-apply-link-wrench-system"}'
  ```

  不要用 `set_pose` 瞬移來模擬被推：瞬移時陀螺儀量不到轉動，只有磁力計會跳，EKF 的反應跟真的被推不一樣。

**看飛控內部（控制器的目標與出力）**：MAVLink 遙測只有 20 Hz，而且沒有控制器的內部值。飛控的 DataFlash log 在 `logs/sim/ardusub/logs/*.BIN`（容器裡是 `/logs/ardusub/logs/`），用 pymavlink 讀：

```python
from pymavlink import mavutil
f = mavutil.mavlink_connection('/logs/ardusub/logs/00000001.BIN')
while (m := f.recv_match(type=['ATT', 'RATE', 'CTUN', 'BARO'])) is not None:
    print(m)
```

常用的訊息：`ATT`（`DesYaw` 目標航向、`Yaw` 實際航向）、`RATE`（`YDes` 目標角速度、`YOut` 控制器出力）、`CTUN`（`DAlt` 目標深度、`Alt` EKF 深度、`BAlt` 深度計）、`BARO`（原始水壓）。PID 各分量（`PIDY` 等）預設不記，要在解鎖前把 `LOG_BITMASK` 加上第 12 位元（4096），只對這次開機有效。

**看起來像錯誤、其實正常的訊息**

| 訊息 | 原因 |
|---|---|
| `Compass performance degraded`（解鎖時） | 沒有 GPS → 沒有 EKF 原點 → 不能查磁偏角表。實機同樣沒有 GPS |
| `GPS 1: detected u-blox` | 模擬的 GPS 設成永遠不定位（`SIM_GPS1_ENABLE 0`），但仍會被偵測到；EKF 一樣沒有水平位置 |
| `GP: No GPS fix`、`CMD: Unexpected command 410, result 4`（mavros） | 沒有 GPS，mavros 要不到 home 位置 |
| `Lost manual control`（只跑 simulator、沒跑 fc_adapter 時） | 沒有程式在送搖桿；fc_adapter 起來後就不會出現 |
| `ParticleEmitter SetColorRange is currently disabled`（三行） | 水體霧的 Gazebo 限制，見 [notes.md](notes.md) |

## 已知問題與限制

**模擬與實機的差異**

- 船的外觀、推進器位置取自 CAD（ORCA AUV 5.0 的「外殼重作版組合件」，加上「防傾斜零件」的底座、DVL、車頂零件）；質量、慣量、浮力、阻力沒有跟著改，仍沿用 [NCTU-AUV/SAUVC-Simulation](https://github.com/NCTU-AUV/SAUVC-Simulation) 的估計值，質心假設在 CAD 外框的中心（都還沒實測），而且模型沒有推進器的反應延遲。結果是模擬比實機「好控」：定深、轉向的過衝比實機小很多（轉 90° 過衝約 1.4°，實機 9～13°），定深時抵銷浮力的垂直出力約 −13 µs（實機約 −50 µs）。**模擬適合驗證流程、方向與邏輯，不適合拿來調 PID。**
- 推進器的 PWM → 推力查 T200 的公開推力表（自寫的 `orca::ThrustCurve` 外掛，16 V），有跟實機一樣的死區（約 1472～1528 µs 推力為 0）。鎖航向、定深的誤差小時 PWM 會落在死區，收斂比直線換算時慢。電壓要跟實機下水時的電池電壓一致（`model.sdf` 的 `<voltage>`）。細節見 [notes.md](notes.md)。
- **過門的平移對準（CenterGate）要有最小推力**：偏離只比門檻大一點時，算出來的 sway 只有約 0.03，換成 PWM 只偏離中位約 12 µs，落在 T200 的死區裡，推力是 0，會卡滿 40 秒才往前。`a25b087` 起還沒對準時 sway 至少 `sway_min`（0.08），模擬裡約 4 秒對準；實機還沒下水確認。往前時（ApproachGate）的 sway 修正沒有這個下限，小偏離一樣推不動。細節見 [notes.md](notes.md) 的「CAD 船體、推力死區」。
- 船的 yaw 阻尼很小：MANUAL 下 r = 300 約 170°/s。受控模式（STABILIZE、DEPTH_HOLD）有 `ATC_RATE_WPY_MAX` 60°/s 限住，跟實機一樣。
- 飛控讀到的深度比 Gazebo 的真實深度多約 2.5%：SITL 用海水密度算水壓，飛控用淡水換回深度。
- 飛控回報的深度以約 1 cm 為單位跳動。
- 船頭朝 Gazebo 的 +x（東）時，飛控航向約 77°，不是 90°：沒有 GPS 就沒有 EKF 原點，飛控不做磁偏角補償，報的是磁北航向（實機也一樣）。測試程式都用相對歸零時的航向，不受影響。
- 場地、道具、水下畫面的限制（static 的門、沒有 caustics、pinger 只有外觀…）見 [world-2027.md](world-2027.md#已知限制)。

**其他**

- ROS 2 Humble 的官方搭配是 Gazebo Fortress；這裡用 Harmonic。之後要接 ROS 橋接時用 `ros-humble-ros-gzharmonic`。

## 檔案

| 路徑（repo 根目錄起算） | 內容 |
|---|---|
| `deploy/up.sh`、`teleop.sh`、`mission.sh`… | 指令，後面加 `sim` |
| `deploy/sim/env.sh`、`deploy/sim/compose.yaml` | 模擬怎麼起、怎麼跑任務；各個服務。Mac 不一樣的部分在 `deploy/mac/` |
| `tools/sim/layout.py` | 決賽主場地的隨機佈局（`--seed`） |
| `tools/sim/start_at.py` | 換出發位置（`--start drop`、`drum`） |
| `docker/sim.Dockerfile` | ROS 2 Humble + Gazebo Harmonic + ArduSub Sub-4.7.2 SITL + [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo) 外掛 + 自寫的 gz 外掛 + MAVProxy |
| `sim/start.sh` | 依序啟動 gz sim、ardusub、mavproxy |
| `sim/plugins/thrust_curve/` | 推力曲線外掛 `orca::ThrustCurve`：PWM 查 T200 推力表（`sim/models/orca/t200_bollard.csv`）再送給 Thruster |
| `firmware/ardusub/sitl.parm` | 飛控參數（取自實機）與 SITL 模擬硬體參數 |
| `sim/worlds/orca_pool.sdf` | 空池世界（25 × 16 m、深 1.6 m，水面 z = 0） |
| `sim/worlds/sauvc_qual.sdf`、`sauvc_final.sdf` | SAUVC 2027 資格賽、決賽主場地（見 [world-2027.md](world-2027.md)） |
| `sim/worlds/generated/` | `--seed`、`--start` 產生的世界檔（不進 git） |
| `sim/models/pool/`、`sim/models/orca/` | 舊泳池、Orca（船體、浮力、阻力、8 顆推進器、IMU、ArduPilotPlugin；外觀是 `meshes/*.stl`） |
| `sim/models/orca_cam/` | Orca + 前視、底部相機（含 depth camera）+ 碰撞外框 |
| `sim/models/poolside_cam/` | 池邊的固定相機，給人在 Foxglove 看的 |
| `sim/models/pool_2027/`、`water/` | 50 × 25 m 泳池、水面與水體霧 |
| `sim/models/` 其他 | 2027 的道具：`gate`、`q_gate`、`orange_flare`、`flare_red/yellow/blue`、`drum_red/blue/red_pinger`、`target_mat`、`surfacing_square`、`start_zone`、`start_marker`、`dropper_ball` |
| `tools/sim/gen_assets.py` | 產生泳池、水、門、flare、drum 的貼圖、mesh、SDF |
| `tools/cad/sldasm_mesh.py` | SolidWorks 組合件 → `sim/models/orca/meshes/*.stl` 與各零件、推進器的姿態（不需要 SolidWorks） |
| `tools/cad/step_mesh.py` | 底座、DVL、車頂零件的 STEP → 同一個資料夾的 STL，並印出每個零件的外框（碰撞外框照它寫） |
| `sim/gz_camera_bridge.py`、`sim/underwater.py` | Gazebo 前視、底部相機 → ROS 影像，含水下後處理（`sim_cameras`） |
| `sim/referee.py`、`sim/gz_dropper_bridge.py` | 模擬裁判（`sim_referee`）、放球機構（`sim_dropper`） |
| `sim/tests/` | 規則事件的驗收（`referee_check.sh`）、佈局、浮力、相機的檢查 |
| `tools/sim_detect/` | 偵測驗證（`detect_sweep.sh`；`sim_sweep`、`detect_eval`） |
| `tools/foxglove/` | 看 rosbag 用的 Foxglove layout（`orca_mission_v2.json`、模擬的池邊視角 `orca_sim_poolside.json`，由 `make_layout.py` 產生） |
| `src/orca_bridge/` | mavros + `auv_adapter.py`，跟實機共用 |
| `tools/pool_tests/` | 水池測試腳本 |

## 之後要加東西

- **底座、DVL、車頂零件改版**：跑 `uv run tools/cad/step_mesh.py <ORCA AUV 5.0 資料夾> sim/models/orca/meshes`，網格已經在機體座標上，`model.sdf` 不用改 pose；尺寸有變的話，照印出來的外框改 `sim/models/orca_cam/model.sdf` 的碰撞外框，和 `sim/referee.py` 的 `HALF_LENGTH`、`HALF_WIDTH`。
- **CAD 改版**（外殼、推進器位置）：從雲端硬碟下載新的 `.SLDASM`，跑 `python3 tools/cad/sldasm_mesh.py <組合件.SLDASM> sim/models/orca/meshes`。它會重寫 STL，並印出各零件在機體座標的 pose、各推進器的中心與軸向，手動更新 `sim/models/orca/model.sdf` 的 `<visual>`、`thruster_N` 的 `<pose>`，以及 `sim/models/orca_cam/model.sdf` 的碰撞外框。推力方向沿用原本 joint 軸的正負號，`ArduPilotPlugin` 的對應與 `<multiplier>` 就不用改。零件名稱換了要用 `--name 零件名=檔名` 指定 STL 檔名。
- **新的世界**：`<include>` `pool_2027`、`water`（夾在 `UNDERWATER:BEGIN`／`END` 之間）、道具與 `orca_cam`，Buoyancy 一定要 `<enable>orca::base_link</enable>`（原因見 `models/orca_cam` 的註解）。`sauvc_qual.sdf`、`sauvc_final.sdf` 可以當範本。
- **新的出發位置**：在 `tools/sim/start_at.py` 的 `STARTS` 加一個、寫對應的轉換函式。
- **新的計分規則**：`sim/referee.py`，再到 `sim/tests/referee_check.py` 加一項驗收。
- **ROS 橋接、視覺、任務層**：在 `deploy/sim/compose.yaml` 新增服務（ROS 2 Humble、host network、`ROS_LOCALHOST_ONLY=1`），不改 `simulator`、`fc_adapter` 的埠與 topic。
