# orca_mission：行為樹決策層

偵測結果加上飛控狀態，換算成 `/auv_control`。整個任務流程寫在 `trees/*.yaml`，旁邊有自動產生的流程圖（`trees/*.md`，GitHub、VS Code 都能直接顯示）。

| 樹 | 內容 | 流程圖 |
|---|---|---|
| `gate_pass` | 過門：航向從解鎖起就鎖住（歸零時的船頭方向），對準只用 sway 平移 | [gate_pass.md](trees/gate_pass.md) |
| `gate_pass_yaw` | 過門：下潛後原地轉 yaw 找門，找到後轉回歸零時的航向鎖住，往門那邊 sway 平移到門正前方、接近、盲走過門就上浮（沒有 U-turn）；找不到門就往前走一段再找；先平移到門前，往前時看到橘色 flare 擋路就繞過 | [gate_pass_yaw.md](trees/gate_pass_yaw.md) |
| `avoid_test` | 避障測試，不找門、不過門：下潛 → 沿歸零時的航向直走 `cruise_s`（3）秒，看到紅色柱子（`red_flare`）擋路就繞過，橘色的不繞（避障的程式、參數跟 `gate_pass_yaw` 一樣，但不看門，`avoid_pass_s` 是 12 秒）→ 從繞完的位置接續直走，走完 `cruise_s` 剩下的秒數 → 上浮。從 flare 前方約 3 m 出發，整趟往前約 4 m。沒看到 flare 也算成功，有沒有繞要看終端機 | [avoid_test.md](trees/avoid_test.md) |
| `smoke_test` | 動作測試（下潛、轉向、前進、上浮），不需要相機 | [smoke_test.md](trees/smoke_test.md) |
| `drop_ball` | 投球：找 drum（左右轉頭；只看到綠墊就先開去綠墊，都沒看到就往前走再找）→ 看到 drum 就轉頭對準、開過去，前視看得到時船頭一直跟著它，看不到才鎖住航向直走到底部相機看到 → 停在正上方 → 放球。需要底部相機與放球機構；綠墊帶路、放球前的顏色確認（預設關閉，`-p fill_min=0.8` 打開）要另外開 `drum_cv.py --mat-only`（模擬自動開） | [drop_ball.md](trees/drop_ball.md) |
| `drop_ball_mat` | 投球，給傳統 CV（[`tools/cv/drum_cv.py`](../../tools/cv/drum_cv.py)）用：前視只對準、接近綠墊（`target_mat`），到了用底部相機沿綠墊左右平移掃出 drum → 停在正上方 → 放球 | [drop_ball_mat.md](trees/drop_ball_mat.md) |
| `drop_ball_bucket` | 投球，底部相機用桶子模型（`ml/bottom_bucket` 的 v2_6k，輸出圓心）：找藍桶跟 `drop_ball` 一樣，在綠墊上平移時前視看到也算 → 開過去，前視看得到時一直修 yaw，**前視看不到 1 秒之後才開始看底部相機** → 平移到圓心正上方，連續 2 秒誤差在 0.08 個桶子直徑（約 5 cm）以內才放球。Jetson、模擬的 `mission.sh` 會自己起桶子模型和綠墊偵測 | [drop_ball_bucket.md](trees/drop_ball_bucket.md) |
| `bucket_hold_test` | 測試底部相機的對準（`tasks/bucket_hold.py`）：小桶（寬 17 cm），從盆子正上方潛 10 cm，維持對準 3 分鐘（`hold_s`），不放球。誤差用盆寬換成公分，再扣掉船身傾斜和磁鐵的位置。水深、盆寬、盆高和船上量來的尺寸寫在任務檔 | [bucket_hold_test.md](trees/bucket_hold_test.md) |
| `bucket_hold_test_big` | 同上，大桶（寬 38 cm）、不下潛：用 STABILIZE 浮在水面 | [bucket_hold_test_big.md](trees/bucket_hold_test_big.md) |
| `drop_test` | 水下放球測試：下潛、停、放球，不需要相機 | [drop_test.md](trees/drop_test.md) |
| `flare_hit` | 撞柱（紅黃藍 flare）：從投球完的位置出發，照水下通訊給的順序撞（等 3 秒沒收到就用預設的 `default_order`）。每支：掃一圈找（沒看到就照 `legs` 走一段再掃）→ 撞（跟 `flare_single` 一樣：往前走，同時轉 yaw 把柱子放在畫面正中間，柱子離開畫面後再往前 `ram_s` 秒；不估距離），接著找下一支。只撞這次決定的顏色，不看橘色（規則上它在導航門之前，不在撞柱的區域） | [flare_hit.md](trees/flare_hit.md) |
| `flare_single` | 撞柱測試，只撞一支：下潛 → 原地轉 yaw 找（看到就停）→ 往前走，同時轉 yaw 把柱子放在畫面正中間 → 柱子離開畫面後再往前 6 秒（`-p ram_s=…`）→ 上浮。不估距離、不看順序、不走 `legs`。找到之後又看不到、還沒開始往前時，5 秒後重新轉一圈找（`flare_hit`、`flare_single_avoid` 也是），都沒有就上浮；其他任何一步失敗也上浮。不判斷顏色，**橘色也會撞**，`-p flare=red_flare` 只撞紅的 | [flare_single.md](trees/flare_single.md) |
| `flare_single_avoid` | 撞柱測試，只撞一支、途中會避障：撞法跟 `flare_single` 一樣，但預設只撞藍色。往前撞時看到黃色柱子擋路、而且比藍色近，就往旁邊讓開、直走過去（`avoid_pass_s` 預設 2 秒，照約 4～5 cm 的細柱子訂的），在那裡重新轉 yaw 找柱子（往右繞就先往左找），直接走過去，不平移回原來的線。繞 2 次還擋路就失敗、上浮。`-p flare=…` 換目標，`-p avoid=…` 換要閃的 | [flare_single_avoid.md](trees/flare_single_avoid.md) |
| `qual_video` | 資格影片（Rulebook 第 6 節）：下潛 → 直走約 5 m → 順時針轉 180° → 往回約 2 m → 停在水下等潛水員按 kill switch。距離用推算位置，不需要相機 | [qual_video.md](trees/qual_video.md) |

## 跑

平常用 `deploy/mission.sh`（模擬是 `deploy/mission.sh sim`）跑，指令見 [README 的「日常指令」](../../README.md#日常指令)，模擬的其他選項（`smoke_test`、隨機佈局等）見 [docs/sim/README.md](../../docs/sim/README.md#跑行為樹missionsh)。它們都是把參數交給容器裡的 `mission`：

```
mission <樹> [-p 名稱=值 ...] [--no-checklist] [--print-tree] [--run-name 名稱]
```

- `-p` 覆寫樹的 `vars`，例如 `-p depth=0.5 -p pass_s=20`。
- `--no-checklist`：不列檢查清單、不等 Enter（只在模擬用）。`--print-tree`：只印出樹的結構，不執行。`--run-name`：CSV 的檔名與標記裡的名稱，預設 `<樹>_<時間>`。

無論樹成功或失敗、流程中飛控自己上鎖、程式出錯、Ctrl-C、Ctrl-Z、Ctrl-\、SIGHUP（用 `nohup` 啟動的不理它、繼續跑）、`docker stop`，都會送 MANUAL、全 0、DISARM，並等飛控上鎖。adapter 的看門狗在 0.5 秒沒收到 `/auv_control` 時只改送中位（ALT_HOLD 下船會停在水裡維持深度），5 秒還沒恢復而且解鎖著才上鎖；5 秒太晚，所以 mission 還是要自己上鎖。

**關掉終端機不會中止任務**：`deploy/mission.sh` 把它跑在容器裡，終端機或 ssh 斷了容器收不到訊號，任務會繼續跑到完。要中止就 `docker stop` 那個 mission 容器（或 `deploy/stop.sh`），或拿掉磁鐵。只有直接在終端機裡執行 `mission` 時，關掉終端機才會收到 SIGHUP。

開始前 `WaitReady` 會等到飛控連線、收得到深度和航向、樹要用的相機和偵測都有資料，而且沒有別的程式（遙控、水池測試）在送 `/auv_control`（被強制結束的程式，約 20 秒後 ROS 才會當它不在），缺什麼會寫在節點的回饋；`Arm` 解鎖前再看一次深度、航向和 `/auv_control`。

終端機寫不出去、CSV 寫不進去（磁碟滿了）都不會中斷任務：CSV 停止記錄並說一次。

`/mavros/state` 跟著飛控心跳，只有 1 Hz，所以「飛控已上鎖」要等 DISARM 送出 0.5 秒之後新收到的狀態才算數，通常在收尾開始後 0.5～1.5 秒印出來；5 秒內沒有等到（或跟飛控斷線）就印「飛控沒有上鎖！」。

上鎖之後會等船浮上水面（深度 ≤ 0.05 m 持續 1 秒，最多 30 秒）才結束，CSV 跟著記到上浮的過程。rosbag 也錄到上浮為止：模擬的 `mission.sh` 在 `mission` 結束後才停止錄影，實機是全程錄影、結束的標記在上浮之後才發。等的時候再按一次 Ctrl-C 就不等；`docker stop` 不等。

## 看狀態

- 終端機每 0.5 秒印一行：目前的節點、深度、航向、指令、執行器的回饋。
- `/mission/status`（`std_msgs/String`，JSON，2 Hz）。
- 即時看整棵樹每個節點的狀態：`docker compose --profile mission run --rm mission py-trees-tree-watcher`。
- CSV（20 Hz）：實機在 `deploy/jetson/logs/session/<場次>/mission/<樹>_<時間>.csv`，模擬在 `deploy/sim/logs/mission/<樹>_<時間>.csv`（`--run-name` 可以指定檔名）。
- 標記（`/session/marker`）：開始時一筆，帶程式版本（`ORCA_GIT`，`mission.sh` 傳進來）；每換一個步驟一筆，例如 `gate_pass_20261120_101500 → 下潛`；結束（上浮後）一筆，帶結果。每一筆都含 run 的名稱。一次 tick（0.1 秒）之內就跑完的節點不會有標記，同一個步驟重試也不另外標。
- rosbag（MCAP，Foxglove 直接開）：模擬每次 `deploy/mission.sh sim` 錄一個，在 `deploy/sim/logs/bag/<樹>_<時間>/`，跟 CSV 同名，影像只有畫好框的 JPEG；實機是場次的全程錄影，用 `deploy/slice.sh --match <樹>_<時間>` 切出這次任務（見 [docs/laptop-rpi-relay.md](../../docs/laptop-rpi-relay.md#紀錄)）。

## 穩定的偵測框

模型常常漏看一兩幀，或分數在門檻上下跳，框就會閃。`stable_boxes` 把前視相機的 `/detections` 變穩，發在 `/detections/stable`。**目前只拿來記錄**，任務程式讀的還是 `/detections`。

1. 0.5 分以上的框照樣輸出，不多等。
2. 同一個東西（同名、方向差不多）0.5 秒內看到兩次 0.5 分以上才算數；算數之後，掉到 0.4 分也收。
3. 算數的東西這一幀沒有框：用上一個框補，照航向的變化左右移，最多補 0.5 秒。框的中心出了畫面就不補。

它不管船在哪、東西在哪，所以不需要 DVL，也不用設池深。

輸出跟 `/detections` 一樣（`vision_msgs/Detection2DArray`），差別在每個框：

| 欄位 | 內容 |
|---|---|
| `id` | 編號，同一個東西一直是同一個 |
| `header.stamp` | 最後一次真的看到的拍攝時間。比整則訊息的 `header.stamp` 舊，就是補的 |
| `score` | 這個東西到目前為止的最高分。這樣任務的門檻不會把 0.4 分的那幾幀丟掉，同名的有好幾個時目標也不會跳來跳去 |

```
ros2 run orca_mission stable_boxes                                   # 跟著船跑
ros2 run orca_mission stable_boxes --bag <rosbag 資料夾> [--out 結果.jsonl]    # 從錄好的 rosbag 重算，跟線上是同一段程式
```

不用自己啟動：Jetson 和模擬（有相機的場地）都預設會起 `stable_boxes` 服務，錄影時 `/detections/stable` 會一起錄進 rosbag。

| | 啟動並錄 rosbag | rosbag 在 |
|---|---|---|
| Jetson | `deploy/teleop.sh`、`deploy/mission.sh`，或只錄影：`deploy/up.sh --record` | `deploy/jetson/logs/session/<場次>/bag_*` |
| 模擬 | `deploy/mission.sh sim <任務>` | `deploy/sim/logs/bag/<任務>_<時間>` |

相機內參是在空氣中校正的，水裡角度會放大約 1.33 倍，所以**實船的資料要加 `--water 1.33`**（模擬不用；Jetson 的服務已經加了）。

用錄影比過（真船 2026-12-29 水下 6 分鐘，模擬撞柱 4 趟）：

| | 每分鐘閃幾次 | 東西在的時候有框 | 同名的有兩個以上時，最高分的那個換了幾次 |
|---|---|---|---|
| 真船，只看 0.5 分以上 | 59 | 80% | 167 |
| 真船，`stable_boxes` | 6.5 | 96% | 3 |
| 模擬，只看 0.5 分以上 | 20 | 91% | 265 |
| 模擬，`stable_boxes` | 3.1 | 98% | 42 |

試過、不值得所以沒放進來的：用框的移動速度預測（跟只看航向差不多）、分數收到 0.25（真船 6.5 → 4.5 次，但假框變多）。要加新的規則，先確認它在全部的錄影平均都有比較好。

已知的弱點：

- 名字認錯時，它也會穩定地錯下去；連續好幾秒看不到，它補不了。這兩個要靠模型。
- **相機裝反時航向的修正方向也會反**，比不修正還糟。下水前先確認：船往右轉，畫面裡的東西要往左移。
- 真船快速轉彎的資料很少，轉彎時準不準只在模擬確認過。
- 任務程式要改用它之前：「連續看到幾秒」和放球只能算真的看到的框，不能算補的；拿「看不到了」當作很近的任務，會最多晚 0.5 秒。

## 架構

```
/mavros/state、rel_alt、imu/data ─> VehicleState ─┐
/detections + 各相機 camera_info ─> Perception ───┤
/comms/flare_order（水下通訊） ───────────────────┴─> Snapshot（每次 tick 一份，唯讀）
                                                         │
        行為樹 10 Hz（任務層：順序、重試、逾時、條件、就緒檢查、歸零、解鎖）
                                                         │ start／status／cancel
        TaskRunner 20 Hz（一次只跑一個執行器，經 Shaper 限幅、限轉速）──> /auv_control
```

| 檔案 | 內容 |
|---|---|
| `orca_mission/node.py` | ROS 節點：訂閱、計時器、收尾（`mission` 指令） |
| `orca_mission/vehicle.py` | `VehicleState`（mavros → 深度、航向；自己記零點；航向歷史內插）、`Command`、`Shaper` |
| `orca_mission/localizer.py` | 推算位置（推力 × 時間，沿航向積分）與 flare 地圖（看過的 flare 推算在哪），由 TaskRunner 每一步更新，Snapshot 的 `pose`、`flare_map` |
| `orca_mission/perception.py` | `/detections` → `Sighting`：方位角、仰角、偏移、框寬、拍攝當下的航向、絕對方位；`last_seen` |
| `orca_mission/stable_boxes.py` | 穩定的偵測框：漏看時補最多 0.5 秒、固定的編號，也可以拿 rosbag 重算，見[穩定的偵測框](#穩定的偵測框)。**目前只記錄，任務程式沒有用** |
| `orca_mission/task_runner.py` | `TaskRunner`：`/auv_control` 唯一的主人 |
| `orca_mission/tasks/` | 執行器：`Hold`、`Dive`、`TurnTo`、`Cruise`（placeholder）、`CruiseDistance`（走到推算距離就停），`FindGate`（原地轉頭找門）、`AlignTo`、`CenterGate`、`ApproachGate`（過門），`FindDrum`（轉頭找 drum、靠綠墊帶路）、`ApproachTarget`、`SweepMat`（沿綠墊掃 drum）、`CenterOver`、`CenterBucket`（對準桶子模型的圓心）（投球），`ScanFor`、`Search`、`ApproachFlare`、`ChaseFlare`（往前走、轉 yaw 把柱子放在畫面中間，不估距離；`flare_single`、`flare_single_avoid`、`flare_hit` 都用它）、`GoToPoint`（走到推算位置）（撞柱），`Dodge`（往旁邊讓開、直走過橘色 flare，只看畫面比例，`tasks/avoid.py`） |
| `orca_mission/bt/behaviours.py` | 行為樹的葉節點：`TaskAction`（包執行器），`WaitReady`、`Confirm`、`Zero`、`Arm`、`Finish`、`Seen`、`DropBall`，撞柱的 `WaitOrder`、`PickFlare`、`MarkHit`；裝飾節點 `Timeout`（用 Snapshot 的時間）、`AvoidObstacle`（看到橘色 flare 擋路就跑 `Dodge`） |
| `orca_mission/bt/loader.py` | YAML → py_trees，載入時檢查（節點種類、參數名稱、必填、型別，以及執行器自己的規則 `Task.check`） |
| `orca_mission/bt/render.py` | YAML → Mermaid 流程圖（`render_tree` 指令） |
| `config/orca.yaml` | 相機（frame_id、camera_info topic、安裝角度、沒校正時的標稱視角）、指令上限、水下通訊的 topic（`comms.flare_order_topic`）、推算位置的速度比例與池深（`odometry`） |
| `test/` | 單元測試，以及用平面模型跑完整過門流程的測試（不需要 ROS）；`test_interrupt.py` 跑真的 mission，測中斷、出錯、飛控自己上鎖時會收尾（要 ROS） |

規則：

- 控制只經 `/auv_control`，mavros 的 topic 只讀，`orca_bridge`（adapter）不改。
- 模式固定 DEPTH_HOLD，`use_depth_target`、`use_yaw_target` 全程 true，不切回 yaw 轉速。原因是切回去之後的 5 秒內，飛控對 yaw 輸入沒有反應。
- 目標航向每秒最多變 `limits.yaw_rate` 度（預設 30°/s）。大角度轉向會自動拆成小步，所以不會出現「相鄰兩筆目標差 180°、飛控不知道往哪邊轉」的情形。
- 執行器只決定目標深度、目標航向和正規化的 surge／sway，閉迴路交給飛控。歸零、解鎖、切模式、放球只有任務層節點能做。
- 放球經 `/ball_dropper/set_hold`（實機 `ball_dropper`、模擬 `sim_dropper`），狀態讀 `/ball_dropper/holding`。`WaitReady` 加 `dropper: true` 會等到回報「吸住」才開始。
- 執行器結束後，保持它最後的目標深度和航向，推力歸 0。下一個執行器從這個目標（沒經過限速的）開始，不是從限速中途的航向。
- 執行時才知道的東西（例如這次要撞哪個顏色）放在 `Context.memory`，YAML 參數寫 `'@名稱'` 引用：任務層節點（`PickFlare`、`MarkHit`）和執行器成功時的 `outputs`（`ScanFor` 挑到的 flare）寫入，節點開始時才取值。

## 寫一棵樹

格式說明在 [`orca_mission/bt/loader.py`](orca_mission/bt/loader.py) 開頭，可用的節點和參數看 `tasks/`、`bt/behaviours.py`。重點：

- 組合節點：`Sequence`、`Selector`（`memory` 預設 true）、`Parallel`（`policy: all | one`）。裝飾節點：`Timeout`、`Retry`、`Inverter`、`ForceSuccess`、`AvoidObstacle`（包住會往前走的動作，見[已知限制](#已知限制)的閃橘色 flare）。
- 任何節點都可以加 `timeout: 秒`、`retry: 次數`（每次重試各自計時）、`name`。
- `vars` 裡的值用 `$名稱` 引用，指令列可以用 `-p` 覆寫。
- 參數名字寫錯、缺了必填參數、型別不對（數字、true/false、列表），或 `legs`、`origin`、`bounds` 的格式不對，載入時就會報錯並指出在樹裡的哪個位置。label 的名稱打錯不會被擋下來。

改完 YAML 要重新產生流程圖，CI 會檢查兩者是否一致：

```bash
# 在 repo 根目錄，寫 trees/*.md。compose 的服務把 src/ 掛成唯讀，寫不進去，所以用 docker run
docker run --rm --network none -u "$(id -u):$(id -g)" -e ORCA_TREES_DIR=/opt/orca_ws/src/orca_mission/trees \
  -v "$PWD/src:/opt/orca_ws/src" -v "$PWD:/out" orca-mission render_tree
```

只看一棵樹時，後面加樹的名稱；再加 `--svg /out/<檔名>.svg` 會另外用 graphviz 畫一張，存在 repo 根目錄（不要放在 `src/` 底下：多一個檔案，`up.sh` 就會重 build 映像）。

新增執行器：在 `tasks/` 寫一個 `Task` 子類別（`Params` dataclass 加上 `step()`，參數有自己的規則就再寫 `check()`），然後加進 `tasks/__init__.py` 的 `TASKS`。

## 測試

```bash
cd src/orca_mission && python3 -m pytest test        # 要有 py_trees；或在 mission 容器裡跑
```

`test_interrupt.py` 要 ROS 和 `py_trees_ros`、`mavros_msgs` 等套件，也要先 `source install/setup.bash`，缺了就整個檔案跳過。CI 設了 `ORCA_REQUIRE_ROS_TESTS=1`，缺套件會是錯誤，不會默默跳過。

## 已知限制

- **遙測是 20 Hz**（2026-11-19 之前約 4 Hz；mavros 拉參數時約 5 Hz）。影像的絕對方位用航向歷史內插；轉向中內插誤差會變大，所以要用絕對方位時，先讓船停止轉向再量。對準（`AlignTo`）用的是「拍攝當下的航向 + 方位角」。
- **水平方向沒有定位**（沒有 DVL、GPS），前進距離只能用時間估（`Cruise`）。`localizer.py` 用推力 × 時間推算位置，誤差會隨距離累積，只拿來「大概往那邊走，到了再用相機找」和避開池壁（`Search` 的 `bounds`），不拿來對準。速度比例在 `config/orca.yaml` 的 `odometry`，實機要在水池校正。
- **內參是空氣中的**：平面視窗在水下會把角度放大約 1.33 倍。閉迴路會收斂，只是等效增益變小。
- **模擬比實機容易**：畫面乾淨，偵測比實機穩定，只適合驗證流程和正負號。
- **投球**：`drop_ball` 用 `FindDrum` 找 drum。drum 只認 `/detections`（RF-DETR）；綠墊來自 `/detections/mat`（`tools/cv/drum_cv.py --mat-only`），兩個來源分開存，那邊只收 `target_mat`（帶路）和 `blue_fill`（放球前的顏色確認）。顏色確認預設關閉（`fill_min` 0），沒有 `--mat-only` 也能跑，只是沒有綠墊帶路，只靠轉頭和往前走找。要用顏色確認就加 `-p fill_min=0.8`，這時收不到藍色比例就不會開始。實機（`deploy/jetson`）只有 `drop_ball_bucket` 會自動開 `--mat-only` 的服務（`mat_detector`），`drop_ball` 要用綠墊或顏色確認時自己開（`docker compose --profile bucket up -d mat_detector`）。往前走只照開始時的航向走固定秒數，不看池壁。看到 drum 就原地轉頭對準（`AlignTo`）再開過去；前視看得到 drum 時目標航向一直跟著它的方位（`track_yaw`），不用 sway，看不到（約 3 m 內從畫面下緣出去）才鎖住航向直走，之後只用 sway、surge 微調。看得到時推力 `surge_far`（0.25），看不到就降到 `surge`（0.15）。掉幀 1 秒以內又看到就恢復；看不到超過 1 秒就鎖死，不加速、船頭也不跟之後冒出來的框（只用 sway 修）。整段不估距離，池深、相機校正不影響投球（2026-12-30 起；之前是推算剩 4.5 m 就放慢，下面的 Gazebo 數字是之前的）。`-p track_yaw=false`：對準之後就鎖住，左右用 sway 修（下面的 Gazebo 數字是這種）。只看到綠墊時才開去綠墊、左右平移找。之後跟丟就失敗，不會再轉頭找。路上看到的 flare 照樣記進推算位置的地圖（結束時印在終端機），不影響前進；整段都不閃柱子，橘色 flare 擋在路上也會直直開過去（2026-12-30 起，之前找 drum 時會繞）。`CenterOver` 沒對準就失敗、不放球；`fill_min` > 0、投藍 drum 時還要底部畫面中央的圓圈（直徑不超過 drum 框寬的 3/4）裡藍色 ≥ `fill_min`，紅的不看。不看整個畫面的藍色比例，因為 drum 還完整在畫面裡時偏了也不變。2026-12-30 模擬影像：誤差 0.08 個直徑以內時都 ≥ 0.99（5 百分位），0.2～0.35 時中位數 0.64，0.35～0.6 時 0.15；真的 drum、水下的顏色沒量過。2026-12-30 Gazebo（底部相機 70°、`drop_ball`，當時 `fill_min` 是 0.8）：drum 在前 9.4 m 左 3.3 m（兩次，一次路旁多一支紅 flare）、前 3.9 m 左 5.4 m、前 1.4 m 右 4.1 m，4 次都投進，整趟 61～68 秒，放球時離 drum 中心 0.12 m 以內。同樣起點試過「先平移到 drum 正前方再往前」（a465d76），57～100 秒，也都投進。開過去時不閃柱子：前 9.4 m 那兩次離路旁的黃 flare 最近約 1.0 m（平移那版 0.4 m）；平面模型 315 種佈局離橘色 flare 最近 0.68 m（平移那版 1.01 m），看佈局，沒有哪一種一定比較遠。電磁鐵和底部相機不在同一點時，用 `aim_x`、`aim_y` 補（裝好後在岸上量）。俯視的 drum：drum 佔畫面太大時偵測不到（70° 鏡頭、投球深度 1.0 m）；底部相機 120°、0.5 m 時分數中位數 0.94（2026-11-26 模擬）。模擬的底部相機 2026-12-30 起是 70°、2027-01-01 起是 40°（照實機錄影估的約 38°）；上面的數字都是之前的視角，40° 時 `drop_ball`、`drop_ball_mat` 沒有調過：平面模型裡在綠墊上平移掃不到 drum，有水流、途中掉幀時也會錯過。`CenterOver` 的推力有下限 0.1，小推力會落在 T200 的死區裡推不動。
- **投球，底部用桶子模型**（`drop_ball_bucket`）：底部的藍桶只看 `/detections/bucket`（樹裡寫 `bottom:bucket`），其他任務看不到它。
  - **分數不到 0.5 的圓，要有 1/4 直徑以上伸進畫面才算看到**（`perception.py` 的 `BUCKET_SURE`、`BUCKET_MIN_INSIDE`）。模型會把「淺藍池底＋綠墊的邊」認成一個很大的圓，只有一小角在畫面裡（2027-01-01 模擬：分數 0.21～0.31，伸進來最多 0.18 個直徑）；沒擋掉時船還沒到桶子就停下來對準、跟丟、失敗。真的桶子只露出一段時，模擬裡有 0.9 以上。
  - 底部相機視角窄（模擬 40°、實機約 38°，還沒量過），所以到了綠墊近緣要再往前開 `onto_extra_s`（4 秒）到中線附近才左右掃。平面模型：藍桶前後離中線 0.3 m 以內都掃得到，相機正裝、轉 45° 都一樣。
  - **深度有上限**：對準時要看得到左右的桶緣，鏡頭離桶口要約 0.95 m 以上，所以 `depth` ≤ 池深 − 1.45 m。2 m 深的池子 0.5 剛好，更淺的池子要調小。
  - 底部相機轉著裝時設 `image_yaw`（`config/orca.yaml`；Jetson 用 `deploy/jetson/.env` 的 `BOTTOM_IMAGE_YAW`，預設 0：2027-01-02 起相機正裝）。下水前要確認，設錯會往錯的方向平移。
  - 球沒對準就不放，跟丟就失敗、上浮，球還在船上。
- **撞柱途中避障**（`flare_single_avoid`，預設撞藍閃黃）：什麼時候繞、怎麼繞跟下一條一樣，但往前撞的時候（`ChaseFlare.ignores`）船頭離柱子的方向超過 5°、黃色沒有比藍色近、或藍色下緣已經出畫面而且沒有更近的黃色時不閃。場地裡的柱子都一樣高，所以比誰近直接比框高。2027-01-02 平面模型（沒有水流），藍色在前 3～5 m、黃色在中間偏 0.35 m 以內，視角 43°、56°、69° 各 200 組隨機位置：各撞到 188 組，另外 12 組藍色一開始就被黃色擋住；都沒碰到黃色，繞的時候船中心離黃色最近 0.42 m。要離遠一點就加大 `avoid_lane_min`：12 時最近 0.47 m（43°）～0.81 m（69°），撞到的組數一樣。做不到的：
  - 藍色被黃色完全擋住就找不到，轉一圈後上浮。擺的時候藍色要偏開「船到黃色」的連線至少 30 cm。
  - 顏色認錯就會撞錯或閃錯：只看模型給的 label。
  - 轉頭找的時候船會被水流帶走，可能漂到黃色旁邊，側面沒有相機看不到：2027-01-01 平面模型（當時閃的是橘色）加 5 cm/s 水流，300 組有 4 組碰到。
- **閃橘色 flare**（`gate_pass_yaw`、`avoid_test`、`flare_single_avoid` 的 `AvoidObstacle`；`avoid_test` 閃的是紅色柱子，`flare_single_avoid` 閃的是黃色柱子，`tasks/avoid.py`）：只看畫面比例，不估距離、不用推算位置（2026-12-31 起；之前是估公尺座標、規劃路徑點）。
  - 位置用 `lane` = `offset_x` ÷（2 × 框寬），也就是 flare 離船頭正前方幾個 flare 寬，跟距離、相機內參、水下折射無關。遠近只看框寬（框寬 ÷ 畫面寬）。
  - 什麼時候繞：船在往前（surge > 0），前視看到 `orange_flare`（只認模型給的 label，被認成黃的不閃），框寬 ≥ `avoid_see_width`（0.018，空氣中約 8 m）、1 秒內至少 3 幀，而且落在「船正前方到門中線」左右各 `avoid_lane_min`（8 個寬，約 1.2 m）以內。平移對準門時不繞。往橫移總量少的那邊繞，差不多就往右。
  - 怎麼繞：航向不動，橫移到 flare 在旁邊 8 個寬；框寬 ≥ `avoid_near_width`（0.045）還不夠就停止前進、只橫移。夠了就直走，flare 離開畫面 0.7 秒後**用 `avoid_surge`（0.3）固定再直走 `avoid_pass_s`（15 秒，約 4.5 m）**，不管看不看得到門；途中又看到就照畫面重來、重新計時。空間還不夠就跟丟：不前進，往外橫移累計滿 7 秒再直走。
  - 一次超過 `avoid_timeout`（90 秒）不算失敗：flare 還在前面看得到，就回到「平移對準門」繼續任務，往前時還擋路再繞一次；flare 已經離開畫面（可能就在船旁邊）就先走完再回去，免得往門平移撞上它。繞了 2 次還擋路，或整段 300 秒到了才失敗、上浮。找門途中往前走時繞不過去，這一輪算沒找到，重新轉頭找門。2027-01-01 平面模型掃 315 組（水下視角）：預設 90 秒時結果跟改之前一樣；上限故意設成 10／15／20／25／30 秒也都過門、離 flare 最近 1.05 m。沒跑過 Gazebo。
  - 繞完從「平移對準門」重來。看不到門時往最後看到的門中線那邊找（扣掉之後橫移的量，分不出來就往繞行的反側；整段都沒看到門就沿用 `FindGate` 的方位）。`CenterGate` 不後退：船後面沒有相機，退回去會撞到剛繞過的 flare，所以繞完太近、看不到門時，平移找不到就失敗。
  - **`avoid_pass_s` 要照實際船速訂**，改 `avoid_surge` 也要跟著改。flare 離開畫面時還在前方 3 m 多（水下視角），約要走「那時的距離 + 1.4 m」。實機量到的船速：

    | 動作 | 船速 | 來源 |
    |---|---|---|
    | 水下前進，推力 0.3 | 0.30 m/s（時間常數約 1.25 秒） | 2026-12-12 `qual_video` 直走 5 趟，DVL |
    | 水面前進，推力 0.3 | 0.38 m/s | 2026-12-12 遙控，DVL |
    | 水面後退，推力 0.3 | 0.36～0.38 m/s | 2026-12-29 遙控，橘柱框寬的變化（假設直徑 15 cm） |
    | 水下前進，推力 0.2 | 約 0.20 m/s（0.19～0.26） | 2026-12-30 `flare_single` 直衝，黃柱框高的變化；柱高約 0.8 m 是用深度計反推的 |
    | 水面平移，推力 0.3 | 約 0.28 m/s | 2026-12-12 遙控，DVL，只推了 2.7 秒。**水下平移沒有量過** |

  - 平面模型 315 組（門在前方 10.8 m、flare 離門至少 4 m，`test/sweep_avoid.py`；沒有水流、沒有死區，只能拿來比較）。每格是「沒過門的組數／船中心離 flare 不到 0.45 m 的組數」，船速 100% 是推力 0.3 → 0.30 m/s（平移也一起乘）：

    | 視角、秒數 | 船速 75% | 85% | 100% | 125% |
    |---|---|---|---|---|
    | 水下（fx 806）13 秒 | 0／116 | 0／91 | 0／0 | 0／0 |
    | 水下 **15 秒** | 0／85 | 0／0 | 0／0 | 5／0 |
    | 水下 17 秒 | 0／0 | 0／0 | 0／0 | 54／0 |
    | 空氣中（fx 606，跟 Gazebo 差不多）13 秒 | 0／0 | 0／0 | 0／0 | 10／0 |
    | 空氣中 **15 秒** | 0／0 | 0／0 | 0／0 | 67／0 |
    | 空氣中 17 秒 | 0／0 | 0／0 | 20／0 | 120／0 |

  - Gazebo（2026-12-31，推力 0.3、15 秒）：seed 1、28、75、87、126、132、133、135 共 8 組都過門、沒撞、各 20 分。seed 1 的 flare 不擋路、沒有繞；其他 7 組離 flare 最近 0.60～1.22 m（船中心；不到約 0.45 m 就會碰到）。改之前（推力 0.2、32 秒）seed 87 撞到 flare、被 abort。
  - **Gazebo 跟實機的差別**：秒數用真實時間數，Gazebo 只有 0.84～0.91 倍速，15 秒只走 3.4～3.8 m，實機約 4.5 m；模擬的 flare 框比實物寬約 1.37 倍，讓開得比較多（約 2 m），flare 也比較早離開畫面。實機的黃柱框寬沒有這個偏差，橘柱還沒單獨驗證。
  - 還沒處理：第一輪找不到門、往前走之後，flare 可能在船的側面，前視看不到，平移會撞上（舊做法的平面模型刻意排 560 組，撞 4 組）。選哪邊繞不看池壁。經過 flare 時看不到它，水流把船橫著推也不會發現。
  - **這個做法還沒下過水**。`gate_pass` 不閃。
- **撞柱**：flare 的偵測距離短（模擬、水下效果開：紅約 4 m、黃藍約 6 m），從 drum 原地掃常常看不到，所以 `Search` 照固定的 `legs`（航向、秒數）走一段再掃。從沒看過的 flare 只能靠 `legs` 盲找，在 `legs` 先走的反方向又在偵測距離外時，常常找到 `search_timeout` 就跳過。橘色 flare 只認模型給的 `orange_flare`（2026-12-30 起不再用框上下緣的仰角量高度來猜顏色）；模型把橘色認成 `yellow_flare` 時（模擬常見）會被當成黃的去撞，要靠模型改善。池深只在 `config/orca.yaml` 的 `odometry.floor` 改一個地方（估距離用），執行器和 flare 地圖都用它，樹的 `depth` 要跟著池深改。深度全程固定在 `depth`（1.0）：深度是飛控讀數，從船浮在水面時歸零，船中心的實際深度要再加約 0.2 m（模擬 0.21 m），所以船身實際在 1.06～1.34 m，撞球和桿子最上面。2026-12-03 模擬用 1.3 撞在離桿底 0.42 m 處，flare 被推走、球沒掉。因為船身跟 flare 一樣高，`Search` 走的時候前面近處（約 1.5 m、±20°）有別的 flare（紅黃藍）就停下來掃，不撞它。看過的 flare 記在地圖上（推算位置），之後要找它就先往那裡走；走的範圍限制在 `arena_bounds`（泳池座標，避開池壁、不回到門的另一邊），`arena_origin` 是出發時船在泳池的位置（模擬 `--start drop` 自動帶）。沒有範圍限制時，`legs` 沿 flare 帶往 +x 走撞了 x = 50 的池壁兩次（−5 分，5 次 abort），現在走到 `arena_bounds` 邊上就停。撞完不驗證球有沒有掉。
- **底部相機**：模擬有；實機在 Jetson 上由 `bottom_camera` 服務（`deploy/jetson/uvc_camera.py`）發 `/bottom_camera/image_raw`、`camera_info`（frame_id `bottom_camera_optical_frame`），RPi 轉接沒有這一路。還沒校正，`camera_info` 的內參是 0，所以用 `config/orca.yaml` 的標稱視角（120°、640×480）換算，收到有校正的內參就改用那份。前視相機沒有標稱值，沒校正就不會開始。
