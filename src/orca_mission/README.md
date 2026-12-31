# orca_mission：行為樹決策層

偵測結果加上飛控狀態，換算成 `/auv_control`。整個任務流程寫在 `trees/*.yaml`，旁邊有自動產生的流程圖（`trees/*.md`，GitHub、VS Code 都能直接顯示）。

| 樹 | 內容 | 流程圖 |
|---|---|---|
| `gate_pass` | 過門：航向從解鎖起就鎖住（歸零時的船頭方向），對準只用 sway 平移 | [gate_pass.md](trees/gate_pass.md) |
| `gate_pass_yaw` | 過門：下潛後原地轉 yaw 找門，找到後轉回歸零時的航向鎖住，往門那邊 sway 平移到門正前方、接近、盲走過門就上浮（沒有 U-turn）；找不到門就往前走一段再找；先平移到門前，往前時看到橘色 flare 擋路就繞過 | [gate_pass_yaw.md](trees/gate_pass_yaw.md) |
| `smoke_test` | 動作測試（下潛、轉向、前進、上浮），不需要相機 | [smoke_test.md](trees/smoke_test.md) |
| `drop_ball` | 投球：找 drum（左右轉頭；只看到綠墊就先開去綠墊，都沒看到就往前走再找）→ 看到 drum 就轉頭對準、開過去，前視看得到時船頭一直跟著它，看不到才鎖住航向直走到底部相機看到 → 停在正上方 → 放球。需要底部相機與放球機構；綠墊帶路、放球前的顏色確認（預設關閉，`-p fill_min=0.8` 打開）要另外開 `drum_cv.py --mat-only`（模擬自動開） | [drop_ball.md](trees/drop_ball.md) |
| `drop_ball_color` | 投球，底部只認藍色（不用模型，只投得了藍桶）：前視看得到桶子時只看前視，看不到了才換底部相機作主 → 停在正上方、船停住 → 放球。前視認錯桶、對準時跟丟，就沿綠墊左右掃。要有 `drum_cv.py --mat-only`（模擬、Jetson 的 `mat_detector` 服務） | [drop_ball_color.md](trees/drop_ball_color.md) |
| `drop_ball_mat` | 投球，給傳統 CV（[`tools/cv/drum_cv.py`](../../tools/cv/drum_cv.py)）用：前視只對準、接近綠墊（`target_mat`），到了用底部相機沿綠墊左右平移掃出 drum → 停在正上方 → 放球 | [drop_ball_mat.md](trees/drop_ball_mat.md) |
| `drop_test` | 水下放球測試：下潛、停、放球，不需要相機 | [drop_test.md](trees/drop_test.md) |
| `flare_hit` | 撞柱（紅黃藍 flare）：從投球完的位置出發，照水下通訊給的順序撞（等 3 秒沒收到就用預設的 `default_order`）。每支：掃一圈找（沒看到就照 `legs` 走一段再掃）→ 撞（跟 `flare_single` 一樣：往前走，同時轉 yaw 把柱子放在畫面正中間，柱子離開畫面後再往前 `ram_s` 秒；不估距離），接著找下一支。只撞這次決定的顏色，橘色擋在前面就停下來 | [flare_hit.md](trees/flare_hit.md) |
| `flare_single` | 撞柱測試，只撞一支：下潛 → 原地轉 yaw 找（看到就停）→ 往前走，同時轉 yaw 把柱子放在畫面正中間 → 柱子離開畫面後再往前 6 秒（`-p ram_s=…`）→ 上浮。不估距離、不看順序、不走 `legs`，任何一步失敗就上浮。不判斷顏色，**橘色也會撞**，`-p flare=red_flare` 只撞紅的 | [flare_single.md](trees/flare_single.md) |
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
- 標記（`/session/marker`）：開始時一筆，帶程式版本（`ORCA_GIT`，`mission.sh` 傳進來）；結束（上浮後）一筆，帶結果。兩筆都含 run 的名稱。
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
| `orca_mission/tasks/` | 執行器：`Hold`、`Dive`、`TurnTo`、`Cruise`（placeholder）、`CruiseDistance`（走到推算距離就停），`FindGate`（原地轉頭找門）、`AlignTo`、`CenterGate`、`ApproachGate`（過門），`FindDrum`（轉頭找 drum、靠綠墊帶路）、`ApproachTarget`、`SweepMat`（沿綠墊掃 drum）、`CenterOver`（投球），`ApproachDrum`（前視看不到才換底部）、`CenterBlue`（底部只看藍色，停住才算）（`drop_ball_color`，`tasks/drum_color.py`），`ScanFor`、`Search`、`ApproachFlare`、`ChaseFlare`（往前走、轉 yaw 把柱子放在畫面中間，不估距離；`flare_single`、`flare_hit` 都用它）、`GoToPoint`（走到推算位置）（撞柱），`Dodge`（左右平移閃過橘色 flare，`tasks/avoid.py`） |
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
- **投球**：`drop_ball` 用 `FindDrum` 找 drum。drum 只認 `/detections`（RF-DETR）；綠墊來自 `/detections/mat`（`tools/cv/drum_cv.py --mat-only`），兩個來源分開存，那邊只收 `target_mat`（帶路）和 `blue_fill`（放球前的顏色確認）。顏色確認預設關閉（`fill_min` 0），沒有 `--mat-only` 也能跑，只是沒有綠墊帶路，只靠轉頭和往前走找。要用顏色確認就加 `-p fill_min=0.8`，這時收不到藍色比例就不會開始。**實機（`deploy/jetson`）還沒有自動開 `--mat-only` 的服務**，要用綠墊或顏色確認時自己開。往前走只照開始時的航向走固定秒數，不看池壁。看到 drum 就原地轉頭對準（`AlignTo`）再開過去；前視看得到 drum 時目標航向一直跟著它的方位（`track_yaw`），不用 sway，看不到（約 3 m 內從畫面下緣出去）才鎖住航向直走，之後只用 sway、surge 微調。看得到時推力 `surge_far`（0.25），看不到就降到 `surge`（0.15）。掉幀 1 秒以內又看到就恢復；看不到超過 1 秒就鎖死，不加速、船頭也不跟之後冒出來的框（只用 sway 修）。整段不估距離，池深、相機校正不影響投球（2026-12-30 起；之前是推算剩 4.5 m 就放慢，下面的 Gazebo 數字是之前的）。`-p track_yaw=false`：對準之後就鎖住，左右用 sway 修（下面的 Gazebo 數字是這種）。只看到綠墊時才開去綠墊、左右平移找。之後跟丟就失敗，不會再轉頭找。路上看到的 flare 照樣記進推算位置的地圖（結束時印在終端機），不影響前進；整段都不閃柱子，橘色 flare 擋在路上也會直直開過去（2026-12-30 起，之前找 drum 時會繞）。`CenterOver` 沒對準就失敗、不放球；`fill_min` > 0、投藍 drum 時還要底部畫面中央的圓圈（直徑不超過 drum 框寬的 3/4）裡藍色 ≥ `fill_min`，紅的不看。不看整個畫面的藍色比例，因為 drum 還完整在畫面裡時偏了也不變。2026-12-30 模擬影像：誤差 0.08 個直徑以內時都 ≥ 0.99（5 百分位），0.2～0.35 時中位數 0.64，0.35～0.6 時 0.15；真的 drum、水下的顏色沒量過。2026-12-30 Gazebo（底部相機 70°、`drop_ball`，當時 `fill_min` 是 0.8）：drum 在前 9.4 m 左 3.3 m（兩次，一次路旁多一支紅 flare）、前 3.9 m 左 5.4 m、前 1.4 m 右 4.1 m，4 次都投進，整趟 61～68 秒，放球時離 drum 中心 0.12 m 以內。同樣起點試過「先平移到 drum 正前方再往前」（a465d76），57～100 秒，也都投進。開過去時不閃柱子：前 9.4 m 那兩次離路旁的黃 flare 最近約 1.0 m（平移那版 0.4 m）；平面模型 315 種佈局離橘色 flare 最近 0.68 m（平移那版 1.01 m），看佈局，沒有哪一種一定比較遠。電磁鐵和底部相機不在同一點時，用 `aim_x`、`aim_y` 補（裝好後在岸上量）。俯視的 drum：drum 佔畫面太大時偵測不到（70° 鏡頭、投球深度 1.0 m）；底部相機 120°、0.5 m 時分數中位數 0.94（2026-11-26 模擬）。模擬的底部相機 2026-12-30 起是 70°，實機的規格是 120°、有畸變，要再確認。`CenterOver` 的推力有下限 0.1，小推力會落在 T200 的死區裡推不動。
- **投球，底部只認藍色**：`drop_ball_color`（[`tasks/drum_color.py`](orca_mission/tasks/drum_color.py)）。
  - **哪台相機作主**：`ApproachDrum` 在前視看得到桶子時不理底部。前視連續 1 秒看不到才看底部：最後的框碰到畫面下緣，就正式換底部、不再理前視；在畫面中間不見的，前視又看到就回去跟著它。
  - **底部認桶子**：`/detections/mat` 的 `blue_blob`（藍色、形狀像桶子、周圍是綠墊）決定往哪移，`blue_fill`（圓圈裡藍色的比例）決定能不能放。RF-DETR 在底部看到的桶子不看。
  - **放球**：`CenterBlue` 要藍色 ≥ `fill_min`，再加上「誤差 ≤ `center_tol`、船速 ≤ `still` 滿 2 秒」或「船速 ≤ `still_fill` 連續 `fill_s` 秒」（船速是相對桶子的）。速度用藍色塊在畫面上移動多快算。
  - **掃綠墊**：開過綠墊還沒看到藍色、或對準失敗時，轉回 `FindDrum` 開始時的航向再左右掃，所以出發時船頭要大致垂直綠墊的長邊。
  - **實機下水前**：底部相機的曝光、白平衡要鎖住，`aim_x`、`aim_y` 要量，`mat_detector` 的 `--aim-x`、`--aim-y` 要一起改（不一樣時不會放球）。水下的顏色門檻還沒用真的底部畫面驗證過。
- **閃橘色 flare**（`gate_pass_yaw` 的 `AvoidObstacle`，`tasks/avoid.py`）：找不到門往前走的時候，以及轉頭找門（`FindGate`）、轉回歸零航向之後接近門的時候，只要船在往前（surge > 0），前視一看到橘色 flare（只認模型給的 `orange_flare`，被認成黃的不閃），在 `avoid_see_dist`（8 m）內、估得出距離（框下緣出了畫面、估不出來時當作 2 m），就估它和門中線在哪（門中線用門框的偏移 ÷ 框寬 × 門寬）。照現在的位置直直往門中線走會離它 < `avoid_clearance`（1.2 m）就停掉接近門，改跑 `Dodge`：航向不動，surge、sway 一起出（斜著走），在 flare 前 `avoid_pass_len`（0.8 m）偏到它旁邊 1.2 m → 保持到過了它 0.8 m（看不到它時再多 1 m）→ 結束，從「平移對準門」重來：回到門中線靠視覺（CenterGate），不照推算的門中線斜著衝回去（推算的門中線、flare 距離在 Gazebo 裡會差 1 m，斜衝回去會停在離門很近、還沒對準的地方）。往哪邊繞挑時間短的（含回到門中線的 `avoid_merge`），時間一樣挑橫移少的。看得到時 flare、門的位置以最近的觀測為主。接手時把前一個動作的速度算進去；橫向差 0.25 m 以內不修，要修就至少 sway 0.15（剛好超過死區的小推力，推算以為不動，Gazebo 裡會推著船漂）；看不到 flare、已經在它旁邊時不往它那邊橫移（還在 1.2 m 外可以往繞行的線靠）。繞完一律重跑平移對準、接近門，對齊完才盲衝；`@gate_bearing` 換成「從繞完的位置看門中線在哪邊」（整段都沒看到門就不換，沿用 `FindGate` 找到的方位），CenterGate 看不到門時往那邊平移找。CenterGate 不後退（船後面沒有相機，退回去會撞到剛繞過的 flare）：flare 離門太近（約 2.5 m 以內）、繞完已經近到看不到門時，往門那邊平移找不到就失敗。不看 `arena_bounds`。位移都是推算的，實機要先校正 `odometry`。2026-12-29 Gazebo 決賽場地（當時加在 `gate_pass`，`gate_pass -p depth=1.0`，flare 移到門前 5 m，在門中線上、偏左 0.5 m、偏右 0.8 m 三種）：都在約 7 m 外、剛出現在畫面左緣時就開始繞，裁判沒記到任何接觸，船實際離 flare 最近 0.91～1.0 m，三次都過門、20 分（偏右那次過門時偏門中心 0.4 m）。平面模型的測試在 `test/test_avoid_flow.py`。2026-12-29 平面模型（`gate_pass_yaw`）掃 315 組：門在前方 8／10／12 m、橫向 0／±1.5／±3／±5 m，flare 在門前 2.5／4／5.5 m、離門中線 0／±0.4／±0.9 m：282 組過門（偏門中心最多 0.2 m），都沒撞到；離 flare 最近的中位數 1.01 m，平移到門中線時 flare 才從畫面邊緣進來、已經在前面 2.5 m 的 4 組只有 0.43～0.45 m（船中心到 flare 中心）。沒過的 33 組都是 flare 在門前 2.5 m：繞完已經近到看不到門，CenterGate 找不到就失敗（離 flare 最近 0.97 m）。代表的幾組留在 `test_layouts_from_sweep`、`test_flare_too_close_to_gate_fails_safely`。2026-12-29 Gazebo 決賽場地（`gate_pass_yaw -p depth=1.0`，船在出發區，門在前方 10.8 m）跑 7 種佈局：預設、flare 在門中線上離門 5 m、偏右 0.8 m 離門 5 m、門在左／右前方畫面外、flare 在平移的路上，6 組都過門、20 分（偏門中心 1.4～3.7 cm），裁判沒記到接觸；flare 在門中線上、離門 2.5 m 那組找不到門，沒碰到東西，浮上來 5 分（試過繞完看不到門就邊退邊平移找，船斜著退回去擦到 flare、整趟中止，所以不退）。同一天再跑 8 種規則範圍內的佈局（flare 在場地 y = 4～8 m，離門至少 4 m；離門 2.5 m 那組比賽不會出現）：門偏左右 0～11.2 m、flare 在船前 2.8～6.8 m、起點換到場地左右兩側，都過門、20 分（偏門中心 1.2～4.0 cm），船中心實際離 flare 最近 0.94 m；門偏 10.8、11.2 m 那兩組原本找不到門（Dodge 沒看到門卻蓋掉門的方位，往反方向平移），修正後重跑才過。平面模型另掃門偏 7～13 m 共 240 組：深度 1.0 m 時 232 組過門、0 碰撞（沒過的 8 組是門偏 13 m，平移逾時）；**深度 0.30 m 時有 12 組撞到 flare**：flare 在船前 2.8 m、從畫面邊緣進來，框下緣已經出畫面，距離只能當作 2 m（`near_guess`），猜錯就繞到它身上，沒修（預設深度已改成 1.0 m，`-p depth` 設淺時要注意）。預設深度 1.0 m 重掃上面的 315 組：313 組過門、0 碰撞，離 flare 最近 1.0 m（前面 282 組那次是深度 0.30 m）。Gazebo 不加 `-p depth` 跑一次（門偏左 1.8 m、flare 在船前 2.8 m）：下潛到 1.0 m、過門、20 分。平移對準門時不閃：先平移到門前，開始往前才看 flare 擋不擋路。以前平移到一半看到就繞，會繞過根本不擋路的 flare，還可能把門繞出畫面。`CenterGate` 0.5 秒以內（`lost_s`）沒看到門時照上一個指令、對準的計時不重來（遠處的門分數在門檻上下跳）。2026-12-29 改成這樣之後，平面模型 555 組（上面的 315 + 240）全過、0 碰撞；Gazebo 同樣 8 種佈局都過門、20 分，沒碰到東西，平均 99 秒（以前 93 秒）：多的時間主要在平移的最後 0.5 個門寬，sway 降到 `sway_min`（0.08，低於推進器死區約 0.09）慢慢蹭，要 7～17 秒。`sway_min` 改成 0.12 之後，同樣 8 種佈局平均 92 秒，另外 7 種新佈局也都過門、20 分，離 flare 最近 0.90 m、過門最多偏 9 cm。死區是模擬校正的，實機要再確認。選哪邊繞不考慮池壁：門離右牆 1.8 m 那組往牆邊繞，船中心離牆最近 0.97 m。還沒處理：第一輪找不到門、往前走之後，flare 可能在船的側面，前視看不到，平移會撞上（平面模型刻意排 560 組，撞 4 組）。還沒在實機跑過；`gate_pass` 不閃。
- **撞柱**：flare 的偵測距離短（模擬、水下效果開：紅約 4 m、黃藍約 6 m），從 drum 原地掃常常看不到，所以 `Search` 照固定的 `legs`（航向、秒數）走一段再掃。從沒看過的 flare 只能靠 `legs` 盲找，在 `legs` 先走的反方向又在偵測距離外時，常常找到 `search_timeout` 就跳過。橘色 flare 只認模型給的 `orange_flare`（2026-12-30 起不再用框上下緣的仰角量高度來猜顏色）；模型把橘色認成 `yellow_flare` 時（模擬常見）會被當成黃的去撞，要靠模型改善。池深只在 `config/orca.yaml` 的 `odometry.floor` 改一個地方（估距離用），執行器和 flare 地圖都用它，樹的 `depth` 要跟著池深改。深度全程固定在 `depth`（1.0）：深度是飛控讀數，從船浮在水面時歸零，船中心的實際深度要再加約 0.2 m（模擬 0.21 m），所以船身實際在 1.06～1.34 m，撞球和桿子最上面。2026-12-03 模擬用 1.3 撞在離桿底 0.42 m 處，flare 被推走、球沒掉。因為船身跟 flare 一樣高，`Search` 走的時候前面近處（約 1.5 m、±20°）有別的 flare 或橘色 flare 就停下來掃，不撞它。看過的 flare 記在地圖上（推算位置），之後要找它就先往那裡走；走的範圍限制在 `arena_bounds`（泳池座標，避開池壁、不回到門的另一邊），`arena_origin` 是出發時船在泳池的位置（模擬 `--start drop` 自動帶）。沒有範圍限制時，`legs` 沿 flare 帶往 +x 走撞了 x = 50 的池壁兩次（−5 分，5 次 abort），現在走到 `arena_bounds` 邊上就停。撞完不驗證球有沒有掉。
- **底部相機**：模擬有；實機在 Jetson 上由 `bottom_camera` 服務（`usb_cam`）發 `/bottom_camera/image_raw`、`camera_info`（frame_id `bottom_camera_optical_frame`），RPi 轉接沒有這一路。還沒校正，`camera_info` 的內參是 0，所以用 `config/orca.yaml` 的標稱視角（120°、640×480）換算，收到有校正的內參就改用那份。前視相機沒有標稱值，沒校正就不會開始。
