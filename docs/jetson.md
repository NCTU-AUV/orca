# Jetson：AUV 獨自跑（deploy/jetson）

新機體的主電腦是 Jetson Orin NX（JetPack 6.2.1），相機（D435i）和飛控（AET-H743-Basic）都直接插在 Jetson 上，所有 ROS 節點在 Jetson 的 Docker 裡跑。下水時不接筆電：任務從岸上用 ssh 啟動、在背景倒數，倒數期間拔網路線、放船下水。筆電只在岸上用：同步程式、下指令、看畫面、拉紀錄。

```
                          Jetson（deploy/jetson，ROS 2 Humble，全部在 Docker）
 D435i ─USB─> camera（realsense2_camera）─> /camera/camera/color/* ─> object_detector（TensorRT）─> /detections
                                                                                       │
 AET-H743 ─USB─> fc_adapter（mavros serial + auv_adapter）<── /auv_control ── mission（背景，orca-mission）
                    ↑ /mavros/cmd/arming（上鎖）
 霍爾感測器 ─GPIO（Pin 29）─> kill_switch ─> /kill_switch（mission 開始前檢查）
 電磁鐵 <─GPIO（Pin 31）─ ball_dropper <── /ball_dropper/command（mission 放球）
                 recorder（全程 rosbag）、marker_log、checks（持續檢查設備）、foxglove_bridge（127.0.0.1:8765）
                 stable_boxes（穩定的偵測框，只記錄）─> /detections/stable，會錄進 rosbag

 筆電 ─ssh（網路線或 Wi-Fi）─> 下指令；view.sh 轉埠看 Foxglove；logs.sh 拉紀錄；update.sh 更新程式
```

日常的指令（鍵盤操控、任務、中止、收工、看畫面、拉紀錄、更新程式）在 [README 的「日常指令」](../README.md#日常指令)，用 `deploy/` 底下那幾支，在筆電上或 `ssh` 進 Jetson 跑都一樣（在筆電上跑時，是連進去跑船上的同一支）。這裡寫的是它們在 Jetson 上怎麼做。

## 筆電連得到 Jetson（每台筆電一次）

這裡的指令都用 `orin` 這個名稱連 Jetson，要先寫進筆電的 `~/.ssh/config`。IP 和帳號問管 Jetson 的人：

```
Host orin
  HostName <Jetson 的 IP>
  User <Jetson 上的帳號>
```

接著放上金鑰，之後連線不用打密碼。`ssh-keygen` 沒有金鑰才要跑，一路按 Enter；最後一行沒有錯誤就是好了：

```bash
ssh-keygen -t ed25519
ssh-copy-id orin
ssh orin true
```

名稱不叫 `orin` 的話，`deploy/` 的指令前面加 `JETSON=<名稱>`。

### 筆電用 Wi-Fi，Jetson 接 router 的網路線（建議）

筆電不用接線，Jetson 那端走網路線。拉紀錄、看畫面會快很多：2027-01-01 量到下載約 640 Mbit/s，Jetson 用自己的 USB Wi-Fi 時只有 34 Mbit/s（2026-12-30）。上傳差不多，約 140 和 120 Mbit/s。只改筆電的 `~/.ssh/config`，Jetson 不用動。

1. Jetson 的網路線插到 router，筆電的 Wi-Fi 連同一台 router。
2. 照上面設好 `orin` 之後，查 Jetson 網路孔的位址，會印出 `fe80::` 開頭的一串（後面的 `/64` 不要）：

   ```bash
   ssh orin ip -br -6 addr show dev enP8p1s0 scope link
   ```

3. 查筆電 Wi-Fi 的介面名稱。Mac 通常是 `en0`：

   ```bash
   route -n get default | grep interface      # Mac
   ip route show default                      # Linux，看 dev 後面那個
   ```

4. 把 `~/.ssh/config` 原本的 `orin` 改名成 `orin-wifi`，再加一個新的 `orin`。位址和介面名稱中間是兩個 `%`：

   ```
   Host orin
     HostName <fe80:: 開頭的位址>%%<筆電的介面名稱>
     User <Jetson 上的帳號>

   Host orin-wifi
     HostName <Jetson 的 IP>
     User <Jetson 上的帳號>
   ```

5. 確認有走網路線，印出來的位址後面要有 `%enP8p1s0`（第一次會問要不要相信這台，打 `yes`）：

   ```bash
   ssh orin 'echo $SSH_CONNECTION'
   ```

- **不要用網路孔的 IPv4 位址（`192.168.` 開頭）代替**：Jetson 的 Wi-Fi 和網路線在同一個網段，實測筆電送過去的資料還是走 Wi-Fi。
- 網路線拔掉後 `ssh orin` 會連不上，不會自動換成 Wi-Fi。這時用 `ssh orin-wifi`，`deploy/` 的指令前面加 `JETSON=orin-wifi`。

## 第一次設定（每台 Jetson 一次）

在筆電上，repo 根目錄（Mac 匯出 ONNX 用 `deploy/mac/export_onnx.sh`）：

```bash
ml/rfdetr/export_onnx.sh                               # .pth → ONNX，並跟 PyTorch 版比對（只要權重沒換就不用重跑）
deploy/update.sh                                       # 程式和模型同步到 Jetson 的 ~/workspace/orca
ssh -t orin workspace/orca/deploy/setup.sh             # 裝 Docker（要 sudo 密碼）
deploy/up.sh                                           # 第一次：build 映像（要上網，約 40 分鐘）、轉 TensorRT 引擎（約 2.5 分鐘）並驗證
deploy/autostart.sh enable                             # 開機自動起相機、偵測、飛控（不開場次、不錄影）
```

`deploy/setup.sh` 在 Jetson 上做的事在 `install.sh`：裝 Docker 27.5.1（擋住升級：JetPack 6 的 kernel 沒有 `iptable_raw`，新版可能起不來）、登記 nvidia runtime、帳號加進 docker 群組、功耗模式 MAXN、開機跑 `jetson_clocks`、開機打開電磁鐵 Pin 31 的輸出。`autostart.sh`、`qgc.sh` 還要這個帳號開了 linger，沒開的話會印出要跑的指令。

`deploy/update.sh` 是 `rsync --delete`，含 `.git`。Jetson 上的 `logs/`、`*.engine`、`deploy/jetson/.env` 不動。偵測模型（`ml/rfdetr/weights/`）不進 git，每台電腦放的版本可能不同，所以不跟著程式換：兩邊的 ONNX 不一樣時會列出各是哪一版，輸入 `m` 才換成這台的；船上還沒有的話直接帶過去。

`deploy/jetson/` 裡的檔案（給人跑的指令都在 `deploy/`，這裡的不用直接跑）：

| 檔案 | 內容 |
|---|---|
| `env.sh` | Jetson 跟舊機體不一樣的部分：起哪些服務、怎麼等設備、遙控的視窗、任務在背景跑。共用的在 `deploy/lib/vehicle.sh` |
| `compose.yaml` | 各個服務 |
| `.env` | 這台自己的設定，不進 git，`update.sh` 不動它：kill switch 接哪支腳（`KILL_SWITCH_LINE`）、要不要經 mavproxy（`FCU_URL`）。沒有的話用預設值，見 `compose.yaml` 開頭 |
| `engine.sh` | 轉 TensorRT 引擎、驗證，見下面「偵測：TensorRT」 |
| `checks.py` | 持續檢查設備，`checks` 服務，見下面「任務怎麼跑」 |
| `services.sh` | 開機自動起服務（systemd 使用者服務 `orca.service`）、岸上的 QGC |
| `qgc.sh`、`qgc_relay.py` | 岸上的 QGC 用的兩個常駐程式，由 systemd 啟動，見下面「QGC」 |
| `install.sh` | 一次性設定，`deploy/setup.sh` 會呼叫 |
| `magnet_pin.sh` | 開機打開電磁鐵 Pin 31 的輸出（`orca-magnet-pin.service`），`install.sh` 會呼叫，也可以單獨跑 |

## 偵測：TensorRT

- 筆電上 `ml/rfdetr/export_onnx.sh` 把 `checkpoint_best_total.pth` 匯出成 `rfdetr-large.onnx`（輸入 704×704），同時產生 `rfdetr-large.json`（類別名稱）和 `check_reference.json`（PyTorch 版在 `docs/sim/reference/` 14 張圖上的結果）。
- Jetson 上第一次 `up.sh` 時用 `build_engine` 轉成 FP16 引擎 `rfdetr-large.sm87.trt10.3.0.fp16.engine`，再跟 `check_reference.json` 比對（`ml/rfdetr/check_export.py`），對不上就停下來。引擎只能在同一種 GPU、同一版 TensorRT 上用，檔名帶這兩個，換了會自動重轉。驗證通過時把上面三個檔的指紋和映像的 ID 記在 `*.engine.checked`（都沒變的話 `up.sh` 就不用再開容器確認），之後指紋不同就是模型換過了，會自動重轉、重驗證。
- 前後處理用 numpy 寫在 `src/orca_perception/orca_perception/rfdetr_trt.py`，照 rfdetr 1.12 的 `predict()`，Jetson 的映像不裝 torch。偵測節點看權重的副檔名選後端：`.pth` 是 PyTorch（筆電、模擬），`.onnx` 是 TensorRT（Jetson）。
- 映像 `docker/perception-jetson.Dockerfile`：NVIDIA 的 `l4t-tensorrt:r10.3.0-runtime`（CUDA 12.6、TensorRT 10.3，跟 JetPack 6.2 同版）加 ROS 2 Humble。JetPack 6 的 nvidia runtime 只把驅動掛進容器，CUDA、TensorRT 要在映像裡。
- CPU 這一側盡量少做事：前處理先在小的原圖上查表正規化，再直接縮放到模型的輸入緩衝區；等 GPU 時 CPU 睡著，不空轉；畫框、壓 JPEG 在另一條執行緒，不擋下一張推論；OpenCV 只用一條執行緒（參數 `cv_threads`）。模型的輸入也可以從 704 縮小到 640，GPU 會更快，準確度在測試圖片上一樣，見 [ml/rfdetr/README.md 的「輸入解析度」](../ml/rfdetr/README.md#輸入解析度)。改完跑 `src/orca_perception/test`，結果要跟原本的公式一樣。

換了權重：在筆電上依序跑 `ml/rfdetr/export_onnx.sh`、`deploy/update.sh`（問到模型時輸入 `m`）、`deploy/up.sh`（會自己重轉引擎、重驗證，要幾分鐘；不用手動刪檔案）。任務在跑時不轉，結束後要再跑一次 `deploy/up.sh`。`fetch_weights.sh` 指定的版本換了的話，匯出之前先跑一次 `ml/rfdetr/fetch_weights.sh`（會蓋掉 `weights/` 裡自己訓練的 `.pth`）。

### 底部相機的桶子模型（`drop_ball_bucket`）

第二個偵測器 `bucket_detector`，跟綠墊的 `mat_detector` 一起放在 `bucket` profile：平常不開，`mission.sh drop_ball_bucket` 會起，之後開著到 `down.sh`。

第一次（或換模型）：在筆電上依序跑 `ml/bottom_bucket/fetch_weights.sh`、`ml/bottom_bucket/export_onnx.sh`、`deploy/update.sh`（桶子模型會直接跟著更新，不會問）。Jetson 第一次起 `bucket_detector` 時會轉引擎、用 `ml/bottom_bucket/check_images/` 的 6 張實拍比對，要幾分鐘；比賽前先在 `deploy/jetson` 跑一次 `docker compose --profile bucket up -d bucket_detector`，看 `docker compose logs -f bucket_detector` 有沒有開始印 fps。

**2027-01-01 還沒在 Jetson 上跑過**：引擎轉不轉得出來、兩個模型一起跑的 GPU 負擔都要先測。`BOTTOM_IMAGE_YAW`（船頭在底部畫面的哪個方向，預設 0，2027-01-02 起相機正裝）也要先確認：船頭前方的東西應該出現在畫面上方。

## 任務怎麼跑

`deploy/mission.sh` 先起服務、開始錄影（不等設備就緒），在終端機列出樹的檢查清單，按 Enter 後用 `docker compose run -d --name orca-mission` 在背景啟動 `mission <樹> --start-delay <秒>`：

- 設備由 `checks` 服務（`checks.py`）從 `up.sh` 起就一直檢查，等 Enter 的時候每秒問它一次「這個任務還缺什麼」，有變化就印出來，還缺的話按了 Enter 也不啟動。用的是行為樹自己的 `WaitReady`，條件一樣；差別是收到過、後來斷線的也算缺。設備斷線、恢復的時間在 `docker compose logs checks`。
- 確認有錄到影、拍飛控參數快照、列飛控 SD 卡上的 `.BIN` 要好幾秒，在等 Enter 的時候背景做；做完才會啟動任務，沒錄到影就不啟動。做到一半取消的話，下一次補做。
- 在 Mac 上用假設備量過（2026-12-26，服務都開著）：從下指令到能按 Enter，原本 7～12 秒，現在約 1 秒。**Jetson 上還沒跑過**。
- 行為樹照常先等就緒（`WaitReady`），檢查清單那一步（`Confirm`）改成倒數，倒數完才歸零、解鎖、下潛。歸零在倒數之後，所以是船放到水面、靜止時的深度與航向。
- ssh 斷線（拔網路線）不影響任務。重新連上後 `docker logs -f orca-mission` 接著看。
- 任務結束後容器留著，下一次 `mission.sh` 才刪，`down.sh` 會把它的輸出存進場次的 `containers.log`。
- `stop.sh` 送 SIGTERM，mission 收尾（MANUAL、全 0、上鎖），結束的標記寫「SIGTERM」。
- 水池測試（`pool_test.sh`）在前景跑，不像任務在背景：ssh 連線結束就中止、上鎖。但網路線直接拔掉時，`sshd` 可能很久才發現斷線，這段時間測試照樣繼續；要停就用 kill switch，或重新連上後跑 `deploy/stop.sh`。要拔線跑的話用 `--bg`，見下面。

### 停用 kill switch

只在岸上、拆槳時用，例如感測器還沒裝好、手邊沒有磁鐵：

```bash
deploy/up.sh --no-kill-switch     # 停用
deploy/up.sh                      # 恢復，下水前一定要跑
```

- 停用時 `kill_switch` 服務不讀 GPIO、不上鎖，`/kill_switch` 固定發 `false`，所以任務、水池測試照樣能開始。直接把容器停掉沒有用：下一次起服務會再開，收不到 `/kill_switch` 任務也不肯開始。
- **拿開磁鐵不會停船**。要停：遙控按空白鍵、`deploy/stop.sh`，或直接斷推進器的電。拔了網路線就只剩斷電，所以停用時不要拔。
- 之後的 `teleop.sh`、`mission.sh` 維持停用。`up.sh`、`status.sh`、任務的檢查清單都會寫「停用中」；Foxglove 看不出來，照樣顯示正常。
- 恢復：再跑一次 `up.sh`（要錄影的話 `up.sh --record`，兩個選項可以一起加）。`down.sh` 之後再開、Jetson 重開機之後再開，也都是有作用的。任務在跑時不會切換。

### 沒有深度計的水池測試

全程 STABILIZE，垂直方向是開迴路（固定往下推多少），用不到深度計，也不歸零。兩支都要收得到 `/kill_switch`、磁鐵有放上才解鎖。先開始錄影（沒接相機再加 `--no-camera`）：

```bash
deploy/up.sh --record
deploy/pool_test.sh water_dive --dive 0.3 --dive-s 2 --hold 0.2    # 接著線：試下潛、壓在水裡各要多少推力，Ctrl-C 結束
deploy/pool_test.sh --bg water_qual --countdown 60                 # 資格影片：下潛 → 直走 → 順時針 180° → 走回來 → 等按 kill switch
```

- `water_dive` 找到的 `--dive`、`--dive-s`、`--hold` 直接給 `water_qual`。其他參數用 `-h` 看。
- `--bg` 在背景跑、不等 Enter，倒數時拔線、放船下水。輸出存在場次的 `pool_tests/*.out`。中止用 `deploy/stop.sh`，拔線之後只能靠 kill switch 或它自己的時間上限。
- 有深度計時拍影片用 `deploy/mission.sh qual_video`，它會定深。
- 2026-12-26 用 ArduSub SITL（內建的物理模型，不是 Gazebo）跑過整套 `water_qual`：轉 180° 停得住，拿開磁鐵會上鎖。推力的預設值沒有在新程式上下水驗證過。

## 遙控

在筆電上跑 `deploy/teleop.sh`：

- 開始：先跑 `up.sh --record`，設備就緒、錄影確定開始了才開始遙控；失敗就不開（剛開的場次也收掉）。`up.sh`、開機自動起的服務都不錄影，所以遙控一律從這支開，不要自己跑 `keyboard.py`。
- 結束：關掉遙控（關視窗、Ctrl+Q、Ctrl-C、ssh 斷線）後，停止錄影並把場次收尾（`deploy/lib/session.sh` 的 `session_end`，`down.sh` 也用它），接著拉這個場次的飛控 `.BIN`、算時間對照（見「紀錄」），其他容器不關。所以一次遙控就是一個場次；遙控前場次已經在錄的話，那個場次也在這時結束。行為樹在跑時不收尾。
- `keyboard.py` 跑在 Jetson 的 `gui_tools` 容器裡（ROS 不出 Jetson）。Ubuntu 筆電的視窗經 ssh 的 X11 轉發（`ssh -X`）顯示：容器用 host 網路，跟 Jetson 同一個 hostname，ssh 給的 `DISPLAY` 和 `~/.Xauthority` 直接能用。
- 畫面每次更新都要傳整張圖（640×430），預設只更新 5 次／秒（`--draw-hz`），`/auv_control` 照樣 20 Hz。畫面右上的 REC 是綠色才表示 recorder 在錄。
- ssh 斷線遙控就結束；沒來得及送上鎖的話，adapter 0.5 秒收不到指令改送中位、5 秒後上鎖。
- 收工（關掉所有容器）還是用 `deploy/down.sh`；場次已經被 `teleop.sh` 收尾的話，它只關容器。
- Jetson 要有 `xauth`，`sshd` 要開 `X11Forwarding`（Ubuntu 預設開）。
- 在 Mac 上跑同一支，視窗是 macOS 原生的，不用 X11（`deploy/lib/remote.sh` 設 `ORCA_WINDOW`）。只差視窗，其他（錄影、收尾、上鎖）都一樣，見 [deploy/mac](../deploy/mac/README.md#從-mac-操作-jetson)。
- `gui_tools` 用 seccomp 擋掉 `shmget`（`deploy/jetson/no-shmget.json`）：pygame（SDL 2.0.20）預設用 X11 共享記憶體（MIT-SHM）傳畫面，經 ssh 轉發時筆電掛不上 Jetson 的共享記憶體，視窗一開就以 `X_ShmAttach` 的 `BadRequest` 當掉、遙控跟著結束。`shmget` 失敗時 SDL 改用一般的 `XPutImage`。

## QGC

岸上的 QGroundControl 經網路（Jetson 的網路線接 router，或 Jetson 的 Wi-Fi）連飛控，跟 mavros 同時開著。一個序列埠不能兩個程式讀，所以由 Jetson 主機上的 mavproxy 佔著飛控的 if00，分給兩邊。每台 Jetson 各自決定要不要開：

```bash
deploy/qgc.sh enable      # 裝 MAVProxy（第一次要上網）和兩個使用者服務，開機自動跑；fc_adapter 在跑的話會重開
deploy/qgc.sh status
deploy/qgc.sh disable     # 改回 mavros 直接開 if00
```

```
飛控 USB if00 ─> orca-mavproxy ─┬─ udp 127.0.0.1:14551 ─> fc_adapter 的 mavros
                                └─ udp 127.0.0.1:14570 ─> orca-qgc-relay ─> 有線或 Wi-Fi 廣播 :14550 ─> 筆電的 QGC
```

- 筆電連上 router 的 Wi-Fi（`ORCA_AUV_FR7`）、開 QGC 就會自動連上，不用設定。筆電的防火牆要讓 UDP 14550 進來。
- Jetson 的網路線接在同一台 router 時走有線，拔掉後自動改走 Jetson 的 Wi-Fi。前提是有線的連線設定（`orin` 上叫 `pc-link`）會跟 router 要位址（`ipv4.method auto`）。
- `qgc_relay.py` 先廣播（筆電的 IP 是 DHCP 配的），收到 QGC 回的封包就改成直接送給它，5 秒沒消息再回到廣播。
- 重開 `fc_adapter` 會讓飛控上鎖，所以有任務、鍵盤操控、水池測試在跑，或飛控解鎖著時，`enable`、`disable` 都不做。
- **QGC 的 joystick 要關掉**，否則跟 mavros 的搖桿指令打架。連得上這個 Wi-Fi 的人都能用 QGC 解鎖、改參數，沒有密碼。
- `.BIN` 照舊走 if02，不經 mavproxy。遙測頻率不受 mavproxy、QGC 影響（`--streamrate=-1`，飛控也設了 `MAV1_OPTIONS 4`）。
- 2026-12-26 用 SITL 驗證過：mavros 經 mavproxy 連上飛控，假的 QGC 經 `qgc_relay.py` 收得到心跳、讀得到參數。

出事時讓船上鎖、浮上來的三層保護見 [architecture.md 的「分層」](architecture.md#分層)。

## 紀錄

場次的規則、目錄結構跟筆電一樣（`deploy/lib/session.sh` 檔頭、[laptop-rpi-relay.md 的「紀錄」](laptop-rpi-relay.md#紀錄)），在 Jetson 的 `deploy/jetson/logs/session/`，筆電用 `deploy/logs.sh` 拉回同一個路徑。差別：

- 相機的壓縮影像由 Jetson 自己壓（image_transport）。30 fps 時相機每秒約 1.9 MB、全部合計約每小時 9～10 GB；15 fps 約減半（未實測）。Jetson 的 NVMe 剩約 400 GB。
- 飛控的 `.BIN`：Jetson 自己拉，不經 RPi。見下面。

### 飛控的 `.BIN`

`.BIN` 的內容、頻率、對時、轉 CSV 跟筆電一樣（[laptop-rpi-relay.md 的「飛控的 DataFlash」](laptop-rpi-relay.md#飛控的-dataflashbin)）。拉法不同：

- 飛控 USB 有兩個 MAVLink 序列埠，mavros 佔著 `…-if00`，拉檔用 `…-if02`（`SERIAL7`，`SERIAL7_PROTOCOL 2`），不跟 mavros 搶。路徑由 `mavros_serial.yaml` 的 `fcu_url` 把 `if00` 換成 `if02` 得到，換飛控只要改那裡。
- `tools/fc_logs/fc_logs.py`（MAVFTP，跟 RPi 用的是同一支）在 `fc_adapter` 容器裡跑（它掛了 `/dev`、有 ttyACM 的權限），直接寫進 `<場次>/fc_logs/`：先寫 `.part`，完整了才改名。`orca-base` 映像為此裝了 pymavlink 2.4.50。
- 什麼時候拉：開新場次時記下 SD 卡上已有的 `.BIN`（`info/fc_logs_start.txt`）；`teleop.sh` 關掉遙控、`down.sh` 收尾時拉「開始時沒有的，或變大了」的檔，再從 bag 算時間對照（`info/fc_time.csv`）。飛控要上鎖，上鎖後會先等檔案 2 秒內不再變大（最多 30 秒）。
- 拉完、算完對時後接著自動做：`.BIN` 轉成帶 ROS 時間的 CSV（`fc_logs/<編號>/<類型>.csv`），以及估每顆推進器的推力、電流、轉速（`fc_logs/<編號>/thrusters.csv`，做法和限制見 [laptop-rpi-relay.md 的「每顆推進器」](laptop-rpi-relay.md#飛控的-dataflashbin)）。在 `orca-base` 映像裡跑。
- 手動：`deploy/fc_logs.sh list`、`fetch [場次] [編號...]`、`csv [場次]`、`est [場次]`。list、fetch 要 `fc_adapter` 在跑；在筆電上跑的話，fetch 的檔案留在船上，csv、est 用 `deploy/logs.sh` 拉回來的紀錄。
- 用 SITL 驗證過（2026-12-05）：UDP 和序列埠（pty 接 SITL）兩種連法都能列出、下載，檔案跟 SITL 寫的逐位元組相同；`session_fc_logs_fetch` 的「只拉新增、變大的檔」也驗證過；解鎖中會拒絕下載。
- 實機（2026-12-29，舊機體的 CUAV V5）：if02 下載約 400 KiB/s，跟經 RPi 時差不多。SD 卡上的檔越多，列檔越慢：262 個檔要 21 秒，超過 pymavlink 預設的 5 秒，會印「列不出 /APM/LOGS（RemoteReplyTimeout）」、整天的場次都沒拉到，所以 `fc_logs.py` 把列檔的時限加長到 90 秒。開場次、收尾時都要列檔，嫌慢就備份後清掉 SD 卡上的舊檔。
- if02 同一時間只能有一個程式開：推進器測試（`tools/hw_tests/motor_test.sh`）也走它，不要同時跑。

## 實測數字（2026-11-26，Orin NX 16 GB、MAXN＋`jetson_clocks`）

| 項目 | 相機 15 fps（現在的設定） | 相機 30 fps |
|---|---|---|
| 偵測 | 15 fps | 23～25 fps |
| 推論（含 CPU 上的前後處理） | 39 ms | 38～40 ms |
| 拍攝到 `/detections` | 約 106 ms | 約 90～97 ms |
| 整機功耗 | 約 14 W | 約 18 W |

這張表是 2026-12-25 改寫前處理、2026-12-26 改寫偵測節點之前量的，還沒重量。重量的方法見下面「量偵測的速度」。

- 前視相機固定 15 fps 的理由見 [architecture.md 的「幀率」](architecture.md#幀率)。
- 推論 39 ms 裡 GPU 約 22～24 ms，其餘是縮放與正規化（CPU）。
- 25W 模式 GPU 被鎖在 408 MHz，會慢很多（[ml/rfdetr/README.md](../ml/rfdetr/README.md#jetson-orin-nx-實測2026-11-26)），所以 `install.sh` 設 MAXN、開機跑 `jetson_clocks`。
- 飛控遙測：`imu/data`、`rel_alt`、`rc/out` 都是 20 Hz。
- 引擎：轉檔 146 秒、62 MB，載入不到 1 秒。記憶體用約 3.5／15.6 GB。

### 量偵測的速度

**平常跑的時候**：偵測節點每 5 秒每台相機印一行，`docker compose logs --tail 20 object_detector`（在 `deploy/jetson` 裡），錄下來的 `/rosout` 也有：

```
camera_color_optical_frame: 15.0 fps, wait 45 ms, infer 28 ms (pre 3.0, gpu 24.0, post 0.5), total 74 ms, worst 101 ms
```

（上面的數字是格式範例。）`wait` 是拍攝到開始處理（曝光、USB、相機節點、傳輸、排隊），`total` 是拍攝到 `/detections` 發出去，`worst` 是這 5 秒最久的一次。兩台相機輪流用同一個模型，所以 `infer` 加上發布要在 33 ms 以內，兩台才都有 15 fps；超過時 `image_topics` 排在後面的那台掉得比較多（預設是底部相機），直接看各自的 fps，跟 `wait` 長短無關。

**只量模型**：不需要相機，會把幾種設定各跑 10 秒，印每一段的時間和佔多少 CPU。

```bash
cd deploy/jetson
docker compose stop object_detector
docker compose run --rm object_detector ros2 run orca_perception bench
docker compose start object_detector
```

「睡」和「轉」那兩行的 CPU 差多少，就是等 GPU 時不空轉省下來的。整機的 GPU、功耗、溫度另外開一個終端機看 `tegrastats`。

## 前視相機的白平衡

固定在 6500，不讓相機自己調（[`deploy/jetson/compose.yaml`](../deploy/jetson/compose.yaml) 的 `camera`）。之後錄來訓練模型的影片，顏色才會一致。曝光還是自動的。**還沒在真的相機上確認過**，只用驅動的程式接假的相機試過。

- 岸上看畫面會偏黃，是正常的。
- 6500 是還沒下水前選的：它是相機的上限，把水裡最弱的紅色放大最多。拿 110 張真實照片加上偏藍、偏黃試過，偵測找到的桿子和認錯顏色的比例都差不多，所以選多少對偵測影響不大。**選定之後就不要再改**，改了前後的影片不能放在一起比。
- 只有 Jetson 這樣設。舊機體的 RPi 轉接（`deploy/rpi-relay/cam_relay.py`）還是自動白平衡。

**改數值**：在筆電上改 `deploy/jetson/compose.yaml`，跑 `deploy/update.sh`，再到 Jetson 的 `deploy/jetson` 裡套用（`up.sh` 不會重開在跑的容器）。以下都在那個資料夾跑：

```bash
docker compose up -d camera
```

**看相機真正的設定**：D435i 要是自動 0、數值 6500。底部相機也可能列出來，不用管它。

```bash
docker compose exec -T camera bash -c 'for d in /dev/video*; do v4l2-ctl -d $d -l 2>/dev/null | grep white_balance && echo "↑ $d"; done'
```

不要用 `ros2 param get` 看：那是程式想要的值，相機沒收下時它照樣印 6500。

**在水裡試別的值**：2800～6500、10 的倍數，一定要有小數點。馬上生效：

```bash
docker compose exec camera /entrypoint.sh ros2 param set /camera/camera rgb_camera.white_balance 5500.0
```

試完一定要重開相機，才會變回 `compose.yaml` 裡的值。這裡用 `up -d` 沒有用，設定沒改過它就不會重開：

```bash
docker compose restart camera
```

## 前視相機換成 USB 相機

D435i 壞掉時的替代：SPCA2650 雙鏡頭 USB 相機（2026-12-30 起裝在 orin 上，上下顛倒裝）。[`deploy/jetson/uvc_camera.py`](../deploy/jetson/uvc_camera.py) 發一樣的 topic，下游不用改；只用其中一個鏡頭，沒有深度。

在那台的 `deploy/jetson/.env` 加一行 `FRONT_CAMERA=uvc`，再到 `deploy/jetson` 裡套用。換回 D435i 就拿掉那行，再跑一次：

```bash
docker compose up -d camera
```

- **水平視角 91.7°**，寫在 orin 的 `deploy/jetson/.env`：`FRONT_HFOV=91.7`（要有小數點）。`.env` 不進 git，換一台 Jetson 要自己加這行，再套用一次。2026-12-31 在空氣中量的，只適用 640×480、單一鏡頭的畫面；沒做棋盤格校正，沒有畸變參數，水下還沒驗證。換相機要重量；沒寫的話 `camera_info` 的內參是 0，畫面、偵測、錄影、遙控都能用，但用到前視的任務不會開始。
- **白平衡固定在 4600**，不是 D435i 的 6500：這台在 6500 時畫面很黃，4600 時灰色是中性的，跟相機自動調的結果一樣（2026-12-30 岸上量的，水下還沒看過）。改 `compose.yaml` 裡的 `white_balance:=4600`，0 是自動。
- 相機裝正了的話，拿掉 `compose.yaml` 裡的 `rotate_180:=true`。

## 底部相機的顏色

水下的藍桶會拍成紫色（空氣中正常），所以 `compose.yaml` 的 `bottom_camera` 用 `controls` 把相機的 `hue` 設成 -2000：每 1000 約轉 10°，負的是把紫往藍轉，白色和亮度不變。代價是空氣中的黃色會偏橘。

不用重開服務就能試別的值（重開後回到 `compose.yaml` 的值）：

```bash
docker compose exec bottom_camera v4l2-ctl -d /dev/v4l/by-id/usb-lihappe8_Corp._USB_2.0_Camera-video-index0 --set-ctrl=hue=-2000
```

白平衡是相機自己調的：這台的 `white_balance_temperature` 從 2500 改到 7000，畫面都一樣（2026-12-31）。

## 踩過的坑

- **改了 `MAV1_*` 要重開飛控**：遙測頻率寫進參數後不會馬上生效，重開才會。重開後 mavros 自己會重新連上，`fc_adapter` 不用重開。
- **`docker compose run` 會讀標準輸入**：`mission.sh` 列檢查清單時沒擋掉的話，會吃掉等 Enter 要讀的輸入。腳本裡跑的 `docker compose run`／`exec` 都加 `< /dev/null`。
- **標記漏寫進 `markers.csv`**：Jetson 上 DDS 的配對比筆電慢，發布端看到訂閱者時，marker_log 那端可能還沒配對好。`Marker` 等訂閱者到齊後再等 0.3 秒才發。
- **`import tensorrt` 在 docker build 時會失敗**：要主機的驅動函式庫（`libnvdla_compiler.so`），nvidia runtime 只在容器跑起來時掛進來。Dockerfile 只檢查檔案在不在。
- **剛加進 docker 群組時，使用者的 systemd 沒有這個群組**：它是開機時啟動的，要重開機才會更新。`orca.service` 用 `sg docker` 跑，不用等重開機。
- **`rs_launch.py` 會丟掉它不認得的參數**：只印一行黃色的警告，相機照樣起來，看起來像有設定。白平衡就是這樣，要寫在 `config_file` 裡；型別不對（要小數卻寫整數）也只有警告。寫在 `config_file` 裡也會印類似的警告（`in config file is not supported`），但值有傳進去，不用管它（2026-12-27，4.59.2）。
- **D435i 接在 USB2 也能跑**：640×480 彩色 15～30 fps 夠用；要開深度影像就要接 USB3。
- **別的程式會佔相機和飛控**：隊友的 `~/workspace/hw_check` 面板（已停用開機自啟，`systemctl --user enable orca-dashboard` 可以開回來）、`~/rfdetr_jetson/stream_rs.py`。跑 orca 時這些要關掉。

## 還沒做

- DVL（Nortek DVL1000，192.168.50.2）、底部相機的校正（`camera_info` 還是空的，`orca_mission` 先用標稱視角 120° 換算；`drop_ball_bucket` 對準時只看圓心離中央幾個直徑，不受影響）。
- 每顆推進器的轉速、電流、溫度錄不到：電變是 Blue Robotics Basic ESC，只吃 PWM（`MOT_PWM_TYPE 0`），沒有回傳的線，原廠韌體也不支援雙向 DShot（2026-12-05 查的，Blue Robotics 論壇的官方回覆）。錄得到的是送出去的 PWM（bag 的 `/mavros/rc/out` 20 Hz、`.BIN` 的 `RCOU` 10 Hz、`MOTB`）和整台的電池電壓、電流（`BAT`）。
  - 刷第三方韌體（Bluejay、JESC）最多只多轉速，電流、溫度一樣沒有；原廠說大概不能用，換掉韌體也可能失去原廠的支援，不做。
  - 要每顆的電流、轉速：換成有回傳的電變（BLHeli32／AM32 加回傳線，或支援雙向 DShot 的），或每顆推進器的電源線加電流感測。
  - 不換硬體的折衷：收尾時用 PWM 和電池電壓查 T200 的官方性能表，估每顆的推力、電流、轉速（`fc_logs/<編號>/thrusters.csv`，見上面「紀錄」）。是穩態、繫留的估計，不是量測。
