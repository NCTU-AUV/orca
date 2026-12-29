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
                 recorder（全程 rosbag）、marker_log、foxglove_bridge（127.0.0.1:8765）

 筆電 ─ssh（網路線或 Wi-Fi）─> 下指令；view.sh 轉埠看 Foxglove；pull.sh 拉紀錄；sync.sh 同步程式
```

日常的指令（同步、開工、任務、中止、收工、看畫面、拉紀錄）在 [README 的「Jetson」](../README.md#jetsonauv-獨自跑)。

## 第一次設定（每台 Jetson 一次）

在筆電上，repo 根目錄：

```bash
ml/rfdetr/export_onnx.sh                               # .pth → ONNX，並跟 PyTorch 版比對（只要權重沒換就不用重跑）
deploy/jetson/sync.sh                                  # 程式和模型同步到 Jetson 的 ~/workspace/orca
ssh -t orin workspace/orca/deploy/jetson/setup.sh      # 裝 Docker（要 sudo 密碼）
ssh orin                                               # 以下在 Jetson 上
cd ~/workspace/orca/deploy/jetson
./up.sh                                                # 第一次：build 映像（要上網，約 40 分鐘）、轉 TensorRT 引擎（約 2.5 分鐘）並驗證
./autostart.sh enable                                  # 開機自動起相機、偵測、飛控（不開場次、不錄影）
```

| 檔案 | 內容 |
|---|---|
| `setup.sh` | 裝 Docker 27.5.1（擋住升級：JetPack 6 的 kernel 沒有 `iptable_raw`，新版可能起不來）、登記 nvidia runtime、帳號加進 docker 群組、功耗模式 MAXN、開機跑 `jetson_clocks` |
| `sync.sh` | 筆電 → Jetson，`rsync --delete`，含 `.git` 和模型。Jetson 上的 `logs/`、`*.engine` 不動 |
| `up.sh`、`mission.sh`、`stop.sh`、`down.sh` | 開工、任務、中止、收工。沒接相機時用 `./up.sh --no-camera`（或 `NO_CAMERA=1 ./teleop.sh`）：不起相機與偵測、不等它們，其他照舊。暫時要遙控不受 kill switch 影響時用 `NO_KILL_SWITCH=1 ./teleop.sh`（停掉 kill_switch，任務不接受） |
| `teleop.sh` | 鍵盤遙控：開遙控就開始錄影、關掉就停止錄影並收尾場次，視窗經 `ssh -X` 轉回筆電，見下面「遙控」 |
| `autostart.sh` | systemd 使用者服務 `orca.service`，開機起服務（要 linger，`setup.sh` 前就開了） |
| `qgc.sh`、`qgc_relay.py` | 岸上的 QGC 經 Wi-Fi 連飛控（每台各自開），見下面「QGC」 |
| `view.sh`、`pull.sh` | 筆電上跑：Foxglove 轉埠、拉場次紀錄 |
| `mark.sh`、`slice.sh`、`pool_test.sh`、`fc_logs.sh` | 連到 `deploy/laptop` 的同名腳本，跟跑法無關（`fc_logs.sh` 在 Jetson 上改走飛控 USB 的 if02，見「紀錄」） |

## 偵測：TensorRT

- 筆電上 `ml/rfdetr/export_onnx.sh` 把 `checkpoint_best_total.pth` 匯出成 `rfdetr-large.onnx`（輸入 704×704），同時產生 `rfdetr-large.json`（類別名稱）和 `check_reference.json`（PyTorch 版在 `docs/sim/reference/` 14 張圖上的結果）。
- Jetson 上 `up.sh` 第一次跑時用 `build_engine` 轉成 FP16 引擎 `rfdetr-large.sm87.trt10.3.0.fp16.engine`，再跟 `check_reference.json` 比對（`ml/rfdetr/check_export.py`），對不上就停下來。引擎只能在同一種 GPU、同一版 TensorRT 上用，檔名帶這兩個，換了會自動重轉。
- 前後處理用 numpy 寫在 `src/orca_perception/orca_perception/rfdetr_trt.py`，照 rfdetr 1.12 的 `predict()`，Jetson 的映像不裝 torch。偵測節點看權重的副檔名選後端：`.pth` 是 PyTorch（筆電、模擬），`.onnx` 是 TensorRT（Jetson）。
- 映像 `docker/perception-jetson.Dockerfile`：NVIDIA 的 `l4t-tensorrt:r10.3.0-runtime`（CUDA 12.6、TensorRT 10.3，跟 JetPack 6.2 同版）加 ROS 2 Humble。JetPack 6 的 nvidia runtime 只把驅動掛進容器，CUDA、TensorRT 要在映像裡。

換了權重：筆電上 `ml/rfdetr/export_onnx.sh`、`deploy/jetson/sync.sh`，Jetson 上刪掉舊的 `*.engine`、`*.checked` 再 `./up.sh`。

## 任務怎麼跑

`./mission.sh` 先跑 `./up.sh`，在終端機列出樹的檢查清單，按 Enter 後用 `docker compose run -d --name orca-mission` 在背景啟動 `mission <樹> --start-delay <秒>`：

- 行為樹照常先等就緒（`WaitReady`），檢查清單那一步（`Confirm`）改成倒數，倒數完才歸零、解鎖、下潛。歸零在倒數之後，所以是船放到水面、靜止時的深度與航向。
- ssh 斷線（拔網路線）不影響任務。重新連上後 `docker logs -f orca-mission` 接著看。
- 任務結束後容器留著，下一次 `./mission.sh` 才刪，`./down.sh` 會把它的輸出存進場次的 `containers.log`。
- `./stop.sh` 送 SIGTERM，mission 收尾（MANUAL、全 0、上鎖），結束的標記寫「SIGTERM」。

## 遙控

筆電上 `ssh -X -t orin workspace/orca/deploy/jetson/teleop.sh`：

- 開始：跟 `mission.sh` 一樣先跑 `./up.sh`，錄影確定開始了才開遙控視窗；`up.sh` 失敗就不開（它剛開的場次也收掉）。開機自動起的服務（`autostart.sh`）不含 recorder，直接遙控的話什麼都不會錄，所以要從這個腳本開。
- 結束：關掉遙控（關視窗、Ctrl+Q、Ctrl-C、ssh 斷線）後，停止錄影並把場次收尾（`deploy/common.sh` 的 `session_end`，`down.sh` 也用它），接著拉這個場次的飛控 `.BIN`、算時間對照（見「紀錄」），其他容器不關。所以一次遙控就是一個場次；遙控前場次已經在錄的話，那個場次也在這時結束。行為樹在跑時不收尾。
- `keyboard.py` 跑在 Jetson 的 `gui_tools` 容器裡（ROS 不出 Jetson），視窗經 ssh 的 X11 轉發顯示在筆電上：容器用 host 網路，跟 Jetson 同一個 hostname，ssh 給的 `DISPLAY` 和 `~/.Xauthority` 直接能用。
- 畫面每次更新都要傳整張圖（640×430），預設只更新 5 次／秒（`--draw-hz`），`/auv_control` 照樣 20 Hz。畫面右上的 REC 是綠色才表示 recorder 在錄。
- ssh 斷線遙控就結束；沒來得及送上鎖的話，adapter 0.5 秒收不到指令改送中位、5 秒後上鎖。
- 收工（關掉所有容器）還是用 `./down.sh`；場次已經被 `teleop.sh` 收尾的話，它只關容器。
- Jetson 要有 `xauth`，`sshd` 要開 `X11Forwarding`（Ubuntu 預設開）。
- `gui_tools` 用 seccomp 擋掉 `shmget`（`deploy/jetson/no-shmget.json`）：pygame（SDL 2.0.20）預設用 X11 共享記憶體（MIT-SHM）傳畫面，經 ssh 轉發時筆電掛不上 Jetson 的共享記憶體，視窗一開就以 `X_ShmAttach` 的 `BadRequest` 當掉、遙控跟著結束。`shmget` 失敗時 SDL 改用一般的 `XPutImage`。

出事時讓船上鎖、浮上來的三層保護見 [architecture.md 的「分層」](architecture.md#分層)。

## QGC

岸上的 QGroundControl 經 Wi-Fi（`ORCA_AUV_FR7`）連飛控，跟 mavros 同時開著，做法同 RPi（[rpi.md](rpi.md)）：主機上的 mavproxy 佔著飛控的 if00，分給 mavros 和 QGC。每台 Jetson 各自決定要不要開，在 Jetson 上：

```bash
./qgc.sh enable      # 裝 MAVProxy、裝兩個使用者服務並開機自啟；fc_adapter 在跑的話會重開（會上鎖）
./qgc.sh status
./qgc.sh disable     # 改回 mavros 直接開 if00
```

```
飛控 USB if00 ─> orca-mavproxy ─┬─ udp 127.0.0.1:14551 ─> fc_adapter（mavros）
                                └─ udp 127.0.0.1:14570 ─> orca-qgc-relay ─> Wi-Fi 廣播 :14550 ─> 筆電的 QGC
```

- 筆電連 `ORCA_AUV_FR7`、開 QGC 就會自動連上，不用設定。筆電的 ufw 要讓 `192.168.0.0/24` 進 UDP 14550。
- `qgc_relay.py` 先廣播（筆電的 IP 是 DHCP 配的），收到 QGC 回的封包就改成直接送給它，5 秒沒消息再回到廣播。
- 開關記在這台的 `deploy/jetson/.env`（`FCU_URL=udp://127.0.0.1:14551@`，`fc_adapter` 讀它）。`mavproxy` 和 mavros 不能同時開 if00，所以 `enable`、`disable` 會先切 `fc_adapter` 再開關 mavproxy。
- 飛控路徑照舊讀 `mavros_serial.yaml` 的 `fcu_url`：換飛控改那裡，同步後 `systemctl --user restart orca-mavproxy`。
- `.BIN` 照舊走 if02，不經 mavproxy。遙測頻率不受 mavproxy、QGC 影響（`--streamrate=-1`，飛控也設了 `MAV1_OPTIONS 4`）。
- QGC 的 joystick 要關掉，否則跟 mavros 的搖桿指令打架。RPi 和 Jetson 同時在 Wi-Fi 上廣播時，QGC 會收到兩台 system id 都是 1 的飛控，一次只開一台。

## DVL

`dvl` 服務（`orca_dvl`）連 DVL（Nortek DVL1000）的資料埠（192.168.50.2 的 TCP 9002），發布 `/dvl/depth`（壓力換算的深度）等，隨 `./up.sh` 啟動，topic 會錄進 bag。介面、已知的問題見 [src/orca_dvl/README.md](../src/orca_dvl/README.md)。

### 用 DVL 的深度定深（飛控認不到深度計時）

飛控認不到深度計就切不進 ALT_HOLD，而 ArduSub 沒有從外部餵深度的入口。所以改成：飛控留在 STABILIZE（姿態自穩），定深、定向由 `auv_adapter` 用 `/dvl/depth` 算（[depth_hold.py](../src/orca_bridge/orca_bridge/depth_hold.py)），對上層的介面不變，任務的樹和水池測試的腳本都不用改。

- 開：在這台 Jetson 的 `deploy/jetson/.env` 加一行 `ORCA_DEPTH_SOURCE=dvl`，再 `./up.sh`（fc_adapter 會重開）。`auv_adapter`、`mission`、水池測試、鍵盤遙控都讀這個變數；沒設就是原本的飛控定深（`fc`）。
- 這時定深一定要有 DVL 的資料：沒有 `/dvl/depth` 時 `./up.sh` 會提醒（不擋，MANUAL、STABILIZE 的遙控照樣能用），歸零（`/auv_adapter/zero`）會失敗，任務和定深的水池測試不會解鎖。
- 水中 DVL 斷訊：0.6 秒沒更新就不再追目標，先用懸停推力撐 2 秒，還沒恢復就不出垂直推力，船浮上來；恢復後接著定深。
- 增益在 [src/orca_bridge/config/auv_adapter.yaml](../src/orca_bridge/config/auv_adapter.yaml)（改了重開 fc_adapter 就生效）。現在的數字是照模擬挑的，**實機還沒下水調過**。第一次下水照這個順序：
  1. `./pool_test.sh water_depth 0.15 0.20 0.10`：看到達時間、過衝、穩定後的誤差。船一直往下沉或浮不下去，先改 `hover`（維持深度大約要的 heave，量到的垂直出力換算：`垂直` 欄的 µs ÷ 400）；振盪就把 `kv`、`kz` 調小。
  2. `./pool_test.sh water_heading`：定向。轉過頭太多把 `yaw_hold.kp` 調小；停在離目標幾度的地方不動，把 `yaw_hold.deadzone` 調大一點。
  3. 再跑任務（`./mission.sh qual_video`）。
- 調的時候看 `/auv_adapter/depth_hold`（`[目標深度, 估計深度, 要的下沉速度, 估計的下沉速度, 垂直推力, 積分項]`，會錄進 bag）。
- 模擬裡也可以跑同一條路：`ORCA_DEPTH_SOURCE=dvl ./run.sh`、`ORCA_DEPTH_SOURCE=dvl ./mission.sh qual_video`（`deploy/sim`，`sim_dvl` 發模擬的 `/dvl/depth`）。

模擬的結果（2026-12-12，`ORCA_DEPTH_SOURCE=dvl`，模擬的 DVL 深度 8 Hz、雜訊 0.7 cm、延遲 0.1 秒）：

| 測試 | 結果 |
|---|---|
| `water_depth.py 0.3 0.5 0.2` | 每段 6～8 秒到達（±2 cm），過衝 2～4 cm，穩定後平均誤差約 0.5 cm；用模擬的真實深度量，穩定後的波動 0.4 cm |
| DVL 斷訊 6 秒（`/sim/dvl/enable`） | 斷訊後不到 3 秒停止垂直推力，船浮上水面；恢復後約 10 秒回到目標深度 |
| `water_heading.py` | 轉 90° 約 3 秒到達（±5°），過衝 3～5°，轉向時深度偏離 2～3 cm |
| `./mission.sh qual_video`（`WORLD=orca_pool.sdf`） | 行為樹 SUCCESS。下潛 7.8 秒，從下潛到回程結束約 31 秒（飛控定深時約 26 秒），全程深度 0.48～0.53 m |
| `./mission.sh gate_pass`（有相機、偵測） | 行為樹 SUCCESS，去程、回程都過門，沒有碰到。同一天用飛控定深（沒設 `ORCA_DEPTH_SOURCE`）跑也一樣 SUCCESS |

### DVL 的接線與網路

- DVL 的網路線和電源接 E 側（S 側是序列埠），跟 Jetson 接在同一台 switch。
- Jetson 的有線網路要有 192.168.50.x 的位址。orin2 的有線介面是 `enP8p1s0`，原本只有 169.254.72.66（NetworkManager 的 `pc-link`），暫時加一個：

  ```bash
  sudo ip addr add 192.168.50.11/24 dev enP8p1s0
  ```

  重開機、或有線網路斷線再連上之後會消失，要再加一次（還沒寫進 NetworkManager 的設定）。
- 確認：`ping 192.168.50.2`、`docker compose logs dvl`、`docker compose exec fc_adapter /entrypoint.sh ros2 topic echo /dvl/ok`。
- DVL 的網頁介面在 `http://192.168.50.2`：筆電上 `ssh -N -L 8080:192.168.50.2:80 orin` 之後開 `http://localhost:8080`。選單的 Data Download、Applications、Documentation，以及 Logs 裡除了 Network Log 以外的按鈕會中斷量測（頁面上有警告）。

## 紀錄

場次的規則、目錄結構跟筆電一樣（`deploy/common.sh` 檔頭、[laptop-rpi-relay.md 的「紀錄」](laptop-rpi-relay.md#紀錄)），在 Jetson 的 `deploy/jetson/logs/session/`，筆電用 `deploy/jetson/pull.sh` 拉回同一個路徑。差別：

- 相機的壓縮影像由 Jetson 自己壓（image_transport）。30 fps 時相機每秒約 1.9 MB、全部合計約每小時 9～10 GB；15 fps 約減半（未實測）。Jetson 的 NVMe 剩約 400 GB。
- 飛控的 `.BIN`：Jetson 自己拉，不經 RPi。見下面。

### 飛控的 `.BIN`

`.BIN` 的內容、頻率、對時、轉 CSV 跟筆電一樣（[laptop-rpi-relay.md 的「飛控的 DataFlash」](laptop-rpi-relay.md#飛控的-dataflashbin)）。拉法不同：

- 飛控 USB 有兩個 MAVLink 序列埠，mavros 佔著 `…-if00`，拉檔用 `…-if02`（`SERIAL7`，`SERIAL7_PROTOCOL 2`），不跟 mavros 搶。路徑由 `mavros_serial.yaml` 的 `fcu_url` 把 `if00` 換成 `if02` 得到，換飛控只要改那裡。
- `tools/fc_logs/fc_logs.py`（MAVFTP，跟 RPi 用的是同一支）在 `fc_adapter` 容器裡跑（它掛了 `/dev`、有 ttyACM 的權限），直接寫進 `<場次>/fc_logs/`：先寫 `.part`，完整了才改名。`orca-base` 映像為此裝了 pymavlink 2.4.50。
- 什麼時候拉：`up.sh` 開新場次時記下 SD 卡上已有的 `.BIN`（`info/fc_logs_start.txt`）；`teleop.sh` 關掉遙控、`down.sh` 收尾時拉「開始時沒有的，或變大了」的檔，再從 bag 算時間對照（`info/fc_time.csv`）。飛控要上鎖，上鎖後會先等檔案 2 秒內不再變大（最多 30 秒）。
- 拉完、算完對時後接著自動做：`.BIN` 轉成帶 ROS 時間的 CSV（`fc_logs/<編號>/<類型>.csv`），以及估每顆推進器的推力、電流、轉速（`fc_logs/<編號>/thrusters.csv`，做法和限制見 [laptop-rpi-relay.md 的「每顆推進器」](laptop-rpi-relay.md#飛控的-dataflashbin)）。在 `orca-base` 映像裡跑。
- 手動：`./fc_logs.sh list`、`./fc_logs.sh fetch [場次] [編號...]`、`./fc_logs.sh csv [場次]`、`./fc_logs.sh est [場次]`（在 Jetson 上跑；list、fetch 要 `fc_adapter` 在跑）。
- 用 SITL 驗證過（2026-12-05）：UDP 和序列埠（pty 接 SITL）兩種連法都能列出、下載，檔案跟 SITL 寫的逐位元組相同；`session_fc_logs_fetch` 的「只拉新增、變大的檔」也驗證過；解鎖中會拒絕下載。**實機的 if02 還沒試過**，速度也還沒量（經 RPi 時約 420 KiB/s，解鎖 1 小時約 7 分鐘）。
- if02 同一時間只能有一個程式開。

## 實測數字（2026-11-26，Orin NX 16 GB、MAXN＋`jetson_clocks`）

| 項目 | 相機 15 fps（現在的設定） | 相機 30 fps |
|---|---|---|
| 偵測 | 15 fps | 23～25 fps |
| 推論（含 CPU 上的前後處理） | 39 ms | 38～40 ms |
| 拍攝到 `/detections` | 約 106 ms | 約 90～97 ms |
| 整機功耗 | 約 14 W | 約 18 W |

- 前視相機固定 15 fps 的理由見 [architecture.md 的「幀率」](architecture.md#幀率)。
- 推論 39 ms 裡 GPU 約 22～24 ms，其餘是 numpy 的縮放與正規化（CPU）。要更快可以把前處理搬到 GPU。
- 25W 模式 GPU 被鎖在 408 MHz，會慢很多（[ml/rfdetr/README.md](../ml/rfdetr/README.md#jetson-orin-nx-實測2026-11-26)），所以 `setup.sh` 設 MAXN、開機跑 `jetson_clocks`。
- 飛控遙測：`imu/data`、`rel_alt`、`rc/out` 都是 20 Hz。
- 引擎：轉檔 146 秒、62 MB，載入不到 1 秒。記憶體用約 3.5／15.6 GB。

## 踩過的坑

- **改了 `MAV1_*` 要重開飛控**：遙測頻率寫進參數後不會馬上生效，重開才會。重開後 mavros 自己會重新連上，`fc_adapter` 不用重開。
- **`docker compose run` 會讀標準輸入**：`mission.sh` 列檢查清單時沒擋掉的話，會吃掉等 Enter 要讀的輸入。腳本裡跑的 `docker compose run`／`exec` 都加 `< /dev/null`。
- **標記漏寫進 `markers.csv`**：Jetson 上 DDS 的配對比筆電慢，發布端看到訂閱者時，marker_log 那端可能還沒配對好。`Marker` 等訂閱者到齊後再等 0.3 秒才發。
- **`import tensorrt` 在 docker build 時會失敗**：要主機的驅動函式庫（`libnvdla_compiler.so`），nvidia runtime 只在容器跑起來時掛進來。Dockerfile 只檢查檔案在不在。
- **剛加進 docker 群組時，使用者的 systemd 沒有這個群組**：它是開機時啟動的，要重開機才會更新。`orca.service` 用 `sg docker` 跑，不用等重開機。
- **D435i 接在 USB2 也能跑**：640×480 彩色 15～30 fps 夠用；要開深度影像就要接 USB3。
- **別的程式會佔相機和飛控**：隊友的 `~/workspace/hw_check` 面板（已停用開機自啟，`systemctl --user enable orca-dashboard` 可以開回來）、`~/rfdetr_jetson/stream_rs.py`。跑 orca 時這些要關掉。

## 還沒做

- DVL（Nortek DVL1000，192.168.50.2）：深度已經可以拿來定深（上面的「DVL」，實機還沒下水調過）；速度、離底距離還沒用在定位。底部相機。
- 每顆推進器的轉速、電流、溫度錄不到：電變是 Blue Robotics Basic ESC，只吃 PWM（`MOT_PWM_TYPE 0`），沒有回傳的線，原廠韌體也不支援雙向 DShot（2026-12-05 查的，Blue Robotics 論壇的官方回覆）。錄得到的是送出去的 PWM（bag 的 `/mavros/rc/out` 20 Hz、`.BIN` 的 `RCOU` 10 Hz、`MOTB`）和整台的電池電壓、電流（`BAT`）。
  - 刷第三方韌體（Bluejay、JESC）最多只多轉速，電流、溫度一樣沒有；原廠說大概不能用，換掉韌體也可能失去原廠的支援，不做。
  - 要每顆的電流、轉速：換成有回傳的電變（BLHeli32／AM32 加回傳線，或支援雙向 DShot 的），或每顆推進器的電源線加電流感測。
  - 不換硬體的折衷：收尾時用 PWM 和電池電壓查 T200 的官方性能表，估每顆的推力、電流、轉速（`fc_logs/<編號>/thrusters.csv`，見上面「紀錄」）。是穩態、繫留的估計，不是量測。
