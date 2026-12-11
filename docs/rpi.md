# RPi：暫時的主電腦（deploy/rpi）

暫時用 RPi 5 當主電腦，只做三件事：鍵盤遙控、水池測試（定深、轉向、系統辨識），以及全程紀錄，拿來跟模擬的參數對照。沒有相機、偵測、行為樹。飛控（AET-H743-Basic）插在 RPi 上；QGC 照舊經 RPi 的 mavproxy 連飛控，可以跟 ROS 同時開著。

```
                          RPi 5（Ubuntu 24.04，ROS 2 Humble 全部在 Docker）
 AET-H743 ─USB if00─> mavproxy.service（主機）─┬─ udp 127.0.0.1:14551 ─> fc_adapter（mavros + auv_adapter）<── /auv_control
                                               │                              ↑ 鍵盤（teleop.sh）或水池測試（pool_test.sh）
                                               └─ 14570 ─> bcast-relay ─> QGC（筆電，UDP 14550 廣播）
          ─USB if02─> fc_logs.py（fc_adapter 容器裡，拉 .BIN）
 霍爾感測器 ─GPIO17─> kill_switch（接好後才開，見下面）
                 recorder（全程 rosbag）、marker_log、foxglove_bridge（127.0.0.1:8765）

 筆電 ─網路線（10.42.0.1），不通時 Wi-Fi ORCA_AUV_FR7（rpi.local）─> ssh 下指令；teleop.sh 的視窗經 ssh -X 轉回；view.sh 看 Foxglove；pull.sh 拉紀錄；sync.sh 同步程式、對時
```

日常的指令（同步、開工、遙控、水池測試、收工、拉紀錄）在 [README 的「RPi」](../README.md#rpi暫時遙控與水池測試)。

## 第一次設定

在筆電上，repo 根目錄：

```bash
deploy/rpi/sync.sh                                     # 程式同步到 RPi 的 ~/workspace/orca（第一次對時會失敗，跑完 setup.sh 就好）
ssh -t rpi workspace/orca/deploy/rpi/setup.sh          # mavproxy 改接 AET-H743、連 Wi-Fi ORCA_AUV_FR7、裝對時、mDNS 名稱改 rpi.local（要 sudo 密碼、Wi-Fi 密碼）
ssh rpi                                                # 以下在 RPi 上
cd ~/workspace/orca/deploy/rpi
./up.sh                                                # 第一次：build orca-base（要上網）
```

| 檔案 | 內容 |
|---|---|
| `.env` | 飛控 USB 的路徑 `FCU_DEVICE`（if00）。換飛控改這裡，再跑一次 `setup.sh` |
| `setup.sh` | 一次性設定（要 sudo）：mavproxy 的 `--master` 改成 `FCU_DEVICE`（其他輸出不動，先備份 unit）；建立 Wi-Fi `ORCA_AUV_FR7` 的連線（系統層級、開機自動連，密碼當場輸入）；裝 `/usr/local/sbin/orca-set-time` 和讓它免密碼的 sudoers；avahi 的 `host-name` 改成 `rpi`（hostname 跟 Jetson 一樣是 `orca`，不改會搶 `orca.local`），筆電的 `ssh rpi` 網路線不通時經 Wi-Fi 找 `rpi.local` |
| `sync.sh` | 筆電 → RPi，`rsync --delete`，含 `.git`，不含模型權重；接著對時。`--time` 只對時 |
| `up.sh`、`down.sh` | 開工、收工 |
| `teleop.sh` | 鍵盤遙控：開遙控就開始錄影、關掉就停止錄影、收尾場次、拉 `.BIN`，視窗經 `ssh -X` 轉回筆電 |
| `pool_test.sh` | 跑 `tools/pool_tests/water_*.py`（在 fc_adapter 容器裡） |
| `mark.sh`、`slice.sh`、`fc_logs.sh` | 標記、切片、飛控 `.BIN`，同 Jetson |
| `view.sh`、`pull.sh` | 筆電上跑：Foxglove 轉埠、拉場次紀錄 |

## 水池測試

先 `./up.sh`（有場次、fc_adapter 在跑），在 RPi 上：

```bash
./pool_test.sh water_depth                 # 定深，預設 0.15 → 0.20 → 0.10 m；深度可以接在後面，例如 water_depth 0.1 0.2
./pool_test.sh water_heading               # 定深 0.15 m，航向 90 → 0 → −90 → 0°；角度可以接在後面，例如 water_heading 45 0
./pool_test.sh water_mission               # 下潛 → 直走 → 轉 180° → 走回來
./pool_test.sh water_sysid surge --amps 0.15   # 校正模擬參數的固定動作，段落與參數見 tools/pool_tests/water_sysid.py 檔頭
./pool_test.sh water_demo                  # 拍影片：下潛 → 慢慢往前 5 秒 → 拿開磁鐵上鎖。不用深度計（STABILIZE、開迴路），要先 KILL_SWITCH=1 ./up.sh
```

- 開頭會列檢查清單、歸零（以浮在水面時的深度與航向為 0）。任何時候 Ctrl-C 都會上鎖，船浮上來。
- 跟鍵盤遙控不要同時跑：同一時間只能有一個程式發 `/auv_control`。
- 跑完場次不會結束、錄影繼續；收工用 `./down.sh`，才會拉 `.BIN`、轉 CSV。

## 紀錄

結構、內容同 Jetson 和筆電：`deploy/rpi/logs/session/<場次>/`，全程 rosbag、`markers.csv`、`pool_tests/*.csv`、開始與結束的飛控參數、飛控 `.BIN` 和轉出的 CSV（帶 ROS 時間）、每顆推進器的估計。各檔案的意思、對時的方法見 [laptop-rpi-relay.md 的「紀錄」](laptop-rpi-relay.md#紀錄)；`.BIN` 經 if02 下載同 [jetson.md](jetson.md)。

- 沒有影像，bag 只有遙測、指令、標記和 `/rosout`，很小。SD 卡剩約 200 GB，不用擔心。
- 遙測頻率由飛控參數決定（`MAV1_*` 20 Hz、`MAV1_OPTIONS 4`），mavproxy 和 QGC 送的頻率請求會被忽略，所以經 mavproxy 也是 20 Hz。
- 對照模擬參數主要用 `.BIN`（`fc_logs/<編號>/*.csv`）和 `pool_tests/*.csv`，bag 用來看全貌、找段落。

## 要注意

- **時鐘**：RPi 沒有 RTC 電池，連不到網路時開機後的時間是錯的（停在上次關機前後），場次名稱、bag、標記都會跟著錯。`up.sh` 在 NTP 沒對上、這次開機也沒經 `sync.sh` 對過時，就不開新場次。RPi 重開機後在筆電跑 `deploy/rpi/sync.sh --time`。
- **kill switch**：霍爾感測器之後接 GPIO17（實體 Pin 11，`/dev/gpiochip4` line 17），接線同 Jetson（[kill-switch-hall.md](hardware/kill-switch-hall.md)：5V 供電，訊號降到 3.3V 才能進 GPIO）。GPIO17 預設下拉，感測器沒接時讀 0（＝正常），所以 `up.sh` 預設不起 `kill_switch`。接好後先確認讀值（放上磁鐵 0、拿開 1），再把 `up.sh` 的 `KILL_SWITCH` 改成 1。
- **QGC**：bcast-relay（RPi 的 `~/workspace/bcast-relay/relay.py`，使用者層級服務，不在 repo）把 MAVLink 廣播到網路線那一段；網路線沒接（`eth0` 沒位址）時自動改廣播到 Wi-Fi，所以筆電只連 `ORCA_AUV_FR7` 也會自動連上（筆電的 ufw 要放行該網段進 UDP 14550）。兩邊不同時廣播，免得 QGC 收到重複封包、指令送兩次。跟 mavros 同時連得上；QGC 的 joystick 要關掉，否則跟 mavros 的搖桿指令打架。`./down.sh` 只關容器，mavproxy 照常跑，QGC 不受影響。
- **mavproxy 是主機上的 systemd 服務**（`/etc/systemd/system/mavproxy.service`，開機自動跑）。飛控沒插時它每 5 秒重試一次，插上就連上，fc_adapter 也跟著連上。
- RPi 上的 `cam-relay`（舊的相機轉接，使用者層級服務）還開著；沒接相機時沒有作用，也不佔飛控。
