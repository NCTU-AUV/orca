# orca_dvl

Nortek DVL1000（1 MHz，序號 101345）的驅動：連 DVL 的 TCP 資料埠，把底部追蹤資料（DF21）裡的壓力換算成深度發布出來。只在 Jetson 上跑（`deploy/jetson/compose.yaml` 的 `dvl` 服務）。

`/dvl/depth` 可以取代飛控的深度計拿來定深：`ORCA_DEPTH_SOURCE=dvl` 時 `auv_adapter` 用它定深、`orca_mission` 和水池測試用它當深度，見 [docs/jetson.md](../../docs/jetson.md#dvl)。沒設這個變數時 `/dvl/*` 只有發布、錄進 bag。

| 檔案 | 內容 |
|---|---|
| `orca_dvl/df21.py` | 切封包、解 DF21、壓力換算深度。不 import ROS，可以單獨測；封包格式和欄位偏移寫在檔頭 |
| `orca_dvl/dvl_node.py` | 節點：連線、重連、發布。只收不送，不對 DVL 下任何指令 |
| `test/` | 用實機錄下來的位元組回放的單元測試（`test/data/`），不需要 ROS、不需要 DVL |
| `../../tools/dvl/fake_dvl.py` | 假的 DVL：照同樣的格式送 DF21，沒有 DVL 時測節點和下游用 |

## 介面

DVL 有在量測時約 8 Hz（跟著 DVL 的取樣率）。

| topic | 型別 | 內容 |
|---|---|---|
| `/dvl/depth` | `std_msgs/Float64` | 深度 [m]，往下為正。零點是 DVL 裡存的壓力偏移，不是水面：跟 `/mavros/global_position/rel_alt` 一樣，使用端要在水面自己歸零 |
| `/dvl/pressure` | `sensor_msgs/FluidPressure` | 壓力 [Pa]，已扣掉 DVL 的壓力偏移 |
| `/dvl/temperature` | `sensor_msgs/Temperature` | 水溫 [°C] |
| `/dvl/df21` | `std_msgs/UInt8MultiArray` | DF21 的資料區原封不動（212 bytes）。錄進 bag 之後可以再解四束的速度、離底距離 |
| `/dvl/ok` | `std_msgs/Bool` | 最近 0.5 秒內有收到 DF21。2 Hz，狀態改變時立刻發 |

參數：`host`（192.168.50.2）、`port`（9002）、`serial`（101345，對不上的資料不發布；0 = 不檢查）、`water_density`（997 kg/m³，淡水；海水約 1025）、`gravity`。

時間戳是 Jetson 收到的時間。DVL 自己的時鐘沒有同步（差了一分多鐘），沒有拿來用。

## 網路

DVL 是 192.168.50.2，Jetson 的有線網路要有同網段的位址，見 [docs/jetson.md](../../docs/jetson.md#dvl)。

## 測試

```bash
cd src/orca_dvl && python3 -m pytest test          # 封包解析，CI 也會跑

# 沒有 DVL 時測節點（兩個終端機，容器內或有 ROS 的環境）
python3 tools/dvl/fake_dvl.py --depth 0.5 --wave 0.1 20
ros2 run orca_dvl dvl_node --ros-args -p host:=127.0.0.1
```

2026-12-11 用假的 DVL 量到：`/dvl/depth` 8.0 Hz、最大間隔 0.14 秒；假的 DVL 關掉再開，2 秒內重連；資料中斷後 0.5 秒內 `/dvl/ok` 變 false。

## 已知的問題（2026-12-11，實機）

DVL 的設定在它的網頁介面（`http://192.168.50.2`，不用登入；怎麼連見 [docs/jetson.md](../../docs/jetson.md#dvl)）。12-11 晚上經網頁改過、做過的事：

| 項目（頁面） | 原本 | 現在 | 為什麼 |
|---|---|---|---|
| Pressure Offset（Instrument Settings） | 10.30 dbar | 9.50 dbar（原廠預設） | 水面附近的壓力讀值被截在 0，見下面 |
| Enable Diagnostics Recording（同上） | 開 | 關 | 排查量測中斷。頁面註明只在 Nortek 支援人員指示下使用 |
| Enable Data Recording，檔名 `20261210v1`（同上） | 開 | 關 | 排查量測中斷。頁面註明正常使用時應關閉。SD 卡上已經錄的檔案沒動 |
| Reboot（Maintenance） | | 23:44 重開一次 | 排查量測中斷。約 20 秒後資料埠就能再連上，設定都還在 |
| 整台斷電再上電 | | 12-12 00:00 | 上電後設定都還在，量測中斷消失，見下面 |

- **壓力偏移（12-11 已改回 9.50）**：DVL 量的是絕對壓力，輸出時扣掉網頁 Instrument Settings 的 Pressure Offset（`GETUSER` 的 `POFF`，dbar）。12-10 有人按了同一頁的 Set Zero Depth（把偏移設成當下的絕對壓力），偏移變成 10.30，比之後的大氣壓大：靠近水面時算出來是負的，儀器輸出 0.0000 bar、完全沒有雜訊，深度在水面下最初幾公分到十幾公分沒有反應。12-11 23:32 改回原廠預設 9.50（原廠選這個值就是為了讓讀值在大氣壓變動時不會變成 0）：同一個位置讀到 0.0713 bar（0.71 dbar），靜置 4 分鐘量到的雜訊：8 Hz 的讀值標準差 0.7 cm，平均 1 秒（8 筆）之後 0.27 cm，平均 2 秒 0.19 cm，4 分鐘內的漂移在 ±0.2 cm 以內。**不要按 Set Zero Depth**；零點由使用端在水面歸零（`/dvl/depth` 在水面不是 0，約 0.6～0.8 m，隨氣壓變）。
- **DVL 斷斷續續地量（12-12 整台斷電重開、換供電後消失）**：12-11 晚上 DVL 量一段就印 `CONFIRM`、`OK`（它在量測中收到中斷指令時的回應）停 60 幾秒，再自己恢復，一直重複。最常見的是每 66～67 秒只量 2 秒（16 筆），有時一段是 12 秒，偶爾幾十秒到幾分鐘。12-11 晚上排除過的原因：
  - 不是 Jetson 或筆電送的：側錄 Jetson 的網路埠 150 秒，除了資料埠那條連線，沒有任何封包送往 DVL；
  - 不是序列埠：S 側沒接東西；
  - 跟資料埠有沒有人連無關：完全不連 9002、只從網頁的資料串流（WebSocket，10100 埠）看 230 秒，一樣每 66 秒 2 秒；
  - 不是錄製：Diagnostics Recording、Data Recording 依序關掉，各觀察 3～4 分鐘，當下沒有變；
  - 不是網路設定：UDP 輸出、時間同步、Additional Online Data Formats 本來就都關著；
  - 重開網路板（Maintenance 的 Reboot）之後也一樣。

  所以是 DVL 內部的行為。它的 System Log 記著 12-09 升級韌體（4055_6）當下 SD 卡檔案系統初始化失敗，之後 12-09 有 3 次、12-10 有 2 次 `Unhandled Exception`（處理器當掉），12-09 另有一次看門狗重置；12-11 沒有新的錯誤紀錄。
  **12-12 00:00 整台斷電再上電之後就連續了**：上電後 4 分半收到 2183 筆、照儀器時間算一筆都沒少（8 Hz，間隔 0.125 秒），沒有再出現 `CONFIRM`。分不出是斷電重開本身的效果，還是前面關掉的兩個錄製要到乾淨地重新開機才生效（22:40 那次上電時兩個錄製都開著，一開始就是斷斷續續的）。一個對不上的地方：Maintenance 頁的「Firmware/FPGA version」最後那個數字每次開機都不一樣（12-10 的截圖是 814、12-11 22:40 那次是 187、這次是 158），不知道代表什麼。之後換了兩次供電（先 15 V，00:17 再換一個），各自連續量了 16 分 19 秒（7832 筆）和 4 分鐘（1921 筆），一筆都沒少；11 日晚上斷斷續續的那段期間，確實有過供電不足的問題。所以最可能是供電不足造成的，但沒有在同一個供電下重現過。
  再發生的話：`/dvl/ok` 會是 false、`docker compose logs dvl` 會有 CONFIRM 的警告；先確認供電、整台斷電重開，還是不行就把 Support File（Maintenance 頁）交給 Nortek。
  當晚的紀錄在 Jetson 的 `~/dvl/logs/`（各次觀察的原始位元組、DVL 的 Network Log 與 System Log、完整設定 `dvl_config_20261211_2340.txt`）。
- 四束到底部的距離、速度的欄位位置照原廠手冊解，距離的讀值合理（靜置水中 0.5～0.7 m）、靜置時速度接近 0，但還沒用尺、沒用已知的移動對過，所以先只發布原始的 `/dvl/df21`。

## 還沒做

- **實機下水調定深的增益**：`auv_adapter` 用 DVL 深度定深的控制器（`src/orca_bridge/orca_bridge/depth_hold.py`）只在模擬裡驗證過，增益是照模擬挑的。第一次下水的順序見 [docs/jetson.md](../../docs/jetson.md#dvl)。
- 為什麼不直接把 DVL 的深度餵給飛控：ArduSub 的 ALT_HOLD 進入前會檢查有沒有「水壓型」的深度計（MS5837、Keller 的驅動才會設這個型別），沒有就回報 `Depth sensor is not connected`；經 MAVLink、DroneCAN、MSP 進來的氣壓資料都算空氣型，沒有現成的路可以把外部的深度餵進去（2026-12-11 讀 `ArduSub-stable` 的原始碼：`ArduSub/Sub.cpp` 的 `control_check_barometer`、`mode_althold.cpp`、`system.cpp`、`libraries/AP_Baro`）。要走那條路得改飛控韌體。
- 速度（`geometry_msgs/TwistStamped`）、離底距離：確認欄位之後再發布。
