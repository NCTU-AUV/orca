# ArduSub 參數

姿態、定深的控制器和推力分配都在 ArduSub 裡，所以這些參數就是 Orca 的控制器設定，跟程式一樣要進版本控制。

| 檔案 | 內容 |
|---|---|
| `real.parm` | 實機（AET-H743-Basic、ArduSub 4.7.2）的完整參數快照。檔頭記了讀取日期，以及快照之後已知的修改 |
| `cuav-v5.parm` | 現在船上的 CUAV V5（orin）的完整參數快照，2027-01-02 讀取 |
| `sitl.parm` | 模擬用：從實機挑出影響控制行為的參數，加上 SITL 的模擬硬體參數（`SIM_*`）。`deploy/sim` 每次開機都從這份重新載入 |
| `archive/cuav-v5.parm` | CUAV V5 換成 AET-H743 之前的快照（2026-11-19），封存。V5 現行的是 `cuav-v5.parm` |

格式是 QGC／Mission Planner 的 `.parm`（一行 `NAME VALUE`），可以直接在 QGC 載入。

## 規則

- 改了實機參數（不管是用 QGC 還是 mavros），就重新讀一次，存成那塊飛控的檔（V5 是 `cuav-v5.parm`，AET-H743 是 `real.parm`），commit 訊息寫改了什麼、為什麼。
- 影響控制行為的修改（`ATC_*`、`PSC_*`、`MOT_*`、`JS_*`、`FS_*` 等）也要同步到 `sitl.parm`，模擬才會跟實機一致。
- 失聯上鎖（`FS_*`）、推力大小（`JS_GAIN_DEFAULT`）這幾個程式依賴的參數，實機開新場次（`mission.sh`、`teleop.sh`、`up.sh --record`）時會檢查，不對會印警告。清單在 [`fc_params.py`](../../src/orca_session/orca_session/fc_params.py) 的 `CRITICAL`，要改這些參數時一起改。
- 感測器校正值（羅盤、加速度計的 offset）只屬於那一塊飛控，不要帶進 `sitl.parm`。

## CUAV V5

### 我們改過的參數

| 參數 | 原本 | 改成 | 理由 |
|---|---|---|---|
| `EK3_OGNM_TEST_SF` | 2（預設） | 0 | 2027-01-02。沒開羅盤時，船在水裡上鎖慢慢轉，EKF 會判定成「沒在動」，把轉動學成陀螺儀的偏差（2026-12-30 解鎖時已經錯 0.9～1.1°/s），航向就一直漂。設 0 永遠不會判定成沒在動，航向等於陀螺儀直接積分。說明書的範圍是 1～10，但程式沒有下限；設 1 還是會學錯。改了要重開飛控，學錯的值才會清掉 |

`EK3_OGNM_TEST_SF 0` 的代價：陀螺儀本身的固定誤差不會再自動修正，上鎖放著航向也會慢慢漂（2027-01-02 靜止時量到 0.055°/s，5 分鐘約 17°；在岸上校正陀螺儀之後是 0.010°/s，約 3°）。所以下水前要在船完全靜止時校正陀螺儀（QGC 的 Gyroscope 校正，或 MAVLink 指令 241 的 param1=1，要上鎖，會自動存檔），任務開始前才歸零。重新開羅盤（`COMPASS_USE 1`）的話，這個參數就沒有作用。

**只在模擬裡確認過，實機還沒測**：岸上上鎖慢轉 90° 看航向有沒有跟著轉 90°，還有下水。不對的話改回 2、重開飛控。

## AET-H743-Basic

2026-11-26 換上的新飛控，USB 接在 Jetson Orin 上。USB 有兩個序列埠（`…-if00`、`…-if02`）都是 MAVLink，mavros 用 `if00`（`SERIAL0`，對應 `MAV1_*`）。

**2026-12-05 又換回 CUAV V5**（[測試紀錄](../../docs/test-logs/2026-12-05-jetson.md)，`mavros_serial.yaml` 的 `fcu_url` 也指它）。V5 現在的參數是 `cuav-v5.parm`，`real.parm` 是 AET-H743 的。

### 我們改過的參數

裝機的人設好之後，2026-11-26 由我們改了下面 12 個，都改回舊飛控（CUAV V5）上的值。其他參數維持裝機時的設定。

| 參數 | 裝機時 | 改成 | 理由 |
|---|---|---|---|
| `JS_GAIN_DEFAULT` | 0.5 | 1 | `auv_adapter` 假設 effort 1.0 是全力；0.5 時全力只出一半 |
| `MAV1_RAW_SENS`、`MAV1_EXT_STAT`、`MAV1_RC_CHAN` | 2 | 20 | USB 通道的遙測 20 Hz：場次紀錄、系統辨識都照 20 Hz 設計 |
| `MAV1_POSITION`、`MAV1_EXTRA3` | 3 | 20 | 同上 |
| `MAV1_EXTRA1`、`MAV1_EXTRA2` | 10 | 20 | 同上 |
| `MAV1_OPTIONS` | 0 | 4 | 忽略 `REQUEST_DATA_STREAM`，頻率只由上面的參數決定，不會被 QGC 等程式的請求蓋掉 |
| `EK3_ALT_M_NSE` | 10（預設） | 0.1 | 舊飛控上調過的深度量測雜訊，定深才跟之前一致。換了深度計之後可能要重調 |
| `LOG_FILE_DSRMROT` | 0 | 1 | 上鎖時關檔，每次解鎖一個 `.BIN` |
| `LOG_BITMASK` | 176126 | 176127 | 加上 ATTITUDE_FAST，`.BIN` 的 ATT、RATE 從 10 Hz 變 25 Hz |

改的理由的細節（舊飛控時寫的）見 [docs/laptop-rpi-relay.md](../../docs/laptop-rpi-relay.md#紀錄)。

### 還沒處理

- **深度計**：只認到一顆氣壓計（I2C 位址 0x76，讀數是大氣壓）。舊飛控是內建＋外接深度計兩顆、以外接為主（`BARO_PRIMARY 1`）；這塊 `BARO_PRIMARY 0`，`BARO_EXT_BUS 1` 上也沒找到東西。下水前要確認深度計有接上、被認到，並設成主要的那顆。
- **漏水偵測**：`FS_LEAK_ENABLE 1`，但 `LEAK1_PIN -1`（沒指定腳位），實際上沒有作用。
- **`sitl.parm`**：還是照舊飛控挑的。新飛控上有些控制參數跟舊的不同（例如 `ATC_RAT_PIT_I`、`ATC_RAT_RLL_I` 0 → 0.09、`ATC_THR_MIX_MAN` 0.5 → 0.1、`ACRO_YAW_P` 4.5 → 3.375），要不要同步到模擬還沒決定。
