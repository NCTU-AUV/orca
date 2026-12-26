# 霍爾感測器 kill switch：實測紀錄

2026-11-26 在 Orin 上測試，用來實作軟體 kill switch。

## 元件和接點

- **感測器**：Keyes KY-003。霍爾元件是 A3144，開集極輸出，板上有接到 VCC 的 10 kΩ 上拉電阻。低電位有效（active low）：有磁鐵時輸出 0。只對南極有反應。
- **主機**：Orin NX，載板 Seeed reComputer J401 v1.0。
- **訊號腳**：J401 排針 Pin 29（`GPIO01`，`PQ.05`）＝ `gpiochip0` line 105。
  - orin2 從 2026-12-10 起接在 Pin 11（`UART1_RTS`，`PR.04`）＝ line 112，已用 `gpiomon` 實測，移動磁鐵時有邊緣。腳位寫在 orin2 自己的 `deploy/jetson/.env`（`KILL_SWITCH_LINE=112`），見 [`compose.yaml`](../../deploy/jetson/compose.yaml) 開頭。這個檔案不在了的話，orin2 會去讀沒有接線的 Pin 29，**kill switch 沒有作用**：`docker compose logs kill_switch` 看它開的是哪個 line。

## 接線

| 模組 | 線色 | 3.3V 接法 | 5V 接法（僅暫時測試） |
|---|---|---|---|
| VCC | 橘 | Pin 1（3V3） | Pin 2（5V） |
| GND | 紅 | Pin 9 | Pin 9 |
| S | 黃 | Pin 29 | Pin 29 |

5V 接法會讓 S 被上拉到 5V，直接灌進 3.3V 的 GPIO，只能在測試時短時間使用（見[電壓限制](#電壓限制)）。插拔黃線前，先把磁鐵貼在感測器上，讓 S 維持在 0V。

## 測試結果

- **3.3V 供電**：霍爾元件不動作，跟 A3144 規格要求的 4.5V 以上一致。
- **5V 供電**：運作正常。一次動作只產生一個邊緣，沒有抖動。
- **orin2 重測**（2026-12-03，同樣接在 Pin 29 ＝ line 105）：結果和 Orin 一樣，有磁鐵讀 0、沒磁鐵讀 1，邊緣乾淨，沒有快速來回切換。
- **orin2 上跑 `kill_switch` 節點**（2026-12-03，5V 供電）：磁鐵在上面時，讀值會自己變成 1（誤 kill），原因還沒查明。每次都是單次切換、之後維持好幾分鐘，沒有來回抖動。`docker compose logs kill_switch` 的紀錄：

  | 時間 | 讀值 | 磁鐵 |
  |---|---|---|
  | 20:43:23 | 1（kill） | 在上面（節點剛啟動）：**異常** |
  | 20:47:57 | 0 | 沒動，自己恢復 |
  | 20:49:05 | 1（kill） | 拿開 |
  | 20:59:26 | 0 | 放回 |
  | 21:06:01 | 1（kill） | 使用者表示沒碰：**異常** |
  | 21:13:13 | 0 | 放上（最後一筆） |

  - 推測：磁場剛好落在 A3144 的動作點和釋放點之間（距離、極性、溫度漂移），其次是 GND 接觸不良（斷線表格 ④）。
  - 還沒做的驗證：磁鐵貼緊印字面、用膠帶固定放 15 分鐘以上；翻面比較；讀到 1 時看 KY-003 的 LED 亮不亮；晃 GND 線看讀值會不會跳。
  - 觸發距離：未記錄
  - 會觸發的磁極和元件面：未記錄
  - 隔著艙殼：未記錄
- **Orin（orin1）接飛控的上鎖測試**（2026-12-03 22:37～22:43，訊號已經是 3.3V，見[電壓限制](#電壓限制)；飛控 AET-H743，MANUAL，推進器沒接）：全部通過。約 6 分鐘裡沒有出現誤 kill。

  | 測試 | 結果 |
  |---|---|
  | 磁鐵拿開再放回（飛控上鎖中） | `KILL`、`解除 kill` 各一行，沒有來回切換 |
  | 飛控解鎖中，拿開磁鐵 | 偵測到 kill 後約 47 ms，飛控回報 `Disarming motors` |
  | kill 中手動解鎖（`/mavros/cmd/arming`） | 約 0.5 秒後被鎖回去。kill_switch 要等 `/mavros/state` 回報解鎖才知道，所以比上一項慢 |
  | 磁鐵放回去 | kill 解除，飛控維持上鎖，不會自己解鎖 |

  - 解鎖時 ArduSub 會回報 `Compass performance degraded`，但不影響解鎖和上鎖。
  - 查狀態的小陷阱：`ros2 topic echo --once /mavros/state` 可能印出剛連上時收到的舊訊息（讀到 `armed: true`，但其實早就上鎖了）。要看現在的狀態，改用不加 `--once`、連續看幾秒。

**斷線時的讀值**（5V 供電）：

| 情況 | 有磁鐵 | 沒磁鐵 |
|---|---|---|
| ① 全部接好 | 0 | 1 |
| ② 拔掉 S | 0 | 0 |
| ③ S 接著，拔掉 VCC | 0 | 0 |
| ④ S 接著，拔掉 GND | 1 | 1 |

②③ 讀 0，是因為 Pin 29 預設有內部下拉電阻。④ 讀 1，是因為霍爾元件沒接地，無法把 S 拉低，只剩模組的上拉電阻把 S 拉到 VCC。

## 電壓限制

J401 的 GPIO 是 3.3V 邏輯，官方文件沒有寫可以承受 5V，所以一律當作不能接 5V。Pin 2 和 Pin 4 是 5V 電源輸出，只能拿來供電，不代表 GPIO 能承受 5V。

**已解決**（2026-12-03）：進 Pin 29 的訊號已經降到 3.3V，用的是之前在 orin2 上驗證過的分壓做法。orin1 接飛控的測試就是用這個接法。斷線時會不會失效是另一個問題，見[待辦](#待辦)。

- [reComputer Jetson GPIO](https://wiki.seeedstudio.com/reComputer_Jetson_GPIO)：「The voltage level per GPIO pin is 3.3V」
- [J401 Carrier Board Interfaces Usage](https://wiki.seeedstudio.com/J401_carrierboard_Hardware_Interfaces_Usage/)

## 決定

2026-12-03 改成**有磁鐵 = 正常運行，沒磁鐵 = kill**（讀值 0 = 運行，1 = kill），用法跟拔掉安全鑰匙一樣。11-26 原本定的是有磁鐵 = kill。

- kill 時 `kill_switch` 直接經 mavros 讓飛控上鎖，不經 adapter，見 [`kill_switch.py`](../../src/orca_safety/orca_safety/kill_switch.py)。
- kill 後鎖住（latch）：任務在飛控被上鎖時就結束了，磁鐵放回去也不會自動解鎖，要重新跑 `deploy/mission.sh`。
- 極性反過來之後，斷線表格的意義跟著變：S 或 VCC 鬆脫讀 0，被當成正常運行，kill 失效；GND 鬆脫讀 1，會 kill，是安全的方向。

## 磁鐵會影響磁力計

隊友 2026-12-11 發現：推拉 kill switch 的磁鐵，飛控的磁力計讀數會差約 1500（平常的雜訊約 15）。EKF 在水裡因此重新對準航向，STABILIZE 就把船轉向舊的航向。當時先把飛控的 `COMPASS_USE*` 設成 0。

要看影響有多大，岸上、船不動，推拉磁鐵時看「變化」那一欄（在 Jetson 的 `deploy/jetson`，服務要開著）：

```bash
docker compose exec fc_adapter /entrypoint.sh python3 /orca/tools/hw_tests/mag_watch.py
```

## 待辦

- [x] **訊號降到 3.3V**：2026-12-03 已解決，見[電壓限制](#電壓限制)。
- [ ] **斷線時要讀成 kill**：分壓電阻原本是照「有磁鐵 = kill」設計的。在新極性下，S 或 VCC 鬆脫會讀 0，被當成正常運行，kill 就失效了。現在的接法還沒重測斷線表格。如果真的會失效，可以改用 BSS138 level shifter：它兩側都有上拉電阻，任何一條線鬆脫都讀 1，也就是 kill。
- [x] **接飛控的上鎖**：2026-12-03 在 orin1 測過，見[測試結果](#測試結果)。
- [ ] **確認可以接受的限制**：軟體 kill 要靠 Jetson、ROS 和 mavros 都正常運作，Jetson 當機時就失效。
- [ ] **確認 SAUVC 規則**：是否要求 kill switch 直接切斷推進器電源。如果是，軟體 kill 只能當輔助。

## 指令

在 Jetson 上（`ssh orin`、`ssh orin2`）。`kill_switch` 容器在跑時會佔住這條 GPIO，`gpioget` 會回 `Device or resource busy`，改看 topic：

```bash
cd ~/workspace/orca/deploy/jetson
docker compose logs -f kill_switch                                                  # 狀態改變時印一行
docker compose exec kill_switch bash -ic 'ros2 topic echo /kill_switch'             # true = kill
```

`kill_switch` 沒在跑時（`docker compose stop kill_switch`）直接讀 GPIO：

```bash
gpioget gpiochip0 105    # 讀目前的值（orin2 是 112）
gpiomon gpiochip0 105    # 即時看邊緣：FALLING = 磁鐵靠近，RISING = 磁鐵移開
```
