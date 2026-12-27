# 待測試：真船（Jetson）

> **臨時文件，測完就可以刪掉。** 沒有其他文件連到這裡，直接刪不會影響任何東西。想留結果的話，刪之前先整理一份到 [`docs/test-logs/`](test-logs/)。

`feat/unified-deploy-scripts` 上的新指令和從 `feat/rpi-deploy-qgc` 併進來的功能，只在模擬和假的連線上測過，**還沒在真船上跑過**。偵測的加速和地標追蹤紀錄（第 10 節）只在 Mac 上測過，Jetson 上的速度、負載、溫度都還不知道。這份照順序做，前面沒過就不要往後做。

- 第 1～7 節在岸上做，**不裝槳**。第 8 節才下水。
- 第 10 節量偵測跑得順不順，第 2 節過了就能做，不用解鎖，推進器不會轉。
- 每一項把看到的填進「結果」。沒過就記編號，照最後的「[沒過的時候](#沒過的時候)」留紀錄。
- 沒特別寫的指令都在筆電的 repo 根目錄跑。以下用 orin2，換一台就改第一行的名稱。每開一個新的終端機都要先跑這行：

```bash
export JETSON=orin2
```

**任何時候要停**：拿開 kill switch 的磁鐵。網路線還接著的話，也可以在另一個終端機跑 `deploy/stop.sh`。

## 1. kill switch 的腳位、更新程式

先做這節。orin2 的 kill switch 接在 Pin 11（line 112），寫在它自己的 `.env`。舊版的 `deploy/jetson/sync.sh` 會刪掉這個檔，刪掉之後讀的是沒接線的腳，**磁鐵拿開也不會上鎖**。

看設定還在不在：

```bash
ssh $JETSON 'cat workspace/orca/deploy/jetson/.env'
```

要看到 `KILL_SWITCH_LINE=112`。沒有的話，先確認線真的接在 Pin 11，再補上（orin1 接 Pin 29，不用這個檔）：

```bash
ssh $JETSON 'echo KILL_SWITCH_LINE=112 >> workspace/orca/deploy/jetson/.env'
```

更新程式。要先全部關掉，因為 `up.sh` 不會重開已經在跑的容器，舊的設定會留著：

```bash
deploy/down.sh
```

```bash
deploy/update.sh
```

它會列出船上哪些檔案會被蓋掉、刪掉。如果說「船上的 commit 不在這台目前的分支裡」，先問隊友船上有沒有還沒存回來的修改，再輸入 `y`。

```bash
deploy/up.sh
```

第一次可能要重 build，Jetson 要能上網。

看有沒有設過開機自動起服務：

```bash
deploy/autostart.sh status
```

有的話重新啟用一次。舊的設定開機時不會起 `checks`（一直檢查設備的那個服務）：

```bash
deploy/autostart.sh enable
```

接著開著這個看 kill switch：

```bash
ssh -t $JETSON 'cd workspace/orca/deploy/jetson && docker compose logs -f --tail 20 kill_switch'
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 1.1 | 看上面的輸出 | `line 112 已開啟`（orin1 是 105） | |
| 1.2 | 拿開磁鐵 | 馬上出現 `KILL：磁鐵移開` | |
| 1.3 | 放回磁鐵 | `解除 kill：磁鐵放上` | |
| 1.4 | 磁鐵放著，5 分鐘不碰 | 沒有自己跳出 `KILL`（orin2 在 2026-12-03 發生過，原因還沒查明） | |
| 1.5 | 更新之後再看一次 `.env` | 還在，內容沒變 | |

**1.1～1.3 有一項沒過，後面全部不要做。**

## 2. 開容器、設備檢查

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 2.1 | `deploy/up.sh` | 最後是「服務都就緒，沒有錄影」 | |
| 2.2 | `deploy/status.sh real` | 程式跟這台一樣、飛控已上鎖、設備都就緒、沒有在錄 | |
| 2.3 | 拔掉前相機，幾秒後再跑 `deploy/status.sh real` | 列出前相機、偵測有問題 | |
| 2.4 | 插回去 | 自己恢復，不用重開。記下花了幾秒 | |
| 2.5 | `deploy/down.sh`，拔掉相機，再 `deploy/up.sh --no-camera` | 不等相機就說就緒 | |

做完把相機插回去，跑 `deploy/up.sh`。

前視相機的白平衡改成固定的（[jetson.md](jetson.md#前視相機的白平衡)）。先套用，再看相機真正的設定：

```bash
ssh $JETSON 'cd workspace/orca/deploy/jetson && docker compose up -d camera'
```

```bash
ssh $JETSON 'cd workspace/orca/deploy/jetson && docker compose exec -T camera bash -c "for d in /dev/video*; do v4l2-ctl -d \$d -l 2>/dev/null | grep white_balance && echo \$d; done"'
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 2.6 | 跑上面兩行（相機起來要等幾秒） | 有一台是自動 `value=0`、數值 `value=6500`（另一台可能是底部相機） | |
| 2.7 | `deploy/view.sh` 看前視相機，對著白紙。拿一塊藍色或紅色的東西占滿畫面 10 秒，再拿開 | 畫面偏黃是正常的；亮度變一下也正常（曝光還是自動的）。等亮度穩定後，白紙的顏色跟之前一樣 | |
| 2.8 | 拔掉前相機再插回去，再跑第二行 | 跟 2.6 一樣 | |

## 3. 鍵盤操控

```bash
deploy/teleop.sh
```

視窗裡按 `Z` 歸零 → `2` 穩定姿態 → `Enter` 解鎖。解鎖後推進器可能自己轉，那是在維持姿態。

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 3.1 | 開視窗 | 右上角的 REC 是綠色 | |
| 3.2 | 按住 `W`，放開 | 按住才加力，放開就停 | |
| 3.3 | 按 `-`、`=` | 力道一次變 0.05 | |
| 3.4 | 按住 `W` 時切到別的視窗 | 馬上停；切回來要先放開按鍵才會再出力 | |
| 3.5 | 空白鍵 | 上鎖 | |
| 3.6 | 再解鎖，另一個終端機跑 `deploy/stop.sh` | 遙控結束，印出「飛控：已上鎖」 | |
| 3.7 | 再開、解鎖，拿開磁鐵 | 上鎖；放回磁鐵也不會自己解鎖 | |
| 3.8 | 再開、解鎖，按住 `W` 時拔網路線 | Mac：很快停止出力，約 5 秒後上鎖 | |
| 3.9 | 接回網路線、再開一次，然後關掉視窗 | 自動上鎖、停止錄影、拉飛控紀錄 | |
| 3.10 | `deploy/logs.sh` | 這次的紀錄拉回來了，裡面有 rosbag 和 `fc_logs/` | |

**3.8 用 Ubuntu 筆電時，一個人拿著磁鐵準備好**：它的視窗走 `ssh -X`，斷線時船可能收不到「放開按鍵」而繼續出力（2026-12-05 記錄的問題，還沒解決）。

## 4. 任務

倒數結束後會真的解鎖、轉推進器。在岸上深度不會變，任務會一直想下潛，到時限才自己上鎖，所以由你中止。

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 4.1 | 先 `deploy/up.sh`，再 `deploy/mission.sh gate_pass` | 很快就能按 Enter。記下幾秒（Mac 上用假設備量是約 1 秒） | |
| 4.2 | 不按 Enter，按 Ctrl-C | 「已取消，沒有任務在跑」 | |
| 4.3 | 拔掉前相機再跑一次，按 Enter | 列出還缺什麼，不會啟動 | |
| 4.4 | 插回相機 | 自己變成「設備都就緒」 | |
| 4.5 | 按 Enter，倒數時按 Ctrl-C | 「收到 Ctrl-C，中止任務」「飛控：已上鎖」 | |
| 4.6 | 再跑、按 Enter，倒數時拔網路線 | 倒數完照樣解鎖、推進器轉 | |
| 4.7 | 接著拿開磁鐵 | 馬上停、上鎖 | |
| 4.8 | 接回網路線，`deploy/status.sh real` | 已上鎖，沒有任務在跑 | |
| 4.9 | `deploy/mark.sh 測試`，再 `deploy/down.sh`、`deploy/logs.sh` | 標記有寫進這次紀錄的 `markers.csv` | |

## 5. 推進器逐顆測試

**轉的時候 kill switch 沒有作用**，要停就按 Ctrl-C。先收掉鍵盤和任務，在 Jetson 上跑：

```bash
ssh -t $JETSON
```

```bash
cd ~/workspace/orca
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 5.1 | `tools/hw_tests/motor_test.sh` | 8 顆的對應、電池電壓、沒有解鎖；推進器不動 | |
| 5.2 | `tools/hw_tests/motor_test.sh --motors 1` | 只有 M1 轉 2 秒，然後「已上鎖」「已恢復」 | |
| 5.3 | `tools/hw_tests/motor_test.sh --motors 1-8` | 依序轉。記下每一號實際是哪個位置、往哪邊轉 | |
| 5.4 | 再跑 5.3，中途按 Ctrl-C | 馬上停，「已上鎖」「已恢復」 | |
| 5.5 | 重做 1.2、1.3 | kill switch 恢復作用 | |
| 5.6 | 開著鍵盤視窗時跑 5.2 | 拒絕，推進器不動 | |

## 6. 岸上的 QGC

筆電連上跟 Jetson 同一個 Wi-Fi，QGC 的 joystick 關掉。

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 6.1 | `deploy/qgc.sh status` | 記下原本有沒有開（隊友可能開過） | |
| 6.2 | `deploy/qgc.sh enable` | 兩個服務都是 active | |
| 6.3 | 筆電打開 QGC | 自己連上，看得到姿態 | |
| 6.4 | 筆電跑 `deploy/status.sh real` | 飛控還是連著的 | |
| 6.5 | QGC 開著，重做 3.2、3.5 | 鍵盤操控照常 | |
| 6.6 | Jetson 重開機 | QGC 自己連回來 | |
| 6.7 | `deploy/qgc.sh disable`，再做 6.4 | 飛控還是連著的 | |

不測 6 也可以下水，它跟其他功能無關。

## 7. 磁鐵對磁力計的影響

船水平放好，離鐵器遠一點。服務要開著，在 Jetson 的 `~/workspace/orca/deploy/jetson` 跑：

```bash
docker compose exec fc_adapter /entrypoint.sh python3 /orca/tools/hw_tests/mag_watch.py
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 7.1 | 船不動，只推拉 kill switch 的磁鐵 | 記下「變化」最大是多少（隊友量過約 1500，雜訊約 15） | |
| 7.2 | 拿開磁鐵，船順時針轉 90° | 「磁力計航向」增加約 90°。反而減少的話，是這支程式的正負號錯了 | |
| 7.3 | 放上磁鐵，再轉 90° | 記下航向還會不會跟著轉 | |
| 7.4 | 用 QGC 看 `COMPASS_USE`、`COMPASS_USE2`、`COMPASS_USE3` | 記下現在是 0 還是 1（隊友暫時設成 0） | |

7.1 的變化很大、`COMPASS_USE` 又是 1 的話，先不要下水：船在水裡可能自己轉向。

## 8. 下水

第 1、3、4、5 節都過了才做。裝槳、綁繩子，水裡的人拿得到磁鐵。這裡測的是不用深度計的兩支。水池測試要先開始錄影：

```bash
deploy/up.sh --record --no-camera
```

先找出下潛、壓在水裡各要多少推力，網路線接著，從小的開始：

```bash
deploy/pool_test.sh water_dive --dive 0.2 --dive-s 1 --hold 0.1
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 8.1 | 跑上面那行，Ctrl-C 結束 | 下潛一點，結束後上鎖、浮上來 | |
| 8.2 | 慢慢加 `--dive`、`--dive-s`、`--hold` | 找到大致停在水裡的數值，記下來。慢慢浮是 `--hold` 太小，慢慢沉是太大 | |
| 8.3 | 在水裡拿開磁鐵 | 馬上停、浮上來 | |

再用找到的數值跑短的整套，網路線、繩子都接著（`…` 換成 8.2 的數值，`0.1` 這種）：

```bash
deploy/pool_test.sh water_qual --dive … --dive-s … --hold … --forward-s 5 --back-s 5
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 8.4 | 跑上面那行 | 下潛 → 直走 → 順時針轉 180° → 走回來 → 停在水裡 | |
| 8.5 | 停在水裡時拿開磁鐵 | 上鎖、浮上來 | |
| 8.6 | 看終端機的「轉完：…°」 | 接近 180°；用看的也真的掉頭了 | |

最後才拔線跑。`--forward-s` 先算好，不要撞牆：

```bash
deploy/pool_test.sh --bg water_qual --countdown 60 --dive … --dive-s … --hold … --forward-s … --back-s …
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 8.7 | 岸上先跑一次，倒數時在筆電跑 `deploy/stop.sh` | 停掉，沒有解鎖 | |
| 8.8 | 再跑，倒數時拔網路線、放船 | 整套照樣跑完 | |
| 8.9 | 最後拿開磁鐵 | 上鎖、浮上來。30 秒內沒拿開也會自己上鎖 | |
| 8.10 | 接回網路線，`deploy/logs.sh` | 紀錄裡有 `pool_tests/water_qual_*.out` 和 `.csv` | |

## 9. Ubuntu 筆電

不用真船也能先測，給用 Ubuntu 的隊友：

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 9.1 | `deploy/setup.sh` | 列出缺什麼、怎麼裝 | |
| 9.2 | `deploy/teleop.sh sim` | 開 Gazebo，再開鍵盤視窗，能操控 | |
| 9.3 | `deploy/mission.sh sim gate_pass` | 跑完過門 | |
| 9.4 | `deploy/down.sh sim` | 全部關掉 | |
| 9.5 | 接 Jetson，做第 2～4 節 | 跟 Mac 一樣（3.8 除外） | |
| 9.6 | 接舊機體，`deploy/teleop.sh old` | 跟以前的 `deploy/laptop/teleop.sh` 一樣 | |

## 10. 偵測的速度和負載

偵測節點改過（少用 CPU、縮短延遲），要確認三件事：框跟以前一樣、兩台相機都跟得上、跑久了不會變慢或過熱。兩台相機都接著，船殼照下水的樣子蓋好。

先開始錄影，跟下水時一樣的負載：

```bash
deploy/up.sh --record
```

下面的指令在 Jetson 上跑（`ssh -t $JETSON` 進去）：

```bash
cd ~/workspace/orca/deploy/jetson
```

### 框對不對

這次改的是前後處理的程式，模型沒換，所以 `up.sh` 不會自己重新驗證，要手動跑一次：

```bash
docker compose run --rm --no-deps object_detector python3 /rfdetr/check_export.py trt /model/rfdetr-large.sm87.trt10.3.0.fp16.engine --ref /model/check_reference.json
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 10.1 | 跑上面那行 | 最後一行是「不一致 0 個」 | |

**10.1 沒過就不要用這一版下水。**

### 平常跑的速度

偵測節點每 5 秒每台相機印一行：

```bash
docker compose logs -f --tail 20 object_detector
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 10.2 | 從頭看一次：`docker compose logs object_detector` | 沒有「cudaSetDeviceFlags 失敗」，沒有其他錯誤 | |
| 10.3 | 看 1 分鐘，把數字填進下面的表 | 兩台都接近 15 fps，`infer` 在 33 ms 以內 | |
| 10.4 | 筆電開 `deploy/view.sh`，看畫好框的影像 | 影像會動、框套在物體上；幀率跟 10.3 差不多 | |

| | 以前（2026-11-26，只有前相機） | 前相機 `camera_color…` | 底部相機 `bottom_camera…` |
|---|---|---|---|
| 幀率 | 15 fps | | |
| `infer`（前處理＋GPU＋後處理） | 39 ms | | |
| `total`（拍攝到 `/detections`） | 約 106 ms | | |
| `worst`（最久的一次） | 沒量 | | |

`infer` 超過 33 ms 的話，底部相機的幀率會先掉。

### 只量模型

不需要相機，四種設定各跑 10 秒：

```bash
docker compose stop object_detector
```

```bash
docker compose run --rm object_detector ros2 run orca_perception bench
```

```bash
docker compose start object_detector
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 10.5 | 把印出來的四行存下來 | 「睡」的 CPU 比「轉」少，合計的時間差不多。「睡」慢很多的話，現在的設定就不划算 | |

### 跑久了會不會變慢、過熱

全部開著跑 30 分鐘。另外開一個終端機看整台的狀況，每 5 秒一行：

```bash
ssh -t $JETSON tegrastats --interval 5000
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 10.6 | `nvpmodel -q` | `MAXN`。不是的話先修好，後面的數字才有意義 | |
| 10.7 | 開始時和 30 分鐘後，各記一次 `tegrastats` 的 `RAM`、`CPU`、`GR3D_FREQ`（GPU）、溫度、`VDD_IN`（功耗） | 溫度會穩定下來，記憶體沒有一直增加。以前是約 14 W、3.5 GB | |
| 10.8 | 30 分鐘後再看一次 10.3 的數字 | 沒有變慢 | |
| 10.9 | `docker stats --no-stream` | 記下 `object_detector` 用多少 CPU（100% 是一個核心）。錄影時會多量桿子、桶子的顏色，每個框在 Mac 上約 0.2 ms，Jetson 還沒量過 | |

做完跑 `deploy/down.sh` 收尾。

### 小一點的模型（不一定要做）

10.3 跟不上，或太熱的時候才需要。640 在測試照片上跟 704 一樣準，GPU 估計從 22 ms 降到 18 ms，還沒量過。在筆電上跑（Mac 用 `deploy/mac/export_onnx.sh 640`）：

```bash
ml/rfdetr/export_onnx.sh 640
```

```bash
deploy/update.sh
```

```bash
deploy/up.sh
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 10.10 | 看 `up.sh` 的輸出 | 自己重轉引擎（幾分鐘），驗證通過 | |
| 10.11 | 重做 10.3、10.5 | `gpu` 變短。記下幾 ms | |

要換回 704，不帶 `640` 再跑一次上面三行。

### 地標追蹤紀錄

只看紀錄，不控制船。要先有一次下水的錄影：開著前相機，池裡放紅、黃、藍三根 flare（有門、桶子更好），用 `deploy/teleop.sh` 開一圈，讓每根都看得到，最好有同時看到兩三根的時候。先量池深，寫進 `src/orca_mission/config/orca.yaml` 的 `floor`（差 20 公分就會影響結果），再 `deploy/update.sh`。

錄之前，先在水裡看前視相機的顏色：照 [jetson.md 的「前視相機的白平衡」](jetson.md#前視相機的白平衡) 試 `6500.0`、`5500.0`、`4600.0`，挑紅桿和藍桿看起來差最多的。選 `6500.0` 就跑 `docker compose restart camera` 變回來；選別的就照那一段改數值、更新、套用。錄影前再照 2.6 看一次，之後都固定用這個值。

在 Jetson 的 `~/workspace/orca` 跑（`…` 換成那次的場次和 bag 的資料夾名稱）：

```bash
docker run --rm -v "$PWD/src:/opt/orca_ws/src:ro" -v "$PWD/deploy/jetson/logs/session:/sessions:ro" orca-mission track_log --water 1.33 --bag /sessions/…/bag_…
```

| 編號 | 做什麼 | 應該看到 | 結果 |
|---|---|---|---|
| 10.12 | 跑上面那行，看最後列出的東西 | 桿子、門、桶子的數量和名字跟池裡放的一樣，沒有重複。寫「不知道」可以接受，**寫「比過顏色」卻說錯不行** | |
| 10.13 | 量兩根柱子的實際距離，跟印出來的位置比 | 記下差多少 | |
| 10.14 | 看桿子後面寫的是「比過顏色」還是「只聽模型的」 | 三根都是「比過顏色」。全部都是「只聽模型的」，表示沒錄到 `/detections/raw` | |

10.1～10.9 的數字量完，更新 [jetson.md 的「實測數字」](jetson.md#實測數字2026-11-26orin-nx-16-gbmaxnjetson_clocks)，那張表是改之前量的。

## 沒過的時候

先上鎖，不要急著重跑。留下這三樣：

1. 編號、大概的時間、畫面上最後印出來的字。
2. 這次的紀錄：

```bash
deploy/logs.sh
```

3. Jetson 上各個服務的輸出（重開容器之後就沒了，所以先存）：

```bash
ssh $JETSON 'cd workspace/orca/deploy/jetson && docker compose logs --tail 500' > ~/jetson_log.txt
```
