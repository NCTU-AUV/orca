# DVL 接進 ArduSub（POSHOLD）

把 Nortek DVL1000 量到的速度送給飛控，讓 EKF 有水平位置，POSHOLD 才進得去。**只在模擬裡測過，還沒上過船。**

```
DVL ── TCP 9002，DF21 ──> dvl_to_ardusub.py ── VISION_POSITION_DELTA ──> 飛控的 EKF3 ──> POSHOLD
```

| 檔案 | 內容 |
|---|---|
| `dvl_to_ardusub.py` | 轉送程式，船上和模擬用同一支。只要 Python 和 pymavlink，不需要 ROS |
| `poshold.parm` | 飛控要改的參數 |
| `poshold_sim.py`、`fake_dvl.py` | 模擬測試（Mac）、照實機特性送封包的假 DVL |
| `test_dvl_to_ardusub.py` | 單元測試，含兩筆實機的封包 |

```bash
deploy/mac/py.sh tools/dvl_nav/test_dvl_to_ardusub.py      # 不到 1 秒
deploy/mac/py.sh tools/dvl_nav/poshold_sim.py              # 9 個情境同時跑，約 1 分鐘。先 deploy/down.sh sim
```

## 飛控的條件

讀 ArduSub 4.7.2（`fb773567`，船上和模擬同一版）的原始碼，並在模擬裡確認過：

- **要有水壓型的深度計**（MS5837 或 Keller）。沒有的話回 `Depth sensor is not connected`，DVL 接好了也一樣。DVL 自己的壓力不改韌體就不能代替。
- **EKF 要有水平位置**：`VISO_TYPE 1`、`EK3_SRC1_VELXY 6`，而且一直收得到速度。
- **`VISO_DELAY_MS` 要小於 200**，不然 EKF 永遠不開始用，也沒有任何錯誤訊息。
- 不需要羅盤，也不用設 EKF 原點。
- 速度斷了 5 秒，EKF 就停止水平定位。模式會留在 POSHOLD，但船會漂；恢復之後定在新的位置，不會回到原來的地方。

## DVL 的資料

2026-12-12 下水的錄影檔（42,283 筆）：

- 座標是前、右、下，跟 ArduSub 一樣；安裝的偏角約 3 度以內。
- 8 Hz，收到時是 143 ms 前的速度（DF21 的 DT2 欄位，跟陀螺儀比對過）。
- 離池底 0.3 m 以上 99% 有效，0.15～0.30 m 約 80%，0.10～0.15 m 56%，再近幾乎沒有。
- DVL 的聲速固定 1500 m/s，淡水裡速度會高估約 0.65%，轉送程式照水溫修正。
