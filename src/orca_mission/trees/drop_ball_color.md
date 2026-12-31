# drop_ball_color

<!-- 由 render_tree 從 drop_ball_color.yaml 產生，不要手改 -->

歸零（浮在水面）→ 解鎖 → 下潛 → 前視找藍桶（只看到綠墊就先開過去）→ 轉向對準 → 開過去，船頭跟著桶子， 前視看不到之後鎖住航向直走、換底部相機看藍色塊（沒看到就沿綠墊掃）→ 停到正上方、船停住 → 放球 → 上鎖。

| 變數（-p 覆寫） | 預設 |
|---|---|
| `depth` | `0.5` |
| `front_labels` | `blue_drum` |
| `min_score` | `0.5` |
| `bottom_min_score` | `0.35` |
| `mat_min_score` | `0.5` |
| `find_step` | `30` |
| `find_angle` | `90` |
| `find_rounds` | `4` |
| `find_advance_s` | `6` |
| `find_surge` | `0.25` |
| `align_tol` | `3` |
| `surge_far` | `0.25` |
| `surge` | `0.2` |
| `blind_s` | `25` |
| `sweep_sway` | `0.25` |
| `sweep_leg_s` | `75` |
| `aim_x` | `0` |
| `aim_y` | `0` |
| `center_tol` | `0.08` |
| `fill_min` | `0.8` |
| `fill_s` | `5` |
| `still` | `0.005` |
| `still_fill` | `0.015` |
| `confirm_drop` | `False` |
| `ready_timeout` | `60` |

```mermaid
flowchart TD
  n0["→ 投球（底部認藍色）"]:::seq
  n1{{"⏱ 60 s"}}:::dec
  n0 -->|1| n1
  n2["<b>等就緒（WaitReady）</b><br/>cameras = front/bottom<br/>detections = True<br/>fill_min = 0.8<br/>labels = blue_blob"]:::mission
  n1 --> n2
  n3["<b>檢查清單（Confirm）</b><br/>檢查清單 4 項"]:::mission
  n0 -->|2| n3
  n4["<b>歸零（Zero）</b>"]:::mission
  n0 -->|3| n4
  n5["<b>解鎖（Arm）</b><br/>depth = 0.5"]:::mission
  n0 -->|4| n5
  n6{{"⏱ 540 s"}}:::dec
  n0 -->|5| n6
  n7["→ 下水之後"]:::seq
  n6 --> n7
  n8{{"⏱ 60 s"}}:::dec
  n7 -->|1| n8
  n9(["<b>下潛（Dive）</b><br/>depth = 0.5<br/>tol = 0.05"]):::task
  n8 --> n9
  n10(["<b>找桶子（前視）（FindDrum）</b><br/>bottom_labels = blue_blob<br/>sweep_sway = 0.25<br/>sweep_leg_s = 75"]):::task
  n7 -->|2| n10
  n11(["<b>轉向對準（前視）（AlignTo）</b><br/>labels = blue_drum<br/>stop_camera = bottom<br/>bottom_labels = blue_blob"]):::task
  n7 -->|3| n11
  n12["? 到桶子上方"]:::sel
  n7 -->|4| n12
  n13{{"⏱ 90 s"}}:::dec
  n12 -->|1| n13
  n14(["<b>開過去（前視 → 底部）（ApproachDrum）</b>"]):::task
  n13 --> n14
  n15{{"⏱ 180 s"}}:::dec
  n12 -->|2| n15
  n16(["<b>沿綠墊掃（底部）（SweepMat）</b><br/>labels = blue_blob<br/>mat_min_score = 0.5<br/>sway = 0.25<br/>initial_dir = 0<br/>leg_timeout_s = 75<br/>max_reversals = 1<br/>yaw = @find_yaw<br/>lost_y = 0.5"]):::task
  n15 --> n16
  n17["? 停到桶子正上方"]:::sel
  n7 -->|5| n17
  n18(["<b>對準（底部）（CenterBlue）</b>"]):::task
  n17 -->|1| n18
  n19["→ 再試一次"]:::seq
  n17 -->|2| n19
  n20{{"⏱ 180 s"}}:::dec
  n19 -->|1| n20
  n21(["<b>沿綠墊掃（底部）（SweepMat）</b><br/>labels = blue_blob<br/>mat_min_score = 0.5<br/>sway = 0.25<br/>initial_dir = 0<br/>leg_timeout_s = 75<br/>max_reversals = 1<br/>yaw = @find_yaw<br/>lost_y = 0.5"]):::task
  n20 --> n21
  n22(["<b>對準（底部）（CenterBlue）</b>"]):::task
  n19 -->|2| n22
  n23["<b>放球（DropBall）</b><br/>wait_s = 3<br/>confirm = False"]:::mission
  n7 -->|6| n23
  n24(["<b>停（Hold）</b>"]):::task
  n7 -->|7| n24
  n25["<b>上鎖（Finish）</b>"]:::mission
  n7 -->|8| n25
  classDef seq fill:#dbeafe,stroke:#1d4ed8,color:#0f172a
  classDef sel fill:#fef3c7,stroke:#b45309,color:#0f172a
  classDef par fill:#ede9fe,stroke:#6d28d9,color:#0f172a
  classDef dec fill:#f1f5f9,stroke:#64748b,color:#0f172a
  classDef task fill:#dcfce7,stroke:#15803d,color:#0f172a
  classDef mission fill:#fee2e2,stroke:#b91c1c,color:#0f172a
  classDef cond fill:#fff,stroke:#0f172a,color:#0f172a
```

圖例：→ Sequence（依序，一個失敗就失敗）、? Selector（依序嘗試，一個成功就成功）、
⇉ Parallel、⏱ 逾時、↻ 重試；綠色圓角 = 執行器（tasks/，經 TaskRunner 控制推進器）、
紅色 = 任務層節點（就緒檢查、確認、歸零、解鎖、上鎖）、菱形 = 條件。
邊上的數字是執行順序。樹結束（成功或失敗）時一律 MANUAL、全 0、DISARM。
