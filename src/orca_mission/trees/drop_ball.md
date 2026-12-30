# drop_ball

<!-- 由 render_tree 從 drop_ball.yaml 產生，不要手改 -->

歸零（浮在水面）→ 解鎖 → 下潛 → 轉頭找 drum（只看到綠墊就先開過去，都沒看到就往前走再找）→ 前視相機原地轉向對準 drum → 開過去，船頭一直跟著 drum，前視看不到了才鎖住航向（之後不再轉）直走， 直到底部相機看到 drum → 用 surge、sway 平移到 drum 正上方（底部畫面的 aim 點）→ 放球 → 停 → 上鎖。

| 變數（-p 覆寫） | 預設 |
|---|---|
| `depth` | `0.5` |
| `labels` | `blue_drum` |
| `min_score` | `0.5` |
| `bottom_min_score` | `0.35` |
| `surge` | `0.15` |
| `surge_far` | `0.25` |
| `far_dist` | `4.5` |
| `track_yaw` | `True` |
| `blind_s` | `20` |
| `mat_labels` | `target_mat` |
| `mat_min_score` | `0.5` |
| `find_step` | `30` |
| `find_angle` | `90` |
| `find_rounds` | `4` |
| `find_advance_s` | `6` |
| `find_surge` | `0.25` |
| `sweep_sway` | `0.2` |
| `avoid_clearance` | `1.2` |
| `aim_x` | `0` |
| `aim_y` | `0` |
| `align_tol` | `3` |
| `center_tol` | `0.08` |
| `fill_min` | `0` |
| `confirm_drop` | `False` |
| `ready_timeout` | `60` |

```mermaid
flowchart TD
  n0["→ 投球"]:::seq
  n1{{"⏱ 60 s"}}:::dec
  n0 -->|1| n1
  n2["<b>等就緒（WaitReady）</b><br/>cameras = front/bottom<br/>detections = True<br/>labels = blue_drum"]:::mission
  n1 --> n2
  n3["<b>檢查清單（Confirm）</b><br/>檢查清單 4 項"]:::mission
  n0 -->|2| n3
  n4["<b>歸零（Zero）</b>"]:::mission
  n0 -->|3| n4
  n5["<b>解鎖（Arm）</b><br/>depth = 0.5"]:::mission
  n0 -->|4| n5
  n6{{"⏱ 480 s"}}:::dec
  n0 -->|5| n6
  n7["→ 下水之後"]:::seq
  n6 --> n7
  n8{{"⏱ 60 s"}}:::dec
  n7 -->|1| n8
  n9(["<b>下潛（Dive）</b><br/>depth = 0.5<br/>tol = 0.05"]):::task
  n8 --> n9
  n10{{"⇆ 看到 orange_flare 就平移閃過"}}:::dec
  n7 -->|2| n10
  n11(["<b>找 drum（FindDrum）</b>"]):::task
  n10 --> n11
  n12(["<b>轉向對準 drum（AlignTo）</b><br/>labels = blue_drum<br/>stop_camera = bottom"]):::task
  n7 -->|3| n12
  n13{{"⏱ 90 s"}}:::dec
  n7 -->|4| n13
  n14(["<b>開到 drum（ApproachTarget）</b><br/>surge_far = 0.25<br/>track_yaw = True<br/>blind_s = 20"]):::task
  n13 --> n14
  n15(["<b>停到 drum 正上方（CenterOver）</b>"]):::task
  n7 -->|5| n15
  n16["<b>放球（DropBall）</b><br/>wait_s = 3<br/>confirm = False"]:::mission
  n7 -->|6| n16
  n17(["<b>停（Hold）</b>"]):::task
  n7 -->|7| n17
  n18["<b>上鎖（Finish）</b>"]:::mission
  n7 -->|8| n18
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
