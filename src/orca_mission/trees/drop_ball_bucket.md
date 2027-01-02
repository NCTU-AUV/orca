# drop_ball_bucket

<!-- 由 render_tree 從 drop_ball_bucket.yaml 產生，不要手改 -->

歸零 → 解鎖 → 下潛 → 前視轉頭找藍桶（只看到綠墊就先開過去，再左右平移掃）→ 對準、開過去，前視看得到時一直修 yaw → 藍桶從前視消失後才開始看底部相機（桶子模型）→ 平移到圓心正上方，連續對準才放球 → 停 → 上鎖。

| 變數（-p 覆寫） | 預設 |
|---|---|
| `depth` | `0.5` |
| `labels` | `blue_drum` |
| `min_score` | `0.5` |
| `bucket_min_score` | `0.21` |
| `bucket_hits` | `3` |
| `mat_labels` | `target_mat` |
| `mat_min_score` | `0.5` |
| `surge_far` | `0.25` |
| `surge` | `0.15` |
| `blind_s` | `45` |
| `find_step` | `30` |
| `find_angle` | `90` |
| `find_rounds` | `4` |
| `find_advance_s` | `6` |
| `find_surge` | `0.25` |
| `onto_extra_s` | `4` |
| `sweep_sway` | `0.2` |
| `sweep_leg_s` | `60` |
| `align_tol` | `3` |
| `aim_x` | `0` |
| `aim_y` | `0` |
| `center_tol` | `0.08` |
| `center_s` | `2` |
| `center_hits` | `6` |
| `confirm_drop` | `False` |
| `ready_timeout` | `60` |

```mermaid
flowchart TD
  n0["→ 投球（桶子模型）"]:::seq
  n1{{"⏱ 60 s"}}:::dec
  n0 -->|1| n1
  n2["<b>等就緒（WaitReady）</b><br/>cameras = front/bottom<br/>detections = True<br/>bucket = True"]:::mission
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
  n10(["<b>找藍桶（FindDrum）</b><br/>stop_camera = bottom:bucket<br/>stop_min_score = 0.21<br/>stop_hits = 3<br/>onto_extra_s = 4<br/>sweep_leg_s = 60<br/>sweep_front = True"]):::task
  n7 -->|2| n10
  n11(["<b>轉向對準藍桶（AlignTo）</b><br/>labels = blue_drum<br/>stop_camera = bottom:bucket<br/>stop_min_score = 0.21"]):::task
  n7 -->|3| n11
  n12{{"⏱ 120 s"}}:::dec
  n7 -->|4| n12
  n13(["<b>開到藍桶（ApproachTarget）</b><br/>stop_camera = bottom:bucket<br/>stop_min_score = 0.21<br/>stop_hits = 3<br/>front_first = True<br/>surge_far = 0.25<br/>track_yaw = True<br/>blind_s = 45"]):::task
  n12 --> n13
  n14(["<b>對準圓心（CenterBucket）</b>"]):::task
  n7 -->|5| n14
  n15["<b>放球（DropBall）</b><br/>wait_s = 3<br/>confirm = False"]:::mission
  n7 -->|6| n15
  n16(["<b>停（Hold）</b>"]):::task
  n7 -->|7| n16
  n17["<b>上鎖（Finish）</b>"]:::mission
  n7 -->|8| n17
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
