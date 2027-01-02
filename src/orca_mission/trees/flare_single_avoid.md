# flare_single_avoid

<!-- 由 render_tree 從 flare_single_avoid.yaml 產生，不要手改 -->

歸零 → 解鎖 → 下潛 → 原地轉 yaw 找 flare（看到就停）→ 往前走，同時轉 yaw 把柱子放在畫面正中間 （橘色 flare 擋路就往旁邊讓開、直走過去，再從轉 yaw 找柱子重來）→ 貼近後柱子離開畫面，再往前 ram_s 秒 → 記成撞過 → 上浮（上鎖）。只撞一支，不估距離，深度全程固定，任何一步失敗就上浮。

| 變數（-p 覆寫） | 預設 |
|---|---|
| `flare` | `red_flare/yellow_flare/blue_flare` |
| `avoid` | `orange_flare` |
| `depth` | `1` |
| `min_score` | `0.5` |
| `track_min_score` | `0.4` |
| `track_gate` | `5` |
| `surge` | `0.2` |
| `ram_s` | `6` |
| `ready_timeout` | `60` |
| `find_step` | `30` |
| `avoid_see_width` | `0.018` |
| `avoid_lane_min` | `8` |
| `avoid_near_width` | `0.045` |
| `avoid_surge` | `0.3` |
| `avoid_pass_s` | `2` |
| `avoid_timeout` | `90` |

```mermaid
flowchart TD
  n0["→ 撞一支柱子（會避障）"]:::seq
  n1{{"⏱ 60 s"}}:::dec
  n0 -->|1| n1
  n2["<b>等就緒（WaitReady）</b><br/>cameras = front<br/>detections = True"]:::mission
  n1 --> n2
  n3["<b>檢查清單（Confirm）</b><br/>檢查清單 5 項"]:::mission
  n0 -->|2| n3
  n4["<b>歸零（Zero）</b>"]:::mission
  n0 -->|3| n4
  n5["<b>解鎖（Arm）</b><br/>depth = 1"]:::mission
  n0 -->|4| n5
  n6{{"⏱ 300 s"}}:::dec
  n0 -->|5| n6
  n7["→ 下水之後"]:::seq
  n6 --> n7
  n8{{"⏱ 60 s"}}:::dec
  n7 -->|1| n8
  n9(["<b>下潛（Dive）</b><br/>depth = 1<br/>tol = 0.05"]):::task
  n8 --> n9
  n10{{"⇆ 看到 orange_flare 就平移閃過"}}:::dec
  n7 -->|2| n10
  n11["→ 找柱子、撞"]:::seq
  n10 --> n11
  n12(["<b>轉 yaw 找（ScanFor）</b><br/>stop_on_seen = True<br/>floor = 0<br/>step = 30<br/>away_from = @dodge_side"]):::task
  n11 -->|1| n12
  n13{{"⏱ 90 s"}}:::dec
  n11 -->|2| n13
  n14(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = red_flare/yellow_flare/blue_flare<br/>track_min_score = 0.4<br/>after_s = 6<br/>scan_step = 30"]):::task
  n13 --> n14
  n15["<b>記成撞過（MarkHit）</b>"]:::mission
  n7 -->|3| n15
  n16["<b>上浮（上鎖）（Finish）</b>"]:::mission
  n7 -->|4| n16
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
