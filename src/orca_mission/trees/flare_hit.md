# flare_hit

<!-- 由 render_tree 從 flare_hit.yaml 產生，不要手改 -->

歸零（浮在 drum 正上方的水面）→ 解鎖 → 下潛 → 等水下通訊的 flare 順序（3 秒沒收到就用預設的）→ 三支各自：決定顏色 → 原地掃一圈找它（沒看到就照 legs 走一段再掃）→ 轉向對準 → 接近到看不見 → 盲衝過去 → 記成撞過 → 接著找下一支 → 補撞跳過的 → 上鎖。深度全程固定。

| 變數（-p 覆寫） | 預設 |
|---|---|
| `depth` | `1` |
| `min_score` | `0.5` |
| `track_min_score` | `0.4` |
| `track_gate` | `5` |
| `track_skip` | `yellow_flare` |
| `order_wait_s` | `3` |
| `default_order` | `R-Y-B` |
| `legs_first` | `(180, 12) (90, 15) (90, 15) (-90, 45) (-90, 15)` |
| `legs_next` | `(90, 15) (90, 15) (-90, 45) (-90, 15)` |
| `search_surge` | `0.25` |
| `arena_origin` | `28.1/22.9` |
| `arena_bounds` | `22.5/48/13/23` |
| `search_timeout` | `200` |
| `align_tol` | `3` |
| `surge` | `0.2` |
| `straight_dist` | `1.5` |
| `lost_s` | `1` |
| `lost_near_dist` | `2.5` |
| `ram_surge` | `0.3` |
| `ram_s` | `7` |
| `ready_timeout` | `60` |

```mermaid
flowchart TD
  n0["→ 撞柱"]:::seq
  n1{{"⏱ 60 s"}}:::dec
  n0 -->|1| n1
  n2["<b>等就緒（WaitReady）</b><br/>cameras = front<br/>detections = True"]:::mission
  n1 --> n2
  n3["<b>檢查清單（Confirm）</b><br/>檢查清單 4 項"]:::mission
  n0 -->|2| n3
  n4["<b>歸零（Zero）</b>"]:::mission
  n0 -->|3| n4
  n5["<b>解鎖（Arm）</b><br/>depth = 1"]:::mission
  n0 -->|4| n5
  n6{{"⏱ 600 s"}}:::dec
  n0 -->|5| n6
  n7["→ 下水之後"]:::seq
  n6 --> n7
  n8{{"⏱ 60 s"}}:::dec
  n7 -->|1| n8
  n9(["<b>下潛（Dive）</b><br/>depth = 1<br/>tol = 0.05"]):::task
  n8 --> n9
  n10["<b>等 flare 順序（WaitOrder）</b><br/>default = R-Y-B"]:::mission
  n7 -->|2| n10
  n11{{"✓ 失敗也算成功"}}:::dec
  n7 -->|3| n11
  n12["→ 第 1 支"]:::seq
  n11 --> n12
  n13["<b>決定第 1 支（PickFlare）</b><br/>slot = 1"]:::mission
  n12 -->|1| n13
  n14{{"⏱ 200 s"}}:::dec
  n12 -->|2| n14
  n15(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (180, 12) (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n14 --> n15
  n16["? 撞（跟丟就原地再掃一次）"]:::sel
  n12 -->|3| n16
  n17["→ 撞"]:::seq
  n16 -->|1| n17
  n18(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n17 -->|1| n18
  n19{{"⏱ 90 s"}}:::dec
  n17 -->|2| n19
  n20(["<b>接近到看不見（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>until_lost = True<br/>lost_near_dist = 2.5"]):::task
  n19 --> n20
  n21(["<b>盲衝（Cruise）</b><br/>surge = 0.3<br/>seconds = 7"]):::task
  n17 -->|3| n21
  n22["<b>記成撞過（MarkHit）</b>"]:::mission
  n17 -->|4| n22
  n23["→ 再找一次、撞"]:::seq
  n16 -->|2| n23
  n24{{"⏱ 120 s"}}:::dec
  n23 -->|1| n24
  n25(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n24 --> n25
  n26["→ 撞"]:::seq
  n23 -->|2| n26
  n27(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n26 -->|1| n27
  n28{{"⏱ 90 s"}}:::dec
  n26 -->|2| n28
  n29(["<b>接近到看不見（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>until_lost = True<br/>lost_near_dist = 2.5"]):::task
  n28 --> n29
  n30(["<b>盲衝（Cruise）</b><br/>surge = 0.3<br/>seconds = 7"]):::task
  n26 -->|3| n30
  n31["<b>記成撞過（MarkHit）</b>"]:::mission
  n26 -->|4| n31
  n32{{"✓ 失敗也算成功"}}:::dec
  n7 -->|4| n32
  n33["→ 第 2 支"]:::seq
  n32 --> n33
  n34["<b>決定第 2 支（PickFlare）</b><br/>slot = 2"]:::mission
  n33 -->|1| n34
  n35{{"⏱ 200 s"}}:::dec
  n33 -->|2| n35
  n36(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n35 --> n36
  n37["? 撞（跟丟就原地再掃一次）"]:::sel
  n33 -->|3| n37
  n38["→ 撞"]:::seq
  n37 -->|1| n38
  n39(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n38 -->|1| n39
  n40{{"⏱ 90 s"}}:::dec
  n38 -->|2| n40
  n41(["<b>接近到看不見（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>until_lost = True<br/>lost_near_dist = 2.5"]):::task
  n40 --> n41
  n42(["<b>盲衝（Cruise）</b><br/>surge = 0.3<br/>seconds = 7"]):::task
  n38 -->|3| n42
  n43["<b>記成撞過（MarkHit）</b>"]:::mission
  n38 -->|4| n43
  n44["→ 再找一次、撞"]:::seq
  n37 -->|2| n44
  n45{{"⏱ 120 s"}}:::dec
  n44 -->|1| n45
  n46(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n45 --> n46
  n47["→ 撞"]:::seq
  n44 -->|2| n47
  n48(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n47 -->|1| n48
  n49{{"⏱ 90 s"}}:::dec
  n47 -->|2| n49
  n50(["<b>接近到看不見（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>until_lost = True<br/>lost_near_dist = 2.5"]):::task
  n49 --> n50
  n51(["<b>盲衝（Cruise）</b><br/>surge = 0.3<br/>seconds = 7"]):::task
  n47 -->|3| n51
  n52["<b>記成撞過（MarkHit）</b>"]:::mission
  n47 -->|4| n52
  n53{{"✓ 失敗也算成功"}}:::dec
  n7 -->|5| n53
  n54["→ 第 3 支"]:::seq
  n53 --> n54
  n55["<b>決定第 3 支（PickFlare）</b><br/>slot = 3"]:::mission
  n54 -->|1| n55
  n56{{"⏱ 200 s"}}:::dec
  n54 -->|2| n56
  n57(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n56 --> n57
  n58["? 撞（跟丟就原地再掃一次）"]:::sel
  n54 -->|3| n58
  n59["→ 撞"]:::seq
  n58 -->|1| n59
  n60(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n59 -->|1| n60
  n61{{"⏱ 90 s"}}:::dec
  n59 -->|2| n61
  n62(["<b>接近到看不見（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>until_lost = True<br/>lost_near_dist = 2.5"]):::task
  n61 --> n62
  n63(["<b>盲衝（Cruise）</b><br/>surge = 0.3<br/>seconds = 7"]):::task
  n59 -->|3| n63
  n64["<b>記成撞過（MarkHit）</b>"]:::mission
  n59 -->|4| n64
  n65["→ 再找一次、撞"]:::seq
  n58 -->|2| n65
  n66{{"⏱ 120 s"}}:::dec
  n65 -->|1| n66
  n67(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n66 --> n67
  n68["→ 撞"]:::seq
  n65 -->|2| n68
  n69(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n68 -->|1| n69
  n70{{"⏱ 90 s"}}:::dec
  n68 -->|2| n70
  n71(["<b>接近到看不見（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>until_lost = True<br/>lost_near_dist = 2.5"]):::task
  n70 --> n71
  n72(["<b>盲衝（Cruise）</b><br/>surge = 0.3<br/>seconds = 7"]):::task
  n68 -->|3| n72
  n73["<b>記成撞過（MarkHit）</b>"]:::mission
  n68 -->|4| n73
  n74{{"✓ 失敗也算成功"}}:::dec
  n7 -->|6| n74
  n75["→ 補撞"]:::seq
  n74 --> n75
  n76["<b>決定補撞哪支（PickFlare）</b>"]:::mission
  n75 -->|1| n76
  n77{{"⏱ 200 s"}}:::dec
  n75 -->|2| n77
  n78(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n77 --> n78
  n79["? 撞（跟丟就原地再掃一次）"]:::sel
  n75 -->|3| n79
  n80["→ 撞"]:::seq
  n79 -->|1| n80
  n81(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n80 -->|1| n81
  n82{{"⏱ 90 s"}}:::dec
  n80 -->|2| n82
  n83(["<b>接近到看不見（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>until_lost = True<br/>lost_near_dist = 2.5"]):::task
  n82 --> n83
  n84(["<b>盲衝（Cruise）</b><br/>surge = 0.3<br/>seconds = 7"]):::task
  n80 -->|3| n84
  n85["<b>記成撞過（MarkHit）</b>"]:::mission
  n80 -->|4| n85
  n86["→ 再找一次、撞"]:::seq
  n79 -->|2| n86
  n87{{"⏱ 120 s"}}:::dec
  n86 -->|1| n87
  n88(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n87 --> n88
  n89["→ 撞"]:::seq
  n86 -->|2| n89
  n90(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n89 -->|1| n90
  n91{{"⏱ 90 s"}}:::dec
  n89 -->|2| n91
  n92(["<b>接近到看不見（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>until_lost = True<br/>lost_near_dist = 2.5"]):::task
  n91 --> n92
  n93(["<b>盲衝（Cruise）</b><br/>surge = 0.3<br/>seconds = 7"]):::task
  n89 -->|3| n93
  n94["<b>記成撞過（MarkHit）</b>"]:::mission
  n89 -->|4| n94
  n95(["<b>停（Hold）</b>"]):::task
  n7 -->|7| n95
  n96["<b>上鎖（Finish）</b>"]:::mission
  n7 -->|8| n96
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
