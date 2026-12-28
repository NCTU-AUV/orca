# flare_hit

<!-- 由 render_tree 從 flare_hit.yaml 產生，不要手改 -->

歸零（浮在 drum 正上方的水面）→ 解鎖 → 下潛 → 等水下通訊的 flare 順序（3 秒沒收到就用預設的）→ 三支各自：決定顏色 → 原地掃一圈找它（沒看到就照 legs 走一段再掃）→ 轉向對準 → 接近到約 2 m → 盲衝過去 → 記成撞過 → 後退 → 補撞跳過的 → 上鎖。深度全程固定。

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
| `near_dist` | `2.5` |
| `ram_surge` | `0.3` |
| `ram_s` | `16` |
| `back_surge` | `-0.2` |
| `back_s` | `6` |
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
  n20(["<b>接近（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>near_dist = 2.5"]):::task
  n19 --> n20
  n21(["<b>衝過去（Cruise）</b><br/>surge = 0.3<br/>seconds = 16"]):::task
  n17 -->|3| n21
  n22["<b>記成撞過（MarkHit）</b>"]:::mission
  n17 -->|4| n22
  n23(["<b>後退（Cruise）</b><br/>surge = -0.2<br/>seconds = 6"]):::task
  n17 -->|5| n23
  n24["→ 再找一次、撞"]:::seq
  n16 -->|2| n24
  n25{{"⏱ 120 s"}}:::dec
  n24 -->|1| n25
  n26(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n25 --> n26
  n27["→ 撞"]:::seq
  n24 -->|2| n27
  n28(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n27 -->|1| n28
  n29{{"⏱ 90 s"}}:::dec
  n27 -->|2| n29
  n30(["<b>接近（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>near_dist = 2.5"]):::task
  n29 --> n30
  n31(["<b>衝過去（Cruise）</b><br/>surge = 0.3<br/>seconds = 16"]):::task
  n27 -->|3| n31
  n32["<b>記成撞過（MarkHit）</b>"]:::mission
  n27 -->|4| n32
  n33(["<b>後退（Cruise）</b><br/>surge = -0.2<br/>seconds = 6"]):::task
  n27 -->|5| n33
  n34{{"✓ 失敗也算成功"}}:::dec
  n7 -->|4| n34
  n35["→ 第 2 支"]:::seq
  n34 --> n35
  n36["<b>決定第 2 支（PickFlare）</b><br/>slot = 2"]:::mission
  n35 -->|1| n36
  n37{{"⏱ 200 s"}}:::dec
  n35 -->|2| n37
  n38(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n37 --> n38
  n39["? 撞（跟丟就原地再掃一次）"]:::sel
  n35 -->|3| n39
  n40["→ 撞"]:::seq
  n39 -->|1| n40
  n41(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n40 -->|1| n41
  n42{{"⏱ 90 s"}}:::dec
  n40 -->|2| n42
  n43(["<b>接近（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>near_dist = 2.5"]):::task
  n42 --> n43
  n44(["<b>衝過去（Cruise）</b><br/>surge = 0.3<br/>seconds = 16"]):::task
  n40 -->|3| n44
  n45["<b>記成撞過（MarkHit）</b>"]:::mission
  n40 -->|4| n45
  n46(["<b>後退（Cruise）</b><br/>surge = -0.2<br/>seconds = 6"]):::task
  n40 -->|5| n46
  n47["→ 再找一次、撞"]:::seq
  n39 -->|2| n47
  n48{{"⏱ 120 s"}}:::dec
  n47 -->|1| n48
  n49(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n48 --> n49
  n50["→ 撞"]:::seq
  n47 -->|2| n50
  n51(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n50 -->|1| n51
  n52{{"⏱ 90 s"}}:::dec
  n50 -->|2| n52
  n53(["<b>接近（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>near_dist = 2.5"]):::task
  n52 --> n53
  n54(["<b>衝過去（Cruise）</b><br/>surge = 0.3<br/>seconds = 16"]):::task
  n50 -->|3| n54
  n55["<b>記成撞過（MarkHit）</b>"]:::mission
  n50 -->|4| n55
  n56(["<b>後退（Cruise）</b><br/>surge = -0.2<br/>seconds = 6"]):::task
  n50 -->|5| n56
  n57{{"✓ 失敗也算成功"}}:::dec
  n7 -->|5| n57
  n58["→ 第 3 支"]:::seq
  n57 --> n58
  n59["<b>決定第 3 支（PickFlare）</b><br/>slot = 3"]:::mission
  n58 -->|1| n59
  n60{{"⏱ 200 s"}}:::dec
  n58 -->|2| n60
  n61(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n60 --> n61
  n62["? 撞（跟丟就原地再掃一次）"]:::sel
  n58 -->|3| n62
  n63["→ 撞"]:::seq
  n62 -->|1| n63
  n64(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n63 -->|1| n64
  n65{{"⏱ 90 s"}}:::dec
  n63 -->|2| n65
  n66(["<b>接近（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>near_dist = 2.5"]):::task
  n65 --> n66
  n67(["<b>衝過去（Cruise）</b><br/>surge = 0.3<br/>seconds = 16"]):::task
  n63 -->|3| n67
  n68["<b>記成撞過（MarkHit）</b>"]:::mission
  n63 -->|4| n68
  n69(["<b>後退（Cruise）</b><br/>surge = -0.2<br/>seconds = 6"]):::task
  n63 -->|5| n69
  n70["→ 再找一次、撞"]:::seq
  n62 -->|2| n70
  n71{{"⏱ 120 s"}}:::dec
  n70 -->|1| n71
  n72(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n71 --> n72
  n73["→ 撞"]:::seq
  n70 -->|2| n73
  n74(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n73 -->|1| n74
  n75{{"⏱ 90 s"}}:::dec
  n73 -->|2| n75
  n76(["<b>接近（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>near_dist = 2.5"]):::task
  n75 --> n76
  n77(["<b>衝過去（Cruise）</b><br/>surge = 0.3<br/>seconds = 16"]):::task
  n73 -->|3| n77
  n78["<b>記成撞過（MarkHit）</b>"]:::mission
  n73 -->|4| n78
  n79(["<b>後退（Cruise）</b><br/>surge = -0.2<br/>seconds = 6"]):::task
  n73 -->|5| n79
  n80{{"✓ 失敗也算成功"}}:::dec
  n7 -->|6| n80
  n81["→ 補撞"]:::seq
  n80 --> n81
  n82["<b>決定補撞哪支（PickFlare）</b>"]:::mission
  n81 -->|1| n82
  n83{{"⏱ 200 s"}}:::dec
  n81 -->|2| n83
  n84(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n83 --> n84
  n85["? 撞（跟丟就原地再掃一次）"]:::sel
  n81 -->|3| n85
  n86["→ 撞"]:::seq
  n85 -->|1| n86
  n87(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n86 -->|1| n87
  n88{{"⏱ 90 s"}}:::dec
  n86 -->|2| n88
  n89(["<b>接近（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>near_dist = 2.5"]):::task
  n88 --> n89
  n90(["<b>衝過去（Cruise）</b><br/>surge = 0.3<br/>seconds = 16"]):::task
  n86 -->|3| n90
  n91["<b>記成撞過（MarkHit）</b>"]:::mission
  n86 -->|4| n91
  n92(["<b>後退（Cruise）</b><br/>surge = -0.2<br/>seconds = 6"]):::task
  n86 -->|5| n92
  n93["→ 再找一次、撞"]:::seq
  n85 -->|2| n93
  n94{{"⏱ 120 s"}}:::dec
  n93 -->|1| n94
  n95(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n94 --> n95
  n96["→ 撞"]:::seq
  n93 -->|2| n96
  n97(["<b>轉向對準（AlignTo）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>find_timeout = 15"]):::task
  n96 -->|1| n97
  n98{{"⏱ 90 s"}}:::dec
  n96 -->|2| n98
  n99(["<b>接近（ApproachFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>near_dist = 2.5"]):::task
  n98 --> n99
  n100(["<b>衝過去（Cruise）</b><br/>surge = 0.3<br/>seconds = 16"]):::task
  n96 -->|3| n100
  n101["<b>記成撞過（MarkHit）</b>"]:::mission
  n96 -->|4| n101
  n102(["<b>後退（Cruise）</b><br/>surge = -0.2<br/>seconds = 6"]):::task
  n96 -->|5| n102
  n103(["<b>停（Hold）</b>"]):::task
  n7 -->|7| n103
  n104["<b>上鎖（Finish）</b>"]:::mission
  n7 -->|8| n104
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
