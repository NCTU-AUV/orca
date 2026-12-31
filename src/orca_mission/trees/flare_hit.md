# flare_hit

<!-- 由 render_tree 從 flare_hit.yaml 產生，不要手改 -->

歸零（浮在 drum 正上方的水面）→ 解鎖 → 下潛 → 等水下通訊的 flare 順序（3 秒沒收到就用預設的）→ 三支各自：決定顏色 → 原地掃一圈找它（沒看到就照 legs 走一段再掃）→ 往前走，同時轉 yaw 把柱子放在 畫面正中間 → 柱子離開畫面後再往前 ram_s 秒 → 記成撞過 → 接著找下一支 → 補撞跳過的 → 上鎖。深度全程固定。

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
| `surge` | `0.2` |
| `ram_s` | `6` |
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
  n16["? 撞（沒撞成就原地再掃一次）"]:::sel
  n12 -->|3| n16
  n17["→ 撞"]:::seq
  n16 -->|1| n17
  n18{{"⏱ 90 s"}}:::dec
  n17 -->|1| n18
  n19(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>after_s = 6<br/>avoid = orange_flare<br/>find_timeout = 15"]):::task
  n18 --> n19
  n20["<b>記成撞過（MarkHit）</b>"]:::mission
  n17 -->|2| n20
  n21["→ 再找一次、撞"]:::seq
  n16 -->|2| n21
  n22{{"⏱ 120 s"}}:::dec
  n21 -->|1| n22
  n23(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n22 --> n23
  n24["→ 撞"]:::seq
  n21 -->|2| n24
  n25{{"⏱ 90 s"}}:::dec
  n24 -->|1| n25
  n26(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>after_s = 6<br/>avoid = orange_flare<br/>find_timeout = 15"]):::task
  n25 --> n26
  n27["<b>記成撞過（MarkHit）</b>"]:::mission
  n24 -->|2| n27
  n28{{"✓ 失敗也算成功"}}:::dec
  n7 -->|4| n28
  n29["→ 第 2 支"]:::seq
  n28 --> n29
  n30["<b>決定第 2 支（PickFlare）</b><br/>slot = 2"]:::mission
  n29 -->|1| n30
  n31{{"⏱ 200 s"}}:::dec
  n29 -->|2| n31
  n32(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n31 --> n32
  n33["? 撞（沒撞成就原地再掃一次）"]:::sel
  n29 -->|3| n33
  n34["→ 撞"]:::seq
  n33 -->|1| n34
  n35{{"⏱ 90 s"}}:::dec
  n34 -->|1| n35
  n36(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>after_s = 6<br/>avoid = orange_flare<br/>find_timeout = 15"]):::task
  n35 --> n36
  n37["<b>記成撞過（MarkHit）</b>"]:::mission
  n34 -->|2| n37
  n38["→ 再找一次、撞"]:::seq
  n33 -->|2| n38
  n39{{"⏱ 120 s"}}:::dec
  n38 -->|1| n39
  n40(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n39 --> n40
  n41["→ 撞"]:::seq
  n38 -->|2| n41
  n42{{"⏱ 90 s"}}:::dec
  n41 -->|1| n42
  n43(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>after_s = 6<br/>avoid = orange_flare<br/>find_timeout = 15"]):::task
  n42 --> n43
  n44["<b>記成撞過（MarkHit）</b>"]:::mission
  n41 -->|2| n44
  n45{{"✓ 失敗也算成功"}}:::dec
  n7 -->|5| n45
  n46["→ 第 3 支"]:::seq
  n45 --> n46
  n47["<b>決定第 3 支（PickFlare）</b><br/>slot = 3"]:::mission
  n46 -->|1| n47
  n48{{"⏱ 200 s"}}:::dec
  n46 -->|2| n48
  n49(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n48 --> n49
  n50["? 撞（沒撞成就原地再掃一次）"]:::sel
  n46 -->|3| n50
  n51["→ 撞"]:::seq
  n50 -->|1| n51
  n52{{"⏱ 90 s"}}:::dec
  n51 -->|1| n52
  n53(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>after_s = 6<br/>avoid = orange_flare<br/>find_timeout = 15"]):::task
  n52 --> n53
  n54["<b>記成撞過（MarkHit）</b>"]:::mission
  n51 -->|2| n54
  n55["→ 再找一次、撞"]:::seq
  n50 -->|2| n55
  n56{{"⏱ 120 s"}}:::dec
  n55 -->|1| n56
  n57(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n56 --> n57
  n58["→ 撞"]:::seq
  n55 -->|2| n58
  n59{{"⏱ 90 s"}}:::dec
  n58 -->|1| n59
  n60(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>after_s = 6<br/>avoid = orange_flare<br/>find_timeout = 15"]):::task
  n59 --> n60
  n61["<b>記成撞過（MarkHit）</b>"]:::mission
  n58 -->|2| n61
  n62{{"✓ 失敗也算成功"}}:::dec
  n7 -->|6| n62
  n63["→ 補撞"]:::seq
  n62 --> n63
  n64["<b>決定補撞哪支（PickFlare）</b>"]:::mission
  n63 -->|1| n64
  n65{{"⏱ 200 s"}}:::dec
  n63 -->|2| n65
  n66(["<b>找（Search）</b><br/>labels = @flare_target<br/>legs = (90, 15) (90, 15) (-90, 45) (-90, 15)<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n65 --> n66
  n67["? 撞（沒撞成就原地再掃一次）"]:::sel
  n63 -->|3| n67
  n68["→ 撞"]:::seq
  n67 -->|1| n68
  n69{{"⏱ 90 s"}}:::dec
  n68 -->|1| n69
  n70(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>after_s = 6<br/>avoid = orange_flare<br/>find_timeout = 15"]):::task
  n69 --> n70
  n71["<b>記成撞過（MarkHit）</b>"]:::mission
  n68 -->|2| n71
  n72["→ 再找一次、撞"]:::seq
  n67 -->|2| n72
  n73{{"⏱ 120 s"}}:::dec
  n72 -->|1| n73
  n74(["<b>再找（Search）</b><br/>labels = @flare_target<br/>origin = 28.1/22.9<br/>bounds = 22.5/48/13/23<br/>ignore = @flares_hit"]):::task
  n73 --> n74
  n75["→ 撞"]:::seq
  n72 -->|2| n75
  n76{{"⏱ 90 s"}}:::dec
  n75 -->|1| n76
  n77(["<b>對準中間往前撞（ChaseFlare）</b><br/>labels = @flare_target<br/>track_min_score = 0.4<br/>track_skip = yellow_flare<br/>after_s = 6<br/>avoid = orange_flare<br/>find_timeout = 15"]):::task
  n76 --> n77
  n78["<b>記成撞過（MarkHit）</b>"]:::mission
  n75 -->|2| n78
  n79(["<b>停（Hold）</b>"]):::task
  n7 -->|7| n79
  n80["<b>上鎖（Finish）</b>"]:::mission
  n7 -->|8| n80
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
