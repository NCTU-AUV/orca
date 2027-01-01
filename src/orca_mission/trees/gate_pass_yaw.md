# gate_pass_yaw

<!-- 由 render_tree 從 gate_pass_yaw.yaml 產生，不要手改 -->

歸零（浮在水面，船頭垂直門面）→ 解鎖 → 下潛 → 原地轉 yaw 找門（0、±find_step… 到 ±find_angle 度），記下門的方位 → 轉回歸零時的航向、鎖住 →（看到橘色 flare 擋路就往旁邊讓開、直走過去）→ 用 sway 往門那邊平移， 讓門中心落在船頭正前方（偏離 ≤ 門寬 × center_tol）→ 前進、左右只用 sway 修 → 門框再寬都不停，直到完全看不到門 → 盲走 pass_s 秒 → 停 → 上浮（上鎖）。 找不到門：轉回歸零航向、往前走 find_advance_s 秒再找，最多 find_rounds 輪。

| 變數（-p 覆寫） | 預設 |
|---|---|
| `depth` | `1` |
| `surge` | `0.2` |
| `pass_s` | `16` |
| `labels` | `gate/qualification_gate` |
| `min_score` | `0.5` |
| `find_step` | `30` |
| `find_angle` | `90` |
| `find_advance_s` | `8` |
| `find_rounds` | `3` |
| `center_tol` | `0.1` |
| `ready_timeout` | `60` |
| `avoid_see_width` | `0.018` |
| `avoid_lane_min` | `8` |
| `avoid_near_width` | `0.045` |
| `avoid_surge` | `0.3` |
| `avoid_pass_s` | `15` |
| `avoid_timeout` | `90` |

```mermaid
flowchart TD
  n0["→ 過門（轉頭找門）"]:::seq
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
  n8{{"⏱ 40 s"}}:::dec
  n7 -->|1| n8
  n9(["<b>下潛（Dive）</b><br/>depth = 1"]):::task
  n8 --> n9
  n10{{"↻ 最多失敗 3 次"}}:::dec
  n7 -->|2| n10
  n11["? 找門（找不到就往前再找）"]:::sel
  n10 --> n11
  n12(["<b>轉頭找門（FindGate）</b>"]):::task
  n11 -->|1| n12
  n13{{"¬ 反轉"}}:::dec
  n11 -->|2| n13
  n14{{"✓ 失敗也算成功"}}:::dec
  n13 --> n14
  n15["→ 往前走一段"]:::seq
  n14 --> n15
  n16{{"⏱ 20 s"}}:::dec
  n15 -->|1| n16
  n17(["<b>轉回歸零航向（TurnTo）</b><br/>yaw = 0"]):::task
  n16 --> n17
  n18{{"⇆ 看到 orange_flare 就平移閃過"}}:::dec
  n15 -->|2| n18
  n19(["<b>往前走（Cruise）</b><br/>seconds = 8"]):::task
  n18 --> n19
  n20{{"⏱ 20 s"}}:::dec
  n7 -->|3| n20
  n21(["<b>轉回歸零航向（TurnTo）</b><br/>yaw = 0"]):::task
  n20 --> n21
  n22{{"⇆ 看到 orange_flare 就平移閃過"}}:::dec
  n7 -->|4| n22
  n23["→ 對準、接近門"]:::seq
  n22 --> n23
  n24(["<b>平移對準門（CenterGate）</b><br/>hint = @gate_bearing"]):::task
  n23 -->|1| n24
  n25(["<b>接近門（ApproachGate）</b>"]):::task
  n23 -->|2| n25
  n26(["<b>盲走過門（Cruise）</b><br/>seconds = 16"]):::task
  n7 -->|5| n26
  n27(["<b>停（Hold）</b>"]):::task
  n7 -->|6| n27
  n28["<b>上浮（上鎖）（Finish）</b>"]:::mission
  n7 -->|7| n28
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
