# qual_video

<!-- 由 render_tree 從 qual_video.yaml 產生，不要手改 -->

歸零（浮在水面）→ 解鎖（航向鎖在歸零時的船頭方向）→ 下潛 → 直走 out_m 公尺 → 停 → 順時針轉 180°（分兩次 90°，中間不停，確保往右轉）→ 往回直走 back_m 公尺 → 停在水下定深、定向，等人按 kill switch（最多 wait_s 秒）→ 上鎖（浮上來）。

| 變數（-p 覆寫） | 預設 |
|---|---|
| `depth` | `0.5` |
| `surge` | `0.3` |
| `out_m` | `5` |
| `back_m` | `2` |
| `out_max_s` | `40` |
| `back_max_s` | `15` |
| `wait_s` | `20` |

```mermaid
flowchart TD
  n0["→ 資格影片"]:::seq
  n1{{"⏱ 30 s"}}:::dec
  n0 -->|1| n1
  n2["<b>等就緒（WaitReady）</b>"]:::mission
  n1 --> n2
  n3["<b>檢查清單（Confirm）</b><br/>檢查清單 5 項"]:::mission
  n0 -->|2| n3
  n4["<b>歸零（Zero）</b>"]:::mission
  n0 -->|3| n4
  n5["<b>解鎖（Arm）</b><br/>depth = 0.5"]:::mission
  n0 -->|4| n5
  n6{{"⏱ 150 s"}}:::dec
  n0 -->|5| n6
  n7["→ 航行"]:::seq
  n6 --> n7
  n8{{"⏱ 40 s"}}:::dec
  n7 -->|1| n8
  n9(["<b>下潛（Dive）</b><br/>depth = 0.5<br/>tol = 0.05<br/>stable_s = 1"]):::task
  n8 --> n9
  n10(["<b>去程（CruiseDistance）</b><br/>surge = 0.3<br/>distance = 5<br/>max_s = 40"]):::task
  n7 -->|2| n10
  n11(["<b>停（Hold）</b><br/>seconds = 1"]):::task
  n7 -->|3| n11
  n12{{"⏱ 15 s"}}:::dec
  n7 -->|4| n12
  n13(["<b>右轉 90°（前半）（TurnTo）</b><br/>yaw = 90<br/>relative = True<br/>tol = 30<br/>stable_s = 0"]):::task
  n12 --> n13
  n14{{"⏱ 20 s"}}:::dec
  n7 -->|5| n14
  n15(["<b>右轉 90°（後半）（TurnTo）</b><br/>yaw = 90<br/>relative = True<br/>tol = 8<br/>stable_s = 0.5"]):::task
  n14 --> n15
  n16(["<b>回程（CruiseDistance）</b><br/>surge = 0.3<br/>distance = 2<br/>max_s = 15"]):::task
  n7 -->|6| n16
  n17(["<b>等 kill switch（Hold）</b><br/>seconds = 20"]):::task
  n0 -->|6| n17
  n18["<b>上鎖（Finish）</b>"]:::mission
  n0 -->|7| n18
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
