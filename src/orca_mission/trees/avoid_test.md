# avoid_test

<!-- 由 render_tree 從 avoid_test.yaml 產生，不要手改 -->

歸零（浮在水面，船頭朝橘色 flare）→ 解鎖 → 下潛 → 鎖住歸零時的航向直走 cruise_s 秒 （看到橘色 flare 擋路就往旁邊讓開、直走過去，再接續直走，走完剩下的秒數）→ 停 → 上浮（上鎖）。

| 變數（-p 覆寫） | 預設 |
|---|---|
| `depth` | `1` |
| `surge` | `0.2` |
| `cruise_s` | `15` |
| `ready_timeout` | `60` |
| `avoid_see_width` | `0.018` |
| `avoid_lane_min` | `8` |
| `avoid_near_width` | `0.045` |
| `avoid_surge` | `0.3` |
| `avoid_pass_s` | `15` |
| `avoid_timeout` | `90` |

```mermaid
flowchart TD
  n0["→ 避障測試"]:::seq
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
  n10{{"⇆ 看到 orange_flare 就平移閃過"}}:::dec
  n7 -->|2| n10
  n11(["<b>直走（Cruise）</b><br/>seconds = 15<br/>resume = True"]):::task
  n10 --> n11
  n12(["<b>停（Hold）</b>"]):::task
  n7 -->|3| n12
  n13["<b>上浮（上鎖）（Finish）</b>"]:::mission
  n7 -->|4| n13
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
