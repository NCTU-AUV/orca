# 開發過程的特別事項

> M0～M5 是建立模擬時的紀錄（2026-11-10），用的是搬進 orca repo 之前的名稱。對照現在的：
> `adapter/` → `src/orca_bridge/`（程式、mavros 設定）與 `tools/pool_tests/`（測試腳本）；
> `sim/params/orca.parm` → `firmware/ardusub/sitl.parm`；`sim/Dockerfile` → `docker/sim.Dockerfile`；
> `run.sh` → `deploy/up.sh sim`；`compose.yaml` → `deploy/sim/`；compose 的 `sim` 服務 → `simulator`、`adapter` 服務 → `fc_adapter`；
> `logs/adapter/` → `deploy/sim/logs/fc_adapter/`；`PLAN.md` → [archive/sim-plan.md](../archive/sim-plan.md)。


建置這套模擬（M0～M5，見 [archive/sim-plan.md](../archive/sim-plan.md) 的里程碑）時遇到的坑、不直觀的設定。之後要改這套模擬、或發現行為怪怪的時候，先看這裡。排錯用的指令（船的位姿、推船、讀飛控的 `.BIN`）在 [README.md 的「排錯」](README.md#排錯)。

每一項的格式：現象 → 原因 → 處理。檔案裡有對應註解的，也標出位置。

## M0：可行性（容器、GPU、套件）

- **ROS 2 Humble 的官方搭配是 Gazebo Fortress，不是 Harmonic。** Harmonic 從 OSRF 的 apt 套件庫裝進 `ros:humble`（Ubuntu 22.04）可以用；之後要接 ROS 橋接時，`ros-humble-ros-gzharmonic` 在 apt 解析得到。
- **混合顯卡筆電（NVIDIA PRIME on-demand）**：容器要帶 `__NV_PRIME_RENDER_OFFLOAD=1`、`__GLX_VENDOR_LIBRARY_NAME=nvidia` 與 `NVIDIA_DRIVER_CAPABILITIES=all`，`glxinfo -B` 才會顯示 NVIDIA。
- **Wayland 桌面**：容器裡的 Gazebo 視窗走 XWayland（`DISPLAY`），要先 `xhost +SI:localuser:root` 允許容器的 root 連線，`deploy/up.sh sim` 會做。

## M1：Gazebo 世界與船

- **SAUVC-Simulation 是 Fortress（Ignition）時期的寫法**：外掛檔名與命名空間要改成 Harmonic 的 `gz-sim-*-system`、`gz::sim::systems::*`。
- **船靜止時浮在 z = −0.210 m（模型原點），傾斜後約 3 秒回正**：浮力體中心在質心上方 0.118 m，浮心高於重心，所以會自己回正。
- **ArduPilotPlugin 一定要有一顆 IMU**：送給 SITL 的陀螺儀與加速度取自它。IMU 繞 x 轉 180°，讀數才是 ArduPilot 的機體座標 FRD（`models/orca/model.sdf`）；世界檔要載入 `gz-sim-imu-system`，IMU 才會更新。原本的規格寫「不放任何感測器」，已改。

## M2：ArduSub SITL ⇄ Gazebo

- **ArduPilotPlugin 的 `no_time_sync` 預設值會讓飛控不跑 EKF**：預設 `1` 時 SITL 會把 `AHRS_EKF_TYPE` 改成 10（直接用模擬真值），在 `orca.parm` 設參數也蓋不掉。模型裡設 `<no_time_sync>0</no_time_sync>`，飛控才跟實機一樣跑 EKF3。**不要拿掉。**
- **關掉模擬的 GPS（`SIM_GPS1_ENABLE 0`）**：實機沒有 GPS，關掉後 EKF 才跟實機一樣沒有水平位置。副作用見下面 M3 的「看起來像錯誤的訊息」。
- **`GZ_IP=127.0.0.1`**（`compose.yaml`）：讓 Gazebo 的通訊只走本機，不與同網段其他電腦的 Gazebo 互通。
- **ArduPilot 淺層複製（`--depth 1`）後要自己 `git submodule update --init --recursive --depth 1`**：交給 `./waf` 自動補子模組不可靠。
- **ArduPilot 的建置需要 `empy` 3.x**，裝到 4.x 會失敗（`sim/Dockerfile` 固定 3.3.4）。
- **MAVProxy 用 `pip install --no-deps` 裝**：只做 MAVLink 轉送，不需要它的地圖、繪圖功能帶進來的 OpenCV、VTK、matplotlib，image 小很多。
- **推進器方向**：`MOT_n_DIRECTION` 照實機設定（−1, 1, −1, 1, 1, −1, −1, 1）。實機用它補償螺旋槳正反轉與接線，模擬沒有這些差異，所以在外掛的推力倍率乘上相同的正負號抵銷（`models/orca/model.sdf` 的 `<multiplier>`）。這樣 PWM 的意義、測試程式裡的 `VERT_SIGN`、`YAW_SIGN` 都與實機一致。
- **推力曲線用 T200 的實測表，不是直線**：ArduPilotPlugin 的 COMMAND 只能把 PWM 線性換算，但 T200 有死區（約 1472～1528 µs 推力為 0），小推力遠比線性小；實機的 PWM 又大多只偏離中位幾十 µs，直線會高估好幾倍（實機紀錄的分析見 `tools/sysid/analyze.py`）。所以外掛改送「PWM − 1500」（`<multiplier>` ±800、`<offset>` −0.5）到 `.../cmd_pwm`，自寫的 `orca::ThrustCurve`（`sim/plugins/thrust_curve/`，在 `docker/sim.Dockerfile` 的 build stage 編）查 Blue Robotics 公開的推力表（`models/orca/t200_bollard.csv`，`<voltage>` 16 V，正反轉取平均）後送到 Thruster 的 `.../cmd_thrust`。換成曲線後，鎖航向、定深的誤差小時 PWM 落在死區，收斂變慢：`smoke_test` 轉 90° 從約 4 秒變約 10 秒、過衝約 5°（直線時不到 1°）。實機有同樣的死區。
- **馬達對應**經 MANUAL 下 12 個方向（前後、左右、上下、左右轉、pitch、roll 各正負）逐一實測確認，表在 [archive/sim-plan.md](../archive/sim-plan.md#馬達對應)。
- **航向的數值**：船頭朝 Gazebo 的 +x（東）時，飛控報約 77°，不是 90°。沒有 EKF 原點時飛控不做磁偏角補償，報的是磁北航向；差的 13° 是模擬地點的磁偏角。實機一樣沒有原點。
- **MAVLink 測試的陷阱**（直接用 pymavlink 送指令時）：
  - ArduSub 只收 system id = `MAV_GCS_SYSID`（255）送的 `MANUAL_CONTROL`，其他的被默默丟掉。
  - 解鎖後要持續送 `MANUAL_CONTROL`，停超過 `FS_PILOT_TIMEOUT`（3 秒）就自己上鎖。
  - roll、pitch 要用擴充欄位：`manual_control_send(sys, x, y, z, r, 0, 0, 3, s, t)`。
  - 解鎖前要等 EKF 對準：`EKF_STATUS_REPORT.flags` = `0x0a7`，沒有 `0x400`。
  - 量 yaw 要邊轉邊取樣、累加相鄰兩點的角度差。只比頭尾兩點的話，轉超過 180° 會繞回去而誤判方向。
  - **同一個 UDP 埠只能有一個程式收**：mavros（adapter）在跑時，不要讓其他程式綁 14551，封包會被分走（實機也出過這個事故）。

## M3：鎖航向與定深

- **定深完全失效：船被全力推到池底，飛控卻以為深度一直是 0。**
  - 原因：ArduSub 的模擬深度計把 SITL 的「海拔高度」直接當成水深來算水壓，而 SITL 預設的起始位置是一座海拔 584 m 的機場，算出的水壓是負的（log 裡 `BARO.Press` ≈ −5.75×10⁶ Pa）。深度計失效，EKF 估不到下潛，ALT_HOLD 就一直往下推。
  - 處理：`orca.parm` 設 `SIM_OPOS_ALT 0`（起始海拔 = 水面）。上游 [bluerov2_gz](https://github.com/clydemcqueen/bluerov2_gz) 也是用海拔 0 的地點啟動。
  - M2 沒發現，是因為 MANUAL 模式用不到深度計。
- **修好之後飛控深度還在亂跳（約 50 cm），和真實深度對不上。**
  - 原因：模擬深度計的雜訊 `SIM_BARO_RND` 預設 0.2 m，是給空中載具氣壓計用的值。
  - 處理：設成 0.0003（±0.3 mm，實機 Bar02 靜止時的量級），第二顆 `SIM_BAR2_RND` 也一樣。
- **飛控深度比 Gazebo 真實深度多約 2.5%**：SITL 用海水密度 1024 kg/m³ 算水壓，飛控用 9800 Pa/m（淡水）換回深度。0.5 m 時差約 1.2 cm。沒有修正（要改就得動飛控參數 `BARO_SPEC_GRAV`，與實機不同）。
- **「被推偏」不能用 `set_pose` 瞬移來模擬**：瞬移時陀螺儀量不到轉動，只有模擬的磁力計會跳，跟真的被推不一樣，EKF 可能拒絕磁力計的新值。改成對船施加一段時間的力矩，見下面「排錯方法」。
- **推回原航向後停在偏 3～5° 的地方，要十幾秒才慢慢回來。**
  - 這是控制器真正的行為，不是模擬錯誤。打開 PID 記錄看分量：推開的那段時間，yaw 角速度迴路的積分項累積到約 +0.08；船回來之後，比例項（−0.028）剛好被積分項（+0.028）抵銷，有誤差卻幾乎沒出力，只能等積分慢慢消掉（`ATC_RAT_YAW_I` 只有 0.018）。這叫積分飽和（integrator windup）。
  - 結果：推開 75° 時 15 秒回到 ±2°，推開 32° 時 6.5 秒；30 秒後都在 1° 以內。實機岸上放手後的紀錄是 −0.8～+1.4°。
- **看起來像錯誤、其實正常的訊息**：
  - `Compass performance degraded`（解鎖時）：ArduSub 解鎖時發現沒有 EKF 原點，不能查磁偏角表，只是警告。實機同樣沒有 GPS、沒有原點。
  - `GPS 1: detected u-blox`：`SIM_GPS1_ENABLE 0` 在 SITL 的意思是「GPS 還在，但永遠不定位」，所以偵測得到、沒有定位。

## M4：adapter（mavros + auv_adapter.py）

- **adapter 程式、`mavros.yaml`、Dockerfile 都不用改**：實機的 `fcu_url` 本來就是 `udp://127.0.0.1:14551@`，模擬的 mavproxy 往同一個埠送。唯一的差別是部署方式，記在 `adapter/CHANGES.md`。
- **遙測約 4 Hz**（姿態、深度、PWM），adapter 送搖桿 20 Hz，與實機相同。（2026-11-19 起實機、模擬都是 20 Hz，見 [laptop-rpi-relay.md 的「遙測頻率」](../laptop-rpi-relay.md#遙測頻率)）
- **mavros 的 `CMD: Unexpected command 410, result 4`、`GP: No GPS fix`**：沒有 GPS 就沒有 home 位置，可忽略。
- **深度以約 1 cm 為單位跳動**（例如 0.143 ↔ 0.154 m），看起來是飛控回報高度的解析度。實機紀錄裡約 1 cm 的「波動」可能也是同一個原因。
- **結果與實機比較**：每一段都在約 2 秒內到達，轉 90° 約 1.5 秒（被 `ATC_RATE_WPY_MAX` 60°/s 限住，與實機相符）。但模擬的過衝小很多（轉向約 1.4°，實機 9～13°；定深最多 0.8 cm，實機最多 6.2 cm），抵銷浮力的垂直出力約 −13 µs（實機約 −50 µs）。原因是船的物理參數是估計值、模型也沒有推進器的反應延遲。**模擬適合驗證流程與方向，不適合調 PID。**
- **同一時間只能有一支測試程式**：開發時曾有兩支 `water_heading.py` 同時對同一套模擬執行，一支解鎖後另一支判定「飛控是解鎖狀態」而退出、或被中止。測試程式彼此不知道對方存在，會互相切模式、解鎖、上鎖。

## M5：交付

- **從零重建（`docker compose build --no-cache --pull`）可以成功**，在 12 核筆電上約 7.5 分鐘（`ros:humble` 基底已在本機）。build log 裡兩則看起來像錯誤的訊息是正常的：
  - `ln: failed to create symbolic link '/etc/resolv.conf': Device or resource busy`：裝 Gazebo 時順帶裝了 systemd，它的安裝腳本想換掉 `/etc/resolv.conf`，但 build 時那個檔案由 Docker 掛進來，換不掉。不影響安裝。
  - pip 的 `dependency conflicts`（MAVProxy 缺 matplotlib、opencv-python 等）：MAVProxy 刻意用 `--no-deps` 裝，見 M2。
- **Gazebo 視窗啟動時的 `libEGL warning: egl: failed to create dri2 screen`**：Mesa 嘗試用內顯失敗的訊息。視窗實際跑在 NVIDIA 上（`nvidia-smi` 看得到 `gz sim -g`），可忽略。
- **乾淨重跑的結果與 M4 一致**：`water_depth.py` 三段 0.8～1.0 s 到達、過衝 0.4～0.8 cm；`water_heading.py` 四段 1.7～1.9 s 到達、過衝 1.4～1.6°。同樣的設定每次跑的結果幾乎相同，可以拿來做回歸測試（改了程式後確認行為沒變）。
- **確認有沒有測試程式在跑**：`docker compose exec adapter pgrep -af 'python3 /work/water_'`。不要寫成 `bash -c 'pgrep -af water_'`，`pgrep` 會比對到這行指令本身而誤報。

## SAUVC 2027 世界（2026-11-17）

重建世界（[world-2027.md](world-2027.md)）時遇到的。

- **Buoyancy 會對 link 上所有 collision 的體積加總**：船的 `main_body_buoyancy` 同時是浮力體，為了判斷碰撞另外加形狀，浮力就會失真。做法：碰撞外框放在另一個 link（`orca_cam` 的 `bumper_link`，fixed joint 接在 `base_link`），世界檔的 Buoyancy 寫 `<enable>orca::base_link</enable>`，只對 `base_link` 算。**漏了 `<enable>` 船會像氣球一樣彈出水面。** 有寫 `<enable>` 時，沒列到的東西都沒有浮力，所以道具的質量直接用「扣掉浮力後的等效值」，會沉的球（flare 頂端的高爾夫球、放球機構的球）要列進去。
- **gz-transport 的 Python 綁定在有訂閱的行程裡送 service 請求，常常等不到回應**（server 早就回了，用 `gz service` 命令列送同一個請求是好的）。有高頻訂閱（`/world/<名稱>/clock`、影像、`dynamic_pose/info`）時幾乎每次都逾時。看起來是收回應的執行緒卡在等 GIL 的訂閱 callback 上。處理：請求交給沒有任何訂閱的子行程送（`sim/gzreq.py`）。`sim/referee.py` 的 `scene/info` 請求沒改，失敗了每秒重試。
- **orca-sim image 裡的 gz Python 綁定要先 `source /opt/ros/humble/setup.bash`**，不然 service 請求一律失敗、訂閱的 callback 報 `No message class registered`。compose 裡用到 gz Python 的服務都先 source。
- **`set_pose` 只改位置，不會把速度歸零**：瞬移之後船帶著原本的速度繼續滑。測試裡先瞬移、等阻力把速度吃掉，再瞬移一次（`referee_check.py` 的 `teleport`）。static 模型也可以用 `set_pose` 搬（偵測驗證的相機就是 static）。
- **`ApplyLinkWrench` 用 `/world/<名稱>/entity/system/add` 動態載入時，回應常常比 3 秒還晚**，但系統其實已經載入了；重送會載入第二份（力加倍）。所以改成寫在世界檔裡。
- **Harmonic 的 ogre2 沒有 fog**：相機影像的水下效果用 depth camera 做後處理（`sim/underwater.py`）。Gazebo 視窗的水體霧用 particle emitter：
  - `<particle_emitter type="box">` 的 `<size>` 三個數依序對應模型的 **y、z、x**（實測），不是 x、y、z。
  - `<color_start>`／`<color_end>` 沒有作用（啟動時印三行 `ParticleEmitter SetColorRange is currently disabled`），顏色用 material 的 diffuse，透明度用貼圖的 alpha。
  - particle 的 visibility flag 是 `0x00100000`；相機的 `<visibility_mask>` 設 `0x0FEFFFFF` 就看不到它。depth camera 本來就不含 particle。
  - **segmentation camera 碰到 particle 會讓 gz server 當掉**（`Ogre2SegmentationCamera` 的 `ItemIdentityException`），visibility mask 也擋不住。偵測驗證用的世界把水體霧拿掉（相機本來就看不到它，影像一樣）。
- **Gazebo 視窗的相機看不到 visibility flag 高於 0x0FFFFFFF 的 visual**，一般相機感測器預設也看不到（預設 mask 是 0x0FFFFFFF）。
- **貼圖的 UV**：`<plane>` 是影像左 → 右 = +x、影像上方 = +y；`<box>` 的側面是「從外面看過去左 → 右、上方 = +z」。OBJ mesh 沒有 `.mtl` 時 gz 會印 `Missing material`，所以附一個空的。
- **DetachableJoint 的 child model 要寫在 parent 的 `<include>` 前面**，不然啟動時找不到（`Child Model ... could not be found`），球不會被固定。
- **OpenCV 的版本**：orca-sim 的 numpy 是 apt 的 1.21；opencv-python-headless 4.7 之後的 `cv2.typing` 需要 numpy ≥ 1.22，import 會失敗，所以鎖在 4.6.0.66（`--no-deps`）。
- **自訂的 SDF 元素**：`<orca:referee>`（`xmlns:orca` 宣告在 `<sdf>` 上）Gazebo 不認得、會略過，`sim/referee.py` 自己讀世界檔取設定。

## CAD 船體、推力死區（2026-11-20）

- **過門的平移對準（CenterGate）推不動船（`a25b087` 起有最小推力 `sway_min`，模擬裡已解決，實機還沒確認；以下是修之前的紀錄）**：`gate_pass` 的 CenterGate 送 `sway = sway_gain × offset_x`（`sway_gain` 0.8）。資格賽出發時船偏離門中線約 20 cm，`offset_x` 約 0.04，所以 sway 只有約 0.03。ArduSub 換成水平推進器的 PWM 是 sway × 400 µs，rosbag 的 `/mavros/rc/out` 實測通道 1～4 只偏離 1500 約 12 µs，落在 T200 的死區裡（16 V 時偏離 < 約 28 µs 推力為 0）。四顆水平推進器推力都是 0，船完全不動。鎖航向的修正也卡在死區，航向會慢慢漂，偏離量偶爾因為航向漂掉而變小。結果 CenterGate 大多 40 秒逾時照樣往前（`give_up_s`），ApproachGate 前進時的 sway 修正（約 ±0.025）也沒有作用，過門靠的是盲走。
  - sway 與四顆水平推進器合起來的橫向推力（16 V）：

    | sway | PWM 偏離 | 橫向推力 |
    |---|---|---|
    | 0.03（現在） | 12 µs | 0 N |
    | 0.075 以下 | ≤ 30 µs | 0～0.5 N |
    | 0.1 | 40 µs | 約 2 N |
    | 0.15 | 60 µs | 約 5.5 N |
  - 從 `af4e613`（推力改用 T200 推力表）開始就這樣，跟船體形狀無關：ArduSub 算 PWM 時不知道推進器裝在哪。之前推力是直線換算，sway 0.03 也有一點推力，對準約 3 秒。
  - **實機很可能一樣**：實機的 T200／ESC 有同樣的死區，出發時的 sway 也只有 0.03 左右。
  - 可能的修法：CenterGate、ApproachGate 需要修正時給 sway 一個下限（例如 0.1，約 2 N），或提高 `sway_gain`（但偏離接近門檻時 sway 還是會掉進死區）。會改到實機的過門行為，要下水確認。
  - 怎麼查：rosbag 的 `/mavros/rc/out` 是飛控送給推進器的 PWM，通道 1～4 減 1500 都在 ±28 µs 以內就是卡在死區。
- **比較改版前後的模擬結果時，推力模型要一樣**：拿推力表之前（直線換算）跑的紀錄當基準，會把死區造成的差異誤當成這次修改造成的。用 `git log` 對紀錄的時間（`logs/mission/` 檔名就是時間）。
- **船體改成 CAD 之後**：外觀與推進器位置由 `tools/cad/sldasm_mesh.py` 從 SolidWorks 組合件產生（`.SLDASM` 裡存有顯示用的網格與各零件的變換，不需要 SolidWorks）。船變短（含推進器長 0.50 m、寬 0.48 m），`sim/referee.py` 的 `FOOTPRINT`、`HALF_LENGTH` 與資格賽的出發位置（船尾貼牆，`sauvc_qual.sdf` 的 arena）要跟著改。質心、浮心、質量、慣量 CAD 裡沒有（沒有電子艙內容物），還是舊的估計值。

## 資格賽出發時船被甩飛（2026-12-25）

- **船靜止貼著池壁（`sauvc_qual.sdf` 的出發位置），幾秒到二十幾秒後在 1 ms 內從約 0.01 m/s 變成每秒幾十公尺以上**，接著 ODE 在 `collision_space.cpp` assert，或 ArduSub SITL 因為位置不合法當掉。看起來像碰撞解算的問題，其實不是。
  - 原因：gz-math 7.6 起 `Box::VolumeBelow`、`CenterOfVolumeBelow` 改用解析公式（[gz-math #724](https://github.com/gazebosim/gz-math/pull/724)），水面跟盒子的面**幾乎平行但不是完全平行**時，相減會把有效位數全部抵銷。用我們的浮力盒（0.6 × 0.2 × 0.2 m）直接呼叫 7.7.0，pitch 固定 1.3e-3 rad：

    | roll [rad] | 算出來的浮心橫向偏移 |
    |---|---|
    | 0 | 0（走另一條公式，正確） |
    | 1e-10 | 約 100 km |
    | 1e-8 | 約 10 m |
    | 1e-7 | 約 0.1 m |
    | 1e-6 以上 | 約 1 mm 以下（正確） |

    體積也會錯。Buoyancy 拿這個浮心算力矩，發散那一步給了船 10⁵～10⁷ N·m。貼著牆時接觸力把 roll 壓在 1e-10 左右，盒頂又剛好在水面附近上下，浮力盒頂面一穿出水面就中。離牆遠時 roll 通常剛好是 0，比較不會發生，但決賽世界跑 `referee_check.py` 推船時也當過。
  - 三個世界都受影響，不只資格賽：每次啟動後不到 0.1 秒內角度極小（1e-30 rad），浮力一度只算出約 22 N（應該約 219 N），船先以約 0.5 m/s 往下掉到 0.3 m 以下再浮回來。資格賽的裁判會把這段判成「下潛後上浮」，還沒出發就結束計分。改完後啟動時最高 0.06～0.07 m/s，不會掉下去。
  - 處理：`models/orca/model.sdf` 的 `main_body_buoyancy` 從盒子改成**直立圓柱**（半徑 0.1953125、高 0.200263 m）。體積、中心、高度、水平截面積都跟原本的盒子一樣，靜置深度不變（−0.210 m）；圓柱的公式沒有這個問題。在水面傾斜時的回正力矩會有一點不同（圓柱前後、左右一樣），完全沒入水中時相同。
  - **圓柱的半徑不要隨便改**：arm64 上（Mac 的 Docker）gz-math 算 `sqrt(r*r − p*p)` 時會用 FMA，p = r 時可能得到極小的負數，浮力變成 NaN，一啟動就當掉。隨機挑 400 個半徑有 206 個會中（例如 0.195441），x86_64 上沒有。0.1953125 = 25/128，平方在 double 裡沒有捨入誤差，不會中。
  - 順帶改善：浮力盒長 0.6 m，比 CAD 船體（0.5 m）長，出發時插進牆裡 5 cm，會被慢慢推開，最後停在離牆約 5 cm 的地方，這時重新計分會被裁判判成「出發沒碰牆」。圓柱比船體短，改由 CAD 外框碰牆，靜置 60 秒後離牆 2.5 cm，還在裁判的 3 cm 門檻內。
  - 驗證（不接 ArduSub、不開相機，出發位置每次差 0.2 mm，出現 > 3 m/s 算發散）：

    | | 改之前 | 改之後 |
    |---|---|---|
    | arm64，20 個起點各 60 秒 | 7 次發散 | 0 次 |
    | x86_64，10 個起點各 20 秒 | 6 次發散 | 0 次 |

    另外把盒子原封不動、只傾斜 0.001 rad 也是 20 次都沒發散：碰撞形狀完全沒變，所以確定是浮心的數值問題，不是碰撞。
  - 裁判規則（`referee_check.py`，不接 ArduSub，等待改看模擬時間）：資格賽 12／13、決賽 33／35，「出發時碰牆」與「出發時沒碰牆：失敗」都通過。原本的盒子（只傾斜、不發散的版本）資格賽只有 10／13：盒子前後各比 CAD 外框突出 5 cm，正面撞門柱時先碰到的是盒子，裁判收不到事件。
  - **換成 CAD 船體就有的漏判，跟這次無關（同一天修好，見下一節）**：浮力體的頂面比 CAD 外框高約 7 cm，船在水面碰到浮著的桿子（資格賽門的浮桿、起始區的浮框、Surfacing Square 的框）時，擋住的是浮力體，裁判收不到事件。上面沒過的 1 項與 2 項就是這三個。
    導航門的橫桿（水面下 0.52 m）也一樣：船的原點在 z 約 −0.75～−0.78 m（定深約 0.54～0.57）時，橫桿剛好對到高出外框的那一段，船被擋住但裁判不扣分。換成圓柱後漏判的範圍變小：固定深度從正面推去撞橫桿，15 個高度（每 3 cm 一個）裡，盒子漏判 8 個（z = −0.57～−0.78），圓柱漏判 2 個；從側面撞兩者相同，都漏 2 個。定深 0.3 m（z = −0.51）撞橫桿，兩者都判得到。
  - 上游已修（[gz-math #847](https://github.com/gazebosim/gz-math/pull/847)，2026-09-15 進 `gz-math7`），但到 2026-12-25 OSRF 的 apt 還是 gz-math 7.7.0、gz-sim 8.16.0。公式寫在標頭檔、編進 gz-sim 的 `buoyancy-system.so`，所以要等 **gz-sim** 也用新的 gz-math 重編發佈才有效，只升 gz-math 沒有用。
  - 之後加會浮在水面、要算浮力的東西時，collision 不要用 `<box>`。

## 撞到細的橫桿，裁判沒收到（2026-12-25）

- **船撞到水平的細桿被擋住，但 `/sim/referee/events` 沒有接觸事件，也不扣分**：資格賽門的浮桿、起始區與 Surfacing Square 的浮框、導航門的橫桿都會。
  - 原因：擋住船的形狀有兩組，`orca_cam` 的 `bumper_link`（CAD 外框，頂面在船的原點上方 0.142 m）和 `orca` 的 `main_body_buoyancy`（浮力體，頂面 0.215 m），原本只有 `bumper_link` 有 contact sensor。桿子只碰到高出來的那約 7 cm 時，沒有東西回報。浮在水面（原點 −0.21 m）時外框頂在 −0.068 m，浮桿、浮框的底最低 −0.025 m，所以只碰得到浮力體。
  - 處理：`models/orca/model.sdf` 的 `main_body_buoyancy` 也掛一顆 contact sensor（`buoyancy_contact`），發到同一個 `/orca/contacts`。`sim/referee.py` 的判斷不用改：接觸是照「碰到哪個道具」記的，外框與浮力體同時碰到同一個道具只算一次；事件的 `vehicle_part` 是 `main_body_buoyancy`。只加感測器，碰撞形狀、浮力都沒動。
  - **contact sensor 只能列同一個 link 的 collision**，所以這顆要寫在 `base_link`，不能併進 `bumper_link` 那一顆。兩顆發同一個 topic 沒有問題。
  - 沒採用「讓浮力體不參與碰撞」：浮在水面的船會直接從浮框、浮桿底下滑過去，連「沒下潛就出不了起始區」都擋不住。
  - **代價**：浮力體高出外框的部分是估計的形狀，不是 CAD。原點在 z 約 −0.68～−0.78 m 從導航門的橫桿底下過時，照 CAD 外框還有 0～10 cm 的空隙，模擬裡會被擋住或擦到、扣 2 分。裁判跟模擬的物理一致，但可能比實機嚴。原點在 −0.80 m 以下（定深約 0.6 m 以上）實測正面、側面都碰不到。實機量到上半部的外形之後再改。
  - 驗證：
    - 固定深度以 25 N 推去撞導航門的橫桿，正面、側面各 15 個高度（每 3 cm 一個）：裁判漏掉的從 4 個變成 0 個。
    - `referee_check.py` 加了橫桿的檢查（z = −0.71 m、15 N，正面與側面，這個高度只碰得到浮力體）。完整的模擬（含 ArduSub）：資格賽 13／13、決賽 39／39；決賽的隨機佈局 SEED=7（不接 ArduSub、不開相機）39／39。拿掉感測器時決賽 34／39：起始區的浮框、Surfacing Square 的框、橫桿的兩次扣分，以及因此不對的總分。
- **`referee_check.py` 推船、等事件改用模擬時間算**：原本用牆上時間，Mac 的 Docker 上 real_time_factor 常掉到約 0.33，「推 4 秒」只推了 1.3 秒，船可能還沒撞到就檢查，誤報失敗。模擬時間取自 `/world/<名稱>/dynamic_pose/info` 的時間戳記；牆上時間 20 秒都沒前進就當成模擬停了，直接報錯。

## 船的模型加上底座、DVL、車頂零件（2026-12-28）

- **照 ORCA AUV 5.0 的「防傾斜零件」（2026-12-27 版）更新外觀、推進器位置、碰撞外框**：底座（側桿和柱子下端齊平、沒有前後下橫桿、沒有腳墊）、Nortek DVL1000、車角 4 個、厚樑 2 支、把手 2 個。整台長 0.564、寬 0.510、高 0.485 m；最低點從原點下方 0.142 m 變成 0.291 m（柱子下端），離池底近了 15 cm。
- **側板連同推進器往左右各移 13.5 mm**：組合件裡的側板會撞到底座的柱子，新零件是照移開之後的位置做的（`sldasm_mesh.py --side-out`）。船頭改成組合件的 -Z，跟新零件一致；外殼前後對稱，只有壓克力艙和固定環差幾 mm。
- **質量、慣量、浮力、阻力都沒有改**：靜止深度（−0.21 m）、上浮速度跟改之前一樣。車頂零件是為了減少移動時的傾斜，但這個模型不算「水推在車頂、車底的力不一樣」，而且浮心比質心高 11.5 cm（水流模擬假設約 2 cm），本來就幾乎不會歪，**所以模擬裡看不出車頂零件的效果**。要看得出來，得先量實車的重量、重心。
- **球從正中央移到底座前下橫桿的前緣**（原點往前 0.165 m、往下 0.15 m）：原本的位置現在是 DVL。電磁鐵、底部相機在實機上的位置都還沒量，兩個都是暫定。球的重量在前面，帶著球時船頭低約 0.4°。
- **底部相機看得到 DVL 和底座**：DVL 在相機後面 4 cm、往下多 16 cm，擋住畫面下半部的中間，兩側是柱子和側桿。相機位置沒有動。
  - 2026-12-31 改掉：實機的底部相機不會被船擋到，所以兩顆底部相機的近裁面從 0.05 改成 0.2 m（船身最低處在鏡頭下方 0.164 m），畫面裡不再有船身。算圖比對過：彩色、深度、加了水下效果的畫面都沒有船身，船的影子還在。試過用 `visibility_mask` 排除船身，彩色相機有效，但深度相機不理它，水下效果會留下船身的形狀。2026-12-28～31 之間錄的底部畫面有船身，不要拿來跟之後的比。
- 跟著改的：`sim/referee.py` 的 `HALF_LENGTH`、`HALF_WIDTH`，`sauvc_qual.sdf` 的出發位置（船尾的車角貼牆），`referee_check.py` 裡靠近池底的高度（原本的高度會讓柱子插進池底）。

## 船的動力參數（2026-12-28）

- **現象**：同樣的馬達 PWM，模擬的船前進、轉向都比實機快一倍（前進 0.65 對 0.30 m/s，轉向 75 對 37 度／秒），放開之後的減速也對不上。
- **原因**：附加質量、阻力是 SAUVC-Simulation 的估計值，太小。之前沒有水平速度的真值，量不出來；2026-12-12 下水有 Nortek DVL1000 的速度（8 Hz，98% 有效，延遲 143 ms），才能擬合。
- **做法**：每個軸當成一維，`M du/dt = F - d1 u - d2 |u| u`。`F` 是實機的 PWM 查 T200 推力表（16 V，跟模擬同一張），從起點開始積分，跟 DVL（轉向用陀螺儀）比，找誤差最小的 `M`、`d1`、`d2`。

| 軸 | 等效質量（剛體＋附加） | 線性阻力 | 二次阻力 | 可信度、資料 |
|---|---|---|---|---|
| 前後 | 24 → 88 kg | 30 → 58 | 1 → 41 | 高：4 次 `qual_video`，輪流留一次驗證，誤差 0.033～0.040 m/s（改之前 0.120）；另一個場次的水面遙控也對得上 |
| 左右 | 24 → 95 kg | 30 → 19 | 1 → 221 | 低：只在水面推過兩次 |
| 上下 | 24 → 61 kg | 30 → 60 | 1 → 0 | 低：8 次上鎖後浮上來的那一段，速度只到 0.18 m/s。定深時的資料分不出質量 |
| yaw | 0.8 → 2.45 kg·m² | 1 → 2.55 | 1 → 2.95 | 中：8 次轉 180° 和停住，前後 4 次互相驗證，誤差 4～6 度／秒（改之前約 18） |
| 淨浮力 | 5.7 → 12 N | | | 中：定深時的垂直推力 |
| roll、pitch | 沒改 | 沒改 | 沒改 | 沒有水下的資料 |

- **驗證**：把實機的 PWM 直接送進 Gazebo（拿掉 ArduPilotPlugin，不經過飛控，控制器才不會把誤差補掉），跟實機量到的速度比：

| 重播的動作 | 改之前的誤差（RMS） | 改之後 |
|---|---|---|
| 前進 10 秒、放開 | 0.325 m/s | 0.067 m/s |
| 前進 5 秒、放開 | 0.238 m/s | 0.040 m/s |
| 左移 | 0.197 m/s | 0.020 m/s |
| 右轉 180°、停住（兩次） | 27.6、21.2 度／秒 | 2.1、3.9 度／秒 |
| 上鎖浮上來 | 0.014 m/s | 0.008 m/s |

  重播用的就是擬合的那批紀錄，所以這張表證明的是「Gazebo 算出來跟擬合時的式子一樣」，不是新的驗證；獨立的驗證是上一張表的留一次。
- **只有比例可信**：推力、質量、阻力同乘一個倍數，運動完全一樣。船沒秤重、飛控讀不到電池電壓（一直是 3.26 V），所以不知道 88 kg 是真的，還是實際推力比 16 V 的表小（用 12 V 的表會擬合出 57 kg）。`model.sdf` 的 `voltage` 跟這些數字是一組的，不要單獨改。
- **附加質量寫在 `<fluid_added_mass>`，不寫在 Hydrodynamics 外掛的 `xDotU`**：外掛用上一步的加速度算力，附加質量比剛體大就容易發散；`fluid_added_mass` 由 DART 跟剛體慣量一起解。需要 SDF 1.11，兩邊都寫會算兩次。
- **實機輸出 1～4 是垂直推進器**（`SERVO1`～`4` = 馬達 7、8、5、6，`SERVO5`～`8` = 馬達 3、4、1、2），模擬的輸出 n 就是馬達 n。拿實機的 `/mavros/rc/out` 比對時要先換。`tools/sysid/analyze.py` 照模擬的順序讀，不能直接用在這台船的紀錄。
- **照時間走的任務要加長**：船變慢之後，照舊速度訂的秒數不夠，實機也一樣會不夠。同一台電腦各跑一次：`gate_pass` 盲走 7 秒停在門下（x = 9.59 m，門在約 9.6 m），`pass_s` 16、`return_s` 22 去、回都過門；`flare_hit` 衝 8 秒只撞到 1／3 支（改之前 3／3），`ram_s` 16、`back_s` 6 恢復 3／3，全程 374 秒（改之前 217 秒）。樹的預設值已經改成這些（`gate_pass_yaw` 也一樣）。
- **上一條之後任務改過**（2026-12-30 合併）：`gate_pass_yaw` 沒有回程了，只剩 `pass_s` 16；`flare_hit` 改成接近到看不見才盲衝、不後退，`ram_s` 7（約 1.9 m，跟改之前走的距離一樣）；`flare_single` 的 `ram_s` 3 → 6、`gate_pass_yaw` 的 `find_advance_s` 5 → 8 也照船速加長。這些只在平面模型的測試裡跑過，還沒在 Gazebo 和實機跑。
- **`flare_hit` 的撞法又改了**（2026-12-30）：改成跟 `flare_single` 一樣的 `ChaseFlare`，不再盲衝，`ram_s` 6。固定佈局和 seed 1～8 跑過 10 趟，追到柱子前面的 25 次全部撞到。還沒處理的：
  - **還很遠就跟丟也記成撞過**（seed 3、5、8，共 3 次）：之後不會補撞那一支。這 3 次的框都沒碰過畫面下緣，撞到的 25 次都碰過（至少 111 幀），可以拿來分辨。
  - **把橘色 flare 認成黃的、往它開過去**（seed 3、5，在約 12 m 外認錯）：中途跟丟才沒撞到。用框的上下緣算高度是約 1.6 m（黃的 0.8 m），但現在只看 label，不量高度。
  - **推算位置偏出 `arena_bounds` 時，`legs` 全部跳過**，只在原地掃（seed 5、seed 7 的第一趟）：模擬跑得比實際時間慢時，推算的距離會偏長。
- **`drop_ball` 球有進藍桶、但拿不到分**（三次都這樣，改之前是 30 分）：船比較重，放球時還以約 2.4 cm/s 橫移，球帶著這個速度落進桶裡。模擬的球沒有水的阻力和滾動阻力，會滾約 14 秒、碰到桶壁才停，那時船已經上浮、計分結束。`drop_ball` 還沒處理；`drop_ball_color` 會等船停住才放（見下一條）。
- **`drop_ball_color`**（2026-12-31，固定佈局、`--start drum`，每種情況各跑一趟，都是 30 分）：
  | 情況 | 加的參數 | 過程 | 放球時 |
  |---|---|---|---|
  | 正常 | 無 | 前視跟到桶子從畫面下緣出去，鎖航向直走約 13 秒看到藍色 | 偏約 1 cm、0.4 cm/s |
  | 前視把紅桶認成藍桶 | `front_labels=[red_drum]` | 開到紅桶那邊沒有藍色，轉回來沿綠墊掃到藍桶 | 偏約 5 cm、0.2 cm/s |
  | 前視看不到桶子 | `front_labels=[none]` | 靠綠墊帶路，到綠墊上掃到藍桶 | 偏約 4 cm、0.2 cm/s |
  - **放球時的速度很重要**：速度門檻原本是 1.5 cm/s，1.1 cm/s 就放的那趟球一直滾到上浮後才停，沒有分。裁判要球速低於約 0.67 cm/s 才算停住，所以改成 0.5 cm/s（`still`）；另一項「比例夠了 5 秒」照舊 1.5 cm/s，因為再等 5 秒船也慢下來了。
  - **電腦太忙時，盲走會變久**：同時跑別的程式時，正常情況的直走從 13 秒變成 22 秒，快到上限（`blind_s` 25）。跑這個任務時不要同時跑別的。
  - 還沒跑：隨機佈局（`--seed`）、側向水流（只在平面模型測過 ±4 cm/s）。
- **有側向水流時 `CenterOver` 對不準**（還沒處理）：船變慢之後抵不掉水流，誤差停在約 5 cm，剛好超過門檻 4.8 cm，60 秒逾時。`test_drop_flow.py` 的 `test_far_detection_dropout_still_reaches_drum[1.5]` 標成已知失敗，修好之後把標記拿掉。原本「跟丟 drum 之後走不回去」的測試，現在的 `drop_ball` 會過。
- **還缺**：`tools/pool_tests/water_sysid.py`（水下側移、垂直、放手回正）、秤重、電池電壓。前進時船身俯仰、被往下帶（實機定深的推力少了約 7 N），模擬沒有這個效果。
