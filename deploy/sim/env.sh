# 環境：模擬（Gazebo＋ArduSub SITL，見 compose.yaml），在 Ubuntu 上。由 lib/target.sh 載入。
# Mac 的 mac/env.sh 也載入這支，再換掉 need_compose、prepare_sim、open_keyboard 那幾個不一樣的。目前目錄都是 deploy/sim。
#
# 環境變數：
#   WORLD=<檔名>            sim/worlds/ 底下的世界檔，指令的 --world 會設。沒指定：資格賽（有 SEED、START 的話是決賽）
#   SEED=<數字>|random      決賽主場地的隨機佈局（--seed）
#   START=drop|drum|before_drop|flare|flare_avoid   出發位置（--start）
#   GUI=0                   不開 Gazebo 視窗（--no-gui）
#   RECORD=0                mission.sh 不錄 rosbag（--no-record）；RECORD_TAIL=15 浮上水面後多錄幾秒（預設 8）
#   UNDERWATER=0            關掉水下效果（乾淨明亮的畫面）；UNDERWATER_STRENGTH=0.5 調強度
#
# 跟舊機體（laptop/env.sh）都綁這台的 UDP 14551，不能同時跑。
PROJECT=$SIM_PROJECT
GUI=${GUI:-1}

# ---------- 場地 ----------

# random_layout <世界檔>：SEED 沒設就原樣印出（固定佈局）；設了的話用 tools/sim/layout.py 照 SAUVC 2027 規則抽一個佈局，
# 產生 sim/worlds/generated/<世界>_seed<N>.sdf，印出它（相對 sim/worlds 的路徑）。只有決賽主場地有，其他世界會報錯。
# 佈局的說明印在標準錯誤；真值在旁邊的 .layout.json，裁判會把它寫進 logs/referee/ 的紀錄
random_layout() {
  if [[ -z ${SEED:-} ]]; then echo "$1"; else python3 "$ROOT/tools/sim/layout.py" "$1" --seed "$SEED"; fi
}

# start_point <世界檔>：START 沒設就原樣印出；設了的話用 tools/sim/start_at.py 換出發位置（例如 drop：投完球的位置，
# 藍 drum 正上方），產生 sim/worlds/generated/<世界>_drop.sdf，印出它。要在 random_layout 之後
start_point() {
  if [[ -z ${START:-} ]]; then echo "$1"; else python3 "$ROOT/tools/sim/start_at.py" "$1" --at "$START"; fi
}

# 決定 WORLD
pick_world() {
  if [[ -z ${WORLD:-} ]]; then
    if [[ -n ${SEED:-}${START:-} ]]; then WORLD=sauvc_final.sdf; else WORLD=sauvc_qual.sdf; fi
  fi
  WORLD=$(random_layout "$WORLD")
  WORLD=$(start_point "$WORLD")
  export WORLD
}

# 世界檔裡有相機（model://orca_cam）才起相機和偵測
has_camera() { grep -q 'model://orca_cam' "$ROOT/sim/worlds/$WORLD"; }

# ---------- 準備這台電腦 ----------

# need_compose：用 docker compose 之前。Mac 要先查容器和 macOS 的位址，這裡不用
need_compose() { :; }

# prepare_sim：起容器之前
prepare_sim() {
  export GUI
  if [[ $GUI == 1 ]]; then
    need_display
    xhost +SI:localuser:root > /dev/null
  fi
  # compose 的 gpus: all 靠 NVIDIA Container Toolkit：註冊成 Docker 的 nvidia runtime，或只裝了它的 hook 都可以
  if ! docker info --format '{{json .Runtimes}}' | grep '"nvidia"' > /dev/null && ! command -v nvidia-container-runtime-hook > /dev/null; then
    die '找不到 Docker 的 nvidia runtime。請安裝 NVIDIA Container Toolkit 並設定 Docker：
  https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html
  sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker'
  fi
}

need_weights() {
  if [[ ! -f $ROOT/ml/rfdetr/weights/checkpoint_best_total.pth ]]; then "$ROOT/ml/rfdetr/fetch_weights.sh"; fi
}

# 這個任務要不要底部相機的桶子模型（樹的 WaitReady 有 bucket: true）
needs_bucket() { grep -q '^ *bucket: true' "$ROOT/src/orca_mission/trees/$1.yaml" 2> /dev/null; }
start_bucket() {
  "$ROOT/ml/bottom_bucket/fetch_weights.sh"
  docker compose --profile vision --profile bucket up -d bucket_detector
}

no_old_vehicle() {
  if [[ -n $(container "$REAL_PROJECT" fc_adapter) ]]; then die '舊機體的服務還開著，跟模擬搶同一個埠。先 ./down.sh old'; fi
}

# ---------- 開模擬 ----------

# start_sim：起整個模擬，不等就緒
start_sim() {
  local profiles=("$@")
  prepare_sim
  source "$ROOT/docker/build-hash.sh"         # 映像的指紋，跟舊機體共用映像，那邊靠它判斷要不要重 build
  if has_camera; then
    profiles+=(--profile vision)
    need_weights
  fi
  docker compose ${profiles[@]+"${profiles[@]}"} up --build -d
}

# 不用 grep -q：它找到就結束，docker 後面的輸出寫不出去而失敗，pipefail 會把這行當成沒找到
ekf_ready() {
  docker logs "$(container "$PROJECT" simulator)" 2>&1 | grep 'MAG0 initial yaw alignment complete' > /dev/null
}
wait_sim() {
  wait_for '飛控 EKF 對準' 120 '跑 ./down.sh sim 全部關掉再試一次' ekf_ready
  wait_for '飛控連線' 90 '跑 ./down.sh sim 全部關掉再試一次' fcu_connected
}

# sim_setting <名稱>：開著的模擬是用什麼設定開的
sim_setting() {
  docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$(container "$PROJECT" simulator)" | sed -n "s/^$1=//p"
}

GUI_SETTING=GUI        # simulator 容器的哪個環境變數表示有開視窗
show_gazebo() { echo '（Gazebo 視窗關掉了的話，要 ./down.sh sim 再開一次）'; }

# reuse_sim：沿用已經開著的模擬。沒開、指定了場地，或上次沒開視窗這次要：回傳 1
reuse_sim() {
  [[ -n $(container "$PROJECT" simulator) ]] || return 1
  (( ! SIM_CHANGED )) || return 1
  if [[ $GUI == 1 ]]; then
    if [[ $(sim_setting $GUI_SETTING) == 1 ]]; then show_gazebo
    elif ! busy "$PROJECT" > /dev/null; then      # 有程式在控制船就不動它
      echo '原本沒開 Gazebo 視窗，用同一個場地重開'
      WORLD=$(sim_setting WORLD)
      return 1
    fi
  fi
  echo '沿用已經開著的模擬'
}

env_up() {
  local what
  need_docker
  no_old_vehicle
  if ! reuse_sim; then
    if what=$(busy "$PROJECT"); then die "${what}還在跑，換場地會讓模擬重來。先 ./stop.sh sim"; fi
    pick_world
    echo "開模擬（${WORLD}）。第一次要下載、build，會比較久"
    start_sim
  fi
  wait_sim
  if [[ -z ${QUIET:-} ]]; then
    echo '模擬開好了。接著：./teleop.sh sim 或 ./mission.sh sim <任務>（跑任務時船會回到出發位置）'
  fi
}

# ---------- 鍵盤操控 ----------

open_keyboard() {
  xhost +SI:localuser:root > /dev/null
  docker compose run --rm gui_tools python3 /orca/tools/teleop/keyboard.py "$@"
}

env_teleop() {
  local what status=0
  if [[ $MACHINE == ubuntu ]]; then need_display; fi
  need_docker
  if what=$(busy "$PROJECT"); then die "${what}還在跑，同一時間只能有一個程式控制船。先 ./stop.sh sim"; fi
  QUIET=1
  env_up
  # 兩個一起發 /auv_control 會互搶，其中一個當掉時，看門狗也因為另一個還在發而不會上鎖。等模擬開好的這段時間可能有人開了
  if what=$(busy "$PROJECT"); then die "${what}剛剛開了，同一時間只能有一個程式控制船。先 ./stop.sh sim"; fi
  open_keyboard --max-depth 1.2 "$@" || status=$?
  echo '模擬還開著：再跑一次 ./teleop.sh sim 會直接接上，全部關掉用 ./down.sh sim'
  exit "$status"
}

# ---------- 任務 ----------

# env_mission <任務> [-p 名稱=值]...
# - 每次執行都會重開 simulator，船從水面、出發位置開始；其他服務沿用已經在跑的。
# - 不列檢查清單（--no-checklist）。任何時候 Ctrl-C：上鎖，船浮上來。
# - 紀錄：logs/mission/<任務>_<時間>.csv，rosbag（MCAP，影像只有畫好框的 JPEG）在同名的 logs/bag/<任務>_<時間>/，
#   從任務開始錄到結束、船浮上水面（mission 上鎖後最多等 30 秒，Ctrl-C 也一樣），再多錄 RECORD_TAIL 秒。
#   裁判（sim_referee）的事件與分數在 logs/referee/<任務>_<時間>.jsonl，跑完會印出來。
env_mission() {
  local tree=$1 what vision=0 start_json origin extra=()
  shift
  need_docker
  if what=$(busy "$PROJECT"); then die "${what}還在跑，先 ./stop.sh sim"; fi
  no_old_vehicle
  if [[ $MACHINE != ubuntu ]] && needs_bucket "$tree"; then die "$tree 要底部相機的桶子模型，還不能在 Mac 的模擬裡跑"; fi
  pick_world
  echo "任務 ${tree}，場地 ${WORLD}"
  prepare_sim
  source "$ROOT/docker/build-hash.sh"
  RUN=$(basename "$tree" .yaml)_$(date +%Y%m%d_%H%M%S)    # CSV、rosbag、裁判紀錄的名稱
  if has_camera; then
    vision=1
    need_weights
  fi

  # mission 的 image 疊在 orca-base 上，要先 build orca-base（recorder 也用 orca-base）。
  # simulator（orca-sim）也 build：Dockerfile 改過才會真的重 build，平常幾秒
  docker compose build simulator fc_adapter
  docker compose --profile mission build mission
  if (( vision )); then
    # sim_cameras 的水下效果跟 UNDERWATER 走，設定變了 compose 會自己重建它
    docker compose --profile vision up -d fc_adapter sim_cameras object_detector mat_detector stable_boxes
    if needs_bucket "$tree"; then start_bucket; fi
  else
    docker compose up -d fc_adapter
  fi
  # 裁判跟 simulator 一起重開：每次從 0 分開始，紀錄檔跟這次的 CSV、rosbag 同名。
  # sim_dropper 也重開：球放掉就吸不回去，它記的「吸著／放開」要跟新的模擬一致
  RUN_NAME=$RUN docker compose up -d --force-recreate simulator sim_referee sim_dropper
  wait_sim
  # 相機、偵測的就緒由行為樹的 WaitReady 再確認一次
  if (( vision )); then wait_for '偵測' 300 '模型載入失敗？看 docker compose logs object_detector' has_topic /detections; fi

  if [[ ${RECORD:-1} == 1 ]]; then
    trap stop_recorder EXIT
    BAG_NAME=$RUN docker compose --profile record up -d --force-recreate recorder
    wait_for '開始錄 rosbag' 30 '看 docker compose logs recorder' recording
  fi
  # 任務結束（含失敗、Ctrl-C）後
  trap 'referee_summary; if [[ ${RECORD:-1} == 1 ]]; then stop_recorder; fi' EXIT

  # START 換了出發位置：樹有 arena_origin 變數（推算位置用的出發點）就自動帶上這次的位置
  start_json=$ROOT/sim/worlds/${WORLD%.sdf}.start.json
  if [[ -n ${START:-} && -f $start_json ]] && grep -q '^  arena_origin:' "$ROOT/src/orca_mission/trees/$tree.yaml" 2> /dev/null; then
    origin=$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print("[%g, %g]" % (d["x"], d["y"]))' "$start_json")
    extra=(-p "arena_origin=$origin")
    echo "出發位置 ${START}：${extra[1]}"
  fi
  docker compose --profile mission run --rm mission mission "$tree" --no-checklist --run-name "$RUN" \
    ${extra[@]+"${extra[@]}"} "$@"
}

recording() { docker compose --profile record logs recorder 2> /dev/null | grep 'Subscribed to topic' > /dev/null; }

stop_recorder() {
  # mission 判定浮上水面（深度 ≤ 0.05 m 持續 1 秒）就結束，船還在水面晃；多錄 RECORD_TAIL 秒，錄到船停穩
  echo "上浮後多錄 ${RECORD_TAIL:-8} 秒 rosbag"
  sleep "${RECORD_TAIL:-8}"
  docker compose --profile record stop recorder > /dev/null 2>&1 || true     # SIGINT：把 .mcap 收尾（< 1 秒）
  echo "rosbag 在 $PWD/logs/bag/$RUN/（用 Foxglove 開裡面的 .mcap）"
}

# 印出裁判這次記到的事件（接觸的開始／結束太多，不印；完整的在紀錄檔裡）
referee_summary() {
  local log=logs/referee/$RUN.jsonl
  [[ -s $log ]] || return 0
  # 裁判要船在水面停 1 秒才記 surfaced（這次的結束），最多再等 10 秒。空池沒有計分規則，不用等
  if ! grep -q '"mode": "none"' "$log"; then
    for _ in $(seq 20); do grep -q '"event": "run_ended"' "$log" && break; sleep 0.5; done
  fi
  echo "---- 裁判（${log}）"
  grep -vE '"event": "contact_(begin|end)"' "$log" || true
}

# ---------- 收工、看畫面、紀錄、狀態 ----------

env_down() {
  if ! docker_ok; then echo '模擬沒有在跑（Docker 沒開）'; return; fi
  # docker compose run 開的（鍵盤操控、任務）要 --remove-orphans 才會一起關
  docker compose --profile '*' down --remove-orphans
}

env_view() {
  need_sim_open
  need_display
  xhost +SI:localuser:root > /dev/null
  docker compose run --rm gui_tools ros2 run rqt_image_view rqt_image_view /detections/image
}
need_sim_open() {
  if [[ -z $(container "$PROJECT" fc_adapter) ]]; then die '還沒開：先 ./up.sh sim'; fi
  if [[ -z $(container "$PROJECT" object_detector) ]]; then
    echo '注意：這個場地沒有開相機和偵測，不會有畫面。換場地：--world qual 或 final' >&2
  fi
}

env_logs() {
  show_newest "$PWD/logs/bag"
  echo "行為樹的 CSV 在 $PWD/logs/mission/，裁判的在 $PWD/logs/referee/"
}

env_status() {
  if docker_ok && [[ -n $(container "$PROJECT" simulator) ]]; then
    echo "  開著　　　場地 $(sim_setting WORLD)"
    status_details
  else
    echo '  沒開'
  fi
}

env_update() { die '模擬用的就是這台電腦上的程式，不用更新'; }
