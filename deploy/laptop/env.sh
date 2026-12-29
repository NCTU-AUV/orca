# 環境：舊機體。所有 ROS 節點跑在這台 Ubuntu 筆電，RPi 只把相機、飛控轉過來（見 compose.yaml）。由 lib/target.sh 載入。
# 大部分的動作跟 Jetson 一樣，在 lib/vehicle.sh；這裡是舊機體不一樣的部分。
#
# - RPi 端要先設好（cam-relay、mavproxy 的 udpin 14560），見 docs/laptop-rpi-relay.md。
# - 跟模擬都綁這台的 UDP 14551，不能同時開。
source "$DEPLOY/lib/vehicle.sh"

SERVICES=(front_camera object_detector fc_adapter marker_log)
FC_LOGS_VIA=rpi
FC_LOGS_HINT='RPi 連得上嗎？fc_logs.py 部署了嗎（deploy/rpi-relay/deploy.sh fc-logs）'
RECORDS_HINT='切出某一段：./slice.sh old --match <標記的文字>'

no_sim() {
  if [[ -n $(container "$SIM_PROJECT" fc_adapter) ]]; then die '模擬還開著，跟舊機體搶同一個埠。先 ./down.sh sim'; fi
}

# ---------- 起服務 ----------

check_model() {
  no_sim
  if [[ ! -f $ROOT/ml/rfdetr/weights/checkpoint_best_total.pth ]]; then "$ROOT/ml/rfdetr/fetch_weights.sh"; fi
}

build_detector() {
  if need_build orca-perception "$ORCA_PERCEPTION_HASH"; then
    docker compose build object_detector
    RECREATE=1
  fi
}

before_services() {
  # 以前的版本建立的 fc_adapter 沒掛 logs/session/，要重開一次
  if service_running fc_adapter && ! docker compose exec -T fc_adapter test -d /sessions; then RECREATE=1; fi
}

wait_devices() {
  wait_for '飛控連線' 60 'RPi 的 mavproxy 有加 udpin 14560 嗎？看 docker compose logs fc_adapter' fcu_connected
  wait_for '相機' 60 'RPi 的 cam-relay 在跑嗎？看 docker compose logs front_camera' \
    has_topic /camera/camera/color/camera_info
  wait_for '偵測' 300 '模型載入失敗？看 docker compose logs object_detector' has_topic /detections
}

status_devices() { :; }
kill_switch_mode() { echo none; }       # 舊機體沒有 kill switch

# ---------- 鍵盤操控 ----------

check_window() { need_display; }

open_keyboard() {
  local run=$1
  shift
  xhost +SI:localuser:root > /dev/null      # 讓容器（root）開視窗
  docker compose run --rm -e ORCA_GIT="$(session_git_version)" gui_tools \
    python3 /orca/tools/teleop/keyboard.py --run-name "$run" "$@"
}

# 飛控的 .BIN 不在這裡拉（經 RPi 約 400 KiB/s，每解鎖 1 小時約 7 分鐘）
after_teleop() { echo "場次 $SESSION 結束。飛控的 .BIN：./fc_logs.sh old fetch ${SESSION}；收工（關掉所有容器）：./down.sh old"; }

# ---------- 任務 ----------

# env_mission <任務> [-p 名稱=值]...：在這個終端機跑。行為樹會列出檢查清單等你按 Enter：那是解鎖前最後一次確認，
# 按了才會歸零、解鎖、下潛。任何時候 Ctrl-C：上鎖，船浮上來。
# 樹結束後等船浮上水面（最多 30 秒，再按一次 Ctrl-C 不等）才插結束的標記。
env_mission() {
  local tree=$1 run what status=0
  shift
  if what=$(busy "$PROJECT"); then die "${what}還在跑，先 ./stop.sh old"; fi
  run=$(basename "$tree" .yaml)_$(date +%Y%m%d_%H%M%S)    # CSV 的檔名，也是標記裡的名稱
  env_up --record
  docker compose --profile mission run --rm -e ORCA_GIT="$(session_git_version)" \
    mission mission "$tree" --run-name "$run" "$@" || status=$?
  echo "切出這次任務的 rosbag：./slice.sh old --match $run"
  exit "$status"
}

# ---------- 看畫面、更新 ----------

env_view() {
  if [[ -z $(container "$PROJECT" fc_adapter) ]]; then die '還沒開：先在另一個終端機跑 ./teleop.sh old 或 ./mission.sh old'; fi
  need_display
  xhost +SI:localuser:root > /dev/null
  docker compose run --rm gui_tools ros2 run rqt_image_view rqt_image_view /detections/image
}

env_update() {
  die '舊機體用的就是這台電腦上的程式，不用更新。改過 RPi 的轉接程式的話：deploy/rpi-relay/deploy.sh'
}
