# 真船的動作，Jetson（jetson/env.sh）和舊機體（laptop/env.sh）共用，由它們載入。兩邊不一樣的部分由 env.sh 提供：
#
#   SERVICES                要起的服務（不含 recorder）
#   MISSION_NAME            背景任務的容器名稱（只有 Jetson）
#   RECORDS_HINT            收工時說紀錄接下來怎麼辦
#   FC_LOGS_VIA、FC_LOGS_HINT   見 session.sh
#   check_model             偵測模型的檔案齊不齊
#   build_detector          偵測的映像、引擎過期就重做，做了就設 RECREATE=1
#   before_services         起服務之前要做的事
#   kill_switch_mode        kill switch 是不是停用著（off），見 jetson/env.sh。舊機體沒有 kill switch，一律 none
#   wait_devices            等設備就緒，等不到就結束（exit 1）
#   check_window            開得了鍵盤操控的視窗嗎
#   open_keyboard <名稱> [keyboard.py 的參數...]   開鍵盤操控，等它關掉
#   after_teleop            遙控的場次收尾之後
#   status_devices          印出哪些設備不對（env_status 用）
PROJECT=$REAL_PROJECT
source "$DEPLOY/lib/session.sh"

# ---------- 起服務 ----------

# services_up：開場次（RECORD=1 時；或沿用）、起服務，不等設備就緒。FORCE=1：一律重 build。
# 映像不存在或過期才 build；沒重 build 的話，已經在跑的容器不動（不重開，mavros 的連線不會斷）。
# 上一次 build 完、還沒重開容器就中斷的話，這次會補重開。任務在跑時一律不重開容器，只印警告。
#
# 過期的判斷：映像的 orca.build-hash label 跟 docker/build-hash.sh 現在算的不同。指紋只包含 Dockerfile、package.xml、
# setup.py、msg 這類「改了就要重 build」的檔案，以及 src/ 的檔案清單（新增、刪除檔案）。改 .py、行為樹的 yaml
# 不會觸發 build：compose 把 src/ 掛進容器（colcon --symlink-install），重跑任務（或重開那個容器）就生效。
# 改了 compose.yaml 要套用到已經在跑的容器：在 deploy/<環境>/ 裡 docker compose up -d <服務>
services_up() {
  local stale
  need_docker
  check_model
  source "$ROOT/docker/build-hash.sh"
  RECREATE=0      # orca-base、偵測的映像換了：用到它們的容器要重開
  if need_build orca-base "$ORCA_BASE_HASH"; then
    docker compose build fc_adapter                   # 相機、recorder、marker_log、gui_tools… 共用
    RECREATE=1
  fi
  # orca-mission 疊在 orca-base 上，要在它之後。只有 mission 換了的話不用重開任何容器（mission 每次都是新的）
  if need_build orca-mission "$ORCA_MISSION_HASH"; then
    docker compose --profile mission build mission
  fi
  build_detector

  if (( RECORD )); then
    session_begin
    if (( NEW )); then touch "$SESSION_ROOT/$SESSION/info/starting"; fi      # session_started 做完才刪
    SERVICES+=(recorder)
    if (( COMMS_MONITOR )); then SERVICES+=(c01b_monitor); fi
  fi
  before_services
  if stale=$(stale_containers "${SERVICES[@]}"); then
    echo "這些服務的容器還在用舊的映像，重開：$stale"
    RECREATE=1
  fi
  if (( RECREATE )) && mission_running; then
    echo "任務在跑（船可能在水裡），容器不重開，照舊的映像繼續跑。任務結束後再跑一次 ./up.sh$T" >&2
    RECREATE=0
  fi
  if (( RECREATE )); then
    docker compose up -d "${SERVICES[@]}"             # 映像或設定換了的容器重開，其他不動
  else
    # --no-recreate：容器已存在就不重開，停著的直接啟動
    docker compose up -d --no-recreate "${SERVICES[@]}"
  fi
}

COMMS_MONITOR=0      # up.sh --comms-monitor（只有 Jetson）：記錄水下通訊何時收到什麼

# env_up [--build] [--record] [--comms-monitor] [--no-camera] [--no-kill-switch]
env_up() {
  local a
  FORCE=0 RECORD=0 NO_KILL_SWITCH=0      # 沒寫 --no-kill-switch 就是要它有作用，停用著的會恢復
  for a in "$@"; do
    case $a in
      --build) FORCE=1 ;;
      --record) RECORD=1 ;;
      --comms-monitor) RECORD=1 COMMS_MONITOR=1 ;;
      --no-camera) NO_CAMERA=1 ;;
      --no-kill-switch) NO_KILL_SWITCH=1 ;;
    esac
  done
  services_up
  wait_devices
  if (( ! RECORD )); then
    if service_running recorder; then echo '服務都就緒。原本就在錄影，照樣繼續錄'
    else echo "服務都就緒，沒有錄影。之後跑 ./mission.sh${T}、./teleop.sh$T 會自己開始錄"; fi
    return
  fi
  wait_for '開始錄影' 30 '看 docker compose logs recorder' session_recording "$SESSION"
  session_started
  if (( COMMS_MONITOR )); then echo "水下通訊的紀錄：$SESSION_ROOT/$SESSION/comms/"; fi
  echo "場次 $SESSION 錄影中。收工用 ./down.sh$T"
}

# ---------- 鍵盤操控 ----------

# env_teleop [--no-camera] [keyboard.py 的參數...]
#   1. up.sh --record：開場次（或沿用進行中的）、起服務、開始全程錄影、等就緒。錄影確定開始了才開視窗；
#      失敗就不開（剛開的場次也一起收尾），不會有沒錄到的遙控
#   2. 鍵盤操控的視窗（keyboard.py）。關視窗、Ctrl+Q、終端機 Ctrl-C 都會先送 MANUAL、全 0、上鎖
#   3. 場次收尾（session_end）：停止錄影、確認 bag 收尾、存容器輸出、拍結束時的參數快照。遙控前場次就在錄的話，
#      那個場次一樣在這裡結束。容器不關，下一次很快就能開
# 一次遙控一個場次（logs/session/<場次>/），開始、結束、M 鍵都有標記。
env_teleop() {
  local a before run keys=() up=(--record) status=0
  for a in "$@"; do
    if [[ $a == --no-camera ]]; then up+=("$a"); else keys+=("$a"); fi
  done
  check_window
  # 下面的 up.sh 不加這個就會恢復：停用著的話維持停用
  if [[ $(kill_switch_mode) == off ]]; then up+=(--no-kill-switch); fi
  if mission_running; then
    die "任務或水池測試還在跑，先 ./stop.sh${T}（同一時間只能有一個程式發 /auv_control）"
  fi

  run=teleop_$(date +%Y%m%d_%H%M%S)    # 標記裡的名稱
  before=$(session_current)
  # 另開一支：它中途失敗會整個結束，這裡還要把剛開的場次收掉
  if ! QUIET=1 "$DEPLOY/up.sh" "$TARGET" "${up[@]}" < /dev/null; then
    if [[ -n $(session_current) && $(session_current) != "$before" ]]; then
      echo '沒有開遙控，剛開的場次收尾' >&2
      session_end teleop.sh 'up.sh 失敗，沒有開遙控（teleop.sh）' < /dev/null || true
    fi
    exit 1
  fi

  # Ctrl-C、關終端機、ssh 斷線（SIGHUP）時這支不能跟著結束：要等遙控收尾（上鎖）完，接著停止錄影。
  # trap 成指令（不是 ''）：子程式的訊號處理會回到預設，遙控照樣收到 Ctrl-C。
  # 斷線後印不出東西，不讓 set -e 因此中斷收尾
  trap ':' INT TERM HUP
  open_keyboard "$run" ${keys[@]+"${keys[@]}"} || status=$?
  set +e

  echo
  echo '遙控結束，停止錄影'
  if mission_running; then
    echo "任務或水池測試在跑，場次不結束、錄影繼續（收工用 ./down.sh${T}）" >&2
    exit "$status"
  fi
  if session_end teleop.sh "遙控結束（teleop.sh，${run}）" < /dev/null; then after_teleop; fi
  exit "$status"
}

# ---------- 收工 ----------

# 代替 docker compose down。直接 down、斷電的話，下一次開始時會發現上一個場次沒收尾，補做還能補的部分。
# teleop.sh 關掉遙控時場次已經結束，這時只關容器。
env_down() {
  local what
  need_docker
  if what=$(busy "$PROJECT"); then die "${what}還在跑（船可能在水裡），先 ./stop.sh$T"; fi

  echo '1. 場次收尾'
  if session_end down.sh '用 down.sh 收尾'; then
    echo '2. 飛控的 .BIN、時間對照'       # 飛控要上鎖
    session_fc_logs_finish "$SESSION"
    echo '3. 關掉所有容器'
  else
    echo '沒有進行中的場次，直接關掉所有容器'
    SESSION=''
  fi
  docker compose --profile '*' down
  docker rm orca-mission > /dev/null 2>&1 || true
  if [[ -n $SESSION ]]; then echo "場次 $SESSION 結束。$RECORDS_HINT"; fi
}

# ---------- 狀態、紀錄 ----------

env_status() {
  local name
  if docker_ok && [[ -n $(container "$PROJECT" fc_adapter) ]]; then
    echo '  服務　　　開著'
    status_details
    status_devices
  else
    echo '  服務　　　沒開'
  fi
  name=$(session_current)
  if [[ -n $(container "$PROJECT" recorder) ]]; then echo "  錄影　　　正在錄（場次 ${name}）"
  elif [[ -n $name ]]; then echo "  錄影　　　沒有在錄，場次 $name 還沒收尾（下次開始時會補做）"
  else echo '  錄影　　　沒有在錄'
  fi
}

env_logs() { show_newest "$PWD/$SESSION_ROOT"; }

# env_mark <內容>
env_mark() {
  service_running marker_log || die "marker_log 沒在跑，先 ./up.sh$T"
  session_mark mark.sh "$*"
}

# pick_session "$@"：第一個參數是場次就用它（PICKED=1），沒給就用目前的場次，沒有的話用最近的一個
pick_session() {
  PICKED=0
  if [[ ${1:-} =~ ^[0-9]{8}_[0-9]{6}$ ]]; then
    SESSION=$1
    PICKED=1
  else
    SESSION=$(session_current)
    SESSION=${SESSION:-$(session_latest)}
  fi
  if [[ -z $SESSION || ! -d $SESSION_ROOT/$SESSION ]]; then
    die "找不到場次 ${SESSION}（$PWD/$SESSION_ROOT/）${NO_SESSION_HINT:-}"
  fi
}

# env_slice [場次] [bag_slice 的參數...]
env_slice() {
  pick_session "$@"
  shift "$PICKED"
  docker compose --profile tools run --rm --no-deps -T gui_tools \
    ros2 run orca_session bag_slice "/sessions/$SESSION" "$@"
}

# env_fc_logs <list｜fetch｜time｜csv｜est> [場次] [參數...]
env_fc_logs() {
  local cmd=$1 status=0
  shift
  if [[ $cmd == list ]]; then fc_logs list; return; fi
  pick_session "$@"
  shift "$PICKED"
  echo "場次 $SESSION"
  case $cmd in
    fetch)
      session_fc_logs_fetch "$SESSION" "$@" || status=1
      session_fc_time "$SESSION" || status=1
      exit "$status" ;;
    time) session_fc_time "$SESSION" ;;
    csv) fc_logs_tool bin_time.py "/sessions/$SESSION" "$@" ;;
    est) fc_logs_tool thruster_est.py "/sessions/$SESSION" "$@" ;;
  esac
}

# ---------- 水池測試 ----------

# env_pool_test [--bg] <腳本> [參數...]
env_pool_test() {
  local bg=0 name out status=0 stop=0
  if [[ $1 == --bg ]]; then bg=1; shift; fi
  name=$1
  shift
  if ! service_running fc_adapter || [[ -z $(session_current) ]]; then
    die "沒有在錄影，或 fc_adapter 沒在跑，先 ./up.sh$T --record"
  fi
  if mission_running; then
    die "已經有任務或水池測試在跑（同一時間只能有一個程式發 /auv_control），先等它結束或用 ./stop.sh$T 中止"
  fi

  if (( bg )); then
    out=$(session_current)/pool_tests/${name}_$(date +%Y%m%d_%H%M%S).out
    mkdir -p "$SESSION_ROOT/$(session_current)/pool_tests"
    : > "$SESSION_ROOT/$out"
    docker compose exec -d -e ORCA_GIT="$(session_git_version)" -e PYTHONUNBUFFERED=1 fc_adapter \
      /entrypoint.sh bash -c 'out=$1; shift; exec python3 "$@" > "$out" 2>&1' _ \
      "/sessions/$out" "/orca/tools/pool_tests/$name.py" --yes "$@"
    cat << EOF
$name 已在背景啟動。
  中止：./stop.sh${T}　　輸出：$PWD/$SESSION_ROOT/$out
以下是它的輸出（Ctrl-C 只停止顯示，不影響測試）：

EOF
    exec 3< "$SESSION_ROOT/$out"          # cat 每次從上次讀到的地方接著印
    while pool_test_running "$PROJECT"; do
      cat <&3
      sleep 0.5
    done
    cat <&3
    return
  fi

  # 終端機關掉、ssh 斷線時容器裡的程式不會收到訊號，會繼續開船，所以由這裡送 SIGTERM 給它，讓它收尾（上鎖）。
  # docker compose exec 放背景再 wait：放前景的話，bash 要等它結束才執行 trap，而 ssh -t 直接跑這支時
  # SIGHUP 只送給這支，docker compose exec 不會跟著結束。<&0：背景的指令預設讀不到終端機（等 Enter 要用）
  trap 'stop=1' HUP INT TERM
  docker compose exec -e ORCA_GIT="$(session_git_version)" fc_adapter \
    /entrypoint.sh python3 "/orca/tools/pool_tests/$name.py" "$@" <&0 &
  wait $! || status=$?
  if (( stop )); then
    docker compose exec -T fc_adapter pkill -TERM -f "/orca/tools/pool_tests/$name.py" \
      < /dev/null > /dev/null 2>&1 || true
    wait || true        # 等它收尾完
  fi
  exit "$status"
}
