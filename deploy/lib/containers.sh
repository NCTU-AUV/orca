# 容器：在不在跑、等它們就緒、要不要重 build、誰在控制船、中止。由 target.sh 載入，每個環境都用得到。
# 環境要設 PROJECT（compose 的專案名稱）。目前目錄是 deploy/<環境>/ 時才能用 docker compose。

docker_ok() { docker info > /dev/null 2>&1; }

# 要用到這台的 Docker：Mac 上 OrbStack 沒開就打開它
need_docker() {
  if docker_ok; then return 0; fi
  if [[ $MACHINE != mac ]]; then die '連不到 Docker。跑 deploy/setup.sh 看缺什麼'; fi
  if [[ ! -d /Applications/OrbStack.app ]]; then die '沒有裝 OrbStack。跑 deploy/setup.sh 看缺什麼'; fi
  open -a OrbStack
  wait_for ' OrbStack 開好' 90 '看 OrbStack 的視窗有沒有在問什麼' docker_ok
}

# container <專案> <服務>：在跑的那個容器的 ID，沒有就什麼都不印
container() {
  docker ps -q --filter "label=com.docker.compose.project=$1" --filter "label=com.docker.compose.service=$2" 2> /dev/null \
    | sed -n 1p
}

# service_running <服務>：目前目錄的 compose 服務有沒有在跑
service_running() {
  docker compose ps --status running --services 2> /dev/null | grep -qx "$1"
}

# in_adapter <指令...>：在 fc_adapter 容器裡執行（/entrypoint.sh 會載入 ROS 環境）
in_adapter() { docker exec "$(container "$PROJECT" fc_adapter)" /entrypoint.sh "$@" 2> /dev/null; }

# ---------- 等就緒 ----------

# wait_for <說明> <最多等幾秒> <沒等到時的提示> <成功條件（指令）...>
wait_for() {
  local what=$1 limit=$2 hint=$3 start=$SECONDS
  shift 3
  printf '等%s' "$what"
  until "$@"; do
    if (( SECONDS - start >= limit )); then
      printf '\n%s 秒內沒等到%s。%s\n' "$limit" "$what" "$hint" >&2
      exit 1
    fi
    printf '.'
    sleep 2
  done
  printf ' 好了\n'
}

fcu_connected() {
  local state
  state=$(in_adapter timeout 5 ros2 topic echo --once --qos-durability volatile /mavros/state) || return 1
  [[ $state == *'connected: true'* ]]
}
has_topic() { in_adapter timeout 5 ros2 topic echo --once "$1" > /dev/null; }

# ---------- build ----------

# need_build <映像> <指紋>：要 build 就印原因並回傳 0。FORCE=1（up.sh --build）時一律 build。
# 過期的判斷：映像的 orca.build-hash label 跟 docker/build-hash.sh 現在算的不同
need_build() {
  local image=$1 want=$2 have
  if (( ${FORCE:-0} )); then
    echo "${image}：--build，重 build"
    return 0
  fi
  if ! have=$(docker image inspect -f '{{index .Config.Labels "orca.build-hash"}}' "$image" 2> /dev/null); then
    echo "${image}：映像不存在，build"
    return 0
  fi
  if [[ $have != "$want" ]]; then
    echo "${image}：build 設定檔或 src/ 的檔案清單有變（指紋 ${have:-無} → ${want}），重 build"
    return 0
  fi
  return 1
}

# stale_containers <服務...>：印出容器還在用舊映像的服務（同名的映像已經換成新的），有的話回傳 0。
# 上一次 up.sh build 完、還沒重開容器就中斷（Ctrl-C、ssh 斷線、引擎驗證沒過）會這樣：映像的指紋已經是新的，
# need_build 看不出來。沒有容器或沒有映像的不算。
# 用 label 找，不用 docker compose ps -a：那個會把 compose run 留下的臨時容器也列進來
stale_containers() {
  local service have image want stale=()
  while read -r service have image; do
    [[ -n $service && " $* " == *" $service "* ]] || continue
    want=$(docker image inspect -f '{{.Id}}' "$image" 2> /dev/null) || continue
    [[ $have == "$want" ]] || stale+=("$service")
  done < <(docker ps -aq --filter "label=com.docker.compose.project=$PROJECT" --filter label=com.docker.compose.oneoff=False \
             | xargs -r docker inspect -f '{{index .Config.Labels "com.docker.compose.service"}} {{.Image}} {{.Config.Image}}')
  echo "${stale[*]}"
  (( ${#stale[@]} ))
}

# ---------- 誰在控制船 ----------

# controllers <專案>：正在控制船的程式，每行「容器ID 任務｜鍵盤操控」。都是 docker compose run 開的
controllers() {
  docker ps --no-trunc --filter "label=com.docker.compose.project=$1" --filter label=com.docker.compose.oneoff=True \
      --format '{{.ID}} {{.Label "com.docker.compose.service"}} {{.Command}}' 2> /dev/null \
    | while read -r id service command; do
        case "$service $command" in
          *py-trees*) ;;                       # 只是看行為樹的狀態
          mission\ *) echo "$id 任務" ;;
          *keyboard.py*|*teleop_remote.py*) echo "$id 鍵盤操控" ;;
        esac
      done
}

# pool_test_running <專案>：有沒有水池測試在跑（pool_test.sh）。它在 fc_adapter 的容器裡跑，不是自己一個容器
pool_test_running() {
  local id
  id=$(container "$1" fc_adapter)
  [[ -n $id ]] && docker exec "$id" pgrep -f /orca/tools/pool_tests/water_ > /dev/null 2>&1
}

# busy <專案>：有程式在控制船就印出是什麼，回傳 0
busy() {
  local names
  names=$(controllers "$1" | sed 's/^[^ ]* //' | LC_ALL=C sort -u | tr '\n' ' ')
  if pool_test_running "$1"; then names+='水池測試 '; fi
  [[ -n $names ]] && echo "${names% }"
}

# vehicle <專案>：飛控現在的狀態，印 armed｜disarmed｜unknown（服務沒開、飛控沒連上）
vehicle() {
  local id state=''
  id=$(container "$1" fc_adapter)
  if [[ -n $id ]]; then
    state=$(docker exec "$id" /entrypoint.sh timeout 5 \
      ros2 topic echo --once --qos-durability volatile /mavros/state 2> /dev/null) || state=''
  fi
  case $state in
    *'connected: true'*'armed: true'*) echo armed ;;
    *'connected: true'*'armed: false'*) echo disarmed ;;
    *) echo unknown ;;
  esac
}

# 服務開著時的細節，給 env_status 用
status_details() {
  local what
  case $(vehicle "$PROJECT") in
    armed) echo '  飛控　　　已解鎖！推進器可能會轉' ;;
    disarmed) echo '  飛控　　　已上鎖' ;;
    *) echo '  飛控　　　還沒連上' ;;
  esac
  what=$(busy "$PROJECT") || what='沒有'
  echo "  誰在控制　$what"
}

# 中止：停掉正在控制船的程式，確認飛控上鎖。模擬、Jetson、舊機體都一樣
env_stop() {
  local ids what adapter left='' state=unknown
  docker_ok || die '連不到 Docker，沒有東西在跑'
  trap '' HUP                       # 中止到一半斷線也要做完

  ids=$(controllers "$PROJECT" | cut -d' ' -f1)
  what=$(busy "$PROJECT") || what=''
  adapter=$(container "$PROJECT" fc_adapter)
  # 送 SIGTERM，程式自己收尾（MANUAL、全 0、上鎖），最多等 15 秒
  if [[ -n $ids ]]; then
    # 剛好自己結束、容器已經不在的話 docker stop 也會失敗，所以再看一次是不是真的還在跑。
    # 不管哪一種，下面的都要做：要問過飛控才知道有沒有上鎖
    # shellcheck disable=SC2086
    if ! docker stop -t 15 $ids > /dev/null; then
      left=$(controllers "$PROJECT" | sed 's/^[^ ]* //' | LC_ALL=C sort -u | tr '\n' ' ') || left=$what
      left=${left% }
    fi
  fi
  if [[ -n $adapter ]]; then docker exec "$adapter" pkill -TERM -f /orca/tools/pool_tests/ > /dev/null 2>&1 || true; fi

  if [[ -n $left ]]; then echo "停不掉：$left" >&2
  elif [[ -n $what ]]; then echo "已中止：$what"
  else echo '沒有任務、鍵盤操控、水池測試在跑'; fi
  if [[ -n ${MISSION_NAME:-} && $what == *任務* ]]; then docker logs --tail 15 "$MISSION_NAME" 2>&1 || true; fi

  # 不只相信程式有收尾，直接問飛控。adapter 5 秒收不到指令也會上鎖，所以多看幾次
  for _ in 1 2 3 4; do
    state=$(vehicle "$PROJECT")
    if [[ $state != armed ]]; then break; fi
    sleep 2
  done
  case $state in
    disarmed) echo '飛控：已上鎖' ;;
    armed)
      if [[ $TARGET == sim ]]; then die '警告：飛控還沒上鎖。./down.sh sim 全部關掉'; fi
      if [[ $(kill_switch_mode) == off ]]; then die '警告：飛控還沒上鎖！kill switch 停用中，馬上斷推進器的電'; fi
      die '警告：飛控還沒上鎖！馬上用 kill switch（拿掉磁鐵）' ;;
    *) echo '飛控：讀不到狀態（服務沒開，或飛控沒連上），沒辦法確認有沒有上鎖' >&2 ;;
  esac
  # 現在上鎖也不算中止：例如還在倒數的任務，等一下會解鎖
  if [[ -n $left ]]; then
    if [[ $TARGET == sim ]]; then die "警告：${left}還在跑。./down.sh sim 全部關掉"; fi
    die "警告：${left}還在跑，隨時可能解鎖！再跑一次 ./stop.sh，還是停不掉就斷推進器的電"
  fi
}
