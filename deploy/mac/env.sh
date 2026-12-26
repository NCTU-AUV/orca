# 環境：模擬，在 Apple 晶片的 Mac 上。由 lib/target.sh 載入；sim/env.sh（Ubuntu）先載入，這裡只換掉不一樣的部分：
#   - Gazebo、ArduSub、偵測的推論在 macOS 上原生跑（用 Mac 的 GPU），由 host/supervisor.py 開關，其他都在 OrbStack 的容器裡
#   - 視窗是 macOS 原生的（Gazebo、鍵盤操控），看畫面用 Foxglove
#   - 容器和 macOS 要經 OrbStack 內部網段互通，用 docker compose 之前先跑 need_compose
# 原理、已知的差異見 README.md。目前目錄是 deploy/sim：compose 的相對路徑、logs/ 都以它為準。
MAC_DIR=$(cd "$DEPLOY/mac" && pwd -P)       # -P：跟 supervisor 回報的路徑比對，不能經過連結
MAC_ROOT=$(cd "$MAC_DIR/../.." && pwd)
MAC_ENV=$MAC_DIR/.pixi/envs/gz
export ORCA_MAC_PORT=${ORCA_MAC_PORT:-5790}
export PATH="$MAC_ENV/bin:$PATH"            # 模擬的工具（python3、gz）；還沒安裝的話沒有這個資料夾
# 裝了 Xcode.app 但還沒同意授權時，系統的 git 會罷工；有 Command Line Tools 就用它的
if [[ -z ${DEVELOPER_DIR:-} && -x /Library/Developer/CommandLineTools/usr/bin/clang ]]; then
  export DEVELOPER_DIR=/Library/Developer/CommandLineTools
fi
cd ../sim
source ./env.sh

# ---------- 跟 Ubuntu 不一樣的動作 ----------

prepare_sim() {
  need_native || exit 1
  need_compose
  # GUI=1 在 compose.yaml 是 X11 的視窗，Mac 沒有；macOS 原生的用 MAC_GUI
  export MAC_GUI=$GUI GUI=0
  start_foxglove || echo 'foxglove 沒有起來（不影響模擬）' >&2
  native_up || exit 1
}

GUI_SETTING=MAC_GUI
show_gazebo() { _native '{"cmd": "gui"}' > /dev/null || true; }      # 視窗關掉了就再開一個，還開著的話什麼都不做

# 視窗在 macOS 上，keyboard.py 在容器裡，由 box/teleop_remote.py 接過去
open_keyboard() {
  source "$MAC_DIR/window.sh"
  need_compose
  open_window
  ORCA_WINDOW=host.docker.internal:$WINDOW_PORT \
    docker compose run --rm -e ORCA_WINDOW gui_tools python3 /mac/teleop_remote.py "$@"
}

env_down() {
  if docker_ok; then
    # 只是關掉，不需要真的位址；compose.yaml 規定要有
    export COMPOSE_FILE=$SIM_COMPOSE ORCA_HOST_IP=${ORCA_HOST_IP:-0.0.0.0} ORCA_BOX_IP=${ORCA_BOX_IP:-0.0.0.0}
    docker compose --profile '*' down --remove-orphans     # 沒有 --remove-orphans 的話，docker compose run 開的（鍵盤操控、任務）會留著
  else
    echo '容器沒有在跑（OrbStack 沒開）'
  fi
  native_down          # OrbStack 關掉時，macOS 上的 Gazebo 可能還留著
}

# rqt_image_view 要 X11，用 Foxglove
env_view() {
  need_sim_open
  need_compose
  start_foxglove
  echo 'Foxglove 開 ws://localhost:8765，影像選 /detections/image/compressed'
}
start_foxglove() {
  # foxglove 用 orca-base。第一次跑時還沒有，要先 build
  if ! docker image inspect orca-base > /dev/null 2>&1; then
    source "$ROOT/docker/build-hash.sh"
    docker compose build fc_adapter
  fi
  docker compose --profile view up -d --no-deps foxglove > /dev/null 2>&1
}

# ---------- docker compose 要的設定 ----------

SIM_COMPOSE=$DEPLOY/sim/compose.yaml:$MAC_DIR/compose.yaml

# 容器和 macOS 要知道彼此在 OrbStack 內部網段的位址，每次現查
need_compose() {
  local pair
  if [[ -n ${ORCA_BOX_IP:-} ]]; then return 0; fi
  need_docker
  pair=$(_orca_ips ros:humble) || die '找不到 OrbStack 的內部網段（容器與 macOS 共用的 bridge）'
  export ORCA_HOST_IP=${pair% *} ORCA_BOX_IP=${pair#* } COMPOSE_FILE=$SIM_COMPOSE
}

# OrbStack 內部網段：容器（network_mode: host）有好幾個位址，找 macOS 也在同一個 bridge 上的那個
_orca_ips() {
  local ip dev host
  for ip in $(docker run --rm --network host --entrypoint hostname "$1" -I); do
    [[ $ip == *.*.*.* ]] || continue
    dev=$(route -n get "$ip" 2>/dev/null | awk '/interface:/ {print $2}')
    [[ $dev == bridge* ]] || continue
    host=$(ipconfig getifaddr "$dev" 2>/dev/null || ifconfig "$dev" | awk '/inet / {print $2; exit}')
    if [[ -n $host && $host != "$ip" ]]; then echo "$host $ip"; return 0; fi
  done
  return 1
}

# ---------- macOS 上的程式（host/supervisor.py）----------

# supervisor 的一問一答：_native '{"cmd": "ping"}'
_native() {
  python3 - "$ORCA_MAC_PORT" "$1" 2>/dev/null <<'PY'
import socket, sys
with socket.create_connection(('127.0.0.1', int(sys.argv[1])), 2) as s:
    s.settimeout(5)
    s.sendall(sys.argv[2].encode() + b'\n')
    print(s.makefile().readline().strip())
PY
}

need_native() {
  if [[ ! -x $MAC_ENV/bin/gz || ! -x $MAC_DIR/.native/bin/ardusub ]]; then
    echo '這台 Mac 還沒安裝模擬：先跑 deploy/setup.sh' >&2
    return 1
  fi
}

# 啟動 host/supervisor.py（已經在跑、程式也沒改過就沿用）。輸出在 deploy/mac/.native/supervisor.log
native_up() {
  local reply rev log=$MAC_DIR/.native/supervisor.log
  need_native || return 1
  _native '{"cmd": "ping"}' > /dev/null || native_down       # 上次當掉留下的要在更新之前清，執行檔換掉就找不到了
  # git pull、換分支之後，安裝的來源可能變了。Linux 上每次都會 docker compose build，這裡也自動更新
  "$MAC_DIR/install.sh" --if-changed || return 1
  check_weights
  rev=$(cat "$MAC_DIR"/host/*.py "$MAC_DIR/.native/stamp/inputs" | sha256sum | cut -c1-16)
  if reply=$(_native '{"cmd": "ping"}'); then
    if [[ $reply != *"\"$MAC_ROOT\""* ]]; then
      echo "埠 $ORCA_MAC_PORT 被另一份 orca 的 supervisor 佔用：$reply" >&2
      return 1
    fi
    if [[ $reply == *"\"$rev\""* ]]; then return 0; fi
    echo 'macOS 上的程式改過了，重開（跑著的模擬會重來）'
    docker compose stop simulator
  fi
  native_down || return 1
  ORCA_MAC_REV=$rev nohup python3 -u "$MAC_DIR/host/supervisor.py" > "$log" 2>&1 < /dev/null &
  for _ in $(seq 50); do
    _native '{"cmd": "ping"}' > /dev/null && return 0
    sleep 0.2
  done
  echo 'supervisor 沒有起來：' >&2; tail -5 "$log" >&2
  return 1
}

# 結束 supervisor（連同模擬、推論服務），等它真的結束才回來：不然緊接著的 native_up 會沿用正在關的那個
native_down() {
  local reply pid
  if reply=$(_native '{"cmd": "ping"}'); then
    pid=$(python3 -c 'import json, sys; print(json.loads(sys.argv[1])["pid"])' "$reply")
    _native '{"cmd": "quit"}' > /dev/null || true
    for _ in $(seq 75); do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.2
    done
  fi
  # supervisor 當掉、被 kill -9 時，它開的程式會留著佔住埠。gz 會改掉自己的行程名稱，所以用執行檔找。
  # -a -d txt：只找正在執行它的。少了這個，容器讀過這兩個檔的話 OrbStack 也會列出來，一起被砍掉
  { pgrep -f "python3 -u $MAC_DIR/host/.*\.py"
    /usr/sbin/lsof -t -a -d txt "$MAC_ENV/bin/ruby" "$MAC_DIR/.native/bin/ardusub" 2> /dev/null; } | xargs kill -9 2> /dev/null || true
}

# 權重不是 ml/rfdetr/fetch_weights.sh 指定的版本就提醒。不自動換掉：可能是故意放別的來試
check_weights() {
  local file=$ROOT/ml/rfdetr/weights/checkpoint_best_total.pth want
  want=$(sed -n 's/^SHA256=//p' "$ROOT/ml/rfdetr/fetch_weights.sh")
  if [[ -f $file && $(sha256sum < "$file") != "$want "* ]]; then
    echo '注意：偵測的權重跟 repo 指定的版本不一樣。不是故意換的話，跑 ml/rfdetr/fetch_weights.sh 更新' >&2
  fi
}
