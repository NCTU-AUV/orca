# deploy/mac 的共用部分，用 source 載入：設好 PATH、COMPOSE_FILE、OrbStack 的 IP，並提供 native_up、native_down。
MAC_DIR=$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)
ORCA_ROOT=$(cd "$MAC_DIR/../.." && pwd)
MAC_ENV=$MAC_DIR/.pixi/envs/gz
export ORCA_MAC_PORT=${ORCA_MAC_PORT:-5790}

if [[ ! -x $MAC_ENV/bin/gz || ! -x $MAC_DIR/.native/bin/ardusub ]]; then
  echo '還沒安裝 macOS 原生的部分：先跑 deploy/mac/setup.sh' >&2
  return 1 2>/dev/null || exit 1
fi
# pixi 環境放前面：deploy/sim 的腳本要新版 bash、python3 和 GNU 的 sha256sum
export PATH="$MAC_ENV/bin:$HOME/.orbstack/bin:$PATH"
# 裝了 Xcode.app 但還沒同意授權時，系統的 git 會罷工；改用 Command Line Tools 的
export DEVELOPER_DIR=${DEVELOPER_DIR:-/Library/Developer/CommandLineTools}

if ! docker info > /dev/null 2>&1; then
  echo '連不到 Docker：先開 OrbStack' >&2
  return 1 2>/dev/null || exit 1
fi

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
_orca_pair=$(_orca_ips ros:humble) || {
  echo '找不到 OrbStack 的內部網段（容器與 macOS 共用的 bridge）' >&2
  return 1 2>/dev/null || exit 1
}
export ORCA_HOST_IP=${_orca_pair% *} ORCA_BOX_IP=${_orca_pair#* }
export COMPOSE_FILE=$ORCA_ROOT/deploy/sim/compose.yaml:$MAC_DIR/compose.yaml
unset _orca_pair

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

# 啟動 host/supervisor.py（已經在跑就沿用）。輸出在 deploy/mac/.native/supervisor.log
native_up() {
  local reply log=$MAC_DIR/.native/supervisor.log
  if reply=$(_native '{"cmd": "ping"}'); then
    if [[ $reply != *"\"$ORCA_ROOT\""* ]]; then
      echo "埠 $ORCA_MAC_PORT 被另一份 orca 的 supervisor 佔用：$reply" >&2
      return 1
    fi
    return 0
  fi
  nohup python3 -u "$MAC_DIR/host/supervisor.py" > "$log" 2>&1 < /dev/null &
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
  reply=$(_native '{"cmd": "ping"}') || return 0
  pid=$(python3 -c 'import json, sys; print(json.loads(sys.argv[1])["pid"])' "$reply")
  _native '{"cmd": "quit"}' > /dev/null || true
  for _ in $(seq 75); do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.2
  done
  echo "supervisor（$pid）15 秒內沒有結束" >&2
  return 1
}

# 執行 deploy/sim 的腳本（原樣，不改）：sim_script mission.sh gate_pass
sim_script() {
  local script=$ORCA_ROOT/deploy/sim/$1; shift
  export MAC_GUI=${GUI:-0} GUI=0      # 那邊的 GUI=1 是 X11，Mac 沒有
  native_up
  ORCA_DOCKER=$(command -v docker); export ORCA_DOCKER PATH="$MAC_DIR/bin:$PATH"     # 原因見 bin/docker
  # LC_ALL=C：macOS 的 UTF-8 語系把全形標點的位元組當成字母，bash 會把「$log）」整個讀成變數名稱
  exec env LC_ALL=C bash "$script" "$@"
}
