# deploy/mac 的共用部分，給這裡的腳本用 source 載入：設好 PATH、COMPOSE_FILE、OrbStack 的 IP，並提供 native_up、native_down。
# 不要在自己的終端機 source：COMPOSE_FILE 會留著，之後在同一個終端機跑 deploy/jetson 的腳本會用錯。用 ./compose.sh。
MAC_DIR=$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd -P)       # -P：跟 supervisor 回報的路徑比對，不能經過連結
ORCA_ROOT=$(cd "$MAC_DIR/../.." && pwd)
MAC_ENV=$MAC_DIR/.pixi/envs/gz
export ORCA_MAC_PORT=${ORCA_MAC_PORT:-5790}

# pixi 環境放前面：deploy/sim 的腳本要新版 bash、python3 和 GNU 的 sha256sum
export PATH="$MAC_ENV/bin:$HOME/.orbstack/bin:$PATH"
# 裝了 Xcode.app 但還沒同意授權時，系統的 git 會罷工；有 Command Line Tools 就用它的
if [[ -z ${DEVELOPER_DIR:-} && -x /Library/Developer/CommandLineTools/usr/bin/clang ]]; then
  export DEVELOPER_DIR=/Library/Developer/CommandLineTools
fi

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
    echo '還沒安裝 macOS 原生的部分：先跑 deploy/mac/setup.sh' >&2
    return 1
  fi
}

# 啟動 host/supervisor.py（已經在跑、程式也沒改過就沿用）。輸出在 deploy/mac/.native/supervisor.log
native_up() {
  local reply rev log=$MAC_DIR/.native/supervisor.log
  need_native || return 1
  _native '{"cmd": "ping"}' > /dev/null || native_down       # 上次當掉留下的要在更新之前清，執行檔換掉就找不到了
  # git pull、換分支之後，安裝的來源可能變了。Linux 上每次都會 docker compose build，這裡也自動更新
  "$MAC_DIR/setup.sh" --if-changed || return 1
  check_weights
  rev=$(cat "$MAC_DIR"/host/*.py "$MAC_DIR/.native/stamp/inputs" | sha256sum | cut -c1-16)
  if reply=$(_native '{"cmd": "ping"}'); then
    if [[ $reply != *"\"$ORCA_ROOT\""* ]]; then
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
  local file=$ORCA_ROOT/ml/rfdetr/weights/checkpoint_best_total.pth want
  want=$(sed -n 's/^SHA256=//p' "$ORCA_ROOT/ml/rfdetr/fetch_weights.sh")
  if [[ -f $file && $(sha256sum < "$file") != "$want "* ]]; then
    echo '注意：偵測的權重跟 repo 指定的版本不一樣。不是故意換的話，跑 ml/rfdetr/fetch_weights.sh 更新' >&2
  fi
}

# 執行 deploy/sim 的腳本（原樣，不改）：sim_script mission.sh gate_pass
sim_script() {
  local script=$ORCA_ROOT/deploy/sim/$1; shift
  export MAC_GUI=${GUI:-0} GUI=0      # 那邊的 GUI=1 是 X11，Mac 沒有
  native_up || exit 1
  # LC_ALL=C：macOS 的 UTF-8 語系把全形標點的位元組當成字母，bash 會把「$log）」整個讀成變數名稱
  exec env LC_ALL=C bash "$script" "$@"
}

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
