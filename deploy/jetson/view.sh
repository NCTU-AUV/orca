#!/usr/bin/env bash
# 在筆電上跑：經 ssh 把 Jetson 上 foxglove_bridge 的 8765 埠轉到筆電，Foxglove 開 ws://localhost:8765 看即時畫面。
#
#   deploy/jetson/view.sh          # Ctrl-C 結束
#
# - foxglove_bridge 只聽 Jetson 的 127.0.0.1，不對外開埠；連線走 ssh（跟 sync.sh 一樣的 Host orin）。
# - layout：tools/foxglove/orca_mission_v2.json（右上角 layout 選單 → Import from file）。即時看用分頁「即時」：
#   只靠飛控、kill switch、相機的 topic，沒跑任務也看得到。
# - 斷線（拔網路線下水、Jetson 重開機）後每 3 秒自動重連，Foxglove 那邊會自己重新連上。
# - 影像請開壓縮過的 topic（/detections/image/compressed、/camera/camera/color/image_raw/compressed），
#   沒壓縮的 640x480@15 每秒約 14 MB，網路線撐得住但 Foxglove 會卡。
set -uo pipefail
HOST=${JETSON:-orin}
PORT=${PORT:-8765}
SSH_OPTS=(-o ExitOnForwardFailure=yes -o ServerAliveInterval=3 -o ServerAliveCountMax=3 -o ConnectTimeout=5)

# 要先檢查：只有 IPv4 被佔用時，ssh 會只綁 IPv6、不停下來，Foxglove 就可能連到別人那邊
port_used() {
  if command -v ss > /dev/null; then
    ss -Hltn "sport = :$PORT" | grep -q .
  else                                        # macOS 沒有 ss
    lsof -nP -iTCP:"$PORT" -sTCP:LISTEN -t > /dev/null
  fi
}
if port_used; then
  echo "筆電的 $PORT 埠已經有人在聽（另一個 view.sh？Mac 上的模擬用 deploy/mac/down.sh 關），換一個：PORT=8766 $0" >&2
  exit 1
fi

check() {
  local s
  s=$(ssh "${SSH_OPTS[@]}" "$HOST" \
    'docker ps --filter name=^orca-foxglove --format "{{.Status}}"') || return 1
  if [ -z "$s" ]; then
    echo "警告：$HOST 上 foxglove 容器沒在跑（在 Jetson 上 ./up.sh 起服務）" >&2
  fi
  return 0
}

trap 'echo; exit 0' INT TERM
while :; do
  if check; then
    echo "$(date +%T) 已連上 ${HOST}，Foxglove 開 ws://localhost:${PORT}（Ctrl-C 結束）"
    ssh -N "${SSH_OPTS[@]}" -L "$PORT:127.0.0.1:8765" "$HOST"
    echo "$(date +%T) 與 $HOST 斷線，3 秒後重連…" >&2
  else
    echo "$(date +%T) 連不上 ${HOST}，3 秒後重試…" >&2
  fi
  sleep 3
done
