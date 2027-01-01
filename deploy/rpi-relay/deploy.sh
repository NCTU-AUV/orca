#!/usr/bin/env bash
# 在筆電執行：把 cam_relay 部署到 RPi，並改成開機自動跑 cam-relay（取代 realsense-web）；
# 順便放上拉飛控 .BIN 用的 tools/fc_logs/fc_logs.py（~/workspace/fc-logs/，用 mavproxy-venv 的 pymavlink）。
# 不需要 sudo。套件都裝好了就不重裝。
#
#   ./deploy.sh           部署 fc_logs.py，並部署、啟用 cam-relay
#   ./deploy.sh fc-logs   只部署 fc_logs.py（不動 cam-relay）
#   ./deploy.sh revert    改回開機跑 realsense-web
set -euo pipefail
HOST=${RPI_HOST:-rpi}
DIR="$(cd "$(dirname "$0")" && pwd)"

if [ "${1:-}" = revert ]; then
  ssh "$HOST" 'systemctl --user disable --now cam-relay.service; systemctl --user enable --now realsense-web.service'
  exit 0
fi

ssh "$HOST" 'mkdir -p ~/workspace/fc-logs'
scp -q "$DIR/../../tools/fc_logs/fc_logs.py" "$HOST:workspace/fc-logs/"
if [ "${1:-}" = fc-logs ]; then
  ssh "$HOST" '~/mavproxy-venv/bin/python -c "import pymavlink.mavftp" && echo "fc_logs.py 已部署"'
  exit 0
fi

ssh "$HOST" 'mkdir -p ~/workspace/cam-relay ~/.config/systemd/user'
scp -q "$DIR/cam_relay.py" "$HOST:workspace/cam-relay/"
scp -q "$DIR/cam-relay.service" "$HOST:.config/systemd/user/"
ssh "$HOST" bash -s <<'EOF'
set -e
cd ~/workspace/cam-relay
# 看套件能不能用，不是看 .venv 在不在：上次裝到一半斷網的話，.venv 已經在了，套件還沒有
if ! .venv/bin/python -c 'import cv2, numpy, pyrealsense2' 2> /dev/null; then
  python3 -m venv .venv
  .venv/bin/pip install -q pyrealsense2==2.59.1.11053 numpy opencv-python-headless
fi
systemctl --user daemon-reload
systemctl --user disable realsense-web.service 2>/dev/null || true
systemctl --user enable cam-relay.service
# 要 restart：已經在跑的話 start（enable --now）什麼都不做，還是跑舊的 cam_relay.py
systemctl --user restart cam-relay.service
sleep 4
systemctl --user --no-pager status cam-relay.service | head -15
EOF
