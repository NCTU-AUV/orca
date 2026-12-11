#!/usr/bin/env bash
# 岸上的 QGC 經 Wi-Fi 連飛控，做法同 deploy/rpi：主機上的 mavproxy 佔著飛控的 if00，分給 mavros 和 QGC。在 Jetson 上跑，不用 sudo。
#
#   ./qgc.sh enable     # 安裝並啟用（開機自動跑），fc_adapter 在跑的話會重開成經 mavproxy 連飛控
#   ./qgc.sh disable    # 停用，fc_adapter 改回直接開 if00
#   ./qgc.sh status
#
#   飛控 USB if00 ─> orca-mavproxy（使用者服務）─┬─ udp 127.0.0.1:14551 ─> fc_adapter 的 mavros
#                                               └─ udp 127.0.0.1:14570 ─> orca-qgc-relay（qgc_relay.py）─> Wi-Fi 廣播 :14550 ─> QGC
#   .BIN 照舊走 if02（fc_adapter 容器裡），不經 mavproxy。
#
# - 每台 Jetson 各自決定要不要開：開了就在這台的 .env（不進 git、sync.sh 不動，見 compose.yaml 的 kill_switch）
#   加一行 FCU_URL=udp://127.0.0.1:14551@，compose 的 fc_adapter 讀它；沒有這行就照舊直接開 if00。
#   兩個不能同時開 if00（一個序列埠兩個程式讀，封包會被拆給兩邊），所以啟用、停用都會照順序重開 fc_adapter。
# - 飛控的路徑跟 mavros 一樣讀 ../../src/orca_bridge/config/mavros_serial.yaml 的 fcu_url，換飛控只改那裡，
#   同步後 systemctl --user restart orca-mavproxy。
# - mavproxy 用 pip 裝在 ~/.local/opt/mavproxy（--target，不動 ~/.local 裡別人在用的 pymavlink）。
#   --streamrate=-1：mavproxy 不送 REQUEST_DATA_STREAM，頻率只由飛控參數決定（飛控也設了 MAV1_OPTIONS 4 忽略它）。
#   --no-state：不寫 tlog，長時間跑不會塞滿磁碟。
# - 使用者服務在沒登入時也會跑，帳號要開 linger（同 autostart.sh）。
# - QGC 那邊：筆電連 ORCA_AUV_FR7、開 QGC 就會自動連上；筆電的防火牆要讓 UDP 14550 從 Wi-Fi 那段進來。
#   QGC 的 joystick 要關掉，否則跟 mavros 的搖桿指令打架。
set -euo pipefail
cd "$(dirname "$0")"

MAVPROXY_DIR=$HOME/.local/opt/mavproxy
ENV_FILE=.env
FCU_LINE='FCU_URL=udp://127.0.0.1:14551@'
UNIT_DIR=$HOME/.config/systemd/user
UNITS='orca-mavproxy.service orca-qgc-relay.service'

fcu_device() {
  local dev
  dev=$(sed -n 's|^ *fcu_url: *"serial://\([^:"]*\).*|\1|p' ../../src/orca_bridge/config/mavros_serial.yaml)
  [[ $dev == /dev/* ]] || { echo "讀不到 mavros_serial.yaml 的 fcu_url" >&2; return 1; }
  echo "$dev"
}

# .env 拿掉 FCU_URL 那行（其他設定不動）
drop_fcu_url() { [[ -f $ENV_FILE ]] && sed -i '/^FCU_URL=/d' "$ENV_FILE" || true; }

# fc_adapter 在跑才重開（讀新的 .env），沒在跑就不動，下次 up.sh 或開機時自然會讀到
recreate_fc_adapter() {
  if [[ -n $(docker compose ps -q fc_adapter 2> /dev/null) ]]; then
    echo "重開 fc_adapter（$1）"
    docker compose up -d --no-deps --no-build fc_adapter
  fi
}

case "${1:-}" in
  enable)
    if [[ $(loginctl show-user "$USER" -p Linger --value 2> /dev/null) != yes ]]; then
      echo "這個帳號沒開 linger，沒登入時使用者服務不會跑。要先：sudo loginctl enable-linger $USER" >&2
      exit 1
    fi
    fcu_device > /dev/null
    if [[ ! -f $MAVPROXY_DIR/bin/mavproxy.py ]]; then
      echo "安裝 MAVProxy 到 $MAVPROXY_DIR（要上網）"
      pip3 install -q --target "$MAVPROXY_DIR" MAVProxy
    fi

    mkdir -p "$UNIT_DIR"
    cat > "$UNIT_DIR/orca-mavproxy.service" << EOF
# 由 $PWD/qgc.sh 產生
[Unit]
Description=Orca：mavproxy，飛控 if00 分給 mavros（14551）和 QGC 轉送（14570）

[Service]
ExecStart=$PWD/qgc.sh mavproxy
Restart=always
RestartSec=5

[Install]
WantedBy=default.target
EOF
    cat > "$UNIT_DIR/orca-qgc-relay.service" << EOF
# 由 $PWD/qgc.sh 產生
[Unit]
Description=Orca：mavproxy 和岸上 QGC 之間的 UDP 轉送（Wi-Fi 廣播 14550）

[Service]
ExecStart=/usr/bin/python3 -u $PWD/qgc_relay.py
Restart=always
RestartSec=5

[Install]
WantedBy=default.target
EOF
    systemctl --user daemon-reload

    # 先讓 fc_adapter 放開 if00，再讓 mavproxy 開
    drop_fcu_url
    [[ -s $ENV_FILE && -n $(tail -c1 "$ENV_FILE") ]] && echo >> "$ENV_FILE"   # 最後一行沒換行就補上
    echo "$FCU_LINE" >> "$ENV_FILE"
    recreate_fc_adapter '改經 mavproxy 連飛控'
    systemctl --user enable --now $UNITS
    sleep 3
    "$0" status
    ;;

  disable)
    systemctl --user disable --now $UNITS 2> /dev/null || true
    drop_fcu_url
    recreate_fc_adapter '改回直接開 if00'
    echo '已停用。MAVProxy 留在 '"$MAVPROXY_DIR"'，不要了就整個刪掉'
    ;;

  status)
    for u in $UNITS; do echo "$u：$(systemctl --user is-active "$u")（$(systemctl --user is-enabled "$u" 2> /dev/null || echo 沒裝)）"; done
    if grep -qx "$FCU_LINE" "$ENV_FILE" 2> /dev/null; then
      echo "fc_adapter 經 mavproxy 連飛控（.env 有 $FCU_LINE）"
    else
      echo 'fc_adapter 直接開 if00（.env 沒有 FCU_URL）'
    fi
    echo '--- orca-qgc-relay 最近的紀錄'
    journalctl --user -u orca-qgc-relay -n 5 --no-pager -o cat 2> /dev/null || true
    ;;

  mavproxy)  # orca-mavproxy.service 的 ExecStart
    DEV=$(fcu_device)
    while [[ ! -e $DEV ]]; do echo "等飛控插上：$DEV"; sleep 5; done
    export PYTHONPATH=$MAVPROXY_DIR
    exec python3 "$MAVPROXY_DIR/bin/mavproxy.py" --master="$DEV" --baudrate=115200 \
      --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14570 \
      --streamrate=-1 --no-state --non-interactive
    ;;

  *)
    echo "用法：$0 enable | disable | status" >&2
    exit 2
    ;;
esac
