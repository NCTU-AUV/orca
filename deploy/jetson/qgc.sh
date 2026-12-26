#!/usr/bin/env bash
# 不是給人跑的（開關 QGC 用 deploy/qgc.sh）：orca-mavproxy.service 用「qgc.sh mavproxy」起它，佔著飛控的 if00，分給 mavros 和 QGC。
# 檔名、參數寫在各台 Jetson 已經安裝的服務檔裡，改名的話那些 Jetson 要重跑一次 deploy/qgc.sh enable，不然飛控會連不上。
#
# --streamrate=-1：mavproxy 不送 REQUEST_DATA_STREAM，頻率只由飛控參數決定（飛控也設了 MAV1_OPTIONS 4 忽略它）。
# --no-state：不寫 tlog，長時間跑不會塞滿磁碟。
set -euo pipefail
cd "$(dirname "$0")"
source ./services.sh
if [[ ${1:-} != mavproxy ]]; then echo '開關 QGC 用 deploy/qgc.sh enable｜disable｜status' >&2; exit 2; fi

DEV=$(fcu_device)
while [[ ! -e $DEV ]]; do echo "等飛控插上：$DEV"; sleep 5; done
export PYTHONPATH=$MAVPROXY_DIR
exec python3 "$MAVPROXY_DIR/bin/mavproxy.py" --master="$DEV" --baudrate=115200 \
  --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14570 \
  --streamrate=-1 --no-state --non-interactive
