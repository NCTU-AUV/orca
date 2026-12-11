#!/usr/bin/env bash
# RPi 的一次性設定（要 sudo，在 RPi 上跑）。先在筆電上 deploy/rpi/sync.sh 把程式放上去，再：
#
#   ssh -t rpi workspace/orca/deploy/rpi/setup.sh      # 從筆電跑；-t 才能輸入 sudo 密碼、Wi-Fi 密碼
#
# 可以重複跑：已經做過的步驟會略過或覆蓋成一樣的結果。換飛控時改 .env 的 FCU_DEVICE 再跑一次。
#
#   1. mavproxy.service 的 --master 改成 .env 的 FCU_DEVICE（飛控 USB 的 if00），其他輸出不動：
#      udp:127.0.0.1:14570 給 bcast-relay（使用者層級的服務，轉給 QGC）、udp:127.0.0.1:14551 給 fc_adapter 的 mavros、udpin 14560。
#      改之前備份成 /etc/systemd/system/mavproxy.service.bak.<時間>
#   2. Wi-Fi ORCA_AUV_FR7：第一次 build 映像要上網，有網路時 NTP 也會自己對時。
#      還沒有這個連線設定就建一個（系統層級、開機自動連），密碼在這裡問你，不經過筆電
#   3. 讓筆電免密碼幫 RPi 對時：/usr/local/sbin/orca-set-time（只接受 Unix 秒數）＋ /etc/sudoers.d/orca-set-time。
#      RPi 沒有 RTC 電池，沒網路時開機後的時間是錯的；筆電的 sync.sh 每次同步時順便對時
#   4. mDNS 名稱固定成 rpi.local：hostname 跟兩台 Jetson 一樣是 orca，avahi 預設會跟 Orin 搶 orca.local。
#      筆電的 ssh rpi 有線不通時經 Wi-Fi 找 rpi.local。改之前備份成 /etc/avahi/avahi-daemon.conf.bak.<時間>
set -euo pipefail
cd "$(dirname "$0")"

FCU_DEVICE=$(sed -n 's|^FCU_DEVICE=||p' .env)
[[ $FCU_DEVICE == /dev/serial/by-id/*-if00 ]] || { echo ".env 的 FCU_DEVICE 不對：${FCU_DEVICE:-（沒有）}" >&2; exit 1; }
USER_NAME=$(id -un)

echo '== 1. mavproxy 改接飛控'
UNIT=/etc/systemd/system/mavproxy.service
if [[ ! -f $UNIT ]]; then
  echo "沒有 $UNIT，略過（這台沒裝 mavproxy.service？）" >&2
elif grep -q -- "--master=$FCU_DEVICE " "$UNIT"; then
  echo "已經是 $FCU_DEVICE"
else
  sudo cp -p "$UNIT" "$UNIT.bak.$(date +%Y%m%d_%H%M%S)"
  sudo sed -i "s|--master=[^ ]*|--master=$FCU_DEVICE|" "$UNIT"
  grep -q -- "--master=$FCU_DEVICE " "$UNIT" || { echo "改不到 $UNIT 的 --master，手動看一下" >&2; exit 1; }
  sudo systemctl daemon-reload
  sudo systemctl restart mavproxy.service
  echo "--master 改成 $FCU_DEVICE，已重開 mavproxy"
fi
if [[ ! -e $FCU_DEVICE ]]; then
  echo "（飛控還沒插上：mavproxy 會每 5 秒重試，插上後自己連上）"
fi

echo '== 2. Wi-Fi ORCA_AUV_FR7'
SSID=ORCA_AUV_FR7
if nmcli -t -f NAME con show | grep -qx "$SSID"; then
  echo "已經有連線設定 $SSID"
  sudo nmcli con up "$SSID" || echo "連不上 $SSID（不在範圍內？），之後會自動連" >&2
else
  echo "建立 $SSID 的連線設定，接著會問 Wi-Fi 密碼"
  sudo nmcli --ask device wifi connect "$SSID" name "$SSID"
fi
sudo nmcli con modify "$SSID" connection.autoconnect yes connection.permissions ''

echo '== 3. 對時（筆電免密碼）'
sudo tee /usr/local/sbin/orca-set-time > /dev/null << 'EOF'
#!/bin/sh
# 由 orca 的 deploy/rpi/setup.sh 產生：筆電的 deploy/rpi/sync.sh 經 sudo 呼叫，把時鐘設成給的 Unix 秒數。
# 只接受 1700000000 以後的整數秒，不接受其他參數
case $1 in ''|*[!0-9]*) echo "用法：$0 <Unix 秒數>" >&2; exit 2 ;; esac
[ "$1" -ge 1700000000 ] || { echo "時間太舊：$1" >&2; exit 2; }
exec /usr/bin/date -s "@$1"
EOF
sudo chmod 755 /usr/local/sbin/orca-set-time
TMP=$(mktemp)
echo "$USER_NAME ALL=(root) NOPASSWD: /usr/local/sbin/orca-set-time" > "$TMP"
if sudo visudo -cf "$TMP" > /dev/null; then
  sudo install -m 0440 "$TMP" /etc/sudoers.d/orca-set-time
  echo "$USER_NAME 可以免密碼執行 sudo /usr/local/sbin/orca-set-time"
else
  echo 'sudoers 檢查沒過，沒裝' >&2
fi
rm -f "$TMP"

echo '== 4. mDNS 名稱 rpi.local'
CONF=/etc/avahi/avahi-daemon.conf
if grep -qx 'host-name=rpi' "$CONF"; then
  echo '已經是 rpi.local'
else
  sudo cp -p "$CONF" "$CONF.bak.$(date +%Y%m%d_%H%M%S)"
  sudo sed -i 's/^#\?host-name=.*/host-name=rpi/' "$CONF"
  grep -qx 'host-name=rpi' "$CONF" || { echo "改不到 $CONF 的 host-name，手動看一下" >&2; exit 1; }
  sudo systemctl restart avahi-daemon
  echo 'avahi 改成公告 rpi.local'
fi

echo
echo '== 現況'
echo "mavproxy：$(systemctl is-active mavproxy.service)，bcast-relay（使用者層級）：$(systemctl --user is-active bcast-relay.service)"
nmcli -t -f NAME,DEVICE con show --active
timedatectl show -p NTPSynchronized
cat << 'EOF'

接著：
- QGC：筆電開 QGroundControl 就會經 bcast-relay 連上（UDP 14550）
- 遙控、水池測試：在 RPi 上 cd ~/workspace/orca/deploy/rpi && ./up.sh（第一次要 build 映像，RPi 要能上網）
EOF
