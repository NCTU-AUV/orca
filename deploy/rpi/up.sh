#!/usr/bin/env bash
# RPi：開場次（或沿用）、起服務、開始全程錄影，等飛控、錄影就緒。在 RPi 上跑。
# 飛控經主機上的 mavproxy.service 連（QGC 同時能用，見 compose.yaml 檔頭），mavproxy 由 setup.sh 設定。
# 起的服務：fc_adapter、recorder（全程 rosbag）、marker_log（標記）、foxglove；KILL_SWITCH=1 時加 kill_switch。
# 映像不存在或過期才 build；沒重 build 的話，已經在跑的容器不動（不重開，mavros 的連線不會斷）。
#
#   ./up.sh            # 自動判斷要不要 build
#   ./up.sh --build    # 不管指紋，全部重 build
#
# - 場次的規則（沿用、補救沒收尾的上一個場次）同 deploy/jetson，寫在 ../common.sh 的 session_begin。
# - 時鐘：RPi 沒有 RTC 電池，沒網路時開機後的時間是錯的，場次名稱、bag、標記的時間都會跟著錯。
#   時鐘沒同步過（NTP 沒對上，這次開機也沒經筆電的 sync.sh 對時）就不開場次。
# - 第一次 build 要下載 ROS 套件（RPi 要連上 Wi-Fi ORCA_AUV_FR7，見 setup.sh），約 20～30 分鐘。
# - 新場次記下飛控 SD 卡上已有的 .BIN（info/fc_logs_start.txt），收尾時（down.sh、teleop.sh）只拉這個場次新增的。
#   經飛控 USB 的第二個序列埠（if02），在 fc_adapter 容器裡跑（../common.sh 的 fc_logs）。
set -euo pipefail
cd "$(dirname "$0")"
source ../../docker/build-hash.sh
source ../common.sh

# 霍爾感測器（GPIO17）接好、確認過讀值（放上磁鐵 0、拿開 1）後改成 1。
# 沒接時 GPIO17 的下拉讓它讀 0（= 正常），起了也只是假的「正常」，所以先不起
KILL_SWITCH=${KILL_SWITCH:-0}

SERVICES=(fc_adapter recorder marker_log foxglove)
(( KILL_SWITCH )) && SERVICES+=(kill_switch)

FORCE=0
case "${1:-}" in
  '') ;;
  --build) FORCE=1 ;;
  *) echo "用法：$0 [--build]" >&2; exit 2 ;;
esac

# ---------- 時鐘 ----------

# 筆電的 sync.sh（settime）對時後寫下當時的開機 ID；NTP 對上了也算
clock_ok() {
  [[ $(timedatectl show -p NTPSynchronized --value 2> /dev/null) == yes ]] && return 0
  [[ -f ~/.orca-clock-set && $(cat ~/.orca-clock-set) == $(cat /proc/sys/kernel/random/boot_id) ]]
}
if [[ -z $(session_current) ]] && ! clock_ok; then
  echo "RPi 的時鐘沒對過（現在顯示 $(date '+%F %T')），紀錄的時間會錯。在筆電上跑 deploy/rpi/sync.sh 對時" \
    '（只對時：deploy/rpi/sync.sh --time），或讓 RPi 連上 Wi-Fi。確定不管時間：ORCA_IGNORE_CLOCK=1 ./up.sh' >&2
  [[ ${ORCA_IGNORE_CLOCK:-0} == 1 ]] || exit 1
fi

# ---------- 映像 ----------

RECREATE=0
if need_build orca-base "$ORCA_BASE_HASH"; then
  docker compose build fc_adapter                   # 所有服務共用 orca-base
  RECREATE=1
fi

# ---------- 場次 ----------

session_begin

if (( RECREATE )); then
  docker compose up -d "${SERVICES[@]}"             # 映像或設定換了的容器重開，其他不動
else
  docker compose up -d --no-recreate "${SERVICES[@]}"
fi

wait_for '飛控連線' 60 '飛控的 USB 插好了嗎（ls /dev/serial/by-id/，跟 .env 的 FCU_DEVICE 一樣嗎）？'\
'mavproxy 在跑嗎（systemctl status mavproxy）？看 docker compose logs fc_adapter' fcu_connected
if (( KILL_SWITCH )); then
  wait_for 'kill switch' 30 '看 docker compose logs kill_switch' has_topic /kill_switch
fi
wait_for '開始錄影' 30 '看 docker compose logs recorder' session_recording "$SESSION"

session_after_ready
if (( NEW )); then
  if session_fc_logs_start "$SESSION"; then
    echo "飛控 SD 卡上已有 $(wc -l < "$SESSION_ROOT/$SESSION/info/fc_logs_start.txt") 個 .BIN，收尾時只拉這個場次新增的"
  else
    echo '列不出飛控 SD 卡上的 .BIN，收尾時不會自動拉。飛控 USB 的 if02 在嗎（ls /dev/serial/by-id/）？' \
      '有別的程式開著它嗎？' >&2
  fi
  session_mark up.sh "場次 $SESSION 開始（$(session_git_version)）" > /dev/null \
    || echo '「場次開始」的標記沒發出去，看 docker compose logs marker_log' >&2
fi
echo "場次 $SESSION 錄影中。水池測試用 ./pool_test.sh，收工用 ./down.sh"
