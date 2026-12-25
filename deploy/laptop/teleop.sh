#!/usr/bin/env bash
# 實機鍵盤遙控：開遙控就開始錄 rosbag，關掉遙控就停止錄影、場次收尾。
#
#   ./teleop.sh                               # GAIN 0.3
#   ./teleop.sh --gain 0.4 --max-depth 0.5    # 參數直接傳給 keyboard.py
#
# 流程：
#   1. ./up.sh：開場次（或沿用進行中的）、起服務、開始全程錄影、等就緒。錄影確定開始了才開遙控視窗；
#      up.sh 失敗就不開（它剛開的場次也一起收尾），不會有沒錄到的遙控
#   2. 遙控視窗（keyboard.py）。關視窗、Ctrl+Q、終端機 Ctrl-C 都會先送 MANUAL、全 0、上鎖
#   3. 場次收尾（../common.sh 的 session_end）：停止錄影、確認 bag 收尾、存容器輸出、拍結束時的參數快照。
#      遙控前場次就在錄（先跑了 ./up.sh）的話，那個場次一樣在這裡結束。容器不關，下一次 ./teleop.sh 很快
#
# - 按鍵、安全機制見 tools/teleop/keyboard.py 檔頭。畫面右上 REC（綠）表示 recorder 在錄。
# - 同一時間只能有一個程式發 /auv_control：行為樹在跑時不開。
# - 一次遙控一個場次（logs/session/<場次>/），開始、結束、M 鍵都有標記。
# - 飛控的 .BIN 不在這裡拉（要好幾分鐘），結束時會印出指令（./fc_logs.sh fetch <場次>）。
# - 收工（關掉所有容器）：./down.sh。
set -euo pipefail
cd "$(dirname "$0")"
source ../common.sh

if [[ -z ${DISPLAY:-} ]]; then
  echo '沒有 DISPLAY，開不了遙控視窗。在筆電的桌面終端機裡跑' >&2
  exit 1
fi
if mission_running; then
  echo '行為樹還在跑（同一時間只能有一個程式發 /auv_control）' >&2
  exit 1
fi
RUN=teleop_$(date +%Y%m%d_%H%M%S)    # 標記裡的名稱

BEFORE=$(session_current)
if ! ./up.sh; then
  # up.sh 開了新場次、起了 recorder 才失敗（例如飛控沒連上）：沒有遙控，這個場次也收掉
  if [[ -n $(session_current) && $(session_current) != "$BEFORE" ]]; then
    echo '沒有開遙控，剛開的場次收尾' >&2
    session_end teleop.sh 'up.sh 失敗，沒有開遙控（teleop.sh）' || true
  fi
  exit 1
fi

xhost +SI:localuser:root > /dev/null      # 讓容器（root）開視窗
# Ctrl-C、關終端機時這個腳本不能跟著結束：要等遙控收尾（上鎖）完，接著停止錄影。
# trap 成指令（不是 ''）：子程式的訊號處理會回到預設，遙控照樣收到 Ctrl-C。
# 之後關了終端機的話印不出東西，不讓 set -e 因此中斷收尾
trap ':' INT TERM HUP
status=0
docker compose run --rm -e ORCA_GIT="$(session_git_version)" gui_tools \
  python3 /orca/tools/teleop/keyboard.py --run-name "$RUN" "$@" || status=$?
set +e

echo
echo '遙控結束，停止錄影'
if mission_running; then
  echo '行為樹在跑，場次不結束、錄影繼續（收工用 ./down.sh）' >&2
  exit "$status"
fi
if session_end teleop.sh "遙控結束（teleop.sh，${RUN}）"; then
  echo "場次 $SESSION 結束。飛控的 .BIN：./fc_logs.sh fetch ${SESSION}；收工（關掉所有容器）：./down.sh"
fi
exit "$status"
