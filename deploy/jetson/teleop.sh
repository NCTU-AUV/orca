#!/usr/bin/env bash
# Jetson 鍵盤遙控：開遙控就開始錄 rosbag，關掉遙控就停止錄影、場次收尾。
# 在 Jetson 上跑，視窗經 ssh 的 X11 轉發顯示在筆電上：
#
#   ssh -X -t orin workspace/orca/deploy/jetson/teleop.sh                  # 在筆電上跑；-X 轉視窗
#   ssh -X -t orin workspace/orca/deploy/jetson/teleop.sh --gain 0.4       # 參數直接傳給 keyboard.py
#   ssh -X -t orin workspace/orca/deploy/jetson/teleop.sh --draw-hz 10     # 畫面更新頻率，預設 5
#
# 筆電是 Mac 的話用 deploy/mac/jetson_teleop.sh：視窗是 macOS 原生的，不用 X11（它設 ORCA_WINDOW 再跑這個腳本）。
#
# 流程：
#   1. ./up.sh：開場次（或沿用進行中的）、起服務、開始全程錄影、等就緒。錄影確定開始了才開遙控視窗；
#      up.sh 失敗就不開（它剛開的場次也一起收尾），不會有沒錄到的遙控
#   2. 遙控視窗（keyboard.py）。關視窗、Ctrl+Q、終端機 Ctrl-C 都會先送 MANUAL、全 0、上鎖
#   3. 場次收尾（../common.sh 的 session_end）：停止錄影、確認 bag 收尾、存容器輸出、拍結束時的參數快照。
#      遙控前場次就在錄（先跑了 ./up.sh）的話，那個場次一樣在這裡結束。容器不關，下一次 ./teleop.sh 很快
#   4. 拉這個場次的飛控 .BIN 到 <場次>/fc_logs/、算飛控時間對照，再轉成帶 ROS 時間的 CSV、估每顆推進器的推力、
#      電流、轉速（fc_logs/<編號>/thrusters.csv）（session_fc_logs_finish）。
#      上鎖後飛控還會寫 15 秒，會先等檔案不再變大；每解鎖 1 小時的 .BIN 約 170 MB，經 RPi 時約 7 分鐘
#
# - 按鍵、安全機制見 tools/teleop/keyboard.py 檔頭。畫面右上 REC（綠）表示 recorder 在錄。
# - ROS 全部在 Jetson 上（ROS_LOCALHOST_ONLY=1），筆電只負責顯示視窗、送按鍵。網路線要接著。
# - 畫面每次更新都要經 ssh 傳整張圖，所以預設只更新 5 次／秒（--draw-hz）；/auv_control 照樣 20 Hz。
# - ssh 斷線：遙控程式跟著結束，這個腳本照樣把場次收尾（輸出看不到，結果在場次的 info/closed.txt）。
#   遙控來不及送上鎖的話，adapter 0.5 秒收不到指令改送中位、5 秒後上鎖。
# - 行為樹（./mission.sh）在跑時不開：同一時間只能有一個程式發 /auv_control。
# - 一次遙控一個場次（logs/session/<場次>/），開始、結束、M 鍵都有標記。紀錄拉回筆電：deploy/jetson/pull.sh。
# - 收工（關掉所有容器）：./down.sh。
set -euo pipefail
cd "$(dirname "$0")"
source ../common.sh

if [[ -n ${ORCA_WINDOW:-} ]]; then     # Mac 上的視窗在這台的哪個位址（ssh 反向通道），見 deploy/mac/jetson_teleop.sh
  WINDOW=(-e ORCA_WINDOW -v "$PWD/../mac/box:/mac:ro")
  KEYBOARD=/mac/teleop_remote.py
  DRAW_HZ=20                            # 只傳畫圖的指令，不是整張圖
  # 同時只能有一個：連線斷了馬上再開時，上一次可能還沒結束，它收尾時會把這次的錄影停掉。鎖在場次收尾完放開
  exec 9< .
  if ! flock -n 9; then
    echo '上一次遙控還在收尾，等它結束（最多 60 秒）'
    if ! flock -w 60 9; then
      echo '另一個遙控還開著，先關掉它的視窗' >&2
      exit 1
    fi
  fi
else
  XAUTH=${XAUTHORITY:-$HOME/.Xauthority}
  if [[ -z ${DISPLAY:-} ]]; then
    echo '沒有 DISPLAY，開不了遙控視窗。從筆電用 ssh -X 連進來：' \
      'ssh -X -t orin workspace/orca/deploy/jetson/teleop.sh' >&2
    exit 1
  fi
  if [[ ! -f $XAUTH ]]; then
    echo "找不到 ${XAUTH}（X11 轉發的授權）。Jetson 有裝 xauth 嗎（sudo apt install xauth）" >&2
    exit 1
  fi
  WINDOW=(-e DISPLAY -e XAUTHORITY=/tmp/.Xauthority -v "$XAUTH:/tmp/.Xauthority:ro")
  KEYBOARD=/orca/tools/teleop/keyboard.py
  DRAW_HZ=5
fi
if mission_running; then
  echo '行為樹還在跑，先 ./stop.sh（同一時間只能有一個程式發 /auv_control）' >&2
  exit 1
fi
RUN=teleop_$(date +%Y%m%d_%H%M%S)    # 標記裡的名稱

BEFORE=$(session_current)
if ! ./up.sh < /dev/null; then
  # up.sh 開了新場次、起了 recorder 才失敗（例如飛控沒連上）：沒有遙控，這個場次也收掉
  if [[ -n $(session_current) && $(session_current) != "$BEFORE" ]]; then
    echo '沒有開遙控，剛開的場次收尾' >&2
    session_end teleop.sh 'up.sh 失敗，沒有開遙控（teleop.sh）' < /dev/null || true
  fi
  exit 1
fi

# Ctrl-C、ssh 斷線（SIGHUP）時這個腳本不能跟著結束：要等遙控收尾（上鎖）完，接著停止錄影。
# trap 成指令（不是 ''）：子程式的訊號處理會回到預設，遙控照樣收到 Ctrl-C。
# 斷線後印不出東西，不讓 set -e 因此中斷收尾
trap ':' INT TERM HUP
# 後面的 "$@" 可以覆寫 --draw-hz（argparse 取最後一個）。
# network_mode: host，容器跟 Jetson 同一個 hostname，ssh 給的 DISPLAY（localhost:10.0）與授權直接能用
status=0
docker compose --profile tools run --rm --no-deps \
  -e ORCA_GIT="$(session_git_version)" "${WINDOW[@]}" \
  gui_tools python3 "$KEYBOARD" --run-name "$RUN" --draw-hz "$DRAW_HZ" "$@" \
  || status=$?
set +e

echo
echo '遙控結束，停止錄影'
if mission_running; then
  echo '行為樹在跑，場次不結束、錄影繼續（收工用 ./down.sh）' >&2
  exit "$status"
fi
if session_end teleop.sh "遙控結束（teleop.sh，${RUN}）" < /dev/null; then
  # 拉飛控紀錄要好幾分鐘，不擋下一次遙控。已經有人在等的話這次不拉：兩邊會搶飛控的同一個序列埠
  exec 9<&-
  if [[ -n ${ORCA_WINDOW:-} ]] && sleep 1 && ! flock -n . true; then
    echo "下一次遙控已經開始，$SESSION 的飛控 .BIN 還沒拉。飛控上鎖時用 ./fc_logs.sh fetch $SESSION 再拉" \
      | tee -a "$SESSION_ROOT/$SESSION/info/closed.txt" >&2
  else
    session_fc_logs_finish "$SESSION" < /dev/null
  fi
  echo "場次 $SESSION 結束。紀錄拉回筆電：deploy/jetson/pull.sh；收工（關掉所有容器）：./down.sh"
fi
exit "$status"
