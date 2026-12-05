#!/usr/bin/env bash
# Jetson 收工：把目前場次收尾，再關掉所有容器。代替 docker compose down。在 Jetson 上跑。
#
#   ./down.sh
#
# 依序：
#   1. 場次收尾（../common.sh 的 session_end）：插「場次結束」標記、停 recorder 並確認每個 bag 都有正常收尾、
#      存場次期間各容器（含最後一次任務 orca-mission）的終端輸出、拍結束時的飛控參數快照，刪掉 logs/session/current
#   2. 拉這個場次的飛控 .BIN 到 <場次>/fc_logs/（飛控 USB 的 if02，MAVFTP），再從 bag 算飛控開機時間 → ROS 時間的
#      對照（info/fc_time.csv），再轉成 CSV、估每顆推進器（session_fc_logs_finish）。飛控要上鎖
#   3. docker compose down（所有 profile 的容器）
#
# ./teleop.sh 關掉遙控時已經做過第 1、2 步（場次已結束），這時只關容器。
#
# 任務還在跑（船可能在水裡）時不做，先 ./stop.sh。
# 開機自動啟動（./autostart.sh enable）的話，下次開機服務會再起來；收工後不想要它們跑就關機。
set -euo pipefail
cd "$(dirname "$0")"
source ../common.sh

MISSION=orca-mission
if [[ $(docker inspect -f '{{.State.Running}}' "$MISSION" 2> /dev/null) == true ]]; then
  echo '任務還在跑（船可能在水裡），先 ./stop.sh' >&2
  exit 1
fi

echo '1. 場次收尾'
if ! session_end down.sh '用 down.sh 收尾'; then
  echo '沒有進行中的場次，直接關掉所有容器'
  docker compose --profile '*' down
  docker rm "$MISSION" > /dev/null 2>&1 || true
  exit 0
fi

echo '2. 飛控的 .BIN、時間對照'
session_fc_logs_finish "$SESSION"

echo '3. 關掉所有容器'
docker compose --profile '*' down
docker rm "$MISSION" > /dev/null 2>&1 || true
echo "場次 $SESSION 結束。紀錄拉回筆電：在筆電上跑 deploy/jetson/pull.sh"
