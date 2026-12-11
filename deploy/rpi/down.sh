#!/usr/bin/env bash
# RPi 收工：把目前場次收尾，再關掉所有容器。代替 docker compose down。在 RPi 上跑。
# 主機上的 mavproxy（QGC 用）不受影響。
#
#   ./down.sh
#
# 依序：
#   1. 場次收尾（../common.sh 的 session_end）：插「場次結束」標記、停 recorder 並確認每個 bag 都有正常收尾、
#      存場次期間各容器的終端輸出、拍結束時的飛控參數快照，刪掉 logs/session/current
#   2. 拉這個場次的飛控 .BIN 到 <場次>/fc_logs/（飛控 USB 的 if02，MAVFTP），再從 bag 算飛控開機時間 → ROS 時間的
#      對照（info/fc_time.csv），再轉成 CSV、估每顆推進器（session_fc_logs_finish）。飛控要上鎖
#   3. docker compose down（所有 profile 的容器）
#
# ./teleop.sh 關掉遙控時已經做過第 1、2 步（場次已結束），這時只關容器。
#
# 容器設了 restart: unless-stopped，沒用 down.sh 關掉就重開機的話，下次開機會自己起來。
set -euo pipefail
cd "$(dirname "$0")"
source ../common.sh

echo '1. 場次收尾'
if ! session_end down.sh '用 down.sh 收尾'; then
  echo '沒有進行中的場次，直接關掉所有容器'
  docker compose --profile '*' down
  exit 0
fi

echo '2. 飛控的 .BIN、時間對照'
session_fc_logs_finish "$SESSION"

echo '3. 關掉所有容器'
docker compose --profile '*' down
echo "場次 $SESSION 結束。紀錄拉回筆電：在筆電上跑 deploy/rpi/pull.sh"
