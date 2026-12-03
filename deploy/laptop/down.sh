#!/usr/bin/env bash
# 實機收工：把目前場次收尾，再關掉所有容器。代替 docker compose down。
#
#   ./down.sh
#
# 依序：
#   1. 場次收尾（../common.sh 的 session_end）：插「場次結束」標記、停 recorder 並確認每個 bag 都有正常收尾、
#      存場次期間各容器的終端輸出（containers.log）、拍結束時的飛控參數快照，刪掉 logs/session/current
#   2. 拉飛控的 DataFlash（.BIN）到 <場次>/fc_logs/（經 RPi，用 MAVFTP，約 400 KiB/s：每解鎖 1 小時約 7 分鐘），
#      再從 bag 算飛控開機時間 → ROS 時間的對照（info/fc_time.csv）。飛控要上鎖
#   3. docker compose down（所有 profile 的容器）
#
# ./teleop.sh 關掉遙控時已經做過第 1 步（場次已結束），這時只關容器；那個場次的 .BIN 用 ./fc_logs.sh fetch <場次> 拉。
#
# 直接 docker compose down、斷電的話，下一次 ./up.sh 會發現上一個場次沒收尾，補做還能補的部分。
set -euo pipefail
cd "$(dirname "$0")"
source ../common.sh

echo '1. 場次收尾'
if ! session_end down.sh '用 down.sh 收尾'; then
  echo '沒有進行中的場次，直接關掉所有容器'
  docker compose --profile '*' down
  exit 0
fi

echo '2. 飛控的 .BIN'
if ! session_fc_logs_fetch "$SESSION"; then
  echo "  沒拉完。之後（飛控上鎖、RPi 連得上時）用 ./fc_logs.sh fetch $SESSION 再拉" >&2
fi
echo '  飛控時間對照'
session_fc_time "$SESSION" || echo "  沒算成功，之後用 ./fc_logs.sh time $SESSION 再算" >&2

echo '3. 關掉所有容器'
docker compose --profile '*' down
echo "場次 $SESSION 結束。切出某一段：./slice.sh $SESSION --match <標記的文字>"
