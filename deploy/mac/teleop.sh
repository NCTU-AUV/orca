#!/usr/bin/env bash
# 模擬的鍵盤操控：tools/teleop/keyboard.py 在容器裡跑，視窗是 macOS 原生的。先起模擬（./run.sh），再另開終端機跑：
#   ./teleop.sh
#   ./teleop.sh --gain 0.5 --max-depth 1.2    # 參數直接傳給 keyboard.py
# 按鍵見 keyboard.py 檔頭。MANUAL 模式推進器不出力，要先按 2 或 3 切模式。
#
# 視窗是 host/teleop_window.m（第一次跑、改過之後自動編譯），容器裡由 box/teleop_remote.py 接過去。
# 只給模擬用。實機（Jetson）用 ./jetson_teleop.sh，才會錄影、收尾場次。
set -euo pipefail
cd "$(dirname "$0")"
source ./common.sh
source ./window.sh

if [[ -z $(docker compose ps -q --status running fc_adapter) ]]; then
  echo '模擬沒在跑：先在另一個終端機跑 deploy/mac/run.sh' >&2
  exit 1
fi
# 同一時間只能有一個程式發 /auv_control。兩個一起發會互搶，其中一個當掉時，看門狗也因為另一個還在發而不會上鎖
RUNNING=$(docker ps --no-trunc --filter label=com.docker.compose.project=orca-sitl \
  --filter label=com.docker.compose.oneoff=True --format '{{.Command}}')       # docker compose run 開的那些在跑什麼
if [[ $RUNNING == *'/entrypoint.sh mission '* ]]; then echo '行為樹還在跑，等它結束再開' >&2; exit 1; fi
if [[ $RUNNING == */teleop_remote.py* ]]; then echo '另一個 teleop 還開著，先關掉它的視窗' >&2; exit 1; fi

open_window
ORCA_WINDOW=host.docker.internal:$WINDOW_PORT \
  docker compose run --rm -e ORCA_WINDOW gui_tools python3 /mac/teleop_remote.py "$@"
