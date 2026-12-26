#!/usr/bin/env bash
# 跑水池測試腳本（tools/pool_tests/water_*.py），在 fc_adapter 容器裡執行。要先 ./up.sh --record（起服務、開始錄影）。
#
#   ./pool_test.sh water_depth            # 定深，預設 0.15 → 0.20 → 0.10 m
#   ./pool_test.sh water_depth 0.1 0.2    # 後面的參數直接傳給腳本
#   ./pool_test.sh water_heading 45 0
#   ./pool_test.sh water_mission
#   ./pool_test.sh water_sysid surge --amps 0.15   # 校正模擬參數的固定動作，段落與參數見腳本檔頭
#   ./pool_test.sh water_dive --hold 0.2           # 沒有深度計時量下潛、壓深要多少推力（只有 Jetson，要 kill switch）
#   ./pool_test.sh --bg water_qual --countdown 60  # 沒有深度計時拍資格影片，在背景跑，倒數時拔線（只有 Jetson）
#   ./pool_test.sh old water_depth                 # 舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# - CSV 寫到 logs/session/<場次>/pool_tests/。
# - 開始、結束都會插標記，開始的標記帶程式版本（commit，有未提交的修改加 +dirty）。
#   直接用 docker compose exec 跑的話，標記裡的版本是「未知」。
# - --bg：在 fc_adapter 容器裡背景執行，不等 Enter，拔掉網路線也繼續跑。只有支援 --yes 的腳本能用。輸出存在 CSV 旁邊的
#   .out，這裡接著顯示（Ctrl-C 只停止顯示）。中止：./stop.sh。以下是沒加 --bg 的情況：
# - 中止：Ctrl-C。關掉終端機、ssh 連線結束也會中止：上鎖，船浮上來。
# - 網路線被拔掉時 sshd 可能很久才發現斷線，這段時間測試照樣繼續。用 kill switch，或重新連上後 ./stop.sh。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"
not_sim '模擬裡跑水池測試腳本的方法見 docs/sim/README.md'
set -- ${ARGS[@]+"${ARGS[@]}"}
OPTS=()
if [[ ${1:-} == --bg ]]; then OPTS+=(--bg); shift; fi
NAME=${1:-}
TESTS=$ROOT/tools/pool_tests
if [[ -z $NAME || $NAME == water_common || ! -f $TESTS/$NAME.py ]]; then
  usage_error "要寫跑哪一支：$(cd "$TESTS" && printf '%s\n' water_*.py | grep -v water_common | sed 's/\.py$//' | tr '\n' ' ')"
fi
if (( ${#OPTS[@]} )) && ! grep -q "'--yes'" "$TESTS/$NAME.py"; then usage_error "$NAME 不能在背景跑（沒有 --yes）"; fi
env_pool_test ${OPTS[@]+"${OPTS[@]}"} "$@"
