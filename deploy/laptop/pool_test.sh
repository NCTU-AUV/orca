#!/usr/bin/env bash
# 跑水池測試腳本（tools/pool_tests/water_*.py），在 fc_adapter 容器裡執行：
#
#   ./pool_test.sh water_depth            # 定深，預設 0.15 → 0.20 → 0.10 m
#   ./pool_test.sh water_depth 0.1 0.2    # 後面的參數直接傳給腳本
#   ./pool_test.sh water_heading 45 0
#   ./pool_test.sh water_mission
#   ./pool_test.sh water_sysid surge --amps 0.15   # 校正模擬參數的固定動作，段落與參數見腳本檔頭
#
# - 要先 ./up.sh（有場次、fc_adapter 在跑）。CSV 寫到 logs/session/<場次>/pool_tests/。
# - 開始、結束都會插標記，開始的標記帶程式版本（commit，有未提交的修改加 +dirty）。
#   直接用 docker compose exec 跑的話，標記裡的版本是「未知」。
# - 中止：Ctrl-C。關掉終端機、ssh 連線結束也會中止：上鎖，船浮上來。
# - 網路線被拔掉時 sshd 可能很久才發現斷線，這段時間測試照樣繼續。用 kill switch，或重新連上後在這個資料夾跑：
#     docker compose exec -T fc_adapter pkill -TERM -f /orca/tools/pool_tests/
set -euo pipefail
cd "$(dirname "$0")"
source ../common.sh

name=${1:-}
if [[ -z $name || $name == water_common || ! -f ../../tools/pool_tests/$name.py ]]; then
  echo "用法：$0 <腳本> [參數...]，腳本：$(cd ../../tools/pool_tests && ls water_*.py | grep -v water_common \
    | sed 's/\.py$//' | tr '\n' ' ')" >&2
  exit 2
fi
shift
if ! service_running fc_adapter || [[ -z $(session_current) ]]; then
  echo '沒有進行中的場次或 fc_adapter 沒在跑，先 ./up.sh' >&2
  exit 1
fi
# 終端機關掉、ssh 斷線時容器裡的程式不會收到訊號，會繼續開船，所以由這裡送 SIGTERM 給它，讓它收尾（上鎖）。
# docker compose exec 放背景再 wait：放前景的話，bash 要等它結束才執行 trap，而 ssh -t 直接跑這個腳本時
# SIGHUP 只送給這個腳本，docker compose exec 不會跟著結束。<&0：背景的指令預設讀不到終端機（等 Enter 要用）
stop=0
status=0
trap 'stop=1' HUP INT TERM
docker compose exec -e ORCA_GIT="$(session_git_version)" fc_adapter \
  /entrypoint.sh python3 "/orca/tools/pool_tests/$name.py" "$@" <&0 &
wait $! || status=$?
if (( stop )); then
  docker compose exec -T fc_adapter pkill -TERM -f "/orca/tools/pool_tests/$name.py" \
    < /dev/null > /dev/null 2>&1 || true
  wait || true        # 等它收尾完
fi
exit "$status"
