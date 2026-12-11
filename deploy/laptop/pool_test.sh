#!/usr/bin/env bash
# 跑水池測試腳本（tools/pool_tests/water_*.py），在 fc_adapter 容器裡執行：
#
#   ./pool_test.sh water_depth            # 定深，預設 0.15 → 0.20 → 0.10 m
#   ./pool_test.sh water_depth 0.1 0.2    # 後面的參數直接傳給腳本
#   ./pool_test.sh water_heading 45 0
#   ./pool_test.sh water_mission
#   ./pool_test.sh water_sysid surge --amps 0.15   # 校正模擬參數的固定動作，段落與參數見腳本檔頭
#   ./pool_test.sh --bg water_qual --countdown 60  # 背景跑（下水後 Wi-Fi 斷線也不影響），只有支援 --yes 的腳本
#   ./pool_test.sh --stop                          # 中止背景（或前景）的測試：送 SIGINT，收尾上鎖
#
# --bg：腳本加上 --yes（不等 Enter）在 fc_adapter 容器裡背景執行，輸出寫到
#   logs/session/<場次>/pool_tests/<腳本>_<時間>.out，這裡接著顯示；Ctrl-C 只停止顯示，不影響測試。
#
# - 要先 ./up.sh（有場次、fc_adapter 在跑）。CSV 寫到 logs/session/<場次>/pool_tests/。
# - 開始、結束都會插標記，開始的標記帶程式版本（commit，有未提交的修改加 +dirty）。
#   直接用 docker compose exec 跑的話，標記裡的版本是「未知」。
set -euo pipefail
cd "$(dirname "$0")"
source ../common.sh

bg=0
case ${1:-} in
  --bg) bg=1; shift ;;
  --stop)
    if docker compose exec -T fc_adapter pkill -INT -f '/orca/tools/pool_tests/water_' 2> /dev/null; then
      echo '已送出中止，測試會收尾上鎖'
    else
      echo '沒有測試在跑'
    fi
    exit 0 ;;
esac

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
if docker compose exec -T fc_adapter pgrep -f '/orca/tools/pool_tests/water_' > /dev/null 2>&1; then
  echo '已經有測試在跑（./pool_test.sh --stop 中止）' >&2
  exit 1
fi
if (( bg )); then
  if ! grep -q "'--yes'" "../../tools/pool_tests/$name.py"; then
    echo "$name 不支援背景執行（沒有 --yes）" >&2
    exit 2
  fi
  session=$(session_current)
  out=pool_tests/${name}_$(date +%Y%m%d_%H%M%S).out
  mkdir -p "$SESSION_ROOT/$session/pool_tests"
  docker compose exec -d -e ORCA_GIT="$(session_git_version)" -e PYTHONUNBUFFERED=1 fc_adapter \
    /entrypoint.sh bash -c 'out=$1; shift; exec python3 "$@" > "$out" 2>&1' _ \
    "/sessions/$session/$out" "/orca/tools/pool_tests/$name.py" --yes "$@"
  echo "$name 已在背景啟動，可以拔線、放船下水。"
  echo "  中止：./pool_test.sh --stop　　輸出：$SESSION_ROOT/$session/$out"
  echo '以下是輸出（Ctrl-C 只停止顯示，不影響測試）：'
  echo
  sleep 1
  exec tail -n +1 -F "$SESSION_ROOT/$session/$out"
fi
exec docker compose exec -e ORCA_GIT="$(session_git_version)" fc_adapter \
  /entrypoint.sh python3 "/orca/tools/pool_tests/$name.py" "$@"
