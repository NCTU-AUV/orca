#!/usr/bin/env bash
# 紀錄：把船上的拉回這台電腦，印出放在哪裡。只複製，不會刪船上的。
#
#   ./logs.sh                    真船（Jetson）最近的一次；中斷了再跑一次會接著傳
#   ./logs.sh all                全部（拉過的不重傳）
#   ./logs.sh 20261203_101500    指定一次
#   ./logs.sh sim                模擬的紀錄放在哪裡（本來就在這台電腦上）
#   ./logs.sh old                舊機體的紀錄放在哪裡（同上）
#
# .mcap 用 Foxglove 開，layout：tools/foxglove/orca_mission_v2.json。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"
WHICH=${ARGS[0]:-latest}
if (( ${#ARGS[@]} > 1 )); then usage_error "一次只能指定一個：${ARGS[*]}"; fi
if [[ $TARGET != real && ${#ARGS[@]} -gt 0 ]]; then
  usage_error "$TARGET 的紀錄本來就在這台電腦上，不用指定要拉哪一次"
fi
if ! [[ $WHICH == all || $WHICH == latest || $WHICH =~ ^[0-9]{8}_[0-9]{6}$ ]]; then
  usage_error "要寫 all、latest，或像 20261203_101500 這樣的名稱：$WHICH"
fi
env_logs "$WHICH"
