#!/usr/bin/env bash
# Jetson 開機自動起服務（相機、偵測、飛控、kill switch、放球機構、標記、設備檢查、foxglove），用 systemd 的使用者服務 orca.service。
#
#   ./autostart.sh enable     # 安裝並啟用（不用 sudo）
#   ./autostart.sh disable    # 停用（不關掉已經在跑的容器）
#   ./autostart.sh status
#
# - 開機只起服務、不開場次、不錄影，跟 ./up.sh 一樣。開機就起好，相機、偵測（TensorRT 引擎已載入）、飛控連線
#   都已經就緒，不用再等。
# - 映像、TensorRT 引擎要先用 ./up.sh 準備好；開機時不 build、不轉引擎。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"
if [[ $TARGET != real ]]; then usage_error '只有真船（Jetson）用得到'; fi
if [[ ${#ARGS[@]} != 1 || ! ${ARGS[0]} =~ ^(enable|disable|status)$ ]]; then usage_error '要寫 enable、disable 或 status'; fi
env_autostart "${ARGS[0]}"
