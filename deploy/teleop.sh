#!/usr/bin/env bash
# 鍵盤操控。Mac、Ubuntu 筆電都是同一個指令：
#
#   ./teleop.sh                    真船（Jetson）：起服務、開始錄影，再開視窗；關掉視窗就收尾
#   ./teleop.sh sim                模擬：沒開的話自動開 Gazebo，等飛控就緒再開視窗
#   ./teleop.sh sim --world pool   換場地：pool 空池、qual 資格賽（預設）、final 決賽
#   ./teleop.sh old                舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# 選項：
#   --gain 0.4         一開始的力道，0.1～1.0（預設 0.3）
#   --max-depth 0.5    按 H 定深時最深到幾公尺（預設：真船 0.25、模擬 1.2）
#   --draw-hz 10       畫面每秒更新幾次
#   --no-camera        只有真船（Jetson）：沒接相機時用，不起相機和偵測，也不等它們
#   只有模擬：--world、--seed <數字|random>、--start <drop|drum|before_drop|flare|flare_avoid>、--no-gui（不開 Gazebo 視窗）
#
# 視窗裡：Z 歸零 → 3 定深（或 2 穩定姿態）→ Enter 解鎖。W/S 前後、A/D 左右、Q/E 轉向、R/F 上下，空白鍵上鎖。
# 其他按鍵、安全機制見 tools/teleop/keyboard.py 檔頭。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"

KEYS=()
set -- ${ARGS[@]+"${ARGS[@]}"}
while (( $# )); do
  case $1 in
    --gain|--max-depth|--draw-hz)
      need_value "$@"
      is_number "$2" || usage_error "$1 要是數字：$2"
      KEYS+=("$1" "$2")
      shift 2 ;;
    --no-camera)
      if [[ $TARGET != real ]]; then usage_error '--no-camera 只有真船（Jetson）能用'; fi
      KEYS+=("$1")
      shift ;;
    *)
      sim_option "$@" || usage_error "不認識的參數：$1"
      shift "$USED" ;;
  esac
done

env_teleop ${KEYS[@]+"${KEYS[@]}"}
