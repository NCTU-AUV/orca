#!/usr/bin/env bash
# 在目前場次插一筆標記：錄進 rosbag（/session/marker），也寫進 <場次>/markers.csv。
# 事後用來找段落，或用 ./slice.sh --match 切出來。只有真船有。
#
#   ./mark.sh surge 0.4 第 2 趟          真船（Jetson）
#   ./mark.sh old surge 0.4 第 2 趟      舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# 鍵盤操控時按 M 也會插標記（內容是編號）。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
QUIET=1 start "$@"
not_sim '標記只有真船有'
if (( ! ${#ARGS[@]} )); then usage_error '要寫標記的內容'; fi
env_mark "${ARGS[@]}"
