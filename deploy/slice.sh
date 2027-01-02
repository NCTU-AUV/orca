#!/usr/bin/env bash
# 從場次的全程 rosbag 切出一段（例如一次任務），另存成獨立的 .mcap。只有真船有（模擬一次任務一個 bag，不用切）。
#
#   ./slice.sh --match gate_pass_20261120_101500                   目前場次；收工後是最近的場次
#   ./slice.sh --match 'gate_pass_20261120_101500 → 下潛' --duration 10    任務裡的一個步驟
#   ./slice.sh 20261120_093000 --match 'keyboard: #3' --duration 60
#   ./slice.sh --start 10:15 --end 10:18:30
#   ./slice.sh old --match …                                       舊機體的紀錄
#
# - 真船（Jetson）的在筆電上切的是 ./logs.sh 拉回來的紀錄；在 Jetson 上跑就直接切船上的。
# - --match：markers.csv 裡含這段文字的標記，從第一筆切到最後一筆。任務、水池測試、遙控開始和結束都有標記，
#   給它的名稱就是整次（跑完會印出這行指令）。
# - 輸出到 logs/session/<場次>/slices/<名稱>/，Foxglove 直接開裡面的 .mcap。
# - 其他參數（--pad、--name）見 src/orca_session/orca_session/bag_slice.py。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
QUIET=1 start "$@"
not_sim '模擬一次任務一個 bag，不用切。放在哪裡：./logs.sh sim'
if (( ! ${#ARGS[@]} )); then usage_error '要寫切哪一段'; fi
env_slice "${ARGS[@]}"
