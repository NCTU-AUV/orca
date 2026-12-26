#!/usr/bin/env bash
# 看即時畫面（相機、偵測框）。Ctrl-C 結束。只是看，不影響船。
#
#   ./view.sh          真船（Jetson）：Foxglove 開 ws://localhost:8765，斷線會自動重連
#   ./view.sh sim      模擬：Mac 用 Foxglove，Ubuntu 直接開視窗
#   ./view.sh old      舊機體（筆電＋RPi）：直接開視窗，只能在 Ubuntu 筆電上
#
# Foxglove 的 layout：tools/foxglove/orca_mission_v2.json（右上角 layout 選單 → Import from file）。
# 影像選 /detections/image/compressed（畫好偵測框的）。8765 埠被佔用時換一個：PORT=8766 ./view.sh
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"
no_args
env_view
