#!/usr/bin/env bash
# 中止：停掉正在控制船的程式（任務、鍵盤操控、水池測試），上鎖，船浮上來。服務、錄影不關。
#
#   ./stop.sh          真船（Jetson），網路線要接著
#   ./stop.sh sim      模擬
#   ./stop.sh old      舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# 網路線拔掉之後這裡停不了，用 kill switch（拿掉磁鐵）。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"
no_args
env_stop
