#!/usr/bin/env bash
# 收工：全部關掉。真船會先把這次的紀錄收尾（停止錄影、拉飛控紀錄），所以不要直接 docker compose down。
#
#   ./down.sh          真船（Jetson）
#   ./down.sh sim      模擬
#   ./down.sh old      舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# 真船有任務或鍵盤操控在跑時不關，先 ./stop.sh。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"
no_args
env_down
