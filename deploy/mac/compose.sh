#!/usr/bin/env bash
# 對模擬下 docker compose 指令，在哪個資料夾跑都可以：
#   deploy/mac/compose.sh logs -f simulator
#   deploy/mac/compose.sh exec fc_adapter bash
set -euo pipefail
source "$(dirname "$0")/common.sh"
exec docker compose "$@"
