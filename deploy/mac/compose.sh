#!/usr/bin/env bash
# 對模擬下 docker compose 指令，在哪個資料夾跑都可以：
#   deploy/mac/compose.sh logs -f simulator
#   deploy/mac/compose.sh exec fc_adapter bash
set -euo pipefail
HERE=$PWD
source "$(dirname "${BASH_SOURCE[0]}")/../lib/target.sh"
which_target sim
load_env
need_compose
cd "$HERE"
exec docker compose "$@"
