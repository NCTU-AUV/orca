#!/usr/bin/env bash
# 只起模擬（跟 deploy/sim/run.sh 一樣）：前景執行，Ctrl-C 結束；其他參數交給 docker compose up，例如 ./run.sh -d。
# 環境變數：WORLD（預設 orca_pool.sdf）、SEED、START、UNDERWATER、GUI=1（macOS 原生的 Gazebo 視窗）
set -euo pipefail
cd "$(dirname "$0")"
source ./common.sh
source "$ORCA_ROOT/deploy/sim/seed.sh"
source "$ORCA_ROOT/docker/build-hash.sh"
WORLD=$(random_layout "${WORLD:-orca_pool.sdf}")
WORLD=$(start_point "$WORLD")
export WORLD MAC_GUI=${GUI:-0}
PROFILES=(--profile view)
if grep -q 'model://orca_cam' "$ORCA_ROOT/sim/worlds/$WORLD"; then PROFILES+=(--profile vision); fi
native_up
# 模擬已經在跑的話 compose 會沿用，被關掉的 Gazebo 視窗要另外叫它再開
if [[ $MAC_GUI == 1 ]]; then _native '{"cmd": "gui"}' > /dev/null; fi
exec docker compose "${PROFILES[@]}" up --build "$@"
