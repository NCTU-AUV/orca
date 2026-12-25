#!/usr/bin/env bash
# 在 Mac 的模擬裡跑一棵行為樹。用法、環境變數跟 deploy/sim/mission.sh 完全一樣（實際上就是呼叫它）：
#   ./mission.sh                                     # gate_pass，資格賽場地
#   WORLD=orca_pool.sdf ./mission.sh smoke_test      # 動作測試，空池，不需要相機
#   SEED=7 WORLD=sauvc_final.sdf ./mission.sh gate_pass_yaw -p depth=1.0
#   START=drum WORLD=sauvc_final.sdf ./mission.sh drop_ball
# 跟 Linux 不同的地方：
#   - GUI 預設 0（用 Foxglove 看，見 README.md）；GUI=1 開 macOS 原生的 Gazebo 視窗
#   - 第一次要先跑 ./setup.sh
# 全部關掉：./down.sh
set -euo pipefail
cd "$(dirname "$0")"
source ./common.sh
need_native
# foxglove 用 orca-base。第一次跑時還沒有，要先 build（指紋同 deploy/sim/mission.sh）
docker image inspect orca-base > /dev/null 2>&1 \
  || { source "$ORCA_ROOT/docker/build-hash.sh"; docker compose build fc_adapter; }
docker compose --profile view up -d --no-deps foxglove > /dev/null 2>&1 || echo 'foxglove 沒有起來（不影響任務）' >&2
sim_script mission.sh "$@"
