#!/usr/bin/env bash
# 裁判的驗收（碰撞、過門、掉球、計分…），用法同 deploy/sim/referee_check.sh（實際上就是呼叫它）：
#   SEED=7 ./referee_check.sh sauvc_final.sdf
set -euo pipefail
cd "$(dirname "$0")"
source ./common.sh
sim_script referee_check.sh "$@"
