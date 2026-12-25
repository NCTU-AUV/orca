#!/usr/bin/env bash
# 偵測驗證：哪個道具在多遠、什麼角度、什麼深度偵測得到。參數、結果資料夾同 deploy/sim/detect_sweep.sh，說明看它的檔頭：
#   QUICK=1 PROPS=gate,q_gate ./detect_sweep.sh
# 只重算（例如換了權重，不重拍），在 repo 根目錄：
#   WEIGHTS=ml/rfdetr/weights/checkpoint_best_total.pth \
#     deploy/mac/py.sh tools/sim_detect/evaluate.py deploy/sim/logs/detect/<RUN>
#
# 拍攝在 orca-sim 容器裡用 CPU 算圖，推論在 macOS 上用 GPU（py.sh）。模擬跑著也可以跑，但會搶 CPU、GPU。
set -euo pipefail
cd "$(dirname "$0")"
./py.sh -c ''           # 還沒裝的話現在就停，不要等拍完
source ./common.sh
cd "$ORCA_ROOT"
export RUN=${RUN:-sweep_$(date +%Y%m%d_%H%M%S)}
export GIT_REV=${GIT_REV:-$(git describe --always --dirty 2>/dev/null || true)}
source deploy/sim/seed.sh
SWEEP_WORLD=$(random_layout "${SWEEP_WORLD:-sauvc_final.sdf}")
export SWEEP_WORLD

export WEIGHTS=ml/rfdetr/weights/checkpoint_best_total.pth
if [[ ! -f $WEIGHTS ]]; then
  ml/rfdetr/fetch_weights.sh
fi
docker compose build simulator     # sim_sweep 用 orca-sim；Dockerfile 改過才會真的重 build
docker compose --profile sweep run --rm sim_sweep
deploy/mac/py.sh -u tools/sim_detect/evaluate.py "deploy/sim/logs/detect/$RUN"
echo
cat "deploy/sim/logs/detect/$RUN/summary.md"
