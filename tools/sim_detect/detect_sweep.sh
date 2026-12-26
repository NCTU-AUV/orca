#!/usr/bin/env bash
# 偵測驗證：用現有的 RF-DETR 權重跑模擬畫面，量「哪個道具在多遠、什麼角度、什麼深度偵測得到」，
# 水下效果開與關各一輪。位姿是程式擺的（不用開船），每次跑結果一樣。Ubuntu、Mac 都能跑。
#
#   tools/sim_detect/detect_sweep.sh                         # 全部道具，約 1500 張影像，拍攝約 4 分鐘 + 推論約 1 分鐘（RTX 3060 Laptop）
#   QUICK=1 tools/sim_detect/detect_sweep.sh                 # 試跑：每個道具 3 個距離
#   PROPS=gate,q_gate tools/sim_detect/detect_sweep.sh       # 只跑這些道具（gate q_gate orange_flare flare_red flare_yellow
#                                                            #   flare_blue drum_red drum_blue surfacing_square）
#   UNDERWATER_STRENGTH=1.5 tools/sim_detect/detect_sweep.sh # 水下效果的強度（「開」那一輪）
#   SEED=7 tools/sim_detect/detect_sweep.sh                  # 在決賽主場地的隨機佈局上拍（道具的背景不同）
#   RUN=名稱 tools/sim_detect/detect_sweep.sh                # 結果資料夾的名稱（預設 sweep_<時間>）
#
# 結果在 deploy/sim/logs/detect/<RUN>/：summary.md（報告）、summary.json、results.csv、samples/、frames/（影像，約 100 MB）。
# 比較兩次：python3 tools/sim_detect/compare.py deploy/sim/logs/detect/<A> deploy/sim/logs/detect/<B>
# 只重算（例如換了權重，不重拍）：
#   Ubuntu，在 deploy/sim：docker compose --profile sweep run --rm detect_eval python3 -u /orca/tools/sim_detect/evaluate.py /out/<RUN>
#   Mac，在 repo 根目錄：WEIGHTS=ml/rfdetr/weights/checkpoint_best_total.pth \
#     deploy/mac/py.sh tools/sim_detect/evaluate.py deploy/sim/logs/detect/<RUN>
# 不需要先起模擬；模擬開著也可以同時跑（另一個 gz partition），只是會搶 CPU、GPU。
#
# Ubuntu 上拍攝、推論都在容器裡用 GPU。Mac 上拍攝在容器裡用 CPU 算圖，推論在 macOS 上用 GPU（mac/py.sh）。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../deploy/lib/target.sh"
which_target sim
load_env                  # 目前目錄：deploy/sim
if [[ $MACHINE == mac ]]; then "$MAC_DIR/py.sh" -c ''; fi       # 還沒裝的話現在就停，不要等拍完
need_docker
need_compose
source "$ROOT/docker/build-hash.sh"
export RUN=${RUN:-sweep_$(date +%Y%m%d_%H%M%S)}
export GIT_REV=${GIT_REV:-$(git -C "$ROOT" describe --always --dirty 2>/dev/null || true)}
SWEEP_WORLD=$(random_layout "${SWEEP_WORLD:-sauvc_final.sdf}")
export SWEEP_WORLD
need_weights

docker compose build simulator     # sim_sweep 用 orca-sim；Dockerfile 改過才會真的重 build
if [[ $MACHINE != mac ]]; then
  docker compose --profile vision build object_detector     # detect_eval 用同一個映像（orca-perception），但它自己沒有 build 設定
fi
docker compose --profile sweep run --rm sim_sweep
if [[ $MACHINE == mac ]]; then
  WEIGHTS=$ROOT/ml/rfdetr/weights/checkpoint_best_total.pth \
    "$MAC_DIR/py.sh" -u "$ROOT/tools/sim_detect/evaluate.py" "$PWD/logs/detect/$RUN"
else
  docker compose --profile sweep run --rm detect_eval python3 -u /orca/tools/sim_detect/evaluate.py "/out/$RUN"
fi
echo
cat "logs/detect/$RUN/summary.md"
