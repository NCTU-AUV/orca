#!/usr/bin/env bash
# 先把容器開起來，等飛控、相機、偵測就緒。只開服務，不錄影、不解鎖，船不會動。
#
#   ./up.sh                    真船（Jetson）。在筆電上跑，或 ssh 進 Jetson 跑都可以
#   ./up.sh sim                模擬：開 Gazebo（資格賽場地）
#   ./up.sh sim --world pool   換場地：pool 空池、qual 資格賽、final 決賽
#   ./up.sh old                舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# 接著再決定要 ./teleop.sh（鍵盤）還是 ./mission.sh（跑任務），錄影從那時候才開始。
# 不先跑這支也可以：那兩支發現沒開會自己開。先跑的好處是船放下水之前就知道哪裡沒接好，之後開始任務也快：
# 真船的設備從這裡起會一直檢查（飛控、kill switch、相機、偵測、放球機構），隨時用 ./status.sh 看。
#
# 只有真船：
#   --record       順便開場次、開始錄影。要跑 ./pool_test.sh 之前用（teleop.sh、mission.sh 會自己開始錄，不用加）
#   --comms-monitor  （只有 Jetson）記錄水下通訊何時收到什麼，寫進場次的 comms/，同時會開始錄影（同 --record）。
#                  平常不開；場次收尾（down.sh、關掉遙控）就停。怎麼跟岸上的發送時間比對見 docs/c01b.md
#   --build        一律重 build 映像。平常不用加：過期了會自己 build
#   --no-camera    （只有 Jetson）沒接相機時：不起相機和偵測，也不等它們
#   --no-kill-switch  （只有 Jetson）停用 kill switch：沒放磁鐵也能解鎖，但拿開磁鐵不會停船。只在岸上測試用。
#                  之後的 teleop.sh、mission.sh 照樣停用；再跑一次 up.sh（不加這個）、down.sh，或 Jetson 重開機就恢復
# 只有模擬：--world、--seed <數字|random>、--start <drop|drum|before_drop|flare|flare_avoid>、--no-gui（不開 Gazebo 視窗）
#
# 全部關掉：./down.sh
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"

OPTS=()
set -- ${ARGS[@]+"${ARGS[@]}"}
while (( $# )); do
  case $TARGET$1 in
    real--no-camera|real--no-kill-switch|real--comms-monitor|real--record|real--build|old--record|old--build) OPTS+=("$1"); shift; continue ;;
  esac
  sim_option "$@" || usage_error "不認識的參數：$1"
  shift "$USED"
done
env_up ${OPTS[@]+"${OPTS[@]}"}
