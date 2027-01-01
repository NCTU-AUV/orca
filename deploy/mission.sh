#!/usr/bin/env bash
# 自己跑一個任務（行為樹，src/orca_mission/trees/<任務>.yaml）。Mac、Ubuntu 筆電都是同一個指令：
#
#   ./mission.sh gate_pass                      真船（Jetson）：列檢查清單、按 Enter，倒數後開始；倒數時拔線放船
#   ./mission.sh gate_pass --delay 90           倒數 90 秒（預設 60）
#   ./mission.sh sim gate_pass                  模擬，資格賽場地
#   ./mission.sh sim drop_ball --start drum     模擬，決賽場地，從藍 drum 前方出發
#   ./mission.sh sim smoke_test --world pool    模擬，空池，動作測試
#   ./mission.sh old gate_pass                  舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# 沒寫任務就是 gate_pass。寫錯名稱會列出有哪些。
#
# 選項：
#   -p depth=0.5       覆寫任務的參數，可以寫很多次
#   只有真船（Jetson）：--delay <秒>
#   只有模擬：--world <pool|qual|final>、--seed <數字|random>、--start <drop|drum|before_drop|flare|flare_avoid>、
#             --no-gui（不開 Gazebo 視窗）、--no-record（不錄影）
#
# 真船先跑過 ./up.sh 的話，幾秒就能按 Enter：設備從那時候起就一直在檢查，這裡只看結果。這個任務要用的還沒好、
# 中途斷線都會印出來，好了才能啟動。
#
# Ctrl-C 一律中止任務、上鎖，船浮上來。真船拔掉網路線之後任務照樣繼續，這時只能靠任務的逾時和 kill switch。
# 網路線接著、只是不想看畫面的話，直接關掉終端機，任務會繼續。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"

TREE=''
OPTS=()
set -- ${ARGS[@]+"${ARGS[@]}"}
while (( $# )); do
  case $1 in
    -p|--param)
      need_value "$@"
      [[ $2 == *=* ]] || usage_error "-p 要寫成 名稱=值：$2"
      OPTS+=(-p "$2")
      shift 2 ;;
    --delay)
      [[ $TARGET == real ]] || usage_error '--delay 只有真船（Jetson）用得到'
      need_value "$@"
      [[ $2 =~ ^[0-9]+$ ]] || usage_error "--delay 要是整數秒：$2"
      OPTS+=(--delay "$2")
      shift 2 ;;
    --no-record)
      [[ $TARGET == sim ]] || usage_error "--no-record 是模擬的選項。要跑模擬的話：$0 sim …"
      export RECORD=0
      shift ;;
    -*)
      sim_option "$@" || usage_error "不認識的參數：$1"
      shift "$USED" ;;
    *)
      [[ -z $TREE ]] || usage_error "一次只能跑一個任務：${TREE}、$1"
      TREE=$1
      shift ;;
  esac
done
TREE=${TREE:-gate_pass}
TREES=$ROOT/src/orca_mission/trees
if [[ ! -f $TREES/$TREE.yaml ]]; then
  usage_error "沒有「${TREE}」這個任務。有的是：$(cd "$TREES" && printf '%s\n' *.yaml | sed 's/\.yaml$//' | tr '\n' ' ')"
fi
env_mission "$TREE" ${OPTS[@]+"${OPTS[@]}"}
