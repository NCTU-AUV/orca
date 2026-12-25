#!/usr/bin/env bash
# 飛控 SD 卡上的 DataFlash（.BIN）：列出、拉回場次資料夾、算時間對照、轉成帶 ROS 時間的 CSV、估每顆推進器。
# 平常收尾時（./down.sh；Jetson 的 ./teleop.sh 也會）全部做完，這支用在沒做成功、補救沒收尾的場次，或換參數重轉時。
#
#   ./fc_logs.sh list                          列出飛控上的 .BIN（編號 大小）
#   ./fc_logs.sh fetch [場次] [編號...]          拉到 <場次>/fc_logs/，接著重算時間對照。沒給編號就拉
#                                              這個場次新增或變大的檔（down.sh 第 2 步做的事），拉過的略過
#   ./fc_logs.sh time [場次]                    從 bag 重算飛控開機時間 → ROS 時間的對照（info/fc_time.csv）
#   ./fc_logs.sh csv [場次] [bin_time.py 的參數]  把 fc_logs/*.BIN 轉成 fc_logs/<編號>/<類型>.csv（加上 ros_time）
#                                              例如 --types ATT,RCOU、--types all、--bin 00000014.BIN
#   ./fc_logs.sh est [場次] [thruster_est.py 的參數]  估每顆推進器的推力、電流、轉速 → fc_logs/<編號>/thrusters.csv
#                                              （電變不回傳，用 PWM、電池電壓查 T200 性能表；例如 --bin 00000014.BIN）
#
# - 沒給場次就用目前的場次，沒有的話用最近的一個。
# - list、fetch：筆電經 RPi（RPi 上要有 fc_logs.py：deploy/rpi-relay/deploy.sh fc-logs）；Jetson（deploy/jetson
#   的同名連結）在 fc_adapter 容器裡開飛控 USB 的 if02。fetch 要飛控上鎖。
# - csv、est 在 orca-base 映像裡跑（docker/base.Dockerfile 裝了 pymavlink）。
set -euo pipefail
cd "$(dirname "$0")"
source ../common.sh

usage() { sed -n '2,17p' "${0##*/}" | sed 's/^# \{0,1\}//' >&2; exit 2; }

cmd=${1:-}
[[ -n $cmd ]] || usage
shift
if [[ $cmd != list ]]; then
  if [[ ${1:-} =~ ^[0-9]{8}_[0-9]{6}$ ]]; then
    SESSION=$1
    shift
  else
    SESSION=$(session_current)
    SESSION=${SESSION:-$(session_latest)}
  fi
  if [[ -z $SESSION || ! -d $SESSION_ROOT/$SESSION ]]; then
    echo "找不到場次 ${SESSION:-（沒有任何場次）}" >&2
    exit 1
  fi
  echo "場次 $SESSION"
fi

case $cmd in
  list)
    fc_logs list
    ;;
  fetch)
    status=0
    session_fc_logs_fetch "$SESSION" "$@" || status=1
    session_fc_time "$SESSION" || status=1
    exit "$status"
    ;;
  time)
    session_fc_time "$SESSION"
    ;;
  csv)
    fc_logs_tool bin_time.py "/sessions/$SESSION" "$@"
    ;;
  est)
    fc_logs_tool thruster_est.py "/sessions/$SESSION" "$@"
    ;;
  *)
    usage
    ;;
esac
