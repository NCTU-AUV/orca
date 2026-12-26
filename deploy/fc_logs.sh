#!/usr/bin/env bash
# 飛控 SD 卡上的 DataFlash（.BIN）：列出、拉回場次資料夾、算時間對照、轉成帶 ROS 時間的 CSV、估每顆推進器。只有真船有。
# 平常收尾時（./down.sh；Jetson 的 ./teleop.sh 也會）全部做完，這支用在沒做成功、補救沒收尾的場次，或換參數重轉時。
#
#   ./fc_logs.sh list                          列出飛控上的 .BIN（編號 大小）
#   ./fc_logs.sh fetch [場次] [編號...]          拉到 <場次>/fc_logs/，接著重算時間對照。沒給編號就拉
#                                              這個場次新增或變大的檔，拉過的略過。飛控要上鎖
#   ./fc_logs.sh time [場次]                    從 bag 重算飛控開機時間 → ROS 時間的對照（info/fc_time.csv）
#   ./fc_logs.sh csv [場次] [bin_time.py 的參數]  把 fc_logs/*.BIN 轉成 fc_logs/<編號>/<類型>.csv（加上 ros_time）
#                                              例如 --types ATT,RCOU、--types all、--bin 00000014.BIN
#   ./fc_logs.sh est [場次] [thruster_est.py 的參數]  估每顆推進器的推力、電流、轉速 → fc_logs/<編號>/thrusters.csv
#                                              （電變不回傳，用 PWM、電池電壓查 T200 性能表；例如 --bin 00000014.BIN）
#   ./fc_logs.sh old list …                    舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# - 沒給場次就用目前的場次，沒有的話用最近的一個。
# - 真船（Jetson）在筆電上跑：list、fetch 在船上做（檔案留在船上，之後 ./logs.sh 拉回來）；time、csv、est 用拉回來的紀錄，在筆電上做。
# - csv、est 在 orca-base 映像裡跑（docker/base.Dockerfile 裝了 pymavlink）。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
QUIET=1 start "$@"
not_sim '飛控紀錄只有真船有'
case ${ARGS[0]:-} in
  list|fetch|time|csv|est) env_fc_logs "${ARGS[@]}" ;;
  '') usage >&2; exit 2 ;;
  *) usage_error "沒有這個：${ARGS[0]}（list、fetch、time、csv、est）" ;;
esac
