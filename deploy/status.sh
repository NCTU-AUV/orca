#!/usr/bin/env bash
# 現在是什麼狀態：模擬開著嗎、船連得到嗎、有沒有解鎖、有沒有程式在控制船。只看，什麼都不會改。
#
#   ./status.sh          全部
#   ./status.sh sim      只看模擬（real、old 也可以）
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
which_target "$@"
no_args
ONLY=''
case ${1:-} in sim|real|old) ONLY=$1 ;; esac

# show <sim｜real｜old> <名稱>：一個環境的狀態。各在自己的 subshell 裡載入環境，不會互相蓋掉
show() {
  if [[ -n $ONLY && $ONLY != "$1" ]]; then return; fi
  echo "$2"
  (TARGET=$1; load_env; env_status)
  echo
}

case $MACHINE in
  jetson)
    if [[ -z ${ORCA_FROM_LAPTOP:-} ]]; then echo '這台：船上的 Jetson'; fi
    docker_ok || die '  連不到 Docker。第一次用的話先跑 deploy/setup.sh'
    load_env
    env_status
    exit 0 ;;
  mac) NAME='Mac' ;;
  *) NAME='Ubuntu 筆電' ;;
esac
if [[ -z $ONLY ]]; then echo "這台：$NAME"; echo; fi
show sim '模擬'
show real "真船（Jetson，${JETSON:-orin}）"
if [[ $MACHINE == ubuntu ]]; then show old '真船（舊機體：筆電＋RPi）'; fi
