#!/usr/bin/env bash
# 在筆電上跑：把 Jetson 上的場次紀錄拉回筆電的 deploy/jetson/logs/session/（同樣的結構，slice、Foxglove 直接用）。
#
#   deploy/jetson/pull.sh                    # 全部場次（已經拉過的檔案不重傳）
#   deploy/jetson/pull.sh 20261203_101500    # 只拉一個場次
#   deploy/jetson/pull.sh latest             # 只拉最近的場次，印出進度；中斷了再跑一次，傳到一半的檔案會接著傳
#
# 只複製、不刪：Jetson 上的紀錄要清時自己在 Jetson 上刪。進行中的場次也可以拉（拉到當下為止）。
set -euo pipefail
cd "$(dirname "$0")"
HOST=${JETSON:-orin}
SRC=workspace/orca/deploy/jetson/logs/session
mkdir -p logs/session
if [[ ${1:-} == latest ]]; then
  LIST=$(ssh "$HOST" "ls $SRC")
  LATEST=$(grep -E '^[0-9]{8}_[0-9]{6}$' <<< "$LIST" | sort | tail -n 1 || true)
  if [[ -z $LATEST ]]; then
    echo "$HOST 上沒有場次（~/${SRC}）" >&2
    exit 1
  fi
  echo "最近的場次：$LATEST"
  rsync -a --stats --partial --progress "$HOST:$SRC/$LATEST" logs/session/
elif [[ -n ${1:-} ]]; then
  rsync -a --stats "$HOST:$SRC/$1" logs/session/
else
  rsync -a --stats --exclude current "$HOST:$SRC/" logs/session/
fi
echo "→ $PWD/logs/session/"
