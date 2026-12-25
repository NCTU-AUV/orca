#!/usr/bin/env bash
# 從 Mac 遙控 Jetson 上的船：視窗是 macOS 原生的，其他都跟 deploy/jetson/teleop.sh 一樣（開場次、錄影、收尾、拉飛控紀錄）。
#
#   deploy/mac/jetson_teleop.sh
#   deploy/mac/jetson_teleop.sh --gain 0.4            # 參數直接傳給 keyboard.py
#   JETSON=orin2 deploy/mac/jetson_teleop.sh          # 預設主機 orin（~/.ssh/config 的 Host）
#
# - 第一次用、改過程式之後先跑 deploy/jetson/sync.sh，把程式帶過去。Jetson 上的映像不用重 build。
# - 不用 XQuartz、OrbStack，也不用先跑 setup.sh；只要有 Command Line Tools（編譯視窗）。
# - keyboard.py 在 Jetson 的容器裡跑，經 ssh 的反向通道（-R）連回這裡的視窗。兩頭都只聽 127.0.0.1，不對外開埠。
# - 安全（box/teleop_remote.py）：網路斷了、卡住，0.5 秒停止出力、5 秒上鎖，不用等 ssh 發現斷線；關視窗馬上上鎖。
#   上鎖、收尾都在 Jetson 上做，這裡的 ssh 斷了照樣做完。
# - 視窗先開，Jetson 起服務、等錄影就緒的這段時間顯示 STARTING。
set -euo pipefail
cd "$(dirname "$0")"
source ./window.sh
HOST=${JETSON:-orin}

ARGS=
for a in "$@"; do ARGS+=" $(printf %q "$a")"; done
open_window
# Jetson 那頭用同一個埠號；剛好被佔用的話 ssh 直接結束（ExitOnForwardFailure），再跑一次就會換一個
ssh -t -o ExitOnForwardFailure=yes -o ConnectTimeout=5 -o ServerAliveInterval=3 -o ServerAliveCountMax=3 \
  -R "127.0.0.1:$WINDOW_PORT:127.0.0.1:$WINDOW_PORT" "$HOST" \
  "grep -qs ORCA_WINDOW workspace/orca/deploy/jetson/teleop.sh \
     || { echo 'Jetson 上的程式太舊（或還沒同步過），先跑 deploy/jetson/sync.sh' >&2; exit 1; }
   ORCA_WINDOW=127.0.0.1:$WINDOW_PORT workspace/orca/deploy/jetson/teleop.sh$ARGS"
