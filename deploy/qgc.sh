#!/usr/bin/env bash
# 岸上的 QGC 經網路（網路線接 router，或 Wi-Fi）連飛控，跟 mavros 同時開著：Jetson 主機上的 mavproxy 佔著飛控的 if00，分給兩邊。不用 sudo。
#
#   ./qgc.sh enable     # 安裝並啟用（開機自動跑），服務開著的話會重開 fc_adapter，改成經 mavproxy 連飛控
#   ./qgc.sh disable    # 停用，改回直接開 if00
#   ./qgc.sh status
#
#   飛控 USB if00 ─> orca-mavproxy（使用者服務）─┬─ udp 127.0.0.1:14551 ─> fc_adapter 的 mavros
#                                               └─ udp 127.0.0.1:14570 ─> orca-qgc-relay（jetson/qgc_relay.py）─> 有線或 Wi-Fi 廣播 :14550 ─> QGC
#   .BIN 照舊走 if02（fc_adapter 容器裡），不經 mavproxy。
#
# - 每台 Jetson 各自決定要不要開，設定在那台的 deploy/jetson/.env。換 Jetson 要在那台再啟用一次。
# - 啟用、停用時飛控會上鎖，所以有程式在控制船、或飛控解鎖著就不做。
# - QGC 那邊：筆電連 ORCA_AUV_FR7、開 QGC 就會自動連上；筆電的防火牆要讓 UDP 14550 從 Wi-Fi 那段進來。
#   QGC 的 joystick 要關掉，否則跟 mavros 的搖桿指令打架。
# - 連得上這個 Wi-Fi 的人都能用 QGC 控制飛控（解鎖、改參數），跟平常用 QGC 一樣，沒有密碼。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"
if [[ $TARGET != real ]]; then usage_error '只有真船（Jetson）用得到'; fi
if [[ ${#ARGS[@]} != 1 || ! ${ARGS[0]} =~ ^(enable|disable|status)$ ]]; then usage_error '要寫 enable、disable 或 status'; fi
env_qgc "${ARGS[0]}"
