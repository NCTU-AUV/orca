#!/bin/bash
# 在 orca-base 容器裡跑 C01B 的 ROS 節點（不用重 build 映像）：
#   ./run.sh receiver    接收節點
#   ./run.sh monitor     測試節點
#   ./run.sh test        假串口測試，不需要硬體，也不會碰到真的 C01B
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p logs       # 先用自己的身分建，不然會變成 root 的

opts=(--rm -i --init -v "$PWD:/c01b" -w /c01b -v /etc/localtime:/etc/localtime:ro
      -e ROS_LOCALHOST_ONLY=1 -e PYTHONUNBUFFERED=1 -e PYTHONDONTWRITEBYTECODE=1)
if [[ -t 0 && -t 1 ]]; then opts+=(-t); fi
# 跟 deploy/ 的服務一樣：共用主機的網路和 IPC，節點才互相看得到
ros=(--network host --ipc host -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}")

case ${1:-} in
  # 整個 /dev 掛進來、開放 ttyUSB（major 188）：轉接頭重插之後裝置節點會變
  receiver) exec docker run "${opts[@]}" "${ros[@]}" --name orca-c01b-receiver \
              -v /dev:/dev --device-cgroup-rule 'c 188:* rmw' orca-base python3 c01b_receiver.py ;;
  monitor)  exec docker run "${opts[@]}" "${ros[@]}" --name orca-c01b-monitor orca-base python3 rx_monitor.py ;;
  # 自己的網路：不會跟正在跑的節點混在一起
  test)     exec docker run "${opts[@]}" --network none orca-base python3 test_c01b.py "${@:2}" ;;
  *)        sed -n '2,5p' "$0" | cut -c3-; exit 2 ;;
esac
