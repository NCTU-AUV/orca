#!/usr/bin/env bash
# 在飛控插著的那台（Jetson；舊機體是 RPi）上跑，在哪個資料夾都行：逐顆測推進器，參數照傳給同資料夾的 motor_test.py。
# 自動找飛控 USB 的第二個埠（if02），所以 mavproxy／mavros 可以繼續佔 if00、QGC 照常連著。
#
#   tools/hw_tests/motor_test.sh                    # 唯讀：列出 馬達→輸出 對應、解鎖狀態、電壓，不解鎖
#   tools/hw_tests/motor_test.sh --motors 1         # 解鎖，M1 以 1550 µs 轉 2 秒，回 1500，上鎖
#   tools/hw_tests/motor_test.sh --motors 1-8       # M1→M8 依序，每顆 2 秒、間隔 1.5 秒
#   tools/hw_tests/motor_test.sh --motors 3 --pwm 1450 --secs 3
#
# - 規則、安全機制見 motor_test.py 的檔頭。--pwm 限 1400～1600；Ctrl+C 會回 1500 並上鎖。
# - Python：有 ~/mavproxy-venv（RPi）就用它的 pymavlink，否則用 orca-base 映像（Jetson）。
# - if02 同時只能一個程式用：別跟 fc_logs（拉 .BIN）同時跑。
# - 有 --motors 時，轉馬達期間暫停（docker pause）up.sh 起的 kill_switch 和 fc_adapter，結束（含 Ctrl+C）再恢復：
#   兩個都會把別人解鎖的飛控鎖回去（kill_switch 讀到 kill；auv_adapter 解鎖後 5 秒沒收到 /auv_control）。
#   所以測試期間 kill switch 沒有作用，只在岸上用。暫停只是凍結，不重啟，場次與錄影照常。
#   有任務、鍵盤操控在跑就不做：船可能在水裡，不能把 fc_adapter 停住。
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)

ports=(/dev/serial/by-id/*-if02)
[[ -e ${ports[0]} ]] || { echo "找不到飛控的 if02（/dev/serial/by-id/*-if02），飛控 USB 有插嗎？" >&2; exit 1; }
(( ${#ports[@]} == 1 )) || { echo "有多個 if02，不知道哪個是飛控：${ports[*]}" >&2; exit 1; }
PORT=${ports[0]}

NAME=orca-motor-test
paused=()
resume() {
  # ssh 斷線時 docker run 跟著結束，但容器還在轉馬達：先停掉它（它會上鎖），再恢復
  docker stop -t 15 "$NAME" > /dev/null 2>&1 || true
  (( ${#paused[@]} )) || return 0
  docker unpause "${paused[@]}" > /dev/null && echo "已恢復：${paused[*]}"
}
if [[ " $* " == *" --motors"* ]] && command -v docker > /dev/null; then
  if [[ -n $(docker ps -q --filter label=com.docker.compose.project=orca --filter label=com.docker.compose.oneoff=True) ]]; then
    echo '有任務、鍵盤操控之類的程式在跑，不測。先結束它（deploy/stop.sh）' >&2
    exit 1
  fi
  adapter=$(docker ps -q --filter label=com.docker.compose.project=orca --filter label=com.docker.compose.service=fc_adapter)
  if [[ -n $adapter ]] && docker exec "$adapter" pgrep -f /orca/tools/pool_tests/ > /dev/null 2>&1; then
    echo '水池測試在跑，不測。先結束它（deploy/stop.sh）' >&2
    exit 1
  fi
  trap resume EXIT
  trap 'exit 130' INT
  trap 'exit 129' HUP TERM
  for svc in kill_switch fc_adapter; do
    while read -r c; do
      [[ -n $c ]] && paused+=("$c")
    done < <(docker ps --filter status=running --filter label=com.docker.compose.project=orca \
               --filter "label=com.docker.compose.service=$svc" --format '{{.Names}}')
  done
  if (( ${#paused[@]} )); then
    docker pause "${paused[@]}" > /dev/null
    echo "暫停（測完恢復，期間 kill switch 沒作用）：${paused[*]}"
  fi
fi

VENV_PY=~/mavproxy-venv/bin/python
if [[ -x $VENV_PY ]] && "$VENV_PY" -c 'import pymavlink' 2> /dev/null; then
  "$VENV_PY" -I "$here/motor_test.py" --device "$PORT" "$@"
  exit
fi
# 容器裡沒有 by-id 的連結，把實際的裝置掛成 /dev/fc
tty=-i
[[ -t 0 ]] && tty=-it
docker run --rm $tty --name "$NAME" --network none --device "$(readlink -f "$PORT"):/dev/fc" \
  -v "$here:/hw_tests:ro" --entrypoint python3 orca-base -I /hw_tests/motor_test.py --device /dev/fc "$@"
