#!/usr/bin/env bash
# 在 Jetson 上跑：逐顆測推進器。包裝隊友的 ~/workspace/hw_check/motor_test.py（MAV_CMD_DO_MOTOR_TEST），
# 自動找飛控的第二個 USB 埠（if02），QGC 可以繼續佔 if00。
#
#   tools/hw_tests/motor_test.sh                    # 唯讀：列出 馬達→輸出 對應、解鎖狀態、電壓，不解鎖
#   tools/hw_tests/motor_test.sh --motors 1         # 解鎖，M1 以 1550 µs 轉 2 秒，回 1500，上鎖
#   tools/hw_tests/motor_test.sh --motors 1-8       # M1→M8 依序，每顆 2 秒、間隔 1.5 秒
#   tools/hw_tests/motor_test.sh --motors 3 --pwm 1450 --secs 3
#
# - 不帶參數只做 --check。原腳本不帶參數會直接轉 1-8，這裡刻意改掉。
# - --pwm 限 1400～1600；送的是原始 PWM，不管 MOT_n_DIRECTION。
# - Ctrl+C 會回 1500 並上鎖；腳本掛掉時飛控約 0.5 秒後自己停。
# - if02 同時只能一個程式用：別跟 fc_logs（拉 .BIN）同時跑。
# - 說明與排錯：~/workspace/hw_check/MOTOR_TEST.md
set -euo pipefail

HW=~/workspace/hw_check
PY=$HW/.venv/bin/python
[[ -x $PY && -f $HW/motor_test.py ]] || { echo "找不到 $HW/motor_test.py 或它的 venv" >&2; exit 1; }

ports=(/dev/serial/by-id/*-if02)
[[ -e ${ports[0]} ]] || { echo "找不到飛控的 if02（/dev/serial/by-id/*-if02），飛控 USB 有插嗎？" >&2; exit 1; }
(( ${#ports[@]} == 1 )) || { echo "有多個 if02，不知道哪個是飛控：${ports[*]}" >&2; exit 1; }
PORT=${ports[0]}
echo "飛控埠：$PORT"

(( $# )) || set -- --check
exec "$PY" "$HW/motor_test.py" --port "$PORT" "$@"
