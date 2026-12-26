#!/usr/bin/env bash
# 一起跑 mavros 與 auv_adapter，給容器當 command 用：bridge.sh <rpi_relay|sitl|serial>
#
# 環境變數 FCU_URL 有設的話蓋過 mavros_<LINK>.yaml 的 fcu_url，其他設定照用：開了 QGC 的 Jetson 用它改成經主機上的
# mavproxy 連飛控（deploy/qgc.sh）。
#
# 停止時（docker compose stop/down 送 SIGTERM）先停 auv_adapter，讓它走收尾（送中位、上鎖），
# 等它結束再停 mavros（上鎖要經過 mavros）。任何一個自己結束，整個就結束，容器的 restart 才會重開。
# 收尾通常不到 1 秒，最久約 8 秒（mavros 掛掉，見 auv_adapter 的 shutdown），compose 的 stop_grace_period 給 20 秒。
#
# 停 auv_adapter 用 SIGTERM，不用 SIGINT：用 & 啟動的程式一開始會忽略 SIGINT，auv_adapter 還在載入、
# 沒裝好 handler 時（約 1 秒）收到的就不見了，下面會永遠卡在 wait。SIGTERM 在那時會直接結束它，還沒送過任何指令，沒關係。
set -u
LINK=${1:?usage: bridge.sh <rpi_relay|sitl|serial>}
SHARE=$(ros2 pkg prefix orca_bridge)/share/orca_bridge
# 直接執行 auv_adapter，不經 ros2 run：訊號才會直接送到它
ADAPTER_BIN=$(ros2 pkg prefix orca_bridge)/lib/orca_bridge/auv_adapter

ARGS=(--params-file "$SHARE/config/mavros_$LINK.yaml")
if [[ -n ${FCU_URL:-} ]]; then ARGS+=(-p "fcu_url:=$FCU_URL"); fi
ros2 run mavros mavros_node --ros-args "${ARGS[@]}" &
MAVROS=$!
"$ADAPTER_BIN" &
ADAPTER=$!
trap 'kill -TERM $ADAPTER; wait $ADAPTER; kill -TERM $MAVROS; wait $MAVROS; exit 0' TERM INT
wait -n
kill -TERM $ADAPTER 2>/dev/null; wait $ADAPTER
kill -TERM $MAVROS 2>/dev/null; wait $MAVROS
