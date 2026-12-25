#!/usr/bin/env bash
# 全部關掉：容器、macOS 上的 Gazebo、ArduSub、推論服務
set -euo pipefail
cd "$(dirname "$0")"
source ./common.sh
docker compose --profile vision --profile record --profile mission --profile view down
native_down
