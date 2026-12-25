#!/usr/bin/env bash
# 全部關掉：容器、macOS 上的 Gazebo、ArduSub、推論服務
set -euo pipefail
cd "$(dirname "$0")"
# OrbStack 沒開的話容器本來就沒在跑，只關 macOS 上的
source ./common.sh || { native_down; echo 'macOS 上的程式已經關掉' >&2; exit 1; }
docker compose --profile '*' down --remove-orphans     # 沒有 --remove-orphans 的話，docker compose run 開的（teleop.sh、mission.sh）會留著
native_down
