#!/usr/bin/env bash
# CI：跑要真的 ROS（節點、mavros_msgs、py_trees_ros…）的測試。參數是測試資料夾，每個各跑一次 pytest：
#   .github/ros-tests.sh src/orca_bridge/test src/orca_safety/test
# 會 apt install，只在 ros:humble 容器裡跑（build.yml、deploy/mac/check.sh）。平常在 mission 容器裡直接跑 pytest，
# 見 README 的「開發」。
# 套件、build 都在這裡做，不靠 build.yml 的其他步驟：check.sh 每一步各用一個全新的容器。
set -eo pipefail            # 不加 -u：ROS 的 setup.bash 會用到沒設的變數
cd "$(dirname "$0")/.."

[[ $# -gt 0 ]] || { echo "用法：$0 <測試資料夾>..." >&2; exit 2; }
PACKAGES=(ros-humble-mavros-msgs ros-humble-vision-msgs ros-humble-py-trees ros-humble-py-trees-ros
          python3-pytest python3-yaml)
for dir in "$@"; do
  [[ -d $dir ]] || { echo "沒有測試資料夾 $dir" >&2; exit 1; }
  case $dir in                # 只有這些測試要的，不讓每個 job 都下載
    src/orca_perception/* | src/orca_cam_bridge/*) PACKAGES+=(python3-opencv) ;;
    src/orca_session/* | src/orca_mission/*) PACKAGES+=(ros-humble-rosbag2-storage-mcap) ;;
    tools/c01b) PACKAGES+=(python3-serial) ;;
    tools/*) PACKAGES+=(python3-pygame) ;;
  esac
done

apt-get update
apt-get install -y --no-install-recommends "${PACKAGES[@]}"
source /opt/ros/humble/setup.bash
colcon build --base-paths src
source install/setup.bash

export ORCA_REQUIRE_ROS_TESTS=1     # 缺套件時算錯誤，不要默默跳過
export ROS_LOCALHOST_ONLY=1         # check.sh 同時跑好幾個容器，彼此不要收到對方的 topic
failed=0
for dir in "$@"; do
  echo "== $dir"
  (cd "$(dirname "$dir")" && python3 -m pytest -q -rs "$(basename "$dir")") || failed=1
done
exit "$failed"
