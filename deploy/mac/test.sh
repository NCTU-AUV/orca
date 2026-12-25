#!/usr/bin/env bash
# 開發時快速跑測試：參數是測試檔、資料夾或任何 pytest 參數，路徑從 repo 根目錄算起。
#   ./test.sh src/orca_mission/test/test_units.py          # 不到一秒
#   ./test.sh src/orca_mission/test -k gate
#   ./test.sh deploy/mac/tests                             # 遙控視窗，約 30 秒
# 用 orca-mission 映像（跑過一次 mission.sh 就有），src/ 直接掛進去，改了不用重 build（.msg 除外）。
# sim/tests 要自己跑一次：跟其他資料夾放在同一個指令會出現 Context.init() must only be called once 的假錯誤。
# 容器沒有網路，碰不到跑著的模擬。push 之前還是要跑 ./check.sh。
set -euo pipefail
cd "$(dirname "$0")/../.."
PATH=$PATH:$HOME/.orbstack/bin
if ! docker image inspect orca-mission > /dev/null; then
  echo '沒有 orca-mission 映像（或 OrbStack 沒開）：先跑一次 deploy/mac/mission.sh' >&2
  exit 1
fi
exec docker run --rm --init --network none -e ORCA_REQUIRE_ROS_TESTS=1 \
  -v "$PWD:/repo:ro" -v "$PWD/src:/opt/orca_ws/src:ro" -w /repo \
  orca-mission python3 -m pytest -p no:cacheprovider -q "$@"
