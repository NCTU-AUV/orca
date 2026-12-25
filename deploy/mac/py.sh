#!/usr/bin/env bash
# 在 Mac 上跑 tools/、ml/ 裡的 Python 工具：numpy、scipy、matplotlib、OpenCV、pymavlink、PyTorch、ONNX 都裝好了。
#   deploy/mac/py.sh tools/sysid/analyze.py <fc_logs 資料夾> --out <輸出資料夾>
# 用法跟 python3 一樣，相對路徑從下指令的資料夾算。不需要 Docker，macOS 內建的 bash 3.2 也能跑。
set -euo pipefail
PY=$(cd "$(dirname "$0")" && pwd)/.pixi/envs/tools/bin/python
if [[ ! -x $PY ]]; then
  echo '還沒安裝 Python 工具的環境：先跑 deploy/mac/setup.sh' >&2; exit 1
fi
exec "$PY" "$@"
