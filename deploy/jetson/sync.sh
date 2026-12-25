#!/usr/bin/env bash
# 在筆電上跑：把整個 repo（含 .git、模型權重）同步到 Jetson 的 ~/workspace/orca。
#
#   deploy/jetson/sync.sh            # 預設主機 orin（~/.ssh/config 的 Host）
#   JETSON=orin2 deploy/jetson/sync.sh
#
# - 筆電是開發機、Jetson 只跑：Jetson 上的程式一律從這裡同步過去，不要直接在 Jetson 上改
#  （--delete 會把 Jetson 上多出來的檔案刪掉）。
# - 連同 .git 一起同步，場次紀錄的程式版本（info/git.txt）才跟筆電上的一致，包含還沒 commit 的修改。
# - 不同步、也不會刪的：各跑法的 logs/（Jetson 上的場次紀錄）、TensorRT 引擎（*.engine，在 Jetson 上轉的，
#   只能在同型號、同 TensorRT 版本的機器上用）和它的驗證紀錄（*.engine.checked，記著是哪一份模型轉的：
#   模型換過 up.sh 會自己重轉、重驗證）、筆電的模擬與編輯器暫存、Mac 的原生環境（deploy/mac/.pixi、.native，約 5 GB）。
# - ml/rfdetr/weights/ 只更新、不刪：沒跑過 export_onnx.sh 的機器（例如 Mac）沒有 ONNX 那三個檔，
#   Jetson 上的被刪掉的話 up.sh 會起不來。
# - macOS 內建的 rsync（openrsync）也能用，所以用 --stats，不用它不認得的 --info。
# - 改了 .py、樹的 yaml：同步後重跑任務（或重開那個容器）就生效。要不要重 build 由 Jetson 上的 up.sh 判斷。
set -euo pipefail
cd "$(dirname "$0")/../.."
HOST=${JETSON:-orin}
DEST=workspace/orca

# worktree 的 .git 是一個檔案，指到筆電上的路徑，同步過去會換掉 Jetson 的 .git 資料夾
if [[ -f .git ]]; then
  echo '這裡是 git worktree，同步過去 Jetson 上的 git 會壞掉，場次記不到程式版本。' \
    '先在這裡 commit，再到主要的 repo 跑：git switch --detach <這個分支>，然後 deploy/jetson/sync.sh' >&2
  exit 1
fi

rsync -a --delete --stats \
  --exclude '/deploy/*/logs/' \
  --exclude '*.engine' --exclude '*.engine.checked' \
  --filter 'P /ml/rfdetr/weights/*' \
  --exclude '/deploy/mac/.pixi/' --exclude '/deploy/mac/.native/' --exclude '/.claude/' \
  --exclude '__pycache__/' --exclude '*.pyc' --exclude '.pytest_cache/' \
  --exclude '/.vscode/' \
  --exclude '/sim/worlds/generated/' \
  ./ "$HOST:$DEST/"
# ${DEST} 的大括號要留著：macOS 的 bash 會把後面的全形括號當成變數名稱的一部分
echo "已同步到 $HOST:~/${DEST}（$(git rev-parse --short HEAD)$(git diff --quiet HEAD || echo '+未提交的修改')）"
