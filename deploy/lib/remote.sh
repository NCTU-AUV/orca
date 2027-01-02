# 環境：真船，從筆電操作。大部分的動作就是 ssh 到船上（Jetson）跑同一支指令，在那裡載入的是 jetson/env.sh。由 target.sh 載入。
BOAT=${JETSON:-orin}                  # ~/.ssh/config 的 Host
BOAT_ROOT=workspace/orca
BOAT_DEPLOY=$BOAT_ROOT/deploy
# 拔掉網路線後約 9 秒就發現斷線，不會一直卡著
BOAT_SSH=(ssh -o ConnectTimeout=5 -o ServerAliveInterval=3 -o ServerAliveCountMax=3)

# ---------- 連線 ----------

# 有沒有在 ~/.ssh/config 設好：沒設的話 HostName 就是名稱本身
boat_configured() { [[ $(ssh -G "$BOAT" 2> /dev/null | sed -n 's/^hostname //p') != "$BOAT" ]]; }

boat_check() {
  if "${BOAT_SSH[@]}" -o BatchMode=yes "$BOAT" true; then return 0; fi
  if ! boat_configured; then die "這台電腦還沒設定怎麼連到船（${BOAT}）：先跑 deploy/setup.sh"; fi
  die "連不到船（${BOAT}）。Jetson 開機了嗎？網路線接了嗎？第一次用這台電腦的話先跑 deploy/setup.sh"
}

# boat_has <deploy/ 底下的指令>：船上有沒有這支（還沒更新過就沒有）
boat_has() { "${BOAT_SSH[@]}" -o BatchMode=yes "$BOAT" "test -x $BOAT_DEPLOY/$1"; }
need_boat_has() { if ! boat_has "$1"; then die '船上的程式太舊，還沒有這個指令：先跑 ./update.sh'; fi; }

# quote <參數...>：給遠端的 shell 用，每個前面有一個空格
quote() { local a; for a in "$@"; do printf ' %q' "$a"; done; }

# on_boat <deploy/ 底下的指令> [參數...]：在船上跑同一支指令，接著這個終端機
on_boat() {
  local script=$1 tty=-T
  shift
  if [[ -t 0 && -t 1 ]]; then tty=-t; fi
  "${BOAT_SSH[@]}" $tty "$BOAT" "ORCA_FROM_LAPTOP=1 $BOAT_DEPLOY/$script$(quote ${1+"$@"})"
}

# on_boat_any <stop.sh｜down.sh>：同上，但船上的程式還沒更新過（沒有這支）時改用它原本的 deploy/jetson/ 同名腳本
on_boat_any() {
  local tty=-T
  if [[ -t 0 && -t 1 ]]; then tty=-t; fi
  "${BOAT_SSH[@]}" $tty "$BOAT" \
    "cd $BOAT_DEPLOY && if [ -x $1 ]; then ORCA_FROM_LAPTOP=1 ./$1; else ./jetson/$1; fi"
}

# ---------- 船上的程式跟這台一不一樣 ----------

# code_version：目前資料夾（repo 根目錄）的程式的指紋，包含還沒 commit 的修改。筆電和船上各算一次來比
code_version() {
  {
    git rev-parse HEAD
    { git diff HEAD --no-renames --name-only -z; git ls-files -o --exclude-standard -z; } | while IFS= read -r -d '' f; do
      case $f in .claude/*|.vscode/*) continue ;; esac
      if [[ -f $f ]]; then echo "$f $(git hash-object --no-filters "$f")"; else echo "$f -"; fi
    done
  } | git hash-object --stdin
}

# boat_same_code：船上的程式跟這台一樣就回傳 0。BOAT_COMMIT 是船上的 commit（讀不到就是空的）
boat_same_code() {
  local theirs
  theirs=$({ declare -f code_version; echo 'git rev-parse HEAD && code_version'; } \
    | "${BOAT_SSH[@]}" -o BatchMode=yes "$BOAT" "cd $BOAT_ROOT && bash -s" 2> /dev/null) || theirs=''
  BOAT_COMMIT=$(sed -n 1p <<< "$theirs")
  [[ -n $theirs && $(sed -n 2p <<< "$theirs") == "$(cd "$ROOT" && code_version)" ]]
}

# boat_code_check：船上的程式跟這台不一樣時問要不要先更新。預設不更新：更新會蓋掉船上的東西
boat_code_check() {
  local answer
  if boat_same_code; then echo '船上的程式跟這台一樣'; return 0; fi
  BOAT_COMMIT=${BOAT_COMMIT:0:7}
  echo "注意：船上的程式跟這台不一樣（船上 ${BOAT_COMMIT:-讀不到}，這台 $(git -C "$ROOT" rev-parse --short=7 HEAD)，其中一邊可能還有沒 commit 的修改）" >&2
  if [[ ! -t 0 ]]; then echo '用船上現有的程式繼續。要更新的話：deploy/update.sh' >&2; return 0; fi
  read -r -p '  按 Enter 用船上現有的程式繼續，輸入 u 先更新：' answer || die '取消'
  if [[ $answer == u || $answer == U ]]; then "$DEPLOY/update.sh"; fi
}

# 會讓船動起來、起服務的指令，先確認這些
boat_ready() {
  boat_check
  need_boat_has "$1"
  boat_code_check
}

# ---------- 在船上跑同一支 ----------

env_up() { boat_ready up.sh; on_boat up.sh "$@"; }

env_mission() {
  local status=0
  boat_ready mission.sh
  on_boat mission.sh "$@" || status=$?
  if (( status == 255 )); then
    cat << EOF

跟船的連線斷了（拔掉網路線就會這樣）。剛才已經按過 Enter 的話，任務照樣在船上跑。
重新連上後：./status.sh 看狀態，./stop.sh 中止，./logs.sh 拉紀錄。
EOF
  fi
  exit "$status"
}

# 不先檢查連線、程式版本：越快送到越好
env_stop() {
  local status=0
  on_boat_any stop.sh || status=$?
  if (( status == 255 )); then die "連不到船（${BOAT}），沒有中止！要馬上停就用 kill switch（拿掉磁鐵）"; fi
  exit "$status"
}

env_down() {
  boat_check
  on_boat_any down.sh
  echo '紀錄拉回這台電腦：./logs.sh'
}

env_mark() { boat_check; need_boat_has mark.sh; on_boat mark.sh "$@"; }
env_pool_test() {
  local status=0
  boat_ready pool_test.sh
  on_boat pool_test.sh "$@" || status=$?
  if (( status == 255 )); then
    if [[ $1 == --bg ]]; then echo '跟船的連線斷了。測試照樣在船上跑，重新連上後用 ./status.sh 看、./stop.sh 中止' >&2
    else echo '跟船的連線斷了。船上可能還在跑，要好幾分鐘才會發現斷線：用 kill switch，或重新連上後 ./stop.sh' >&2; fi
  fi
  exit "$status"
}
env_qgc() { boat_ready qgc.sh; on_boat qgc.sh "$@"; }
env_autostart() { boat_ready autostart.sh; on_boat autostart.sh "$@"; }

env_status() {
  if ! boat_configured; then
    echo '  這台電腦還沒設定怎麼連到船：./setup.sh'
  elif ! "${BOAT_SSH[@]}" -o BatchMode=yes "$BOAT" true 2> /dev/null; then
    echo '  連不到（沒開機、網路線沒接，或任務正在水裡跑）'
  else
    if boat_same_code; then echo '  程式　　　跟這台一樣'; else echo '  程式　　　跟這台不一樣（./update.sh 更新）'; fi
    if boat_has status.sh; then on_boat status.sh || true; else echo '  船上的程式太舊，看不到其他狀態'; fi
  fi
}

# ---------- 鍵盤操控：程式在船上跑，視窗開在這台 ----------

env_teleop() {
  local status=0
  if [[ $MACHINE == ubuntu ]]; then need_display; fi
  boat_ready teleop.sh
  if [[ $MACHINE == mac ]]; then
    # 視窗是 macOS 原生的（mac/host/teleop_window.m），keyboard.py 在 Jetson 的容器裡跑，經 ssh 的反向通道（-R）連回來。
    # 兩頭都只聽 127.0.0.1，不對外開埠。Jetson 那頭用同一個埠號，剛好被佔用的話 ssh 直接結束，再跑一次就會換一個。
    # 視窗先開，Jetson 起服務、等錄影就緒的這段時間顯示 STARTING。網路斷了、卡住：0.5 秒停止出力、5 秒上鎖
    #（mac/box/teleop_remote.py），不用等 ssh 發現斷線；關視窗馬上上鎖。上鎖、收尾都在 Jetson 上做，ssh 斷了照樣做完
    source mac/window.sh
    open_window
    "${BOAT_SSH[@]}" -t -o ExitOnForwardFailure=yes -R "127.0.0.1:$WINDOW_PORT:127.0.0.1:$WINDOW_PORT" "$BOAT" \
      "ORCA_FROM_LAPTOP=1 ORCA_WINDOW=127.0.0.1:$WINDOW_PORT $BOAT_DEPLOY/teleop.sh$(quote ${1+"$@"})" || status=$?
  else
    "${BOAT_SSH[@]}" -X -t "$BOAT" "ORCA_FROM_LAPTOP=1 $BOAT_DEPLOY/teleop.sh$(quote ${1+"$@"})" || status=$?
  fi
  echo '紀錄拉回這台電腦：./logs.sh　收工：./down.sh'
  exit "$status"
}

# ---------- 紀錄 ----------
# 船上的場次拉回 deploy/jetson/logs/session/，結構一樣。只複製、不刪：船上的紀錄要清時自己在船上刪。
# 進行中的場次也可以拉（拉到當下為止）。

env_logs() {       # env_logs <all｜latest｜場次>
  local src=$BOAT_DEPLOY/jetson/logs/session dest=jetson/logs/session list latest
  boat_check
  mkdir -p "$dest"
  case $1 in
    all) rsync -a --stats --exclude current "$BOAT:$src/" "$dest/" ;;
    latest)
      list=$(ssh "$BOAT" "ls $src")
      latest=$(grep -E '^[0-9]{8}_[0-9]{6}$' <<< "$list" | sort | tail -n 1 || true)
      if [[ -z $latest ]]; then die "$BOAT 上沒有場次（~/${src}）"; fi
      echo "最近的場次：$latest"
      # 印出進度；中斷了再跑一次，傳到一半的檔案會接著傳
      rsync -a --stats --partial --progress "$BOAT:$src/$latest" "$dest/"
      echo '只拉了最近的一次，全部：./logs.sh all' ;;
    *) rsync -a --stats "$BOAT:$src/$1" "$dest/" ;;
  esac
  echo "→ $DEPLOY/$dest/"
}

# 切片、轉檔用拉回來的紀錄，在這台電腦上做。飛控上的 .BIN 要到船上才拿得到
env_slice() { on_pulled slice "$@"; }
env_fc_logs() {
  case $1 in
    list|fetch) boat_check; need_boat_has fc_logs.sh; on_boat fc_logs.sh "$@" ;;
    *) on_pulled fc_logs "$@" ;;
  esac
}
on_pulled() {
  local action=$1
  shift
  need_docker
  cd "$DEPLOY/jetson"
  source ./env.sh
  NO_SESSION_HINT='，先 ./logs.sh 拉回來'
  "env_$action" "$@"
}

# ---------- 看畫面 ----------

# foxglove_bridge 只聽 Jetson 的 127.0.0.1，不對外開埠：經 ssh 把它的 8765 埠轉到這台的 $PORT。
# 斷線（拔網路線下水、Jetson 重開機）後每 3 秒自動重連，Foxglove 那邊會自己重新連上。
# 影像請開壓縮過的 topic（…/compressed），沒壓縮的 640x480@15 每秒約 14 MB，網路線撐得住但 Foxglove 會卡
env_view() {
  local port=${PORT:-8765} running
  # 要先檢查：只有 IPv4 被佔用時，ssh 會只綁 IPv6、不停下來，Foxglove 就可能連到別人那邊
  if port_used "$port"; then
    die "這台電腦的 $port 埠已經有人在聽（另一個 view.sh？Mac 上的模擬用 ./down.sh sim 關），換一個：PORT=8766 $0"
  fi
  trap 'echo; exit 0' INT TERM
  while :; do
    if running=$("${BOAT_SSH[@]}" "$BOAT" 'docker ps --filter name=^orca-foxglove --format "{{.Status}}"'); then
      if [[ -z $running ]]; then echo "警告：$BOAT 上 foxglove 容器沒在跑（./up.sh 起服務）" >&2; fi
      echo "$(date +%T) 已連上 ${BOAT}，Foxglove 開 ws://localhost:${port}（Ctrl-C 結束）"
      "${BOAT_SSH[@]}" -N -o ExitOnForwardFailure=yes -L "$port:127.0.0.1:8765" "$BOAT" || true
      echo "$(date +%T) 與 $BOAT 斷線，3 秒後重連…" >&2
    else
      echo "$(date +%T) 連不上 ${BOAT}，3 秒後重試…" >&2
    fi
    sleep 3
  done
}
port_used() {
  if command -v ss > /dev/null; then
    ss -Hltn "sport = :$1" | grep -q .
  else                                        # macOS 沒有 ss
    lsof -nP -iTCP:"$1" -sTCP:LISTEN -t > /dev/null
  fi
}

# ---------- 更新船上的程式 ----------

# sync_code [rsync 的其他參數...]：把整個 repo 同步到船上。
# - 筆電是開發機、Jetson 只跑，--delete 會把 Jetson 上多出來的檔案刪掉。
# - 連同 .git 一起，場次紀錄的程式版本（info/git.txt）才跟這台的一致，包含還沒 commit 的修改。
# - 不同步、也不會刪的：各環境的 logs/（紀錄）、TensorRT 引擎（*.engine，在 Jetson 上轉的，只能在同型號、
#   同 TensorRT 版本的機器上用）和它的驗證紀錄（*.engine.checked，記著是哪一份模型轉的：模型換過 up.sh 會自己重轉）、
#   各台 Jetson 自己的設定（deploy/jetson/.env，例如 kill switch 的腳位）、這台的模擬與編輯器暫存、
#   Mac 的原生環境（deploy/mac/.pixi、.native，約 5 GB）、訓練 v3 的資料和存檔（ml/rfdetr/v3 的 data/、runs/，約 16 GB）、
#   Python 的 .venv/。rsync 不看 .gitignore，大的東西要在這裡列出來。
# - ml/rfdetr/weights/（偵測模型）不跟著程式更新，要換的話 env_update 會另外問，見 pick_model。換的時候也只蓋掉、不刪。
# - ml/bottom_bucket/weights/（底部相機的桶子模型）跟著更新：檔名帶版本，不會混到別版。這台沒有的話船上的留著。
#   .pth 船上用不到，不帶。
# - macOS 內建的 rsync（openrsync）也能用，所以用 --stats，不用它不認得的 --info。
sync_code() {
  rsync -a --delete --stats \
    --exclude '/deploy/*/logs/' \
    --exclude '*.engine' --exclude '*.engine.checked' \
    --exclude '/deploy/jetson/.env' \
    --filter 'P /ml/rfdetr/weights/*' \
    --filter 'P /ml/bottom_bucket/weights/*' --exclude '/ml/bottom_bucket/weights/*.pth' \
    --exclude '/deploy/mac/.pixi/' --exclude '/deploy/mac/.native/' --exclude '/.claude/' \
    --exclude '/ml/rfdetr/v3/data/' --exclude '/ml/rfdetr/v3/runs/' --exclude '.venv/' \
    --exclude '__pycache__/' --exclude '*.pyc' --exclude '.pytest_cache/' \
    --exclude '/.vscode/' \
    --exclude '/sim/worlds/generated/' \
    ${1+"$@"} "$ROOT/" "$BOAT:$BOAT_ROOT/"
}

# 偵測模型（ml/rfdetr/weights/）不進 git，每台電腦放的版本可能不一樣，所以不跟著程式一起更新：
# 2027-01-01 有一台放著 v2 的電腦更新程式，船上的 v3 就被換回 v2，下水才發現認不出資格門。
MODEL_DIR=ml/rfdetr/weights

# model_note < rfdetr-large.json：這個模型是哪一版，給人看的
model_note() {
  local json sha want tag size
  json=$(cat)
  if [[ -z $json ]]; then echo '讀不到是哪一版'; return 0; fi
  sha=$(exported_model <<< "$json")
  want=$(wanted_model)
  tag=$(sed -n 's#^URL=.*/download/\([^/]*\)/.*#\1#p' "$ROOT/ml/rfdetr/fetch_weights.sh" 2> /dev/null || true)
  size=$(sed -n 's/.*"resolution": *\([0-9]*\).*/\1/p' <<< "$json")
  if [[ $sha == "$want" ]]; then echo "${tag:-${sha:0:7}}（repo 指定的版本）${size:+，輸入 ${size}}"
  else echo "權重 ${sha:0:7}，不是 repo 指定的 ${tag:-版本}${size:+，輸入 ${size}}"
  fi
}

# pick_model <會變的檔案>：設定 SEND_MODEL，1 是這次連模型一起更新。船上已經有別的模型就問，預設不換
pick_model() {
  local changes f answer=''
  SEND_MODEL=0
  # Jetson 只用這三個檔。.pth 不一樣不算，要換模型時才一起帶過去
  changes=$(grep -E " $MODEL_DIR/(rfdetr-large\.onnx|rfdetr-large\.json|check_reference\.json)$" <<< "$1") || return 0
  for f in rfdetr-large.onnx rfdetr-large.json check_reference.json; do
    if [[ ! -f $ROOT/$MODEL_DIR/$f ]]; then
      echo "偵測模型：這台少了 ${f}，船上的不動"
      return 0
    fi
  done
  if ! grep -q '^蓋掉 ' <<< "$changes"; then
    echo "偵測模型：船上還沒有，會帶過去：$(model_note < "$ROOT/$MODEL_DIR/rfdetr-large.json")"
    SEND_MODEL=1
    return 0
  fi
  echo '偵測模型：船上的跟這台的不一樣'
  echo "  船上：$("${BOAT_SSH[@]}" -o BatchMode=yes "$BOAT" "cat $BOAT_ROOT/$MODEL_DIR/rfdetr-large.json" < /dev/null | model_note)"
  echo "  這台：$(model_note < "$ROOT/$MODEL_DIR/rfdetr-large.json")"
  if [[ -t 0 ]]; then
    read -r -p '  >>> 船上的模型也要換成這台的，就輸入 m 再按 Enter。直接按 Enter 是不換：' answer || answer=''
  fi
  if [[ $answer == m || $answer == M ]]; then SEND_MODEL=1; else echo '  船上的模型不動'; fi
}

env_update() {
  local running out changes mine answer skip=''
  # worktree 的 .git 是一個檔案，指到筆電上的路徑，同步過去會換掉 Jetson 的 .git 資料夾
  if [[ -f $ROOT/.git ]]; then
    die '這裡是 git worktree，同步過去 Jetson 上的 git 會壞掉，場次記不到程式版本。先在這裡 commit，再到主要的 repo 跑：git switch --detach <這個分支>，然後 deploy/update.sh'
  fi
  if ! command -v rsync > /dev/null; then die '這台電腦沒有 rsync。跑 deploy/setup.sh 看怎麼裝'; fi
  boat_check
  running=$("${BOAT_SSH[@]}" -o BatchMode=yes "$BOAT" 'docker ps -q --filter name=^orca-mission$ 2> /dev/null' || true)
  if [[ -n $running ]]; then die '船上有任務在跑，不更新。先 ./stop.sh，或等它結束'; fi

  echo '比對船上的程式…'
  # -n 只列出、不動檔案；-i 列出每個檔；-c 比內容，不看時間
  out=$(sync_code -n -i -c) || die "比對失敗（rsync 結束碼 $?），沒有更新，船上的程式沒變。再跑一次試試"
  # 每行是「<代號> 檔名」：*deleting 刪掉；<f+++ 船上沒有的；<fc、<f.s 內容不同。.git 裡的不列，用 commit 表示
  changes=$(LC_ALL=C awk '
    { name = $0; sub(/^[^ ]+ +/, "", name) }
    name ~ /^\.git\// || name ~ /\/$/ { next }
    $1 == "*deleting" { print "刪掉 " name }
    $1 ~ /^[<>]f\+/ { print "新增 " name }
    $1 ~ /^[<>]f(c|.s)/ { print "蓋掉 " name }' <<< "$out")
  boat_same_code || true                  # 要的是 BOAT_COMMIT
  mine=$(git -C "$ROOT" rev-parse HEAD)
  pick_model "$changes"
  if [[ $SEND_MODEL == 0 ]]; then
    skip=--exclude=/$MODEL_DIR/
    changes=$(grep -v " $MODEL_DIR/" <<< "$changes" || true)
  fi
  if [[ -z $changes && $BOAT_COMMIT == "$mine" ]]; then
    echo '船上的程式已經跟這台一樣，不用更新'
    return
  fi

  echo
  echo "commit：船上 ${BOAT_COMMIT:-沒有（或讀不到）} → 這台 $mine"
  if [[ -n $BOAT_COMMIT ]] && ! git -C "$ROOT" merge-base --is-ancestor "$BOAT_COMMIT" HEAD 2> /dev/null; then
    echo '  注意：船上的 commit 不在這台目前的分支裡，可能是別人更新上去的。先問一下，或先 git pull'
  fi
  list_changes 蓋掉 '船上會被蓋掉的檔案' "$changes"
  list_changes 刪掉 '船上會被刪掉的檔案（這台沒有的）' "$changes"
  echo "船上還沒有、會新增的檔案：$(grep -c '^新增 ' <<< "$changes" || true) 個"
  echo
  [[ -t 0 ]] || die '沒有確認就不更新：在終端機裡跑'
  read -r -p '  >>> 要更新就輸入 y 再按 Enter：' answer || answer=''
  if [[ $answer != y && $answer != Y ]]; then echo '沒有更新，船上的程式沒變'; exit 1; fi
  sync_code ${skip:+"$skip"} || die "更新到一半失敗（rsync 結束碼 $?），船上的程式現在新舊混在一起。再跑一次 ./update.sh，成功之前不要開船"
  echo "已更新 $BOAT:~/${BOAT_ROOT}（$(git -C "$ROOT" rev-parse --short HEAD)$(git -C "$ROOT" diff --quiet HEAD || echo '+未提交的修改')）"
}

list_changes() {     # list_changes <蓋掉｜刪掉> <說明> <清單>
  local lines n
  lines=$(grep "^$1 " <<< "$3" | cut -d' ' -f2-) || return 0
  n=$(wc -l <<< "$lines" | tr -d ' ')
  echo "$2（$n 個）："
  sed -n '1,30s/^/  /p' <<< "$lines"
  if (( n > 30 )); then echo "  …還有 $((n - 30)) 個"; fi
}
