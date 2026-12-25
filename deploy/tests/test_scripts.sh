#!/usr/bin/env bash
# deploy/ 腳本的測試：把 deploy/ 複製到暫存資料夾，PATH 最前面放假的 docker、ssh、scp、systemctl，跑真的腳本，
# 看它做了什麼。不需要 Docker、Jetson、RPi，幾秒：
#
#   deploy/tests/test_scripts.sh                       # 全部
#   deploy/tests/test_scripts.sh test_sync             # 只跑一個
#   deploy/tests/test_scripts.sh laptop                # 只跑筆電上直接跑的腳本（下面的 LAPTOP）
#
# 其他腳本在 Jetson、Ubuntu 或 deploy/mac 的環境裡跑，要 bash 5 和 GNU 的工具；LAPTOP 那些用 macOS 內建的也要能跑。
# Mac 上在 repo 根目錄：
#
#   PATH="$PWD/deploy/mac/.pixi/envs/gz/bin:$PATH" deploy/tests/test_scripts.sh                # 全部
#   env PATH=/usr/bin:/bin:/usr/sbin:/sbin /bin/bash deploy/tests/test_scripts.sh laptop      # 內建的 bash 3.2、BSD 工具
#   docker run --rm -v "$PWD:/w:ro" ros:humble bash /w/deploy/tests/test_scripts.sh           # 全部，Linux
#
# test_sync 要 rsync，沒裝就跳過（ros:humble 沒有，CI 會先裝）。
set -uo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
FAILED=0
SESSION=20260101_000000

# ---------- 假的指令 ----------

mkdir -p "$TMP/bin"

# 映像、容器的狀態是 $STATE 底下的檔案：
#   image/<映像>        「ID 指紋」
#   container/<服務>    「up|exited 映像ID 映像名稱 載入的引擎」
#   log                 每次呼叫的參數
#   其他檔名（mission、check_fails…）存在就模擬那種狀況
cat > "$TMP/bin/docker" << 'EOF'
#!/bin/bash
echo "$*" >> "$STATE/log"
W=../../ml/rfdetr/weights
ENGINE=rfdetr-large.sm87.trt10.3.0.fp16.engine

build() { echo "$1#$(date +%s%N) $2" > "$STATE/image/$1"; }
image_of() {
  case $1 in
    object_detector) if [[ ${PWD##*/} == jetson ]]; then echo orca-perception-jetson; else echo orca-perception; fi ;;
    *) echo orca-base ;;
  esac
}
start() {     # 啟動（沒有容器就建立）：偵測在這時載入引擎，錄影在這時開 bag
  local f=$STATE/container/$1 id image
  if [[ -f $f ]]; then read -r _ id image _ < "$f"; else image=$(image_of "$1"); read -r id _ < "$STATE/image/$image"; fi
  echo "up $id $image $(cat "$W/$ENGINE" 2> /dev/null)" > "$f"
  if [[ $1 == recorder ]]; then
    mkdir -p "logs/session/$(cat logs/session/current)/bag_1"
    touch "logs/session/$(cat logs/session/current)/bag_1/0.mcap" "logs/session/$(cat logs/session/current)/bag_1/metadata.yaml"
  fi
}

case "$*" in
  'image inspect '*'{{.Id}}'*) [[ -f $STATE/image/$5 ]] && cut -d' ' -f1 "$STATE/image/$5" ;;
  'image inspect '*build-hash*) [[ -f $STATE/image/$5 ]] && cut -d' ' -f2 "$STATE/image/$5" ;;
  'image inspect orca-'*) ;;
  'run --rm --gpus all --entrypoint bash '*) exec bash -c "${@: -1}" ;;      # export_onnx.sh
  'run --rm --network none '*'--entrypoint python3 orca-base '*) ;;             # fc_logs_tool
  'ps -q '*service=mission*) [[ ! -f $STATE/mission ]] || echo mission ;;
  'ps -aq '*project=orca*oneoff=False*) ls "$STATE/container" ;;
  'inspect -f '*compose.service*)
    for s in "${@:4}"; do read -r _ id image _ < "$STATE/container/$s"; echo "$s $id $image"; done ;;

  'compose build fc_adapter') build orca-base "$ORCA_BASE_HASH" ;;
  'compose build object_detector')
    [[ ! -f $STATE/build_fails ]] || exit 1
    if [[ ${PWD##*/} == jetson ]]; then build orca-perception-jetson "$ORCA_PERCEPTION_JETSON_HASH"
    else build orca-perception "$ORCA_PERCEPTION_HASH"; fi ;;
  'compose --profile mission build mission') build orca-mission "$ORCA_MISSION_HASH" ;;
  'compose --profile vision build object_detector') build orca-perception "$ORCA_PERCEPTION_HASH" ;;
  'compose build '*) ;;

  'compose run '*build_engine*)
    if [[ ! -f $W/$ENGINE ]]; then
      [[ ! -f $STATE/convert_fails ]] || exit 1
      cp "$W/rfdetr-large.onnx" "$W/$ENGINE"
      echo CONVERT >> "$STATE/log"
    fi
    echo "/model/$ENGINE" ;;
  'compose run '*check_export.py*)
    echo CHECK >> "$STATE/log"
    [[ ! -f $STATE/check_fails ]] && cmp -s "$W/rfdetr-large.onnx" "$W/$ENGINE" ;;

  'compose ps --status running --services') grep -l '^up ' "$STATE"/container/* 2> /dev/null | sed 's|.*/||' ;;
  'compose stop '*)
    for s in "${@:3}"; do [[ ! -f $STATE/container/$s ]] || { sed -i.bak 's/^up /exited /' "$STATE/container/$s"; rm "$STATE/container/$s.bak"; }; done ;;
  'compose up -d --no-recreate '*) for s in "${@:5}"; do grep -qs '^up ' "$STATE/container/$s" || start "$s"; done ;;
  'compose up -d --force-recreate '*) ;;
  'compose up -d '*)
    for s in "${@:4}"; do
      if [[ -f $STATE/container/$s ]]; then
        read -r _ id image _ < "$STATE/container/$s"
        [[ $id == "$(cut -d' ' -f1 "$STATE/image/$image")" ]] || rm "$STATE/container/$s"
      fi
      grep -qs '^up ' "$STATE/container/$s" || start "$s"
    done ;;

  'compose exec '*'topic echo '*) echo 'connected: true' ;;
  'compose exec '*' fc_params '*)
    [[ ! -f $STATE/params_fail ]] || exit 1
    out=$(grep -o '/sessions/[^ ]*' <<< "$*")
    echo '# 快照' > "logs/session/${out#/sessions/}"
    if [[ -f $STATE/params_bad && "$*" == *' --check'* ]]; then echo 'JS_GAIN_DEFAULT 是 0.5，應該是 1'; exit 3; fi ;;
  'compose exec '*/orca/tools/fc_logs/fc_logs.py*) exec "$(dirname "$0")/fc_logs" "${@:7}" ;;
  'compose exec '*' pkill '*) touch "$STATE/pool_killed" ;;
  'compose exec '*/orca/tools/pool_tests/*)
    [[ ! -f $STATE/pool_status ]] || exit "$(cat "$STATE/pool_status")"
    trap '' HUP            # 真的 docker compose exec 在終端機關掉之後也還在，等容器裡的程式結束
    touch "$STATE/pool_running"
    until [[ -f $STATE/pool_killed ]]; do /bin/sleep 0.05; done ;;
  'compose exec '*) ;;

  # 比對到的那行後面還有很多輸出，讀的人提早結束的話會寫不出去而失敗，跟真的 docker 一樣
  'compose logs '*|'compose --profile record logs '*)
    [[ ! -f $STATE/not_ready ]] || exit 0
    echo '模型：'; echo 'MAG0 initial yaw alignment complete'; echo 'Subscribed to topic'
    for i in {1..20000}; do echo "後面的輸出 $i" || exit 1; done ;;
  'compose --profile sweep run '*evaluate.py*) mkdir -p "logs/detect/$RUN"; echo 報告 > "logs/detect/$RUN/summary.md" ;;
  'compose --profile '*) ;;
  *) echo "測試的假 docker 沒有這個指令：$*" >&2; exit 99 ;;
esac
EOF

# tools/fc_logs/fc_logs.py：飛控上的檔案是 $STATE/fc/<8 位編號>.BIN。/sessions/ 換成本機的路徑
cat > "$TMP/bin/fc_logs" << 'EOF'
#!/bin/bash
[[ $1 != --device ]] || shift 2
case $1 in
  list) for f in $(ls "$STATE/fc"); do n=$(basename "$f" .BIN); echo "$((10#$n)) $(stat -c %s "$STATE/fc/$f")"; done ;;
  get)
    dest=${2/#\/sessions/logs/session}
    [[ ! -f $STATE/get_fails ]] || exit 1
    mkdir -p "$dest"
    for n in "${@:3}"; do
      echo "GET $n" >> "$STATE/log"
      f=$(printf '%08d.BIN' "$n")
      cp "$STATE/fc/$f" "$dest/$f"
      echo "$n $(stat -c %s "$dest/$f") 1"
    done ;;
esac
EOF

# 遠端主機是 $REMOTE 資料夾
cat > "$TMP/bin/ssh" << 'EOF'
#!/bin/bash
if [[ -f $STATE/ssh_fails ]]; then echo 'ssh: Could not resolve hostname orin' >&2; exit 255; fi
while [[ $1 == -* ]]; do case $1 in -o|-l|-p) shift 2 ;; *) shift ;; esac; done
shift
cd "$REMOTE" && HOME=$REMOTE exec bash -c "$*"
EOF
cat > "$TMP/bin/scp" << 'EOF'
#!/bin/bash
[[ $1 != -q ]] || shift
from=$1 to=$2
[[ $from != *:* ]] || from=$REMOTE/${from#*:}
[[ $to != *:* ]] || to=$REMOTE/${to#*:}
if [[ -f $STATE/scp_breaks ]]; then head -c 500 "$from" > "$to"; exit 1; fi
cp "$from" "$to"
EOF

# cam-relay 服務：$STATE/cam_relay 是正在跑的程式內容。start 時已經在跑就什麼都不做
cat > "$TMP/bin/systemctl" << 'EOF'
#!/bin/bash
load() { cp "$REMOTE/workspace/cam-relay/cam_relay.py" "$STATE/cam_relay"; }
case "$*" in
  *'enable --now cam-relay.service') [[ -f $STATE/cam_relay ]] || load ;;
  *'restart cam-relay.service') load ;;
esac
EOF
printf '#!/bin/bash\nexec /bin/sleep 0.01\n' > "$TMP/bin/sleep"

# 記下筆電這端給 rsync 的參數（--server 是 ssh 那端起的），再跑真的
if RSYNC=$(command -v rsync); then
  printf '#!/bin/bash\n[[ $1 == --server ]] || echo "$*" >> "$STATE/rsync"\nexec "%s" "$@"\n' "$RSYNC" > "$TMP/bin/rsync"
fi

# 遙控的鎖（macOS 沒有 flock）。$STATE/lock 是 closing：上一次還在收尾，等得到；busy：等不到。有 $STATE/next：下一次在等
cat > "$TMP/bin/flock" << 'EOF'
#!/bin/bash
echo "flock $*" >> "$STATE/log"
if [[ $* == '-n . true' ]]; then [[ ! -f $STATE/next ]]; exit; fi
[[ ! -f $STATE/lock ]] || [[ $1 == -w && $(cat "$STATE/lock") == closing ]]
EOF

# 下載：給 $STATE/served 的內容
cat > "$TMP/bin/curl" << 'EOF'
#!/bin/bash
echo "curl $*" >> "$STATE/log"
while [[ $1 != -o ]]; do shift; done
cp "$STATE/served" "$2"
EOF

# deploy/sim 的腳本在 Mac 上會擋下來。預設當成 Linux，在 Mac 上跑測試才測得到
cat > "$TMP/bin/uname" << 'EOF'
#!/bin/bash
[[ $* == -s ]] || exec /usr/bin/uname "$@"
if [[ -f $STATE/mac ]]; then echo Darwin; else echo Linux; fi
EOF
chmod +x "$TMP"/bin/*

# ---------- 共用 ----------

# setup：新的一份 repo（BOX）和狀態
setup() {
  local dir
  dir=$(mktemp -d "$TMP/box.XXXXXX")
  BOX=$dir/repo
  export STATE=$dir/state REMOTE=$dir/remote
  mkdir -p "$STATE"/{image,container,fc} "$REMOTE" "$BOX"/{src,sim} "$BOX/ml/rfdetr/weights" \
    "$BOX/src/orca_bridge/config" "$BOX/tools/pool_tests" "$BOX/tools/fc_logs"
  tar -C "$REPO" --exclude='deploy/*/logs' --exclude=deploy/mac -cf - deploy docker .dockerignore sim/worlds | tar -C "$BOX" -xf -
  cp "$REPO/src/orca_bridge/config/mavros_serial.yaml" "$BOX/src/orca_bridge/config/"
  touch "$BOX/tools/pool_tests/water_depth.py" "$BOX/tools/fc_logs/fc_logs.py"
  touch "$BOX/ml/rfdetr/weights/checkpoint_best_total.pth"
  local f
  for f in rfdetr-large.onnx rfdetr-large.json check_reference.json; do echo old > "$BOX/ml/rfdetr/weights/$f"; done
  mkdir -p "$BOX"/deploy/{laptop,jetson}/logs/session
}

# run <deploy 底下的腳本> [參數...]：結束碼放 RC，輸出放 $STATE/out，這次的 docker 呼叫放 $STATE/log
run() {
  : > "$STATE/log"
  # 經過 cat：up.sh 的 tee /dev/stderr 會把直接接成檔案的輸出清空
  PATH=$TMP/bin:$PATH timeout 60 bash "$BOX/deploy/$1" "${@:2}" 2>&1 < /dev/null | cat > "$STATE/out"
  RC=${PIPESTATUS[0]}
}

ok() {        # ok <說明> <條件（指令）...>
  local what=$1
  shift
  if ! "$@"; then
    FAILED=1
    echo "  沒過：$what"
    if [[ -f $STATE/out ]]; then tail -n 15 "$STATE/out" | cut -c1-300 | sed 's/^/      /'; fi
  fi
}
said() { grep -q -- "$1" "$STATE/out"; }
called() { grep -q -- "$1" "$STATE/log"; }
not() { ! "$@"; }
count() { [[ $(grep -c -- "$1" "$STATE/log") == "$2" ]]; }
rc() { [[ $RC == "$1" ]]; }
failed() { [[ $RC != 0 && $RC != 124 ]]; }                       # 124：timeout
loaded() { [[ $(cut -d' ' -f4 "$STATE/container/object_detector") == "$1" ]]; }     # 在跑的偵測載入的是哪個引擎
same_image() { [[ $(cut -d' ' -f2 "$STATE/container/$1") == "$(cut -d' ' -f1 "$STATE/image/$2")" ]]; }

# ---------- 測試 ----------

# 換了偵測模型：重轉、重驗證，在跑的 object_detector 換成新的引擎
test_engine() {
  setup
  local w=$BOX/ml/rfdetr/weights checked=$BOX/ml/rfdetr/weights/rfdetr-large.sm87.trt10.3.0.fp16.engine.checked
  run jetson/up.sh
  ok '第一次：轉、驗證、記指紋' rc 0
  ok '第一次：轉一次' count CONVERT 1
  ok '第一次：驗證一次' count CHECK 1
  ok '第一次：有指紋' grep -q 'sha256=[0-9a-f]\{64\}$' "$checked"
  run jetson/up.sh
  ok '沒換模型：成功' rc 0
  ok '沒換模型：不轉' count CONVERT 0
  ok '沒換模型：不驗證' count CHECK 0
  ok '沒換模型：偵測不停' not called '^compose stop object_detector'

  echo new > "$w/rfdetr-large.onnx"
  touch "$STATE/mission"
  run jetson/up.sh
  ok '任務在跑：成功' rc 0
  ok '任務在跑：不轉' count CONVERT 0
  ok '任務在跑：偵測不停' not called '^compose stop object_detector'
  ok '任務在跑：有提醒' said '引擎這次不轉'
  rm "$STATE/mission"
  run jetson/up.sh
  ok '換模型：成功' rc 0
  ok '換模型：重轉' count CONVERT 1
  ok '換模型：驗證' count CHECK 1
  ok '換模型：在跑的偵測換成新引擎' loaded new
  run jetson/up.sh
  ok '換模型之後：不再轉' count CONVERT 0

  echo '{"class_names": ["b", "a"]}' > "$w/rfdetr-large.json"
  run jetson/up.sh
  ok '只換類別名稱：也重轉' count CONVERT 1

  echo '2026-01-01 00:00:00 驗證通過' > "$checked"
  run jetson/up.sh
  ok '沒有指紋的舊紀錄、引擎是對的：只驗證' count CONVERT 0
  ok '沒有指紋的舊紀錄、引擎是對的：補上指紋' grep -q sha256= "$checked"
  echo '2026-01-01 00:00:00 驗證通過' > "$checked"
  echo newer > "$w/rfdetr-large.onnx"
  run jetson/up.sh
  ok '沒有指紋的舊紀錄、引擎是舊的：成功' rc 0
  ok '沒有指紋的舊紀錄、引擎是舊的：重轉一次' count CONVERT 1
  ok '沒有指紋的舊紀錄、引擎是舊的：偵測換成新引擎' loaded newer

  echo newest > "$w/rfdetr-large.onnx"
  touch "$STATE/convert_fails"
  run jetson/up.sh
  ok '轉到一半中斷：失敗' failed
  ok '轉到一半中斷：沒留驗證紀錄' not test -e "$checked"
  rm "$STATE/convert_fails"
  run jetson/up.sh
  ok '中斷後再跑：成功' rc 0
  ok '中斷後再跑：偵測是新引擎' loaded newest

  echo bad > "$w/rfdetr-large.onnx"
  touch "$STATE/check_fails"
  run jetson/up.sh
  ok '驗證沒過：停下來' rc 1
  ok '驗證沒過：不寫驗證紀錄' not test -e "$checked"
  ok '驗證沒過：不起服務' not called '^compose up'
  run jetson/up.sh
  ok '驗證沒過、再跑一次：還是停下來' rc 1
  rm "$STATE/check_fails"
  echo fixed > "$w/rfdetr-large.onnx"
  run jetson/up.sh
  ok '驗證沒過之後換一份好的模型：成功' rc 0
  ok '驗證沒過之後換一份好的模型：偵測是新引擎' loaded fixed
}

# ONNX 不是從 fetch_weights.sh 指定的權重匯出的：只提醒，照樣起
test_stale_onnx() {
  setup
  local dir=$BOX/ml/rfdetr v2=0c8eccf88c103515d8616087738252aef2e6c69e9a1ff06bb184a28adba9c2c8 warning='警告：偵測的 ONNX'
  run jetson/up.sh
  ok '沒有 fetch_weights.sh：成功' rc 0
  ok '沒有 fetch_weights.sh：不提醒' not said "$warning"
  echo "SHA256=$v2" > "$dir/fetch_weights.sh"
  run jetson/up.sh
  ok '.json 沒記權重、權重沒換過：不提醒' not said "$warning"
  echo SHA256=12ab > "$dir/fetch_weights.sh"
  run jetson/up.sh
  ok '換了權重、.json 沒記：成功' rc 0
  ok '換了權重、.json 沒記：提醒' said "$warning"
  ok '換了權重、.json 沒記：引擎不重轉' count CONVERT 0

  # 真的跑 export_onnx.sh 裡的程式，只有 rfdetr 是假的：.json 的格式要跟 up.sh 讀的對得上
  mkdir "$STATE/py"
  cp "$REPO/ml/rfdetr/export_onnx.sh" "$dir/"
  cat > "$STATE/py/rfdetr.py" << 'EOF'
import os
class RFDETRLarge:
    class_names = ['gate']
    def __init__(self, **kw): pass
    def export(self, **kw):
        if os.path.exists(os.environ['STATE'] + '/export_fails'): raise RuntimeError('disk full')
EOF
  cat > "$STATE/py/python3" << EOF
#!/bin/bash
[[ \$1 == - ]] || { echo "RAN \$1" >> "\$STATE/log"; exit; }
sed 's|/model/|$dir/weights/|' | PYTHONPATH=\$STATE/py "$(command -v python3)" -
EOF
  chmod +x "$STATE/py/python3"
  echo 新的權重 > "$dir/weights/checkpoint_best_total.pth"
  PATH=$STATE/py:$PATH run ../ml/rfdetr/export_onnx.sh
  ok '匯出：成功' rc 0
  ok '匯出：有比對' count '^RAN .*check_export.py' 2
  echo "SHA256=$(sha256sum "$dir/weights/checkpoint_best_total.pth" | cut -c1-64)" > "$dir/fetch_weights.sh"
  run jetson/up.sh
  ok '用新的權重匯出過：成功' rc 0
  ok '用新的權重匯出過：不提醒' not said "$warning"
  echo SHA256=12ab > "$dir/fetch_weights.sh"
  run jetson/up.sh
  ok '匯出之後又換了權重：提醒' said "$warning"
  touch "$STATE/export_fails"
  PATH=$STATE/py:$PATH run ../ml/rfdetr/export_onnx.sh
  ok '匯出失敗：失敗' failed
  ok '匯出失敗：說原因' said 'disk full'
  ok '匯出失敗：不拿舊的 ONNX 比對' not called '^RAN'
}

# 上一次 build 完就中斷：這次要重開還在用舊映像的容器。任務在跑時不重開
test_recreate() {
  local d
  for d in laptop jetson; do
    setup
    run $d/up.sh
    ok "$d 第一次" rc 0
    run $d/up.sh
    ok "$d 沒變：不重開" called '^compose up -d --no-recreate '

    echo '# 改了' >> "$BOX/docker/base.Dockerfile"           # 三個映像的指紋都變了
    echo '# 改了' >> "$BOX/docker/entrypoint.sh"
    touch "$STATE/build_fails"
    run $d/up.sh
    ok "$d 後面的 build 失敗" failed
    ok "$d 中斷時 orca-base 已經是新的" not same_image fc_adapter orca-base
    rm "$STATE/build_fails"
    # 偵測的映像也 build 好了才中斷，下一次就沒有任何映像要 build
    (cd "$BOX/deploy/$d" && source ../../docker/build-hash.sh && PATH=$TMP/bin:$PATH docker compose build object_detector)

    touch "$STATE/mission"
    run $d/up.sh
    ok "$d 任務在跑：成功" rc 0
    ok "$d 任務在跑：不重開" called '^compose up -d --no-recreate '
    ok "$d 任務在跑：容器沒動" not same_image fc_adapter orca-base
    ok "$d 任務在跑：有提醒" said '容器不重開'
    rm "$STATE/mission"

    run $d/up.sh
    ok "$d 中斷後再跑：成功" rc 0
    ok "$d 中斷後再跑：沒有 build" not called ' build '
    ok "$d 中斷後再跑：fc_adapter 換成新映像" same_image fc_adapter orca-base
    ok "$d 中斷後再跑：印出重開哪些" said '還在用舊的映像，重開：.*fc_adapter'
    run $d/up.sh
    ok "$d 再一次：不重開" called '^compose up -d --no-recreate '
    touch "$STATE/mission"
    run $d/up.sh --build
    ok "$d 任務在跑、--build：不重開" called '^compose up -d --no-recreate '
  done
}

# 飛控的關鍵參數不對：明顯警告，照樣開場次
test_fc_params() {
  setup
  touch "$STATE/params_bad"
  run laptop/up.sh
  ok '參數不對：照樣就緒' rc 0
  ok '參數不對：列出哪個' said 'JS_GAIN_DEFAULT 是 0.5'
  ok '參數不對：警告' said '警告：飛控的關鍵參數不對'
  ok '參數不對：不當成沒拍到' not said '快照沒拍到'
  setup
  touch "$STATE/params_fail"
  run laptop/up.sh
  ok '沒拍到：照樣就緒' rc 0
  ok '沒拍到：說沒拍到' said '快照沒拍到'
  ok '沒拍到：沒有參數警告' not said '關鍵參數不對'
  setup
  run laptop/up.sh
  ok '參數都對：沒有警告' not said '關鍵參數不對'
}

# 拉飛控的 .BIN：沒拉完要回報失敗，不留下不完整的檔；重試只拉缺的
test_fc_logs() {
  local d dir
  for d in laptop jetson; do
    setup
    dir=$BOX/deploy/$d/logs/session/$SESSION
    mkdir -p "$dir/info"
    echo > "$dir/info/fc_logs_start.txt"              # 開始時飛控上沒有任何 .BIN
    echo "up x orca-base" > "$STATE/container/fc_adapter"
    mkdir -p "$REMOTE/mavproxy-venv/bin"           # RPi 上的 python fc_logs.py
    printf '#!/bin/bash\nshift\nexec "%s" "$@"\n' "$TMP/bin/fc_logs" > "$REMOTE/mavproxy-venv/bin/python"
    chmod +x "$REMOTE/mavproxy-venv/bin/python"
    head -c 1000 /dev/zero > "$STATE/fc/00000014.BIN"

    run $d/fc_logs.sh fetch $SESSION
    ok "$d 正常：成功" rc 0
    ok "$d 正常：檔案完整" cmp "$STATE/fc/00000014.BIN" "$dir/fc_logs/00000014.BIN"
    head -c 2000 /dev/zero > "$STATE/fc/00000015.BIN"
    run $d/fc_logs.sh fetch $SESSION
    ok "$d 多一個檔：成功" rc 0
    ok "$d 多一個檔：只拉新的" not called 'GET 14'
    ok "$d 多一個檔：有拉到" cmp "$STATE/fc/00000015.BIN" "$dir/fc_logs/00000015.BIN"
    run $d/fc_logs.sh fetch $SESSION
    ok "$d 都拉過了：成功" rc 0
    ok "$d 都拉過了：不拉" not called GET

    head -c 3000 /dev/zero > "$STATE/fc/00000014.BIN"            # 再次解鎖，接著寫同一個檔
    touch "$STATE/get_fails"
    run $d/fc_logs.sh fetch $SESSION
    ok "$d 檔案變大但沒拉到：回報失敗" rc 1
    ok "$d 檔案變大但沒拉到：說哪個" said '00000014.BIN 沒拉到'
    rm "$STATE/get_fails"
    if [[ $d == laptop ]]; then
      touch "$STATE/scp_breaks"
      rm "$dir/fc_logs/00000014.BIN"
      run $d/fc_logs.sh fetch $SESSION
      ok "$d 複製到一半斷線：回報失敗" rc 1
      ok "$d 複製到一半斷線：不留不完整的檔" not compgen -G "$dir/fc_logs/00000014.BIN*"
      rm "$STATE/scp_breaks"
    fi
    run $d/fc_logs.sh fetch $SESSION
    ok "$d 重試：成功" rc 0
    ok "$d 重試：檔案完整" cmp "$STATE/fc/00000014.BIN" "$dir/fc_logs/00000014.BIN"
  done
}

# 不給參數：從哪個資料夾跑都要印用法
test_fc_logs_usage() {
  setup
  local d
  for d in laptop jetson; do
    (cd "$BOX" && PATH=$TMP/bin:$PATH bash deploy/$d/fc_logs.sh) > "$STATE/out" 2>&1
    RC=$?
    ok "$d 沒有參數：結束碼 2" rc 2
    ok "$d 沒有參數：印用法" said 'fc_logs.sh fetch'
  done
}

# 沒給場次就用最近的一個；沒有場次要說，不能默默結束
test_latest_session() {
  setup
  local root=$BOX/deploy/jetson/logs/session
  mkdir -p "$root"/{$SESSION,20261203_101500,2026120_3101500,20261203_101500.bak}
  run jetson/slice.sh --match gate_pass
  ok 'slice.sh：成功' rc 0
  ok 'slice.sh：用最近的場次' called 'bag_slice /sessions/20261203_101500 --match gate_pass$'
  run jetson/fc_logs.sh csv
  ok 'fc_logs.sh csv：成功' rc 0
  ok 'fc_logs.sh csv：用最近的場次' called 'bin_time.py /sessions/20261203_101500$'
  rm -r "$root"
  run jetson/slice.sh --match gate_pass
  ok 'slice.sh 沒有場次：結束碼 2' rc 2
  ok 'slice.sh 沒有場次：有說' said '找不到場次'
  run jetson/fc_logs.sh csv
  ok 'fc_logs.sh csv 沒有場次：結束碼 1' rc 1
  ok 'fc_logs.sh csv 沒有場次：有說' said '找不到場次'
}

# 標記裡的程式版本：Finder 產生的 .DS_Store 不算修改
test_git_version() {
  setup
  export GIT_CONFIG_GLOBAL=/dev/null           # 使用者自己的設定可能本來就忽略 .DS_Store
  cp "$REPO/.gitignore" "$BOX/"
  git -C "$BOX" init -q
  git -C "$BOX" add .
  git -C "$BOX" -c user.name=t -c user.email=t@t commit -qm t
  version() { (cd "$BOX/deploy/jetson" && source ../common.sh && session_git_version) > "$STATE/out"; }
  touch "$BOX/src/.DS_Store" "$BOX/tools/.DS_Store"
  version
  ok '只多了 .DS_Store：沒有 +dirty' grep -qx '[0-9a-f]\{7\}' "$STATE/out"
  touch "$BOX/src/new.py"
  version
  ok '多了程式：+dirty' said '+dirty$'
  unset GIT_CONFIG_GLOBAL
}

# 下載權重：sha256 對的才放進 weights/
test_fetch_weights() {
  setup
  local out=$BOX/ml/rfdetr/weights/checkpoint_best_total.pth
  echo 權重 > "$STATE/served"
  sed "s/^SHA256=.*/SHA256=$(sha256sum "$STATE/served" | cut -c1-64)/" "$REPO/ml/rfdetr/fetch_weights.sh" > "$BOX/ml/rfdetr/fetch_weights.sh"
  rm "$out"
  run ../ml/rfdetr/fetch_weights.sh
  ok '沒有權重：成功' rc 0
  ok '沒有權重：下載' cmp "$STATE/served" "$out"
  run ../ml/rfdetr/fetch_weights.sh
  ok '已經有了：成功' rc 0
  ok '已經有了：不下載' not called curl
  echo 壞的 > "$out"
  run ../ml/rfdetr/fetch_weights.sh
  ok '現有的檔案不對：重新下載' cmp "$STATE/served" "$out"
  rm "$out"
  echo 壞的 > "$STATE/served"
  run ../ml/rfdetr/fetch_weights.sh
  ok '下載到不對的檔案：失敗' failed
  ok '下載到不對的檔案：不放進 weights/' not test -e "$out"
}

# 水池測試跑到一半關掉終端機（ssh 斷線）：要送 SIGTERM 給容器裡的程式
test_pool_test() {
  setup
  mkdir -p "$BOX/deploy/laptop/logs/session/$SESSION"
  echo $SESSION > "$BOX/deploy/laptop/logs/session/current"
  echo "up x orca-base" > "$STATE/container/fc_adapter"
  echo 3 > "$STATE/pool_status"
  run laptop/pool_test.sh water_depth 0.1
  ok '正常結束：結束碼照傳' rc 3
  ok '正常結束：參數照傳' called 'pool_tests/water_depth.py 0.1$'
  ok '正常結束：不送 SIGTERM' not called pkill
  rm "$STATE/pool_status"
  : > "$STATE/log"
  PATH=$TMP/bin:$PATH timeout 60 python3 - "$BOX/deploy/laptop/pool_test.sh" > "$STATE/out" 2>&1 << 'EOF'
# pty.fork：腳本是這個終端機的 session leader，跟 ssh -t orin .../pool_test.sh 一樣
import os, pty, sys, time
pid, master = pty.fork()
if pid == 0:
    os.execvp('bash', ['bash', sys.argv[1], 'water_depth'])
deadline = time.monotonic() + 20
while not os.path.exists(os.environ['STATE'] + '/pool_running'):
    if time.monotonic() > deadline:
        sys.exit('測試程式沒有起來')
    time.sleep(0.02)
os.close(master)        # 關掉終端機
while time.monotonic() < deadline + 20:
    done, status = os.waitpid(pid, os.WNOHANG)
    if done:
        sys.exit(os.waitstatus_to_exitcode(status) % 256)
    time.sleep(0.02)
sys.exit('腳本沒有結束')
EOF
  RC=$?
  ok '關終端機：結束碼 129' rc 129
  ok '關終端機：送 SIGTERM' called '^compose exec -T fc_adapter pkill -TERM -f /orca/tools/pool_tests/water_depth.py$'
}

# 同步到 Jetson、拉回紀錄。來源的 weights/ 沒有 ONNX（沒跑過 export_onnx.sh 的機器）
test_sync() {
  if ! command -v rsync > /dev/null; then
    echo '  跳過：沒有 rsync'
    return
  fi
  setup
  unset JETSON
  local dst=$REMOTE/workspace/orca f args sessions=workspace/orca/deploy/jetson/logs/session
  mkdir -p "$dst"/{old,ml/rfdetr/weights,deploy/jetson/logs/session/{20251231_235959,$SESSION}} "$BOX"/deploy/mac/{.pixi,.native} "$BOX/.claude"
  for f in rfdetr-large.onnx rfdetr-large.json check_reference.json x.engine x.engine.checked; do
    echo jetson > "$dst/ml/rfdetr/weights/$f"
  done
  touch "$dst/old/f" "$dst/deploy/jetson/logs/session/$SESSION/x.csv" "$BOX"/deploy/mac/{.pixi,.native}/big "$BOX/.claude/big"
  rm "$BOX"/ml/rfdetr/weights/{rfdetr-large.json,check_reference.json}
  echo 'laptop 的新模型' > "$BOX/ml/rfdetr/weights/rfdetr-large.onnx"
  git -C "$BOX" init -q
  git -C "$BOX" add docker deploy
  git -C "$BOX" -c user.name=t -c user.email=t@t commit -qm t
  : > "$STATE/log"
  # UTF-8 語系：macOS 的 bash 在這種語系下，變數後面接全形標點要有大括號
  LC_ALL=en_US.UTF-8 PATH=$TMP/bin:$PATH bash "$BOX/deploy/jetson/sync.sh" > "$STATE/out" 2>&1
  RC=$?
  ok '同步：成功' rc 0
  ok '同步：程式有過去' test -f "$dst/deploy/jetson/up.sh"
  ok '同步：來源沒有的程式刪掉' not test -e "$dst/old/f"
  ok '同步：紀錄不動' test -f "$dst/deploy/jetson/logs/session/$SESSION/x.csv"
  ok '同步：有新模型就更新' grep -q laptop "$dst/ml/rfdetr/weights/rfdetr-large.onnx"
  for f in rfdetr-large.json check_reference.json x.engine x.engine.checked; do
    ok "同步：Jetson 上的 $f 還在" test -f "$dst/ml/rfdetr/weights/$f"
  done
  for f in deploy/mac/.pixi deploy/mac/.native .claude; do ok "同步：不帶 $f" not test -e "$dst/$f"; done
  git -C "$BOX" worktree add -q "$BOX.worktree"
  LC_ALL=en_US.UTF-8 PATH=$TMP/bin:$PATH bash "$BOX.worktree/deploy/jetson/sync.sh" > "$STATE/out" 2>&1
  RC=$?
  ok '從 worktree 同步：擋下來' rc 1
  ok '從 worktree 同步：說怎麼做' said 'git switch --detach'
  ok '從 worktree 同步：Jetson 的 .git 還是資料夾' test -d "$dst/.git"

  for f in '' $SESSION latest; do
    rm -rf "$BOX/deploy/jetson/logs" "$STATE/rsync"
    # shellcheck disable=SC2086
    LC_ALL=en_US.UTF-8 PATH=$TMP/bin:$PATH bash "$BOX/deploy/jetson/pull.sh" $f > "$STATE/out" 2>&1
    RC=$?
    ok "拉紀錄 ${f}：成功" rc 0
    ok "拉紀錄 ${f}：有拉到" test -f "$BOX/deploy/jetson/logs/session/$SESSION/x.csv"
    case $f in
      '') args="-a --stats --exclude current orin:$sessions/ logs/session/" ;;
      latest) args="-a --stats --partial --progress orin:$sessions/$SESSION logs/session/" ;;
      *) args="-a --stats orin:$sessions/$f logs/session/" ;;
    esac
    ok "拉紀錄 ${f}：rsync 的參數" grep -qxe "$args" "$STATE/rsync"
  done
  ok '拉紀錄 latest：只拉最近的' not test -e "$BOX/deploy/jetson/logs/session/20251231_235959"
  rm -r "$dst/deploy/jetson/logs/session/"*
  run jetson/pull.sh latest
  ok '拉紀錄 latest、沒有場次：失敗' rc 1
  ok '拉紀錄 latest、沒有場次：有說' said 'orin 上沒有場次'
  touch "$STATE/ssh_fails"
  run jetson/pull.sh latest
  ok '拉紀錄 latest、連不上：失敗' failed
  ok '拉紀錄 latest、連不上：說原因' said 'Could not resolve hostname'
  ok '拉紀錄 latest、連不上：不說沒有場次' not said '沒有場次'
}

# 更新 RPi 的 cam_relay.py：在跑的服務要換成新的
test_rpi_deploy() {
  setup
  mkdir -p "$BOX/tools/fc_logs" "$REMOTE/workspace/cam-relay/.venv/bin"
  printf '#!/bin/bash\n' > "$REMOTE/workspace/cam-relay/.venv/bin/python"      # 有 venv 就不會去下載
  chmod +x "$REMOTE/workspace/cam-relay/.venv/bin/python"
  run rpi-relay/deploy.sh
  ok '第一次部署：成功' rc 0
  ok '第一次部署：起來了' cmp "$BOX/deploy/rpi-relay/cam_relay.py" "$STATE/cam_relay"
  echo '# 新版' >> "$BOX/deploy/rpi-relay/cam_relay.py"
  run rpi-relay/deploy.sh
  ok '更新：成功' rc 0
  ok '更新：在跑的是新的' cmp "$BOX/deploy/rpi-relay/cam_relay.py" "$STATE/cam_relay"
}

# 模擬：就緒的那行後面還有很多輸出時，也要判斷成就緒
test_sim() {
  setup
  WORLD=orca_pool.sdf GUI=0 RECORD_TAIL=0 run sim/mission.sh smoke_test
  ok 'mission.sh：成功' rc 0
  ok 'mission.sh：跑了任務' called '^compose --profile mission run .* mission smoke_test '
  ok 'mission.sh：不拿 mavros 留著的舊狀態' called '--qos-durability volatile /mavros/state'
  run sim/referee_check.sh sauvc_qual.sdf
  ok 'referee_check.sh：成功' rc 0
  ok 'referee_check.sh：跑了檢查' called referee_check.py
  ok 'referee_check.sh：第一次就看到就緒' count '^compose logs sim_referee' 1
  touch "$STATE/not_ready"
  run sim/referee_check.sh
  ok 'referee_check.sh 沒就緒：結束碼 1' rc 1
  ok 'referee_check.sh 沒就緒：兩個世界都說' said 'sauvc_qual.sdf：裁判沒有就緒'
  ok 'referee_check.sh 沒就緒：不跑檢查' not called referee_check.py
  ok 'referee_check.sh 沒就緒：照樣停掉容器' called '^compose stop simulator'

  setup
  RUN=t run sim/detect_sweep.sh
  ok 'detect_sweep.sh：成功' rc 0
  ok 'detect_sweep.sh：先 build 偵測的映像再拍' \
    test "$(grep -n 'build object_detector' "$STATE/log" | cut -d: -f1)" -lt "$(grep -n 'run --rm sim_sweep' "$STATE/log" | cut -d: -f1)"
  ok 'detect_sweep.sh：映像有指紋' grep -q ' [0-9a-f]\{16\}$' "$STATE/image/orca-perception"

  setup
  touch "$STATE/mac"
  local s
  for s in run mission referee_check detect_sweep; do
    ORCA_HOST_IP='' GUI=0 run sim/$s.sh
    ok "Mac 上直接跑 $s.sh：擋下來" rc 1
    ok "Mac 上直接跑 $s.sh：指到 deploy/mac" said 'deploy/mac/ 底下的同名腳本'
    ok "Mac 上直接跑 $s.sh：不碰 docker" test ! -s "$STATE/log"
  done
  ORCA_HOST_IP=127.0.0.1 run sim/referee_check.sh sauvc_qual.sdf
  ok 'deploy/mac 起的 referee_check.sh：照跑' called referee_check.py
}

# Jetson 遙控：平常（ssh -X）的跑法，和 Mac 的視窗（ORCA_WINDOW，deploy/mac/jetson_teleop.sh）
test_jetson_teleop() {
  setup
  printf '#!/bin/bash\nmkdir -p logs/session/%s/info\necho %s > logs/session/current\n' $SESSION $SESSION > "$BOX/deploy/jetson/up.sh"
  local x11=$STATE/xauth run_args='^compose --profile tools run --rm --no-deps -e ORCA_GIT=[^/]*'
  local name='--run-name teleop_[0-9]*_[0-9]*'
  touch "$x11"
  DISPLAY=localhost:10.0 XAUTHORITY=$x11 run jetson/teleop.sh --gain 0.4
  ok 'ssh -X：成功' rc 0
  ok 'ssh -X：X11 視窗、每秒 5 次、參數照傳' called "$run_args -e DISPLAY -e XAUTHORITY=/tmp/.Xauthority -v $x11:/tmp/.Xauthority:ro gui_tools python3 /orca/tools/teleop/keyboard.py $name --draw-hz 5 --gain 0.4\$"
  ok 'ssh -X：不用鎖' not called flock
  DISPLAY='' run jetson/teleop.sh
  ok '沒有 DISPLAY：結束碼 1' rc 1
  ok '沒有 DISPLAY：說怎麼連' said 'ssh -X -t orin'
  ok '沒有 DISPLAY：不開遙控' not called gui_tools
  DISPLAY=localhost:10.0 XAUTHORITY=$STATE/none run jetson/teleop.sh
  ok '沒有 X11 的授權：不開遙控' not called gui_tools
  [[ ! ${1:-} ]] || return 0
  DISPLAY='' ORCA_WINDOW=127.0.0.1:50000 run jetson/teleop.sh --gain 0.4
  ok 'Mac 的視窗：成功' rc 0
  ok 'Mac 的視窗：不用 X11，參數照傳' called "$run_args -e ORCA_WINDOW -v $BOX/deploy/jetson/../mac/box:/mac:ro gui_tools python3 /mac/teleop_remote.py $name --draw-hz 20 --gain 0.4\$"
  echo closing > "$STATE/lock"
  DISPLAY='' ORCA_WINDOW=127.0.0.1:50000 run jetson/teleop.sh
  ok '上一次還在收尾：等它完再開' called /mac/teleop_remote.py
  ok '上一次還在收尾：說在等' said '上一次遙控還在收尾'
  ok '沒有人在等：拉飛控紀錄' said '- 飛控的 .BIN'
  touch "$STATE/next"
  DISPLAY='' ORCA_WINDOW=127.0.0.1:50000 run jetson/teleop.sh
  ok '下一次已經在等：這次不拉飛控紀錄' not said '- 飛控的 .BIN'
  ok '下一次已經在等：說怎麼補拉，也記在場次裡' grep -q 'fc_logs.sh fetch' "$BOX/deploy/jetson/logs/session/$SESSION/info/closed.txt"
  rm "$STATE/next"
  echo busy > "$STATE/lock"
  DISPLAY='' ORCA_WINDOW=127.0.0.1:50000 run jetson/teleop.sh
  ok '另一個遙控還開著：結束碼 1' rc 1
  ok '另一個遙控還開著：有說' said '另一個遙控還開著'
  ok '另一個遙控還開著：不開遙控' not called gui_tools
  rm "$STATE/lock"
  touch "$STATE/mission"
  DISPLAY='' ORCA_WINDOW=127.0.0.1:50000 run jetson/teleop.sh
  ok '任務在跑：不開遙控' not called gui_tools
}

# 看 Jetson 畫面的埠轉發：筆電的埠有人在用要先說，連不上要說原因
test_view() {
  setup
  local port
  touch "$STATE/ssh_fails"
  mkdir "$STATE/ss"
  printf '#!/bin/bash\n[[ $* != "-Hltn sport = :1234" ]] || echo LISTEN\n' > "$STATE/ss/ss"
  chmod +x "$STATE/ss/ss"
  PATH=$STATE/ss:$PATH PORT=1234 run jetson/view.sh
  ok 'ss 說埠被佔用：結束碼 1' rc 1
  ok 'ss 說埠被佔用：說換一個' said '筆電的 1234 埠已經有人在聽'

  PATH=$TMP/bin:$PATH PORT=1 bash "$BOX/deploy/jetson/view.sh" > "$STATE/out" 2>&1 &
  for _ in {1..200}; do
    [[ $(grep -c '秒後重試' "$STATE/out") -lt 2 ]] || break
    /bin/sleep 0.05
  done
  kill $!
  wait $!
  RC=$?
  ok '連不上：一直重試，Ctrl-C 才結束' rc 0
  ok '連不上：說原因' said 'Could not resolve hostname orin'

  # 真的佔一個埠。CI 的容器 ss、lsof 都沒有
  command -v ss > /dev/null || command -v lsof > /dev/null || return 0
  exec 4< <(exec python3 -c 'import socket, time
s = socket.create_server(("127.0.0.1", 0)); print(s.getsockname()[1], flush=True); time.sleep(20)')
  read -r -u 4 port
  PORT=$port run jetson/view.sh
  exec 4<&-
  ok '埠被佔用：結束碼 1' rc 1
  ok '埠被佔用：說換一個' said "筆電的 $port 埠已經有人在聽"
}

# 筆電上直接跑的腳本：用 macOS 內建的 bash 3.2、BSD 工具也要能跑
LAPTOP=(test_latest_session test_fc_logs_usage test_fetch_weights test_view test_sync)
ALL=(test_engine test_stale_onnx test_recreate test_fc_params test_fc_logs test_git_version test_pool_test test_jetson_teleop
     "${LAPTOP[@]}" test_rpi_deploy test_sim)
case ${1:-} in
  '') set -- "${ALL[@]}" ;;
  laptop) set -- "${LAPTOP[@]}" ;;
esac
for t in "$@"; do
  echo "$t"
  $t
done
if (( FAILED )); then echo '有沒過的' >&2; else echo '全部通過'; fi
exit "$FAILED"
