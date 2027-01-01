#!/usr/bin/env bash
# deploy/ 指令的測試：把 deploy/ 複製到暫存資料夾，PATH 最前面放假的 docker、ssh、scp、systemctl，跑真的指令，
# 看它做了什麼。船上的 Jetson 是另一個暫存資料夾，經假的 ssh 跑同一套指令。不需要 Docker、Jetson、RPi，約 1 分鐘：
#
#   deploy/tests/test_scripts.sh                       # 全部
#   deploy/tests/test_scripts.sh test_update           # 只跑一個
#   deploy/tests/test_scripts.sh laptop                # 只跑筆電上會用到的（下面的 LAPTOP）
#
# 其他的在 Jetson、Ubuntu 上跑，有 bash 5 和 GNU 的工具；LAPTOP 那些用 macOS 內建的也要能跑。
# Mac 上在 repo 根目錄：
#
#   PATH="$PWD/deploy/mac/.pixi/envs/gz/bin:$PATH" deploy/tests/test_scripts.sh                # 全部
#   env PATH=/usr/bin:/bin:/usr/sbin:/sbin /bin/bash deploy/tests/test_scripts.sh laptop      # 內建的 bash 3.2、BSD 工具
#   docker run --rm -v "$PWD:/w:ro" ros:humble bash /w/deploy/tests/test_scripts.sh           # 全部，Linux
#
# test_sync、test_update、test_update_model 要 rsync，沒裝就跳過（ros:humble 沒有，CI 會先裝）。
set -uo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
FAILED=0
SESSION=20260101_000000
# UTF-8 語系：macOS 的 bash 在這種語系下，變數後面接全形標點要有大括號
if [[ $(uname -s) == Darwin ]]; then UTF8=en_US.UTF-8; else UTF8=C.UTF-8; fi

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

# 模擬（目前目錄是 deploy/sim）：起哪些容器只分有沒有相機，SIM_UP 記下場地和要不要視窗
if [[ ${PWD##*/} == sim && "$*" == 'compose '*' down'* ]]; then rm -f "$STATE"/running/orca-sitl.*; exit; fi
if [[ ${PWD##*/} == sim && "$*" == 'compose '*'up '* ]]; then
  echo "SIM_UP W=${WORLD:-} G=${GUI:-} M=${MAC_GUI:-}" >> "$STATE/log"
  mkdir -p "$STATE/running"
  touch "$STATE"/running/orca-sitl.{simulator,fc_adapter}
  [[ "$*" != *vision* ]] || touch "$STATE/running/orca-sitl.object_detector"
  exit
fi

build() { echo "$1#$(date +%s%N) $2" > "$STATE/image/$1"; }
image_of() {
  case $1 in
    object_detector) if [[ ${PWD##*/} == jetson ]]; then echo orca-perception-jetson; else echo orca-perception; fi ;;
    checks) echo orca-mission ;;
    *) echo orca-base ;;
  esac
}
start() {     # 啟動（沒有容器就建立）：偵測在這時載入引擎，錄影在這時開 bag
  local f=$STATE/container/$1 id image new=0
  [[ -f $f ]] || new=1
  if [[ -f $f ]]; then read -r _ id image _ < "$f"; else image=$(image_of "$1"); read -r id _ < "$STATE/image/$image"; fi
  echo "up $id $image $(cat "$W/$ENGINE" 2> /dev/null)" > "$f"
  if [[ $1 == kill_switch && $new == 1 ]]; then echo "${KILL_SWITCH_DISABLED:-false}" > "$STATE/kill_disabled"; fi
  if [[ $1 == recorder ]]; then
    mkdir -p "logs/session/$(cat logs/session/current)/bag_1"
    touch "logs/session/$(cat logs/session/current)/bag_1/0.mcap" "logs/session/$(cat logs/session/current)/bag_1/metadata.yaml"
  fi
}

case "$*" in
  # 在跑的容器：真船的看 container/，或 running/<專案>.<服務>；controllers.<專案>：docker compose run 開的，
  # 每行「ID 服務 指令」；armed：飛控解鎖中；pool：有水池測試在跑
  'info --format '*) echo '{"nvidia":{}}' ;;
  info*) [[ ! -f $STATE/docker_off ]] ;;
  'ps --no-trunc '*oneoff=True*)
    p=${4##*=}; p=${p%% *}
    cat "$STATE/controllers.$p" 2> /dev/null || true ;;
  'ps -q '*service=mission*) [[ ! -f $STATE/mission ]] || echo mission ;;
  'ps -q --filter label=com.docker.compose.project='*service=*)
    p=${4##*=} s=${6##*=}
    if [[ -f $STATE/running/$p.$s ]] || { [[ $p == orca ]] && grep -qs '^up ' "$STATE/container/$s"; }; then echo "$p.$s"; fi ;;
  'ps -q -a '*service=kill_switch*) [[ ! -f $STATE/container/kill_switch ]] || echo orca.kill_switch ;;
  'inspect -f {{.Config.Cmd}} orca.kill_switch') echo "[kill_switch disabled:=$(cat "$STATE/kill_disabled")]" ;;
  'ps --filter name=^orca-foxglove'*) echo 'Up 3 minutes' ;;
  'ps -q --filter name=^orca-mission$') cat "$STATE/controllers.orca" 2> /dev/null | cut -d' ' -f1 ;;
  'stop -t 15 '[!o]*)       # already_gone：剛好自己結束，容器已經不在了。stop_fails：停不掉，還在跑
    if [[ -f $STATE/stop_fails ]]; then echo 'cannot stop container' >&2; exit 1; fi
    if [[ -f $STATE/already_gone ]]; then rm -f "$STATE"/controllers.*; echo 'No such container' >&2; exit 1; fi
    rm -f "$STATE"/controllers.* "$STATE/armed" ;;
  'exec '*' pkill -TERM -f /orca/tools/pool_tests/') [[ -f $STATE/pool ]] && rm "$STATE/pool" ;;
  'exec '*' pgrep -f /orca/tools/pool_tests/'*) [[ -f $STATE/pool ]] ;;
  'exec '*'/mavros/state')
    echo 'connected: true'
    if [[ -f $STATE/armed ]]; then echo 'armed: true'; else echo 'armed: false'; fi ;;
  'exec '*'topic echo '*|'exec '*' orca_session fc_time '*) ;;
  'logs --tail '*|'rm orca-mission') ;;
  'inspect orca-mission') exit 1 ;;

  # 背景的任務。平常馬上就結束；有 $STATE/stay 就一直跑，輸出接著印，到有人停掉它為止。slow_launch：啟動要一下子
  'compose --profile mission run --no-deps -d --name orca-mission '*)
    [[ ! -f $STATE/launch_fails ]] || exit 1
    if [[ -f $STATE/slow_launch ]]; then trap '' INT; touch "$STATE/launching"; /bin/sleep 0.5; fi
    echo 'm mission "/entrypoint.sh mission gate_pass"' > "$STATE/controllers.orca"
    touch "$STATE/armed" ;;
  'logs -f orca-mission')
    touch "$STATE/started"
    while [[ -f $STATE/stay && -f $STATE/controllers.orca ]]; do echo 任務的輸出 || exit 1; /bin/sleep 0.1; done
    [[ -f $STATE/stay ]] || rm -f "$STATE/controllers.orca" "$STATE/armed" ;;

  # 持續檢查設備（deploy/jetson/checks.py）。missing：任務還缺的，一行一個；devices：不對的設備；no_fc：飛控沒連上
  'exec orca.checks python3 /jetson/checks.py wait'|'exec orca.checks python3 /jetson/checks.py wait --no-camera')
    if [[ -f $STATE/devices ]]; then echo "60 秒內沒等到$(cat "$STATE/devices")" >&2; exit 1; fi
    echo 設備就緒 ;;
  'exec orca.checks python3 /jetson/checks.py checklist '*)
    if [[ $* == *nope* ]]; then echo '載入失敗：樹裡沒有這個變數' >&2; exit 2; fi
    printf '%s\n' 船頭正對門 繩子綁好 ;;
  'exec orca.checks python3 /jetson/checks.py task '*) if [[ -s $STATE/missing ]]; then cat "$STATE/missing"; exit 1; fi ;;
  'exec orca.checks python3 /jetson/checks.py ok 飛控') [[ ! -f $STATE/no_fc ]] ;;
  'exec orca.checks python3 /jetson/checks.py show') cat "$STATE/devices" 2> /dev/null || true ;;
  'logs '*.simulator) echo 'MAG0 initial yaw alignment complete' ;;
  'inspect -f {{range .Config.Env}}'*)
    echo WORLD=sauvc_final.sdf
    if [[ -f $STATE/no_gui ]]; then printf '%s\n' GUI=0 MAC_GUI=0; else printf '%s\n' GUI=1 MAC_GUI=1; fi ;;

  'image inspect '*'{{.Id}}'*) [[ -f $STATE/image/$5 ]] && cut -d' ' -f1 "$STATE/image/$5" ;;
  'image inspect '*build-hash*) [[ -f $STATE/image/$5 ]] && cut -d' ' -f2 "$STATE/image/$5" ;;
  'image inspect orca-'*) ;;
  'run --rm --gpus all --entrypoint bash '*) exec bash -c "${@: -1}" ;;      # export_onnx.sh
  'run --rm --network none '*'--entrypoint python3 orca-base '*) ;;             # fc_logs_tool
  'ps -q '*oneoff=True) cut -d' ' -f1 "$STATE/controllers.orca" 2> /dev/null ;;
  'compose up -d --no-deps --no-build fc_adapter') echo "FCU_URL $(grep '^FCU_URL=' .env 2> /dev/null)" >> "$STATE/log" ;;
  # tools/hw_tests/motor_test.sh
  'ps --filter status=running '*) s=$*; s=${s#*compose.service=}; s=${s%% *}; [[ ! -f $STATE/container/$s ]] || echo "orca-$s-1" ;;
  'pause '*) touch "$STATE/paused" ;;
  'unpause '*) rm "$STATE/paused" ;;
  'stop -t 15 orca-motor-test') ;;
  'run --rm '*'--name orca-motor-test '*)
    if [[ -f $STATE/paused ]]; then echo MOTOR_PAUSED >> "$STATE/log"; fi
    [[ ! -f $STATE/motor_status ]] || exit "$(cat "$STATE/motor_status")" ;;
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
  'compose up -d --no-deps kill_switch') rm -f "$STATE/container/kill_switch"; start kill_switch ;;
  'compose up -d --no-recreate '*) for s in "${@:5}"; do grep -qs '^up ' "$STATE/container/$s" || start "$s"; done ;;
  'compose up -d '*)
    for s in "${@:4}"; do
      if [[ -f $STATE/container/$s ]]; then
        read -r _ id image _ < "$STATE/container/$s"
        [[ $id == "$(cut -d' ' -f1 "$STATE/image/$image")" ]] || rm "$STATE/container/$s"
      fi
      grep -qs '^up ' "$STATE/container/$s" || start "$s"
    done ;;

  'compose exec '*' fc_params '*)
    [[ ! -f $STATE/params_fail ]] || exit 1
    [[ ! -f $STATE/params_slow ]] || /bin/sleep 2
    out=$(grep -o '/sessions/[^ ]*' <<< "$*")
    echo '# 快照' > "logs/session/${out#/sessions/}"
    if [[ -f $STATE/params_bad && "$*" == *' --check'* ]]; then echo 'JS_GAIN_DEFAULT 是 0.5，應該是 1'; exit 3; fi ;;
  'compose exec '*/orca/tools/fc_logs/fc_logs.py*) exec "$(dirname "$0")/fc_logs" "${@:7}" ;;
  'compose exec '*' orca_session mark '*) echo '[INFO] 標記已發' >&2 ;;          # 真的那支也印在 stderr
  'compose exec '*' pkill '*) touch "$STATE/pool_killed" ;;
  # pool_test.sh --bg：真的跑它給的 bash -c（python3 換成假的），/sessions 換成本機的路徑，跑完就不在了
  'compose exec -d '*/orca/tools/pool_tests/*)
    touch "$STATE/pool"
    a=("${@:10}")           # bash -c <指令> _ <輸出檔> <腳本> [參數...]
    a[4]=logs/session/${a[4]#/sessions/}
    (python3() { echo "跑了 $*"; /bin/sleep 0.5; echo 最後一行; }; export -f python3
     a[2]=${a[2]/exec python3/python3}; "${a[@]}"; rm -f "$STATE/pool") > /dev/null 2>&1 & ;;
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
  'compose --profile * down') rm -f "$STATE"/container/* ;;
  'compose --profile '*) ;;
  'compose --profile tools run '*|'compose run '*) ;;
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
while [[ $1 == -* ]]; do case $1 in -o|-l|-p|-R|-L) shift 2 ;; *) shift ;; esac; done
shift
# $STATE/ssh_drops：跑含這段文字的指令時斷線
if [[ -f $STATE/ssh_drops && $* == *"$(cat "$STATE/ssh_drops")"* ]]; then exit 255; fi
cd "$REMOTE" && ORCA_MACHINE=jetson HOME=$REMOTE exec bash -c "$*"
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
  '--user enable '*|'--user disable '*) echo "systemctl $*" >> "$STATE/log" ;;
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

# qgc.sh 要的：linger 開著沒、裝 MAVProxy
cat > "$TMP/bin/loginctl" << 'EOF'
#!/bin/bash
if [[ -f $STATE/no_linger ]]; then echo no; else echo yes; fi
EOF
cat > "$TMP/bin/pip3" << 'EOF'
#!/bin/bash
echo "pip3 $*" >> "$STATE/log"
mkdir -p "$4/bin"
touch "$4/bin/mavproxy.py"
EOF
printf '#!/bin/bash\n' > "$TMP/bin/journalctl"

# 下載：給 $STATE/served 的內容
cat > "$TMP/bin/curl" << 'EOF'
#!/bin/bash
echo "curl $*" >> "$STATE/log"
while [[ $1 != -o ]]; do shift; done
cp "$STATE/served" "$2"
EOF

# 開視窗、開 OrbStack
printf '#!/bin/bash\n' > "$TMP/bin/xhost"
printf '#!/bin/bash\necho "open $*" >> "$STATE/log"\n' > "$TMP/bin/open"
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
  tar -C "$REPO" --exclude='deploy/*/logs' --exclude=deploy/mac/.pixi --exclude=deploy/mac/.native --exclude=sim/worlds/generated \
    -cf - deploy docker .dockerignore sim/worlds sim/tests/referee_check.sh tools/sim tools/sim_detect src/orca_mission/trees | tar -C "$BOX" -xf -
  cp "$REPO/src/orca_bridge/config/mavros_serial.yaml" "$BOX/src/orca_bridge/config/"
  touch "$BOX/tools/pool_tests/water_depth.py" "$BOX/tools/fc_logs/fc_logs.py"
  touch "$BOX/ml/rfdetr/weights/checkpoint_best_total.pth"
  local f
  for f in rfdetr-large.onnx rfdetr-large.json check_reference.json; do echo old > "$BOX/ml/rfdetr/weights/$f"; done
  mkdir -p "$BOX"/deploy/{laptop,jetson}/logs/session
}

# run <deploy 底下的指令> [參數...]：結束碼放 RC，輸出放 $STATE/out，這次的 docker 呼叫放 $STATE/log
run() {
  : > "$STATE/log"
  # 經過 cat：up.sh 的 tee /dev/stderr 會把直接接成檔案的輸出清空
  PATH=$TMP/bin:$PATH timeout 60 bash "$BOX/deploy/$1" "${@:2}" 2>&1 < /dev/null | cat > "$STATE/out"
  RC=${PIPESTATUS[0]}
}

# on <mac｜ubuntu｜jetson> <指令> [參數...]：在那種電腦上跑
on() { BOX=$(box_of $1) ORCA_MACHINE=$1 DISPLAY=:0 XAUTHORITY=$REMOTE/.Xauthority LC_ALL=$UTF8 run "${@:2}"; }

# box_of <電腦>：它的那份 repo。有船（setup_commands）的話 jetson 是船上的那份
box_of() {
  if [[ $1 == jetson && -d $REMOTE/workspace/orca/deploy ]]; then echo "$REMOTE/workspace/orca"; else echo "$BOX"; fi
}

# veh <jetson｜laptop> <指令> [參數...]：真船，就在那台上跑。laptop 是舊機體
veh() {
  if [[ $1 == jetson ]]; then on jetson "${@:2}"; else on ubuntu "$2" old "${@:3}"; fi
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
  on jetson up.sh
  ok '第一次：轉、驗證、記指紋' rc 0
  ok '第一次：轉一次' count CONVERT 1
  ok '第一次：驗證一次' count CHECK 1
  ok '第一次：有指紋' grep -q 'sha256=[0-9a-f]\{64\}$' "$checked"
  on jetson up.sh
  ok '沒換模型：成功' rc 0
  ok '沒換模型：不轉' count CONVERT 0
  ok '沒換模型：不驗證' count CHECK 0
  ok '沒換模型：不用開容器問引擎是哪一個' not called build_engine
  ok '沒換模型：偵測不停' not called '^compose stop object_detector'

  echo new > "$w/rfdetr-large.onnx"
  touch "$STATE/mission"
  on jetson up.sh
  ok '任務在跑：成功' rc 0
  ok '任務在跑：不轉' count CONVERT 0
  ok '任務在跑：偵測不停' not called '^compose stop object_detector'
  ok '任務在跑：有提醒' said '引擎這次不轉'
  rm "$STATE/mission"
  on jetson up.sh
  ok '換模型：成功' rc 0
  ok '換模型：重轉' count CONVERT 1
  ok '換模型：驗證' count CHECK 1
  ok '換模型：在跑的偵測換成新引擎' loaded new
  on jetson up.sh
  ok '換模型之後：不再轉' count CONVERT 0

  echo '{"class_names": ["b", "a"]}' > "$w/rfdetr-large.json"
  on jetson up.sh
  ok '只換類別名稱：也重轉' count CONVERT 1

  echo '2026-01-01 00:00:00 驗證通過' > "$checked"
  on jetson up.sh
  ok '沒有指紋的舊紀錄、引擎是對的：只驗證' count CONVERT 0
  ok '沒有指紋的舊紀錄、引擎是對的：補上指紋' grep -q sha256= "$checked"
  echo '2026-01-01 00:00:00 驗證通過' > "$checked"
  echo newer > "$w/rfdetr-large.onnx"
  on jetson up.sh
  ok '沒有指紋的舊紀錄、引擎是舊的：成功' rc 0
  ok '沒有指紋的舊紀錄、引擎是舊的：重轉一次' count CONVERT 1
  ok '沒有指紋的舊紀錄、引擎是舊的：偵測換成新引擎' loaded newer

  echo newest > "$w/rfdetr-large.onnx"
  touch "$STATE/convert_fails"
  on jetson up.sh
  ok '轉到一半中斷：失敗' failed
  ok '轉到一半中斷：沒留驗證紀錄' not test -e "$checked"
  rm "$STATE/convert_fails"
  on jetson up.sh
  ok '中斷後再跑：成功' rc 0
  ok '中斷後再跑：偵測是新引擎' loaded newest

  echo bad > "$w/rfdetr-large.onnx"
  touch "$STATE/check_fails"
  on jetson up.sh
  ok '驗證沒過：停下來' rc 1
  ok '驗證沒過：不寫驗證紀錄' not test -e "$checked"
  ok '驗證沒過：不起服務' not called '^compose up'
  on jetson up.sh
  ok '驗證沒過、再跑一次：還是停下來' rc 1
  rm "$STATE/check_fails"
  echo fixed > "$w/rfdetr-large.onnx"
  on jetson up.sh
  ok '驗證沒過之後換一份好的模型：成功' rc 0
  ok '驗證沒過之後換一份好的模型：偵測是新引擎' loaded fixed
}

# ONNX 不是從 fetch_weights.sh 指定的權重匯出的：只提醒，照樣起
test_stale_onnx() {
  setup
  local dir=$BOX/ml/rfdetr v2=0c8eccf88c103515d8616087738252aef2e6c69e9a1ff06bb184a28adba9c2c8 warning='警告：偵測的 ONNX'
  on jetson up.sh
  ok '沒有 fetch_weights.sh：成功' rc 0
  ok '沒有 fetch_weights.sh：不提醒' not said "$warning"
  echo "SHA256=$v2" > "$dir/fetch_weights.sh"
  on jetson up.sh
  ok '.json 沒記權重、權重沒換過：不提醒' not said "$warning"
  echo SHA256=12ab > "$dir/fetch_weights.sh"
  on jetson up.sh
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
    def export(self, shape, **kw):
        print('SHAPE', *shape)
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
  ok '匯出：預設的輸入大小' said 'SHAPE 704 704'
  echo "SHA256=$(sha256sum "$dir/weights/checkpoint_best_total.pth" | cut -c1-64)" > "$dir/fetch_weights.sh"
  on jetson up.sh
  ok '用新的權重匯出過：成功' rc 0
  ok '用新的權重匯出過：不提醒' not said "$warning"
  echo SHA256=12ab > "$dir/fetch_weights.sh"
  on jetson up.sh
  ok '匯出之後又換了權重：提醒' said "$warning"
  PATH=$STATE/py:$PATH run ../ml/rfdetr/export_onnx.sh 640
  ok '匯出：指定輸入大小' said 'SHAPE 640 640'
  ok '匯出：.json 記著輸入大小' grep -q '"resolution": 640' "$dir/weights/rfdetr-large.json"
  PATH=$STATE/py:$PATH run ../ml/rfdetr/export_onnx.sh 700
  ok '匯出：輸入大小不對就失敗' failed
  ok '匯出：輸入大小不對，說原因' said '32 的倍數'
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
    veh $d up.sh
    ok "$d 第一次" rc 0
    veh $d up.sh
    ok "$d 沒變：不重開" called '^compose up -d --no-recreate '

    echo '# 改了' >> "$BOX/docker/base.Dockerfile"           # 三個映像的指紋都變了
    echo '# 改了' >> "$BOX/docker/entrypoint.sh"
    touch "$STATE/build_fails"
    veh $d up.sh
    ok "$d 後面的 build 失敗" failed
    ok "$d 中斷時 orca-base 已經是新的" not same_image fc_adapter orca-base
    rm "$STATE/build_fails"
    # 偵測的映像也 build 好了才中斷，下一次就沒有任何映像要 build
    (cd "$BOX/deploy/$d" && source ../../docker/build-hash.sh && PATH=$TMP/bin:$PATH docker compose build object_detector)

    touch "$STATE/mission"
    veh $d up.sh
    ok "$d 任務在跑：成功" rc 0
    ok "$d 任務在跑：不重開" called '^compose up -d --no-recreate '
    ok "$d 任務在跑：容器沒動" not same_image fc_adapter orca-base
    ok "$d 任務在跑：有提醒" said '容器不重開'
    rm "$STATE/mission"

    veh $d up.sh
    ok "$d 中斷後再跑：成功" rc 0
    ok "$d 中斷後再跑：沒有 build" not called ' build '
    ok "$d 中斷後再跑：fc_adapter 換成新映像" same_image fc_adapter orca-base
    ok "$d 中斷後再跑：印出重開哪些" said '還在用舊的映像，重開：.*fc_adapter'
    veh $d up.sh
    ok "$d 再一次：不重開" called '^compose up -d --no-recreate '
    touch "$STATE/mission"
    veh $d up.sh --build
    ok "$d 任務在跑、--build：不重開" called '^compose up -d --no-recreate '
  done
}

# up.sh：只起服務，不開場次、不錄影。--record（水池測試之前）才開始錄
test_up_record() {
  local d root
  for d in laptop jetson; do
    setup
    root=$BOX/deploy/$d/logs/session
    veh $d up.sh
    ok "$d 不錄影：成功" rc 0
    ok "$d 不錄影：服務有起來" same_image fc_adapter orca-base
    ok "$d 不錄影：沒有起 recorder" not test -e "$STATE/container/recorder"
    ok "$d 不錄影：沒有開場次" not test -e "$root/current"
    ok "$d 不錄影：有說" said '沒有錄影'
    if [[ $d == jetson ]]; then ok "$d 不錄影：穩定的偵測框有起來" same_image stable_boxes orca-base; fi
    veh $d up.sh --record
    ok "$d 接著開始錄：成功" rc 0
    ok "$d 接著開始錄：recorder 起來了" test -f "$STATE/container/recorder"
    ok "$d 接著開始錄：是新場次" said '新場次'
    ok "$d 接著開始錄：其他服務不重開" called '^compose up -d --no-recreate '
    cp "$root/current" "$STATE/before"
    veh $d up.sh
    ok "$d 已經在錄：場次不動" cmp "$STATE/before" "$root/current"
    ok "$d 已經在錄：繼續錄" grep -q '^up ' "$STATE/container/recorder"
    ok "$d 已經在錄：有說" said '照樣繼續錄'
    veh $d up.sh --nope
    ok "$d 參數寫錯：結束碼 2" rc 2
    echo "$(cat "$root/current")" > "$STATE/before"
    veh $d down.sh
    ok "$d 收工：成功" rc 0
    ok "$d 收工：場次收尾" test ! -e "$root/current" -a -f "$root/$(cat "$STATE/before")/info/closed.txt"
    ok "$d 收工：關掉容器" called '^compose --profile \* down$'
  done
}

# 沒接相機：不碰相機、偵測、引擎，也不等它們
test_no_camera() {
  setup
  on jetson up.sh --no-camera
  ok '沒接相機：成功' rc 0
  ok '沒接相機：飛控有起來' test -f "$STATE/container/fc_adapter"
  ok '沒接相機：不起相機、偵測' not grep -q '^up ' "$STATE"/container/{camera,bottom_camera,object_detector} -s
  ok '沒接相機：不 build 偵測的映像、不轉引擎' not called 'build object_detector\|build_engine\|CONVERT'
  ok '沒接相機：檢查時不等它們' called 'checks.py wait --no-camera$'
  on jetson up.sh
  ok '接回來：相機、偵測起來了' grep -q '^up ' "$STATE/container/object_detector"
  ok '接回來：檢查包含它們' called 'checks.py wait$'
  on jetson up.sh --no-camera --record
  ok '本來開著：停掉' grep -q '^exited ' "$STATE/container/object_detector"
  ok '本來開著：照樣能錄影' grep -q '^up ' "$STATE/container/recorder"
  on jetson up.sh
  touch "$STATE/mission"
  on jetson up.sh --no-camera
  ok '任務在跑：不停相機' grep -q '^up ' "$STATE/container/object_detector"
  rm "$STATE/mission"
  ORCA_WINDOW=127.0.0.1:50000 on jetson teleop.sh --no-camera --gain 0.4
  ok '遙控：成功' rc 0
  ok '遙控：檢查時不等相機' called 'checks.py wait --no-camera$'
  ok '遙控：--no-camera 不傳給鍵盤程式' called '--draw-hz 20 --gain 0.4$'
}

# 水下通訊的紀錄：只有 --comms-monitor 才開，會開場次，跟著場次停
test_comms_monitor() {
  setup
  on jetson up.sh --record
  ok '平常：接收有起來' same_image c01b orca-base
  ok '平常：不記' not test -e "$STATE/container/c01b_monitor"
  on jetson down.sh
  on jetson up.sh --comms-monitor
  ok '開：成功' rc 0
  ok '開：有起來' grep -q '^up ' "$STATE/container/c01b_monitor"
  ok '開：有開場次、錄影' grep -q '^up ' "$STATE/container/recorder"
  ok '開：說在哪裡' said '水下通訊的紀錄：logs/session/.*/comms/'
  on jetson down.sh
  ok '收工：停掉' called '^compose stop c01b_monitor$'
  on jetson up.sh --record
  ok '下一次：預設不開' not grep -qs '^up ' "$STATE/container/c01b_monitor"
}

# 停用 kill switch：只有 --no-kill-switch 才停用，遙控、任務維持原樣，不加再跑 up.sh、重開機都要恢復
kill_is() { [[ $(cat "$STATE/kill_disabled") == "$1" ]] && grep -q '^up ' "$STATE/container/kill_switch"; }
test_no_kill_switch() {
  local change='^compose up -d --no-deps kill_switch$'
  setup
  on jetson up.sh
  ok '平常：有作用' kill_is false
  ok '平常：不提停用' not said '停用'
  on jetson up.sh --no-kill-switch
  ok '停用：成功' rc 0
  ok '停用：換掉在跑的' kill_is true
  ok '停用：只重開 kill_switch' count "$change" 1
  ok '停用：警告' said '警告：kill switch 停用中'
  on jetson status.sh real
  ok '狀態：看得到' said 'kill switch　停用中'
  on jetson up.sh --no-kill-switch --record
  ok '已經停用：不重開' not called "$change"

  ORCA_WINDOW=127.0.0.1:50000 on jetson teleop.sh --gain 0.4
  ok '遙控：成功' rc 0
  ok '遙控：維持停用' kill_is true
  ok '遙控：警告' said '警告：kill switch 停用中'
  ok '遙控：不傳給鍵盤程式' called '--draw-hz 20 --gain 0.4$'
  ORCA_MACHINE=jetson tty_run '' '按 Enter 啟動' mission.sh gate_pass
  ok '任務：啟動' rc 0
  ok '任務：維持停用' kill_is true
  ok '任務：檢查清單有寫' said '- kill switch 停用中'

  touch "$STATE/mission"
  on jetson up.sh
  ok '任務在跑：不恢復' kill_is true
  ok '任務在跑：有說' said 'kill switch 維持原樣'
  rm "$STATE/mission"
  on jetson up.sh
  ok '恢復：有作用' kill_is false
  ok '恢復：有說' said 'kill switch 恢復作用'
  ok '恢復：不再警告' not said '停用中'
  touch "$STATE/mission"
  on jetson up.sh --no-kill-switch
  ok '任務在跑：不停用' kill_is false
  ok '任務在跑：不說停用了' not said '停用中'
  rm "$STATE/mission"

  # Jetson 重開機：停用的容器不會自己起來（restart: no），任務不能把它照原樣開起來
  on jetson up.sh --no-kill-switch
  sed -i.bak 's/^up /exited /' "$STATE/container/kill_switch"; rm "$STATE/container/kill_switch.bak"
  ORCA_MACHINE=jetson tty_run '' '按 Enter 啟動' mission.sh gate_pass
  ok '重開機後跑任務：恢復' kill_is false

  on jetson up.sh --no-kill-switch
  on jetson down.sh
  on jetson up.sh
  ok '收工再開：恢復' kill_is false
}

# 岸上的 QGC：設定只寫在這台的 .env，其他設定不動；重開 fc_adapter 會上鎖，船在動時不做
test_qgc() {
  setup
  local env=$BOX/deploy/jetson/.env units=$REMOTE/.config/systemd/user line='FCU_URL=udp://127.0.0.1:14551@'
  export HOME_WAS=$HOME HOME=$REMOTE USER=${USER:-orca}
  echo "up x orca-base" > "$STATE/container/fc_adapter"
  printf 'KILL_SWITCH_LINE=112' > "$env"             # 最後沒有換行
  on jetson qgc.sh enable
  ok '啟用：成功' rc 0
  ok '啟用：.env 加一行，原本的還在' test "$(cat "$env")" == $'KILL_SWITCH_LINE=112\n'"$line"
  ok '啟用：裝固定版本的 MAVProxy' called '^pip3 install -q --target .*/.local/opt/mavproxy MAVProxy==1.8.75$'
  ok '啟用：兩個服務的檔案' test -f "$units/orca-mavproxy.service" -a -f "$units/orca-qgc-relay.service"
  ok '啟用：先讓 fc_adapter 放開序列埠，再開 mavproxy' \
    test "$(grep -n "^FCU_URL $line" "$STATE/log" | cut -d: -f1)" -lt "$(grep -n 'systemctl --user enable' "$STATE/log" | cut -d: -f1)"
  ok '啟用：說現在的狀態' said 'fc_adapter 經 mavproxy 連飛控'
  on jetson qgc.sh enable
  ok '再啟用一次：不重裝' not called pip3
  ok '再啟用一次：.env 還是只有一行' test "$(grep -c FCU_URL "$env")" == 1
  on jetson qgc.sh disable
  ok '停用：成功' rc 0
  ok '停用：只拿掉那一行' test "$(cat "$env")" == KILL_SWITCH_LINE=112
  ok '停用：先停 mavproxy，再讓 fc_adapter 開序列埠' \
    test "$(grep -n 'systemctl --user disable' "$STATE/log" | cut -d: -f1)" -lt "$(grep -n '^FCU_URL $' "$STATE/log" | cut -d: -f1)"

  local f
  for f in controllers.orca pool armed no_linger; do
    echo 'm mission x' > "$STATE/$f"
    on jetson qgc.sh enable
    ok "${f}：不做" rc 1
    ok "${f}：什麼都不動" not called 'systemctl\|compose up'
    ok "${f}：.env 不動" not grep -q FCU_URL "$env"
    rm "$STATE/$f"
  done

  # 已經裝好的服務檔用的是這支，路徑、參數都不能變
  ok '服務檔：用 jetson/qgc.sh 起 mavproxy' grep -q '^ExecStart=.*/deploy/jetson/qgc.sh mavproxy$' "$units/orca-mavproxy.service"
  ok '服務檔：轉送程式的位置' grep -q "^ExecStart=/usr/bin/python3 -u .*/deploy/jetson/qgc_relay.py$" "$units/orca-qgc-relay.service"
  sed -i.bak 's|serial://[^:"]*|serial:///dev/null|' "$BOX/src/orca_bridge/config/mavros_serial.yaml"
  echo 'import sys; print("MAVPROXY", *sys.argv[1:])' > "$REMOTE/.local/opt/mavproxy/bin/mavproxy.py"
  run jetson/qgc.sh mavproxy
  ok 'mavproxy：開飛控的序列埠，分給 mavros 和轉送' \
    said '^MAVPROXY --master=/dev/null --baudrate=115200 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14570 '

  on jetson autostart.sh enable
  ok '開機自動起：成功' rc 0
  ok '開機自動起：相機、偵測、飛控、kill switch 都起，不 build' \
    grep -q "docker compose up -d --no-build camera bottom_camera object_detector fc_adapter kill_switch " "$units/orca.service"
  ok '開機自動起：在 deploy/jetson 裡跑' grep -q '^WorkingDirectory=.*/deploy/jetson$' "$units/orca.service"
  HOME=$HOME_WAS
  unset HOME_WAS
}

# 推進器測試：轉的時候 kill_switch、fc_adapter 暫停，怎麼結束都要恢復；船在動時不做
test_motor() {
  setup
  mkdir -p "$BOX/tools/hw_tests" "$STATE"/{home,running}
  sed "s|/dev/serial/by-id/|$STATE/|" "$REPO/tools/hw_tests/motor_test.sh" > "$BOX/tools/hw_tests/motor_test.sh"
  touch "$STATE/usb-fc-if02" "$STATE"/container/{fc_adapter,kill_switch} "$STATE/running/orca.fc_adapter"
  local HOME=$STATE/home f
  run ../tools/hw_tests/motor_test.sh
  ok '唯讀：成功' rc 0
  ok '唯讀：不暫停' not called '^pause'
  run ../tools/hw_tests/motor_test.sh --motors 1-8
  ok '轉：成功' rc 0
  ok '轉：參數照傳' called '--name orca-motor-test --network none --device .*usb-fc-if02:/dev/fc .*motor_test.py --device /dev/fc --motors 1-8$'
  ok '轉：兩個都暫停' called '^pause orca-kill_switch-1 orca-fc_adapter-1$'
  ok '轉：暫停之後才轉' called '^MOTOR_PAUSED'
  ok '轉：恢復' not test -e "$STATE/paused"
  echo 1 > "$STATE/motor_status"
  run ../tools/hw_tests/motor_test.sh --motors 1-8
  ok '沒上鎖成功：結束碼照傳' rc 1
  ok '沒上鎖成功：照樣恢復 kill_switch' not test -e "$STATE/paused"
  for f in controllers.orca pool; do
    echo 'm mission x' > "$STATE/$f"
    run ../tools/hw_tests/motor_test.sh --motors 1-8
    ok "${f}：不做" rc 1
    ok "${f}：不暫停、不轉" not called '^pause\|^run'
    rm "$STATE/$f"
  done
}

# 飛控的關鍵參數不對：明顯警告，照樣開場次
test_fc_params() {
  setup
  touch "$STATE/params_bad"
  veh laptop up.sh --record
  ok '參數不對：照樣就緒' rc 0
  ok '參數不對：列出哪個' said 'JS_GAIN_DEFAULT 是 0.5'
  ok '參數不對：警告' said '警告：飛控的關鍵參數不對'
  ok '參數不對：不當成沒拍到' not said '快照沒拍到'
  setup
  touch "$STATE/params_fail"
  veh laptop up.sh --record
  ok '沒拍到：照樣就緒' rc 0
  ok '沒拍到：說沒拍到' said '快照沒拍到'
  ok '沒拍到：沒有參數警告' not said '關鍵參數不對'
  setup
  veh laptop up.sh --record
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

    veh $d fc_logs.sh fetch $SESSION
    ok "$d 正常：成功" rc 0
    ok "$d 正常：檔案完整" cmp "$STATE/fc/00000014.BIN" "$dir/fc_logs/00000014.BIN"
    head -c 2000 /dev/zero > "$STATE/fc/00000015.BIN"
    veh $d fc_logs.sh fetch $SESSION
    ok "$d 多一個檔：成功" rc 0
    ok "$d 多一個檔：只拉新的" not called 'GET 14'
    ok "$d 多一個檔：有拉到" cmp "$STATE/fc/00000015.BIN" "$dir/fc_logs/00000015.BIN"
    veh $d fc_logs.sh fetch $SESSION
    ok "$d 都拉過了：成功" rc 0
    ok "$d 都拉過了：不拉" not called GET

    head -c 3000 /dev/zero > "$STATE/fc/00000014.BIN"            # 再次解鎖，接著寫同一個檔
    touch "$STATE/get_fails"
    veh $d fc_logs.sh fetch $SESSION
    ok "$d 檔案變大但沒拉到：回報失敗" rc 1
    ok "$d 檔案變大但沒拉到：說哪個" said '00000014.BIN 沒拉到'
    rm "$STATE/get_fails"
    if [[ $d == laptop ]]; then
      touch "$STATE/scp_breaks"
      rm "$dir/fc_logs/00000014.BIN"
      veh $d fc_logs.sh fetch $SESSION
      ok "$d 複製到一半斷線：回報失敗" rc 1
      ok "$d 複製到一半斷線：不留不完整的檔" not compgen -G "$dir/fc_logs/00000014.BIN*"
      rm "$STATE/scp_breaks"
    fi
    veh $d fc_logs.sh fetch $SESSION
    ok "$d 重試：成功" rc 0
    ok "$d 重試：檔案完整" cmp "$STATE/fc/00000014.BIN" "$dir/fc_logs/00000014.BIN"
  done
}

# 不給參數：從哪個資料夾跑都要印用法
test_fc_logs_usage() {
  setup
  local d
  for d in 'ubuntu old' 'jetson' 'mac'; do
    # shellcheck disable=SC2086
    set -- $d
    (cd "$BOX" && ORCA_MACHINE=$1 PATH=$TMP/bin:$PATH bash deploy/fc_logs.sh ${2:-}) > "$STATE/out" 2>&1
    RC=$?
    ok "$d 沒有參數：結束碼 2" rc 2
    ok "$d 沒有參數：印用法" said 'fc_logs.sh fetch'
    ok "$d 沒有參數：不碰 docker" test ! -s "$STATE/log"
  done
}

# 沒給場次就用最近的一個；沒有場次要說，不能默默結束。在筆電上用的是拉回來的紀錄，不連船
test_latest_session() {
  setup
  local root=$BOX/deploy/jetson/logs/session m
  touch "$STATE/ssh_fails"
  mkdir -p "$root"/{$SESSION,20261203_101500,2026120_3101500,20261203_101500.bak}
  for m in mac jetson; do
    on $m slice.sh --match gate_pass
    ok "$m slice.sh：成功" rc 0
    ok "$m slice.sh：用最近的場次" called 'bag_slice /sessions/20261203_101500 --match gate_pass$'
    on $m slice.sh $SESSION --match gate_pass
    ok "$m slice.sh：指定場次" called "bag_slice /sessions/$SESSION --match gate_pass\$"
    on $m fc_logs.sh csv --types all
    ok "$m fc_logs.sh csv：成功" rc 0
    ok "$m fc_logs.sh csv：用最近的場次，參數照傳" called 'bin_time.py /sessions/20261203_101500 --types all$'
  done
  rm -r "$root"
  for m in mac jetson; do
    on $m slice.sh --match gate_pass
    ok "$m slice.sh 沒有場次：結束碼 1" rc 1
    ok "$m slice.sh 沒有場次：有說" said '找不到場次'
    on $m fc_logs.sh csv
    ok "$m fc_logs.sh csv 沒有場次：結束碼 1" rc 1
    ok "$m fc_logs.sh csv 沒有場次：有說" said '找不到場次'
  done
  on mac slice.sh --match gate_pass
  ok '筆電上沒有場次：說先拉回來' said '先 ./logs.sh'
}

# 標記裡的程式版本：Finder 產生的 .DS_Store 不算修改
test_git_version() {
  setup
  export GIT_CONFIG_GLOBAL=/dev/null           # 使用者自己的設定可能本來就忽略 .DS_Store
  cp "$REPO/.gitignore" "$BOX/"
  git -C "$BOX" init -q
  git -C "$BOX" add .
  git -C "$BOX" -c user.name=t -c user.email=t@t commit -qm t
  version() { (cd "$BOX/deploy/jetson" && PROJECT=orca && source ../lib/session.sh && session_git_version) > "$STATE/out"; }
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
  veh laptop pool_test.sh water_depth 0.1
  ok '正常結束：結束碼照傳' rc 3
  ok '正常結束：參數照傳' called 'pool_tests/water_depth.py 0.1$'
  ok '正常結束：不送 SIGTERM' not called pkill
  rm "$STATE/pool_status"
  : > "$STATE/log"
  ORCA_MACHINE=ubuntu PATH=$TMP/bin:$PATH timeout 60 python3 - "$BOX/deploy/pool_test.sh" > "$STATE/out" 2>&1 << 'EOF'
# pty.fork：腳本是這個終端機的 session leader，跟從筆電用 ssh -t 跑一樣
import os, pty, sys, time
pid, master = pty.fork()
if pid == 0:
    os.execvp('bash', ['bash', sys.argv[1], 'old', 'water_depth'])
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

# 背景的水池測試：輸出存檔、接著顯示，跑完自己結束；同時只能有一個程式控制船
test_pool_bg() {
  setup
  local s=$BOX/deploy/jetson/logs/session out
  mkdir -p "$s/$SESSION"
  echo $SESSION > "$s/current"
  echo "up x orca-base" > "$STATE/container/fc_adapter"
  echo "p.add_argument('--yes')" > "$BOX/tools/pool_tests/water_qual.py"
  on jetson pool_test.sh --bg water_qual --countdown 60
  out=$(echo "$s/$SESSION"/pool_tests/water_qual_*.out)
  ok '背景：成功' rc 0
  ok '背景：加 --yes，參數照傳' grep -q '^跑了 /orca/tools/pool_tests/water_qual.py --yes --countdown 60$' "$out"
  ok '背景：說怎麼中止' said '中止：./stop.sh　'
  ok '背景：顯示到最後一行' said '^最後一行$'
  ok '背景：看完不去停它' not called pkill
  on jetson pool_test.sh --bg water_depth
  ok '不支援 --yes 的：擋下來' rc 2
  ok '不支援 --yes 的：不跑' not called 'exec -d'
  local f cmd
  for f in pool mission; do
    touch "$STATE/$f"
    for cmd in 'pool_test.sh water_depth' 'pool_test.sh --bg water_qual' 'teleop.sh'; do
      # shellcheck disable=SC2086
      ORCA_WINDOW=127.0.0.1:50000 on jetson $cmd
      ok "$f 在跑、${cmd}：不開" rc 1
      ok "$f 在跑、${cmd}：有說" said '在跑'
      ok "$f 在跑、${cmd}：沒有開" not called 'python3 /orca/tools/pool\|gui_tools\|exec -d'
    done
    rm "$STATE/$f"
  done
  touch "$STATE/pool"
  on jetson down.sh
  ok '水池測試在跑：不收工' rc 1
  ok '水池測試在跑：沒有關' not called 'compose .*down'
}

# 更新船上的程式、拉回紀錄：哪些檔案過去、哪些不動。這台的 weights/ 少了檔案，不能拿去換船上的模型
test_sync() {
  if ! command -v rsync > /dev/null; then
    echo '  跳過：沒有 rsync'
    return
  fi
  setup
  unset JETSON
  export ORCA_MACHINE=mac
  local dst=$REMOTE/workspace/orca f args sessions=workspace/orca/deploy/jetson/logs/session
  mkdir -p "$dst"/{old,ml/rfdetr/weights,deploy/jetson/logs/session/{20251231_235959,$SESSION}} "$BOX"/deploy/mac/{.pixi,.native} "$BOX/.claude"
  for f in rfdetr-large.onnx rfdetr-large.json check_reference.json x.engine x.engine.checked; do
    echo jetson > "$dst/ml/rfdetr/weights/$f"
  done
  echo KILL_SWITCH_LINE=112 > "$dst/deploy/jetson/.env"
  touch "$dst/old/f" "$dst/deploy/jetson/logs/session/$SESSION/x.csv" "$BOX"/deploy/mac/{.pixi,.native}/big "$BOX/.claude/big"
  mkdir -p "$BOX"/ml/rfdetr/v3/{data/pool,runs/full,.venv}
  touch "$BOX"/ml/rfdetr/v3/{train.py,data/pool/1.jpg,runs/full/checkpoint.ckpt,.venv/big}
  rm "$BOX"/ml/rfdetr/weights/{rfdetr-large.json,check_reference.json}
  echo laptop > "$BOX/ml/rfdetr/weights/rfdetr-large.onnx"
  git -C "$BOX" init -q
  git -C "$BOX" add docker deploy
  git -C "$BOX" -c user.name=t -c user.email=t@t commit -qm t
  tty_run y '要更新就輸入 y' update.sh
  ok '同步：成功' rc 0
  ok '同步：程式有過去' test -x "$dst/deploy/up.sh" -a -f "$dst/deploy/lib/target.sh"
  ok '同步：來源沒有的程式刪掉' not test -e "$dst/old/f"
  ok '同步：那台的 .env 不動' grep -qx KILL_SWITCH_LINE=112 "$dst/deploy/jetson/.env"
  ok '同步：紀錄不動' test -f "$dst/deploy/jetson/logs/session/$SESSION/x.csv"
  ok '同步：這台的模型不完整，有說' said '這台少了 rfdetr-large.json'
  for f in rfdetr-large.onnx rfdetr-large.json check_reference.json x.engine x.engine.checked; do
    ok "同步：Jetson 上的 $f 沒動" grep -qx jetson "$dst/ml/rfdetr/weights/$f"
  done
  for f in deploy/mac/.pixi deploy/mac/.native .claude ml/rfdetr/v3/{data,runs,.venv}; do
    ok "同步：不帶 $f" not test -e "$dst/$f"
  done
  ok '同步：訓練的程式有過去' test -f "$dst/ml/rfdetr/v3/train.py"
  git -C "$BOX" worktree add -q "$BOX.worktree"
  run ../../repo.worktree/deploy/update.sh
  ok '從 worktree 同步：擋下來' rc 1
  ok '從 worktree 同步：說怎麼做' said 'git switch --detach'
  ok '從 worktree 同步：Jetson 的 .git 還是資料夾' test -d "$dst/.git"

  for f in all $SESSION latest ''; do
    rm -rf "$BOX/deploy/jetson/logs" "$STATE/rsync"
    # shellcheck disable=SC2086
    on mac logs.sh $f
    ok "拉紀錄 ${f}：成功" rc 0
    ok "拉紀錄 ${f}：有拉到" test -f "$BOX/deploy/jetson/logs/session/$SESSION/x.csv"
    case $f in
      all) args="-a --stats --exclude current orin:$sessions/ jetson/logs/session/" ;;
      ''|latest) args="-a --stats --partial --progress orin:$sessions/$SESSION jetson/logs/session/" ;;
      *) args="-a --stats orin:$sessions/$f jetson/logs/session/" ;;
    esac
    ok "拉紀錄 ${f}：rsync 的參數" grep -qxe "$args" "$STATE/rsync"
  done
  ok '拉紀錄 latest：只拉最近的' not test -e "$BOX/deploy/jetson/logs/session/20251231_235959"
  rm -r "$dst/deploy/jetson/logs/session/"*
  on mac logs.sh
  ok '拉紀錄、船上沒有場次：失敗' rc 1
  ok '拉紀錄、船上沒有場次：有說' said 'orin 上沒有場次'
  touch "$STATE/ssh_fails"
  on mac logs.sh
  ok '拉紀錄、連不上：失敗' failed
  ok '拉紀錄、連不上：說原因' said '連不到船（orin）'
  ok '拉紀錄、連不上：不說沒有場次' not said '沒有場次'
  unset ORCA_MACHINE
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
  ok '更新：套件都在，不重裝' not called '^pip'

  # 上次裝到一半斷網：.venv 在，套件不在
  local venv=$REMOTE/workspace/cam-relay/.venv/bin PATH=$STATE/bin:$PATH
  mkdir "$STATE/bin"
  printf '#!/bin/bash\necho "python3 $*" >> "$STATE/log"\n' > "$STATE/bin/python3"
  printf '#!/bin/bash\nexit 1\n' > "$venv/python"
  printf '#!/bin/bash\necho "pip $*" >> "$STATE/log"\n' > "$venv/pip"
  chmod +x "$STATE/bin/python3" "$venv/pip"
  run rpi-relay/deploy.sh
  ok '套件沒裝完：再裝一次' called '^pip install .*pyrealsense2'
}

# 模擬：就緒的那行後面還有很多輸出時，也要判斷成就緒
test_sim() {
  setup
  local s
  RECORD_TAIL=0 on ubuntu mission.sh sim smoke_test --world pool --no-gui
  ok 'mission.sh：成功' rc 0
  ok 'mission.sh：跑了任務' called '^compose --profile mission run .* mission smoke_test --no-checklist '
  ok 'mission.sh：不拿 mavros 留著的舊狀態' called '--qos-durability volatile /mavros/state'
  ok 'mission.sh：有錄影、有收尾' called '^compose --profile record stop recorder'
  ok 'mission.sh：場地、不開視窗' called '^SIM_UP W=orca_pool.sdf G=0 '
  RECORD_TAIL=0 on ubuntu mission.sh sim smoke_test --world pool --no-gui --no-record
  ok 'mission.sh --no-record：成功' rc 0
  ok 'mission.sh --no-record：不錄' not called 'record'
  RECORD_TAIL=0 on ubuntu mission.sh sim flare_hit --start drum --no-gui -p depth=0.5
  ok 'mission.sh --start：成功' rc 0
  ok 'mission.sh --start：決賽場地，出發位置換了' called '^SIM_UP W=generated/sauvc_final.*drum.*sdf '
  ok '有相機的世界：穩定的偵測框有起來' called '^compose --profile vision up -d .* stable_boxes$'
  ok 'mission.sh --start：樹知道從哪裡出發，參數照傳' called 'mission flare_hit .* -p arena_origin=\[[-0-9.]*, [-0-9.]*\] -p depth=0.5$'

  setup
  ORCA_MACHINE=ubuntu run ../sim/tests/referee_check.sh sauvc_qual.sdf
  ok 'referee_check.sh：成功' rc 0
  ok 'referee_check.sh：跑了檢查' called referee_check.py
  ok 'referee_check.sh：第一次就看到就緒' count '^compose logs sim_referee' 1
  touch "$STATE/not_ready"
  ORCA_MACHINE=ubuntu run ../sim/tests/referee_check.sh
  ok 'referee_check.sh 沒就緒：結束碼 1' rc 1
  ok 'referee_check.sh 沒就緒：兩個世界都說' said 'sauvc_qual.sdf：裁判沒有就緒'
  ok 'referee_check.sh 沒就緒：不跑檢查' not called referee_check.py
  ok 'referee_check.sh 沒就緒：照樣停掉容器' called '^compose stop simulator'

  setup
  RUN=t ORCA_MACHINE=ubuntu run ../tools/sim_detect/detect_sweep.sh
  ok 'detect_sweep.sh：成功' rc 0
  ok 'detect_sweep.sh：先 build 偵測的映像再拍' \
    test "$(grep -n 'build object_detector' "$STATE/log" | cut -d: -f1)" -lt "$(grep -n 'run --rm sim_sweep' "$STATE/log" | cut -d: -f1)"
  ok 'detect_sweep.sh：映像有指紋' grep -q ' [0-9a-f]\{16\}$' "$STATE/image/orca-perception"
}

# Jetson 遙控：平常（ssh -X）的跑法，和 Mac 的視窗（ORCA_WINDOW）
test_jetson_teleop() {
  setup
  printf '#!/bin/bash\nmkdir -p logs/session/%s/info\necho %s > logs/session/current\n' $SESSION $SESSION > "$BOX/deploy/up.sh"
  local x11=$STATE/xauth run_args='^compose --profile tools run --rm --no-deps -e ORCA_GIT=[^/]*'
  local name='--run-name teleop_[0-9]*_[0-9]*'
  touch "$x11"
  jet() {      # jet <環境變數=值>... [teleop.sh 的參數...]
    local vars=(ORCA_MACHINE=jetson)
    while [[ ${1:-} == *=* ]]; do vars+=("$1"); shift; done
    # shellcheck disable=SC2163
    (export "${vars[@]}"; run teleop.sh "$@"; exit "$RC")
    RC=$?
  }
  jet DISPLAY=localhost:10.0 XAUTHORITY=$x11 --gain 0.4
  ok 'ssh -X：成功' rc 0
  ok 'ssh -X：X11 視窗、每秒 5 次、參數照傳' called "$run_args -e DISPLAY -e XAUTHORITY=/tmp/.Xauthority -v $x11:/tmp/.Xauthority:ro gui_tools python3 /orca/tools/teleop/keyboard.py $name --draw-hz 5 --gain 0.4\$"
  ok 'ssh -X：不用鎖' not called flock
  jet DISPLAY=
  ok '沒有 DISPLAY：結束碼 1' rc 1
  ok '沒有 DISPLAY：說怎麼連' said '在筆電上跑 deploy/teleop.sh'
  ok '沒有 DISPLAY：不開遙控' not called gui_tools
  jet DISPLAY=localhost:10.0 XAUTHORITY=$STATE/none
  ok '沒有 X11 的授權：不開遙控' not called gui_tools
  [[ ! ${1:-} ]] || return 0
  jet DISPLAY= ORCA_WINDOW=127.0.0.1:50000 --gain 0.4
  ok 'Mac 的視窗：成功' rc 0
  ok 'Mac 的視窗：不用 X11，參數照傳' called "$run_args -e ORCA_WINDOW -v $BOX/deploy/mac/box:/mac:ro gui_tools python3 /mac/teleop_remote.py $name --draw-hz 20 --gain 0.4\$"
  echo closing > "$STATE/lock"
  jet DISPLAY= ORCA_WINDOW=127.0.0.1:50000
  ok '上一次還在收尾：等它完再開' called /mac/teleop_remote.py
  ok '上一次還在收尾：說在等' said '上一次遙控還在收尾'
  ok '沒有人在等：拉飛控紀錄' said '- 飛控的 .BIN'
  touch "$STATE/next"
  jet DISPLAY= ORCA_WINDOW=127.0.0.1:50000
  ok '下一次已經在等：這次不拉飛控紀錄' not said '- 飛控的 .BIN'
  ok '下一次已經在等：說怎麼補拉，也記在場次裡' grep -q 'fc_logs.sh fetch' "$BOX/deploy/jetson/logs/session/$SESSION/info/closed.txt"
  rm "$STATE/next"
  echo busy > "$STATE/lock"
  jet DISPLAY= ORCA_WINDOW=127.0.0.1:50000
  ok '另一個遙控還開著：結束碼 1' rc 1
  ok '另一個遙控還開著：有說' said '另一個遙控還開著'
  ok '另一個遙控還開著：不開遙控' not called gui_tools
  rm "$STATE/lock"
  touch "$STATE/mission"
  jet DISPLAY= ORCA_WINDOW=127.0.0.1:50000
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
  PATH=$STATE/ss:$PATH PORT=1234 on mac view.sh
  ok 'ss 說埠被佔用：結束碼 1' rc 1
  ok 'ss 說埠被佔用：說換一個' said '這台電腦的 1234 埠已經有人在聽'

  ORCA_MACHINE=mac PATH=$TMP/bin:$PATH PORT=1 bash "$BOX/deploy/view.sh" > "$STATE/out" 2>&1 &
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
  PORT=$port on mac view.sh
  exec 4<&-
  ok '埠被佔用：結束碼 1' rc 1
  ok '埠被佔用：說換一個' said "這台電腦的 $port 埠已經有人在聽"
}

# ---------- 從筆電操作（船是另一個資料夾，經假的 ssh）----------

# setup_commands：船上（$REMOTE）放一份一樣的程式。Mac 原生的部分（Gazebo、視窗）換成只記下來
setup_commands() {
  setup
  unset JETSON
  mkdir -p "$STATE/running" "$REMOTE/workspace"
  touch "$REMOTE/.Xauthority"
  printf '%s\n' logs/ '*.pth' '*.engine*' sim/worlds/generated/ __pycache__/ > "$BOX/.gitignore"
  cat >> "$BOX/deploy/mac/env.sh" << 'EOF'
need_native() { [[ ! -f $STATE/no_native ]]; }
need_compose() { :; }
native_up() { echo NATIVE_UP >> "$STATE/log"; }
native_down() { echo NATIVE_DOWN >> "$STATE/log"; }
_native() { echo "NATIVE $1" >> "$STATE/log"; }
EOF
  echo 'open_window() { echo WINDOW >> "$STATE/log"; WINDOW_PORT=50000; }' > "$BOX/deploy/mac/window.sh"
  git -C "$BOX" init -q
  git -C "$BOX" add .
  git -C "$BOX" -c user.name=t -c user.email=t@t commit -qm t
  cp -R "$BOX" "$REMOTE/workspace/orca"
}

# tty_on <mac｜ubuntu｜jetson> <tty_run 的參數...>
tty_on() { BOX=$(box_of $1) ORCA_MACHINE=$1 DISPLAY=:0 tty_run "${@:2}"; }

# tty_run <int｜hup｜要輸入的字> <等到這個檔案或這段輸出出現再送> <腳本> [參數...]：在真的終端機（pty）裡跑。
# 還要再送的話用 THEN='等到的輸出=要送的'，好幾個用 | 分開，照順序，只看上一次送完之後的輸出
tty_run() {
  : > "$STATE/log"
  PATH=$TMP/bin:$PATH LC_ALL=$UTF8 python3 - "$1" "$2" "$BOX/deploy/$3" "${@:4}" > "$STATE/out" 2>&1 << 'EOF'
import os, pty, select, signal, sys, time
args = sys.argv[3:]
steps = [(sys.argv[2], sys.argv[1])] + [s.split('=') for s in os.environ.get('THEN', '').split('|') if s]
pid, master = pty.fork()
if pid == 0:
    for s in signal.SIGINT, signal.SIGHUP:      # 測試在背景跑時是忽略的，會一路傳下去
        signal.signal(s, signal.SIG_DFL)
    os.execvp('bash', ['bash'] + args)
deadline, seen, text = time.monotonic() + 20, 0, b''
while time.monotonic() < deadline:
    if master is not None and select.select([master], [], [], 0.05)[0]:
        try:
            text += os.read(master, 65536)
        except OSError:
            pass
    if steps and (os.path.exists(steps[0][0]) or steps[0][0].encode() in text[seen:]):
        seen, send = len(text), steps.pop(0)[1]
        if send == 'hup':
            os.close(master)
            master = None
        else:
            os.write(master, b'\x03' if send == 'int' else send.encode() + b'\n')
    done, status = os.waitpid(pid, os.WNOHANG)
    if done:
        while master is not None and select.select([master], [], [], 0.2)[0]:
            try:
                data = os.read(master, 65536)
            except OSError:         # 讀完了：Linux 是錯誤，macOS 是空的
                break
            if not data:
                break
            text += data
        sys.stdout.buffer.write(text)
        sys.stdout.flush()
        sys.exit(os.WEXITSTATUS(status) if os.WIFEXITED(status) else 128 + os.WTERMSIG(status))
sys.exit('腳本沒有結束')
EOF
  RC=$?
}

# 哪台電腦、操作誰 → 在對的地方做對的事。沒寫就是真船
test_commands() {
  setup_commands
  local f m keys='--run-name teleop_[0-9_]* --draw-hz' launch='run --no-deps -d --name orca-mission .* mission mission'
  for f in "$BOX"/deploy/*.sh; do
    f=${f##*/}
    on mac $f --help
    ok "$f --help：成功" rc 0
    ok "$f --help：有說明" said "./$f"
    ok "$f --help：什麼都不做" test ! -s "$STATE/log"
  done

  on mac teleop.sh --gain 0.4
  ok 'Mac 沒寫 sim：成功' rc 0
  ok 'Mac 沒寫 sim：真船' said '現在操作的是：真船（Jetson）'
  ok 'Mac 沒寫 sim：視窗開在這台' called '^WINDOW'
  ok 'Mac 沒寫 sim：鍵盤程式在船上跑' called "gui_tools python3 /mac/teleop_remote.py $keys 20 --gain 0.4\$"
  ok 'Mac 沒寫 sim：不碰模擬' not called SIM_UP
  ok 'Mac 沒寫 sim：先錄影才開視窗' said '錄影中'
  ok '船上的程式一樣：有說' said '船上的程式跟這台一樣'
  on mac teleop.sh real --no-camera
  ok '寫 real 也一樣' called "/mac/teleop_remote.py $keys 20\$"
  ok '沒接相機：不起相機' called 'checks.py wait --no-camera$'
  on ubuntu teleop.sh --gain 0.4
  ok 'Ubuntu 沒寫 sim：在船上開遙控，X11 視窗' called "-e DISPLAY .* gui_tools python3 /orca/tools/teleop/keyboard.py $keys 5 --gain 0.4\$"
  on jetson teleop.sh
  ok '船上直接跑' called "/orca/tools/teleop/keyboard.py $keys 5\$"

  for m in mac ubuntu jetson; do
    on $m up.sh
    ok "$m 只開船上的容器：成功" rc 0
    ok "$m 只開船上的容器：不錄影" not called '^compose up .* recorder'
    ok "$m 只開船上的容器：不做別的" not called 'gui_tools\|SIM_UP\|WINDOW\|--profile mission run'
    tty_on $m '' '按 Enter 啟動' mission.sh drop_ball --delay 90 -p 'a=[0, 1]'
    ok "$m 沒寫 sim：在船上跑任務，參數照傳" called "$launch drop_ball .*--start-delay 90 -p a=\[0, 1\]\$"
    ok "$m 沒寫 sim：任務結束就結束" rc 0
  done
  on mac mark.sh surge 0.4 '第 2 趟'
  ok '標記：傳到船上' called "orca_session mark --source mark.sh -- surge 0.4 第 2 趟\$"
  on mac pool_test.sh nope
  ok '沒有這支水池測試：不連船' rc 2
  echo 'mission.sh gate_pass' > "$STATE/ssh_drops"
  tty_on mac '' '連線斷了' mission.sh gate_pass
  ok '任務中途斷線：說還在跑' said '任務照樣在船上跑'
  echo 'pool_test.sh water_depth' > "$STATE/ssh_drops"
  on mac pool_test.sh water_depth
  ok '水池測試中途斷線：說怎麼停' said '用 kill switch，或重新連上後 ./stop.sh'
  ok '水池測試中途斷線：不算成功' rc 255
  echo "p.add_argument('--yes')" > "$(box_of mac)/tools/pool_tests/water_qual.py"
  echo 'pool_test.sh --bg' > "$STATE/ssh_drops"
  on mac pool_test.sh --bg water_qual --countdown 60
  ok '背景的水池測試斷線：說還在跑' said '測試照樣在船上跑'
  rm "$(box_of mac)/tools/pool_tests/water_qual.py"          # 跟船上的程式一樣，後面才不會先問
  rm "$STATE/ssh_drops"
  on mac fc_logs.sh list
  ok '列出飛控的 .BIN：在船上做' called '/orca/tools/fc_logs/fc_logs.py .*list$'
  on mac down.sh
  ok '收工：關掉船上的容器' called '^compose --profile \* down$'
  ok '收工：說紀錄怎麼拉' said './logs.sh'

  # 模擬
  rm -f "$STATE"/controllers.*
  on mac teleop.sh sim
  ok 'Mac 模擬：自己開模擬，資格賽場地、有 Gazebo 視窗' called '^SIM_UP W=sauvc_qual.sdf G=0 M=1$'
  ok 'Mac 模擬：macOS 上的程式也開了' called '^NATIVE_UP'
  ok 'Mac 模擬：再開視窗' called '^compose run --rm -e ORCA_WINDOW gui_tools python3 /mac/teleop_remote.py --max-depth 1.2$'
  ok 'Mac 模擬：沒有連船' not called 'checks.py\|orca-mission'
  on mac teleop.sh sim --max-depth 0.5
  ok '模擬已經開著：沿用' not called SIM_UP
  ok '模擬已經開著：Gazebo 視窗關掉了就補開' called '^NATIVE .*gui'
  ok '自己給的 --max-depth 在後面' called '--max-depth 1.2 --max-depth 0.5$'
  on mac up.sh sim --no-gui
  ok '模擬已經開著、--no-gui：什麼都不動' not called 'SIM_UP\|NATIVE'
  on mac view.sh sim
  ok 'Mac 看畫面：說 Foxglove 怎麼開' said 'ws://localhost:8765'
  touch "$STATE/no_gui"
  on mac up.sh sim
  ok '上次沒開視窗：用同一個場地重開' called '^SIM_UP W=sauvc_final.sdf G=0 M=1$'
  echo 'x gui_tools "/entrypoint.sh python3 /mac/teleop_remote.py"' > "$STATE/controllers.orca-sitl"
  on mac up.sh sim
  ok '上次沒開視窗、有人在操控：不重開' not called SIM_UP
  rm "$STATE/no_gui"
  on mac up.sh sim --world final
  ok '有人在操控：不換場地' rc 1
  ok '有人在操控：不換場地，什麼都不動' not called SIM_UP
  on mac teleop.sh sim
  ok '另一個鍵盤操控開著：不開第二個' rc 1
  ok '另一個鍵盤操控開著：有說' said '鍵盤操控還在跑'
  on mac mission.sh sim
  ok '鍵盤操控開著：不開任務' not called 'SIM_UP\|mission run'
  rm "$STATE/controllers.orca-sitl"
  on mac teleop.sh sim --start drum --no-gui
  ok '指定出發位置：重開，換成決賽場地' called '^SIM_UP W=generated/sauvc_final.*drum.*sdf G=0 M=0$'
  RECORD_TAIL=0 on mac mission.sh sim drop_ball --start drum -p depth=0.5
  ok 'Mac 模擬任務：成功' rc 0
  ok 'Mac 模擬任務：macOS 上的程式先開' called '^NATIVE_UP'
  ok 'Mac 模擬任務' called '^compose --profile mission run --rm mission mission drop_ball .*-p depth=0.5$'
  on mac down.sh sim
  ok 'Mac 關模擬：容器' called '^compose --profile \* down --remove-orphans$'
  ok 'Mac 關模擬：macOS 上的程式' called '^NATIVE_DOWN'
  touch "$STATE/no_native"
  on mac up.sh sim
  ok 'Mac 還沒安裝模擬：不開' not called SIM_UP
  rm "$STATE/no_native"

  on ubuntu up.sh sim
  ok 'Ubuntu 只開模擬：有 Gazebo 視窗' called '^SIM_UP W=sauvc_qual.sdf G=1 '
  ok 'Ubuntu 只開模擬：不開鍵盤視窗、不跑任務' not called 'gui_tools\|mission run'
  on ubuntu teleop.sh sim --world pool
  ok 'Ubuntu 模擬：自己開模擬' called '^SIM_UP W=orca_pool.sdf '
  ok 'Ubuntu 模擬：再開視窗' called '^compose run --rm gui_tools python3 /orca/tools/teleop/keyboard.py --max-depth 1.2$'

  # 舊機體跟模擬搶同一個埠
  on ubuntu mission.sh old
  ok '模擬開著：不開舊機體' not called 'compose up\|mission run'
  on ubuntu down.sh sim
  ok 'Ubuntu 關模擬' called '^compose --profile \* down --remove-orphans$'
  on ubuntu up.sh old
  ok '只開舊機體的容器：成功' rc 0
  ok '只開舊機體的容器：不錄影' said '沒有錄影'
  on ubuntu mission.sh old
  ok '舊機體的任務：接著這個終端機跑' called '^compose --profile mission run --rm -e ORCA_GIT=.* mission mission gate_pass --run-name gate_pass_'
  ok '舊機體的任務：先開始錄影' said '錄影中'
  on ubuntu teleop.sh old
  ok '舊機體的遙控' called "gui_tools python3 /orca/tools/teleop/keyboard.py --run-name teleop_[0-9_]*\$"
  on ubuntu teleop.sh sim
  ok '舊機體開著：不開模擬' not called SIM_UP
  on ubuntu down.sh old

  # 擋下來的都不能碰船、模擬
  for f in 'mac teleop.sh old' 'jetson teleop.sh sim' 'jetson mission.sh old' 'mac mission.sh nope' 'mac mission.sh --world final' \
           'mac mission.sh sim --delay 5' 'mac mission.sh sim gate_pass drop_ball' 'mac teleop.sh sim --world nope' \
           'mac teleop.sh sim --no-camera' 'mac up.sh sim --no-camera' 'ubuntu teleop.sh old --no-camera' 'ubuntu up.sh old --no-camera' \
           'mac up.sh sim --comms-monitor' 'ubuntu up.sh old --comms-monitor' 'mac up.sh sim --no-kill-switch' 'ubuntu up.sh old --no-kill-switch' \
           'mac up.sh sim --record' 'mac mark.sh sim x' 'mac mark.sh' 'mac slice.sh sim --match x' 'mac slice.sh' 'mac fc_logs.sh sim list' \
           'mac fc_logs.sh nope' 'mac pool_test.sh sim water_depth' 'mac pool_test.sh --bg water_depth' 'mac qgc.sh' 'mac qgc.sh sim enable' \
           'ubuntu qgc.sh old enable' 'ubuntu autostart.sh old enable' 'mac autostart.sh nope' 'mac logs.sh sim latest' 'mac logs.sh ../x' \
           'mac teleop.sh --gain' 'mac teleop.sh --gain abc' 'mac teleop.sh simm' 'mac up.sh gate_pass' 'mac up.sh --world final' \
           'mac up.sh old' 'mac down.sh sims' 'mac update.sh sim' 'jetson update.sh' 'jetson view.sh'; do
    # shellcheck disable=SC2086
    on $f
    ok "${f}：擋下來" failed
    ok "${f}：什麼都不做" test ! -s "$STATE/log"
  done
  WORLD=sauvc_final.sdf on mac mission.sh drop_ball
  ok '設了 WORLD 卻沒寫 sim：不連船' test ! -s "$STATE/log"
  ok '設了 WORLD 卻沒寫 sim：說怎麼寫' said 'mission.sh sim'

  touch "$STATE/ssh_fails"
  on mac teleop.sh
  ok '連不到船：失敗' rc 1
  ok '連不到船：說怎麼辦' said '連不到船（orin）'
  ok '連不到船：不開視窗' not called WINDOW
}

# 任務在船上：Ctrl-C 中止，斷線、關終端機照樣跑。直接在船上跑、從筆電跑都一樣
test_mission_ctrl_c() {
  setup_commands
  local enter='按 Enter 啟動' m
  touch "$STATE/stay"
  for m in jetson mac; do
    THEN="$STATE/started=hup" tty_on $m '' "$enter" mission.sh gate_pass
    ok "$m 斷線：任務沒有被中止" test -f "$STATE/controllers.orca"
    ok "$m 斷線：沒有叫它停" not called '^stop'
    rm "$STATE/started" "$STATE/controllers.orca"
    THEN="$STATE/started=int" tty_on $m '' "$enter" mission.sh gate_pass
    ok "$m Ctrl-C：中止" called '^stop -t 15 m$'
    ok "$m Ctrl-C：確認上鎖" said '飛控：已上鎖'
    ok "$m Ctrl-C：結束碼 130" rc 130
    rm "$STATE/started"
    tty_on $m int "$enter" mission.sh gate_pass
    ok "$m 還沒按 Enter 就 Ctrl-C：沒有啟動" not called '--name orca-mission'
    ok "$m 還沒按 Enter 就 Ctrl-C：沒有任務要停" not called '^stop'
    ok "$m 還沒按 Enter 就 Ctrl-C：說取消了" said '已取消'
  done
  touch "$STATE/slow_launch"
  THEN="$STATE/launching=int" tty_on jetson '' "$enter" mission.sh gate_pass
  ok '剛好在啟動的時候 Ctrl-C：啟動了也要中止' called '^stop -t 15 m$'
  ok '剛好在啟動的時候 Ctrl-C：結束碼 130' rc 130
  rm "$STATE/slow_launch"
  touch "$STATE/launch_fails"
  tty_on jetson '' "$enter" mission.sh gate_pass
  ok '任務沒啟動成功：失敗' rc 1
  ok '任務沒啟動成功：有說' said '任務沒有啟動'
}

# 真船的任務：設備早就在檢查了，馬上能按 Enter；沒好、有警告沒看過就不啟動
test_mission_start() {
  export ORCA_MACHINE=jetson
  setup
  local info launch='^compose --profile mission run --no-deps -d --name orca-mission .* mission mission gate_pass .*--start-delay 60'
  run up.sh
  tty_run '' '按 Enter 啟動' mission.sh gate_pass -p depth=0.5
  ok '都就緒：成功' rc 0
  ok '都就緒：按一次就好' not said '再按一次'
  ok '都就緒：列檢查清單' said '船頭正對門'
  ok '都就緒：啟動，參數照傳' called "$launch -p depth=0.5\$"
  ok '都就緒：不重新連一輪' not called 'topic echo\|checks.py wait\|build_engine\|print-checklist'
  info=$BOX/deploy/jetson/logs/session/$(cat "$BOX/deploy/jetson/logs/session/current")/info
  ok '都就緒：啟動前拍了飛控參數快照、記了 .BIN' test -f "$info/fc_params_start.parm" -a -f "$info/fc_logs_start.txt" -a ! -e "$info/starting"

  echo '收不到 /detections' > "$STATE/missing"
  (/bin/sleep 3; rm "$STATE/missing") &
  THEN='設備都就緒=' tty_run '' '設備還沒好' mission.sh
  wait $!
  ok '設備還沒好：列出來' said '- 收不到 /detections'
  ok '設備好了：按 Enter 啟動' count "$launch" 1
  ok '設備好了：成功' rc 0
  echo '收不到 /detections' > "$STATE/missing"
  THEN='設備還沒好=int' tty_run '' '設備還沒好' mission.sh
  ok '一直沒好：按了 Enter 也不啟動' not called "$launch"
  ok '一直沒好：Ctrl-C 取消' rc 130
  rm "$STATE/missing"

  run mission.sh
  ok '沒有終端機可以按 Enter：不啟動' rc 1
  ok '沒有終端機可以按 Enter：有說' said '沒有讀到確認'
  run mission.sh gate_pass -p nope=1
  ok '參數寫錯：不啟動' failed
  ok '參數寫錯：有說' said '載入失敗'

  setup
  touch "$STATE/params_bad" "$STATE/params_slow"
  THEN='看過再按一次 Enter=' tty_run '' '按 Enter 啟動' mission.sh
  ok '飛控參數不對、已經按了 Enter：警告' said '警告：飛控的關鍵參數不對'
  ok '飛控參數不對、已經按了 Enter：要看過再按一次' said '看過再按一次 Enter'
  ok '飛控參數不對、再按一次：啟動' count "$launch" 1

  setup
  touch "$STATE/no_fc"
  tty_run int '按 Enter 啟動' mission.sh
  ok '還沒收齊就取消：不啟動' not called "$launch"
  rm "$STATE/no_fc"
  run up.sh --record
  ok '還沒收齊就取消：下一次補做' said '飛控 SD 卡上已有'
  run up.sh --record
  ok '收齊了：不再做' not said '飛控 SD 卡上已有'

  setup
  echo 飛控 > "$STATE/devices"
  run up.sh
  ok 'up.sh 設備沒好：失敗' rc 1
  ok 'up.sh 設備沒好：說哪個' said '沒等到飛控'
  unset ORCA_MACHINE
}

# 中止、收工
test_stop() {
  setup_commands
  local m
  for m in jetson mac ubuntu; do
    touch "$STATE/running/orca.fc_adapter" "$STATE/armed" "$STATE/pool"
    printf '%s\n' 'm mission "/entrypoint.sh mission gate_pass"' 'k gui_tools "/entrypoint.sh python3 /mac/teleop_remote.py"' \
      'v gui_tools "/entrypoint.sh ros2 run rqt_image_view rqt_image_view"' > "$STATE/controllers.orca"
    cp "$STATE/controllers.orca" "$STATE/keep"
    on $m down.sh
    ok "$m 任務在跑：不收工" failed
    ok "$m 任務在跑：說先停" said '還在跑（船可能在水裡），先 ./stop.sh'
    ok "$m 任務在跑：沒有關" not called ' down'
    rm "$STATE/controllers.orca"
    on $m down.sh
    ok "$m 只有水池測試在跑：不收工" said '水池測試還在跑（船可能在水裡），先 ./stop.sh'
    on $m mission.sh gate_pass
    ok "$m 只有水池測試在跑：不開任務" not called '--name orca-mission'
    cp "$STATE/keep" "$STATE/controllers.orca"
    on $m stop.sh
    ok "$m 中止：成功" rc 0
    ok "$m 中止：任務、鍵盤操控都停，看畫面的不停" called '^stop -t 15 m k$'
    ok "$m 中止：水池測試也停" not test -f "$STATE/pool"
    ok "$m 中止：說停了哪些" said '已中止：任務 鍵盤操控 水池測試$'
    ok "$m 中止：確認上鎖" said '飛控：已上鎖'
    on $m down.sh
    ok "$m 收工" called '^compose --profile \* down$'
  done
  on mac stop.sh
  ok '沒有東西在跑：成功' rc 0
  ok '沒有東西在跑：有說' said '沒有任務'
  touch "$STATE/armed"
  on mac stop.sh
  ok '還是解鎖：失敗' rc 1
  ok '還是解鎖：叫人用 kill switch' said 'kill switch'
  echo 'm mission "/entrypoint.sh mission gate_pass"' > "$STATE/controllers.orca"
  touch "$STATE/already_gone" "$STATE/pool"
  on mac stop.sh
  ok '停的時候剛好自己結束：水池測試照樣停' not test -f "$STATE/pool"
  ok '停的時候剛好自己結束：照樣問飛控，叫人用 kill switch' said 'kill switch'
  rm "$STATE/armed" "$STATE/already_gone"
  echo 'm mission "/entrypoint.sh mission gate_pass"' > "$STATE/controllers.orca"
  touch "$STATE/stop_fails"
  on mac stop.sh
  ok '停不掉：失敗，就算飛控現在是上鎖的' rc 1
  ok '停不掉：說還在跑' said '任務還在跑'
  ok '停不掉：不說已中止' not said '已中止'
  rm "$STATE/stop_fails" "$STATE/controllers.orca"

  rm "$REMOTE/workspace/orca/deploy/"{stop,down,mission}.sh
  printf '#!/bin/bash\necho OLD_STOP >> "$STATE/log"\n' > "$REMOTE/workspace/orca/deploy/jetson/stop.sh"
  printf '#!/bin/bash\necho OLD_DOWN >> "$STATE/log"\n' > "$REMOTE/workspace/orca/deploy/jetson/down.sh"
  chmod +x "$REMOTE/workspace/orca/deploy/jetson/"{stop,down}.sh
  on mac stop.sh
  ok '船上的程式還是舊的：用它原本的 stop.sh' called OLD_STOP
  on mac down.sh
  ok '船上的程式還是舊的：用它原本的 down.sh' called OLD_DOWN
  on mac mission.sh gate_pass
  ok '船上的程式還是舊的：不跑任務' not called compose
  ok '船上的程式還是舊的：說先更新' said './update.sh'
  touch "$STATE/ssh_fails"
  on mac stop.sh
  ok '連不到：明講沒有中止' said '沒有中止'
  ok '連不到：失敗' rc 1

  rm "$STATE/ssh_fails"
  touch "$STATE/running/orca-sitl.fc_adapter"
  echo 's mission "/entrypoint.sh mission gate_pass"' > "$STATE/controllers.orca-sitl"
  on mac stop.sh sim
  ok '中止模擬的任務' called '^stop -t 15 s$'
}

# 更新船上的程式：先列出會蓋掉什麼，問過才做
test_update() {
  if ! command -v rsync > /dev/null; then
    echo '  跳過：沒有 rsync'
    return
  fi
  setup_commands
  export ORCA_MACHINE=mac
  local boat=$REMOTE/workspace/orca prompt='要更新就輸入 y'
  mkdir -p "$boat/deploy/jetson/logs"
  echo 紀錄 > "$boat/deploy/jetson/logs/x"
  run update.sh
  ok '一樣：成功' rc 0
  ok '一樣：不用更新' said '不用更新'
  touch "$boat/deploy/lib/session.sh"
  run update.sh
  ok '只有時間不同：不用更新' said '不用更新'

  echo '# 船上直接改的' >> "$boat/deploy/lib/session.sh"
  echo 船上的 > "$boat/only_boat.txt"
  echo '# 這台改的' >> "$BOX/deploy/up.sh"
  touch "$BOX/new.txt"
  run update.sh
  ok '沒有終端機可以問：不更新' failed
  ok '沒有終端機可以問：船上沒變' test -f "$boat/only_boat.txt"
  tty_run n "$prompt" update.sh
  ok '回答 n：不更新' said '沒有更新'
  ok '回答 n：船上沒變' grep -q 船上直接改的 "$boat/deploy/lib/session.sh"
  ok '列出會蓋掉的' said '  deploy/lib/session.sh'
  ok '列出會蓋掉的（這台改的）' said '  deploy/up.sh'
  ok '列出會刪掉的' said '  only_boat.txt'
  ok '新增的只算數量' said '會新增的檔案：1 個'
  tty_run y "$prompt" update.sh
  ok '回答 y：成功' rc 0
  ok '回答 y：蓋掉了' cmp "$BOX/deploy/lib/session.sh" "$boat/deploy/lib/session.sh"
  ok '回答 y：多的刪掉了' not test -e "$boat/only_boat.txt"
  ok '回答 y：紀錄還在' test -f "$boat/deploy/jetson/logs/x"
  run update.sh
  ok '更新完：一樣了' said '不用更新'

  # maintenance.auto：git 在背景整理時，rsync 剛好掃到消失的暫存檔會失敗
  git -C "$boat" -c maintenance.auto=false -c user.name=t -c user.email=t@t commit -q --allow-empty -m 別人的
  run update.sh
  ok '船上有這台沒有的 commit：提醒' said '可能是別人更新上去的'
  echo '# 又改了' >> "$BOX/deploy/up.sh"
  on mac teleop.sh
  ok '程式不一樣、沒有終端機：提醒，用船上現有的繼續' said '船上的程式跟這台不一樣'
  ok '程式不一樣、沒有終端機：照開' called /mac/teleop_remote.py
  echo 'm mission "/entrypoint.sh mission gate_pass"' > "$STATE/controllers.orca"
  run update.sh
  ok '任務在跑：不更新' said '船上有任務在跑'
  unset ORCA_MACHINE
}

# 偵測模型不跟著程式更新：兩邊不一樣就列出版本另外問，預設不換
put_model() {        # put_model <repo> <權重的 sha256，空的是舊版匯出的> <內容，每份長度要不同：rsync 看大小和時間>
  local dir=$1/ml/rfdetr/weights
  mkdir -p "$dir"
  echo "$3" | tee "$dir/rfdetr-large.onnx" "$dir/check_reference.json" > "$dir/checkpoint_best_total.pth"
  echo "{\"resolution\": 704${2:+, \"weights_sha256\": \"$2\"}, \"x\": \"$3\"}" > "$dir/rfdetr-large.json"
}
model_is() {         # model_is <repo> <內容>：四個檔都是同一份
  local f
  for f in rfdetr-large.onnx check_reference.json checkpoint_best_total.pth rfdetr-large.json; do
    grep -q -- "$2" "$1/ml/rfdetr/weights/$f" || return 1
  done
}
test_update_model() {
  if ! command -v rsync > /dev/null; then
    echo '  跳過：沒有 rsync'
    return
  fi
  setup_commands
  export ORCA_MACHINE=mac
  local boat=$REMOTE/workspace/orca ask='就輸入 m 再按 Enter' go='要更新就輸入 y' new=abcdef0123 f
  for f in "$BOX" "$boat"; do
    printf 'URL=https://x/releases/download/rfdetr-v9/a.pth\nSHA256=%s\n' "$new" > "$f/ml/rfdetr/fetch_weights.sh"
  done

  # 2027-01-01 的狀況：船上是指定的新模型，這台還放著舊的
  put_model "$boat" "$new" 新模型
  put_model "$BOX" '' 舊的模型
  run update.sh
  ok '只有模型不同、沒有終端機：不用更新' said '不用更新'
  ok '只有模型不同、沒有終端機：船上的模型沒動' model_is "$boat" 新模型
  echo '# 這台改的' >> "$BOX/deploy/up.sh"
  THEN="$go=y" tty_run '' "$ask" update.sh
  ok '這台是舊模型、按 Enter：成功' rc 0
  ok '這台是舊模型、按 Enter：程式有更新' cmp "$BOX/deploy/up.sh" "$boat/deploy/up.sh"
  ok '這台是舊模型、按 Enter：船上的模型沒動' model_is "$boat" 新模型
  ok '列出船上的版本' said '船上：rfdetr-v9（repo 指定的版本），輸入 704'
  ok '列出這台的版本' said '這台：權重 0c8eccf，不是 repo 指定的 rfdetr-v9'
  ok '不換的話，不列在會蓋掉的檔案裡' not said '  ml/rfdetr/weights/'

  # 反過來：這台的比較新
  put_model "$boat" '' 舊的模型
  put_model "$BOX" "$new" 新模型
  echo 引擎 > "$boat/ml/rfdetr/weights/x.engine"
  THEN="$go=n" tty_run m "$ask" update.sh
  ok '要換、最後回答 n：船上的模型沒動' model_is "$boat" 舊的模型
  ok '要換：列在會蓋掉的檔案裡' said '  ml/rfdetr/weights/rfdetr-large.onnx'
  THEN="$go=y" tty_run m "$ask" update.sh
  ok '要換：成功' rc 0
  ok '要換：船上的換了' model_is "$boat" 新模型
  ok '要換：船上的引擎還在' test -f "$boat/ml/rfdetr/weights/x.engine"
  run update.sh
  ok '換完：不用更新' said '不用更新'
  ok '換完：不再問模型' not said 偵測模型

  # 這台只有 .pth（沒匯出過 ONNX）
  rm "$BOX"/ml/rfdetr/weights/{rfdetr-large.onnx,rfdetr-large.json,check_reference.json}
  echo 別的 > "$BOX/ml/rfdetr/weights/checkpoint_best_total.pth"
  echo '# 又改了' >> "$BOX/deploy/up.sh"
  tty_run y "$go" update.sh
  ok '這台沒有 ONNX：程式有更新' cmp "$BOX/deploy/up.sh" "$boat/deploy/up.sh"
  ok '這台沒有 ONNX：船上的模型沒動' model_is "$boat" 新模型

  # 船上還沒有模型：不用問，一起帶過去
  rm -r "$boat/ml/rfdetr/weights"
  put_model "$BOX" "$new" 新模型
  tty_run y "$go" update.sh
  ok '船上還沒有：有說' said '船上還沒有，會帶過去：rfdetr-v9'
  ok '船上還沒有：帶過去了' model_is "$boat" 新模型
  unset ORCA_MACHINE
}

# 狀態、新電腦的檢查：連不到船、Docker 沒開也要跑得完
test_status() {
  setup_commands
  local m
  for m in mac ubuntu jetson; do
    on $m status.sh
    ok "$m 都沒開：成功" rc 0
    ok "$m 都沒開：有說" said '沒開'
  done
  touch "$STATE/running/orca-sitl.simulator" "$STATE/running/orca-sitl.fc_adapter" "$STATE/running/orca.fc_adapter" "$STATE/armed"
  echo 'm mission "/entrypoint.sh mission gate_pass"' > "$STATE/controllers.orca"
  on mac status.sh
  ok '開著：模擬的場地' said '場地 sauvc_final.sdf'
  ok '開著：解鎖中' said '已解鎖'
  ok '開著：船上誰在控制' said '誰在控制　任務'
  ok '開著：沒有在錄影' said '沒有在錄'
  ok '開著：不改任何東西' not called '^stop\|^compose'
  touch "$STATE/running/orca.checks"
  on mac status.sh real
  ok '船上的設備：都就緒' said '設備　　　都就緒'
  echo '底部相機：沒有畫面' > "$STATE/devices"
  on mac status.sh real
  ok '船上的設備：哪個不對' said '- 底部相機：沒有畫面'
  touch "$STATE/ssh_fails" "$STATE/docker_off"
  on mac status.sh
  ok '連不到、Docker 沒開：成功' rc 0
  ok '連不到：有說' said '連不到'
  on ubuntu setup.sh
  ok 'setup.sh 有缺的：結束碼 1' rc 1
  ok 'setup.sh 有缺的：說怎麼辦' said 'ssh-copy-id orin'
}

# 錄影不錄沒壓縮的影像（一路約 50 GB／小時）；-a 一訂閱，平常沒人看的也會開始發，所以每一路都要列在 -x
test_recorder_topics() {
  setup
  local m skip t
  skips() { grep -qE -- "$skip" <<< "$1"; }
  for m in jetson laptop sim; do
    skip=$(sed -n "s/^ *-x '\(.*\)'\$/\1/p" "$REPO/deploy/$m/compose.yaml" | sed 's/\$\$/$/g')
    ok "${m}：找得到 -x" test -n "$skip"
    for t in /camera/camera/color/image_raw /bottom_camera/image_raw /detections{,/mat}/{,bottom_}image; do
      ok "${m}：不錄 $t" skips "$t"
    done
    for t in /detections /detections/mat /detections/stable /detections{,/mat}/{,bottom_}image/compressed /mavros/state; do
      ok "${m}：要錄 $t" not skips "$t"
    done
  done
}

# 靜態檢查：變數後面直接接全形標點、中文的話要有大括號。macOS 的 UTF-8 語系把那些位元組當成字母，整串會變成變數名稱
test_braces() {
  setup
  (cd "$REPO" && LC_ALL=C grep -nE '^[^#]*\$[A-Za-z_][A-Za-z0-9_]*[^ -~	]' \
    deploy/*.sh deploy/lib/*.sh deploy/*/*.sh sim/tests/*.sh tools/sim_detect/*.sh) | grep -v "\$'[^']*\$USER" > "$STATE/out"
  ok '變數後面接全形字要有大括號' test ! -s "$STATE/out"
}

# 筆電上會用到的：用 macOS 內建的 bash 3.2、BSD 工具也要能跑
LAPTOP=(test_braces test_latest_session test_fc_logs_usage test_fetch_weights test_view test_sync
        test_commands test_mission_ctrl_c test_stop test_update test_update_model test_status test_sim)
ALL=(test_engine test_stale_onnx test_recreate test_up_record test_no_camera test_no_kill_switch test_comms_monitor test_fc_params test_fc_logs test_git_version
     test_pool_test test_pool_bg test_motor test_qgc test_jetson_teleop test_mission_start
     "${LAPTOP[@]}" test_rpi_deploy test_recorder_topics)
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
