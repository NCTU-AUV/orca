# 環境：真船，在船上的 Jetson 裡跑（從筆電操作時是 lib/remote.sh 連進來跑同一支指令）。由 lib/target.sh 載入。
# 大部分的動作跟舊機體一樣，在 lib/vehicle.sh；這裡是 Jetson 不一樣的部分：
#   - 偵測用 TensorRT 引擎（engine.sh）
#   - checks 服務（checks.py）一直在檢查設備，up.sh、mission.sh 直接問它，不用每次重查
#   - 任務在背景的容器裡跑，拔掉網路線也繼續
#   - 視窗在筆電上：Ubuntu 用 ssh -X，Mac 用原生視窗（ORCA_WINDOW）
#   - 飛控 USB 直插，.BIN 走它的第二個序列埠（if02）
#   - 開機自動起服務、岸上的 QGC（services.sh）
source "$DEPLOY/lib/vehicle.sh"
source ./engine.sh
source ./services.sh

SERVICES=(fc_adapter kill_switch ball_dropper marker_log checks stable_boxes foxglove)
CAMERAS=(camera bottom_camera object_detector)
MISSION_NAME=orca-mission
FC_LOGS_VIA=local
FC_LOGS_HINT='飛控 USB 的 if02 在嗎（ls /dev/serial/by-id/）？有別的程式開著它嗎？'
RECORDS_HINT=''
if [[ -z ${ORCA_FROM_LAPTOP:-} ]]; then RECORDS_HINT='紀錄拉回筆電：在筆電上跑 deploy/logs.sh'; fi
# 沒接相機：不起相機和偵測（在跑的也停掉）、不等它們，也不 build 偵測的映像、不轉引擎。只測飛控、kill switch、遙控時用。
# 平常用 --no-camera；mission.sh 沒有這個選項，要的話設環境變數 NO_CAMERA=1
NO_CAMERA=${NO_CAMERA:-0}

# kill switch 停用：1 停用（up.sh --no-kill-switch）、0 啟用（up.sh）、keep 維持現在的樣子（mission.sh，它不經 env_up）
NO_KILL_SWITCH=${NO_KILL_SWITCH:-keep}

# kill_switch_mode [-a]：kill_switch 容器現在是 on｜off（停用）｜none（沒有容器）。-a：沒在跑的也算
kill_switch_mode() {
  local id
  id=$(docker ps -q ${1+"$1"} --filter "label=com.docker.compose.project=$PROJECT" \
         --filter label=com.docker.compose.service=kill_switch --filter label=com.docker.compose.oneoff=False | sed -n 1p)
  if [[ -z $id ]]; then echo none
  elif [[ $(docker inspect -f '{{.Config.Cmd}}' "$id") == *disabled:=true* ]]; then echo off
  else echo on
  fi
}

# 決定 kill switch 要不要停用，現有的容器不一樣就換掉。停用的容器沒在跑（Jetson 重開過）的話，keep 也恢復成啟用。
# 任務在跑時不換：停用會拿掉水裡唯一的急停，恢復時磁鐵不在的話會馬上上鎖
set_kill_switch() {
  local now want=on
  now=$(kill_switch_mode)
  if [[ $NO_KILL_SWITCH == 1 || ( $NO_KILL_SWITCH == keep && $now == off ) ]]; then want=off; fi
  if [[ $now != none && $now != "$want" ]] && mission_running; then
    echo '任務在跑，kill switch 維持原樣。任務結束後再跑一次 ./up.sh' >&2
    want=$now
  fi
  # 一定要 export 成這次要的：後面的 docker compose up 會照它決定容器要不要重開
  if [[ $want == off ]]; then export KILL_SWITCH_DISABLED=true KILL_SWITCH_RESTART=no
  else export KILL_SWITCH_DISABLED=false KILL_SWITCH_RESTART=unless-stopped; fi
  now=$(kill_switch_mode -a)
  if [[ $now != none && $now != "$want" ]]; then
    docker compose up -d --no-deps kill_switch
    if [[ $want == on ]]; then echo 'kill switch 恢復作用，磁鐵要放上才能解鎖'; fi
  fi
}

# checks <參數...>：問設備的狀態，見 checks.py
checks() { docker exec "$(container "$PROJECT" checks)" python3 /jetson/checks.py "$@" < /dev/null; }

# ---------- 起服務 ----------

# 模型：筆電上 ml/rfdetr/export_onnx.sh 匯出，update.sh 帶過來
check_model() {
  local f want have
  if [[ $NO_CAMERA == 1 ]]; then return 0; fi
  for f in rfdetr-large.onnx rfdetr-large.json check_reference.json; do
    if [[ ! -f $WEIGHTS/$f ]]; then
      die "沒有 ml/rfdetr/weights/${f}：在筆電上跑 ml/rfdetr/export_onnx.sh，再 deploy/update.sh"
    fi
  done
  # 換了權重、還沒重新匯出 ONNX 的話，Jetson 會一直用舊的模型。只提醒，不擋。
  want=$(wanted_model)
  have=$(exported_model < "$WEIGHTS/rfdetr-large.json")
  if [[ -n $want && $have != "$want" ]]; then
    echo '警告：偵測的 ONNX 不是從 fetch_weights.sh 指定的權重匯出的，可能是舊的模型。不是故意換的話，在筆電上跑 ml/rfdetr/fetch_weights.sh、ml/rfdetr/export_onnx.sh，再 deploy/update.sh（問要不要換模型時輸入 m）' >&2
  fi
}

# 第一次 build 要下載 NVIDIA 的 l4t-tensorrt（約 1.5 GB）和 ROS 套件，Jetson 要能上網
build_detector() {
  if [[ $NO_CAMERA == 1 ]]; then return 0; fi
  if need_build orca-perception-jetson "$ORCA_PERCEPTION_JETSON_HASH"; then
    docker compose build object_detector
    RECREATE=1
  fi
  prepare_engine
}

before_services() {
  set_kill_switch
  if [[ $NO_CAMERA != 1 ]]; then
    SERVICES=("${CAMERAS[@]}" "${SERVICES[@]}")
  elif ! mission_running; then
    # 開機自動起的、上一次 up.sh 起的：相機不在時只會一直重開，在的話也讓給別的程式用
    echo '--no-camera：不起相機和偵測'
    docker compose stop "${CAMERAS[@]}" > /dev/null 2>&1 || true
  fi
}

# checks 一直在檢查，本來就好的話馬上回來。底部相機、放球機構沒好只提醒、不擋：過門這類任務用不到
wait_devices() {
  local args=(wait)
  if [[ $NO_CAMERA == 1 ]]; then args+=(--no-camera); fi
  checks "${args[@]}"
  if [[ $(kill_switch_mode) == off ]]; then
    echo '警告：kill switch 停用中，拿開磁鐵不會停船！只在岸上用，下水前跑 ./up.sh（不加 --no-kill-switch）恢復' >&2
  fi
}

status_devices() {
  local bad
  if [[ $(kill_switch_mode) == off ]]; then echo '  kill switch　停用中！拿開磁鐵不會停船。恢復：./up.sh'; fi
  [[ -n $(container "$PROJECT" checks) ]] || return 0
  if ! bad=$(checks show 2> /dev/null); then echo '  設備　　　檢查程式沒有回應'
  elif [[ -z $bad ]]; then echo '  設備　　　都就緒'
  else
    echo '  設備　　　有問題：'
    sed 's/^/    - /' <<< "$bad"
  fi
}

# ---------- 鍵盤操控 ----------
# ROS 全部在 Jetson 上（ROS_LOCALHOST_ONLY=1），筆電只負責顯示視窗、送按鍵，網路線要接著。
# ssh 斷線：遙控程式跟著結束，場次照樣收尾（輸出看不到，結果在場次的 info/closed.txt）。
# 遙控來不及送上鎖的話，adapter 0.5 秒收不到指令改送中位、5 秒後上鎖。

# 設定 WINDOW（給容器的參數）、KEYBOARD、DRAW_HZ
check_window() {
  local xauth
  if [[ -n ${ORCA_WINDOW:-} ]]; then     # Mac 上的視窗在這台的哪個位址（ssh 反向通道），見 lib/remote.sh
    WINDOW=(-e ORCA_WINDOW -v "$DEPLOY/mac/box:/mac:ro")
    KEYBOARD=/mac/teleop_remote.py
    DRAW_HZ=20                            # 只傳畫圖的指令，不是整張圖
    # 同時只能有一個：連線斷了馬上再開時，上一次可能還沒結束，它收尾時會把這次的錄影停掉。鎖在場次收尾完放開
    exec 9< .
    if ! flock -n 9; then
      echo '上一次遙控還在收尾，等它結束（最多 60 秒）'
      flock -w 60 9 || die '另一個遙控還開著，先關掉它的視窗'
    fi
    return
  fi
  xauth=${XAUTHORITY:-$HOME/.Xauthority}
  if [[ -z ${DISPLAY:-} ]]; then die '船上沒有螢幕，開不了視窗：在筆電上跑 deploy/teleop.sh'; fi
  if [[ ! -f $xauth ]]; then die "找不到 ${xauth}（X11 轉發的授權）。Jetson 有裝 xauth 嗎（sudo apt install xauth）"; fi
  WINDOW=(-e DISPLAY -e XAUTHORITY=/tmp/.Xauthority -v "$xauth:/tmp/.Xauthority:ro")
  KEYBOARD=/orca/tools/teleop/keyboard.py
  DRAW_HZ=5                               # 每次更新都要經 ssh 傳整張圖；/auv_control 照樣 20 Hz
}

open_keyboard() {
  local run=$1
  shift
  # 後面的參數可以覆寫 --draw-hz（argparse 取最後一個）。
  # network_mode: host，容器跟 Jetson 同一個 hostname，ssh 給的 DISPLAY（localhost:10.0）與授權直接能用
  docker compose --profile tools run --rm --no-deps -e ORCA_GIT="$(session_git_version)" "${WINDOW[@]}" \
    gui_tools python3 "$KEYBOARD" --run-name "$run" --draw-hz "$DRAW_HZ" "$@"
}

# 拉這個場次的飛控 .BIN、轉成 CSV。上鎖後飛控還會寫 15 秒，會先等檔案不再變大；每解鎖 1 小時約 170 MB
after_teleop() {
  # 要好幾分鐘，不擋下一次遙控。已經有人在等的話這次不拉：兩邊會搶飛控的同一個序列埠
  exec 9<&-
  if [[ -n ${ORCA_WINDOW:-} ]] && sleep 1 && ! flock -n . true; then
    echo "下一次遙控已經開始，$SESSION 的飛控 .BIN 還沒拉。飛控上鎖時用 ./fc_logs.sh fetch $SESSION 再拉" \
      | tee -a "$SESSION_ROOT/$SESSION/info/closed.txt" >&2
  else
    session_fc_logs_finish "$SESSION" < /dev/null
  fi
  echo "場次 $SESSION 結束。$RECORDS_HINT"
}

# ---------- 任務 ----------

# env_mission <任務> [--delay <秒>] [-p 名稱=值]...
#   1. 起服務、開場次（或沿用）、開始錄影。服務本來就開著的話幾秒就好
#   2. 在這個終端機列出樹的檢查清單，馬上就能按 Enter（Ctrl-C 取消，什麼都不會動）。等 Enter 的時候每秒看一次設備：
#      這個任務要用的還沒好、中途斷線都會印出來，沒好的話按了 Enter 也不啟動。
#      同時在背景確認有錄到影、拍飛控參數快照，按了 Enter 要等它做完才啟動
#   3. 任務在背景啟動（容器 orca-mission），倒數 --delay 秒：這段時間拔掉網路線、把船放下水。倒數完才歸零、解鎖、下潛
#   4. 這裡接著顯示任務的輸出，分清楚兩種結束：
#        Ctrl-C（SIGINT）             → 中止任務、上鎖
#        ssh 斷線、關終端機（SIGHUP） → 任務繼續跑
#
# 任務結束（完成、逾時、出錯）都會 MANUAL、上鎖，船浮上來。mission 被強制結束（沒走收尾）的話，
# auv_adapter 5 秒收不到指令會上鎖；adapter 也掛掉的話飛控 3 秒收不到搖桿指令會上鎖（FS_PILOT_INPUT）。
env_mission() {
  local tree=$1 delay=60 vars=() run what status=0 checklist missing shown=none item ctrl_c=0
  shift
  while (( $# )); do
    case $1 in
      --delay) delay=$2; shift 2 ;;
      *) vars+=("$1"); shift ;;
    esac
  done
  if what=$(busy "$PROJECT"); then die "${what}還在跑，先 ./stop.sh"; fi

  # 還沒啟動任務之前 Ctrl-C：什麼都沒動，直接結束。
  # 要自己接：剛好按在 docker exec 上的話，它自己收掉、正常結束，bash 會當作沒事繼續跑
  trap cancel_mission INT
  WORK=$(mktemp -d)
  trap 'rm -rf "$WORK"' EXIT
  FORCE=0 RECORD=1
  services_up < /dev/null                  # < /dev/null：不要吃掉下面等 Enter 要讀的輸入
  # 樹的 WaitReady 有 bucket: true：要底部相機的桶子模型和綠墊偵測，平常不開。之後開著，到 down.sh 才關
  if grep -q '^ *bucket: true' "$ROOT/src/orca_mission/trees/$(basename "$tree" .yaml).yaml" 2> /dev/null; then
    docker compose --profile bucket up -d --no-build --no-deps bucket_detector mat_detector
  fi
  checklist=$(checks checklist "$tree" ${vars[@]+"${vars[@]}"})      # 順便確認樹載得起來、參數沒寫錯

  # 要好幾秒的在背景做，不擋著等 Enter
  prepare_mission > /dev/null 2> "$WORK/warnings" < /dev/null &
  PREPARE=$!

  run=$(basename "$tree" .yaml)_$(date +%Y%m%d_%H%M%S)    # CSV 的檔名，也是標記裡的名稱
  echo
  echo "任務 ${tree}（${run}），啟動後倒數 $delay 秒才歸零、解鎖、下潛。開始前確認："
  while IFS= read -r item; do
    [[ -n $item ]] && echo "  - $item"
  done <<< "$checklist"
  echo "  - 倒數 $delay 秒內來得及拔網路線、把船放到起點"
  if [[ $(kill_switch_mode) == off ]]; then echo '  - kill switch 停用中，拿開磁鐵不會停船：船在岸上、槳拆掉了、網路線不拔'; fi

  # 等 Enter。每秒看一次設備，有變化才重印
  while true; do
    if [[ -n $PREPARE ]] && ! kill -0 "$PREPARE" 2> /dev/null; then
      mission_prepared
      if [[ -s $WORK/warnings ]]; then shown=none; fi
    fi
    missing=$(checks task "$tree" ${vars[@]+"${vars[@]}"}) || [[ -n $missing ]] \
      || missing='檢查程式沒有回應（docker compose logs checks）'
    if [[ $missing != "$shown" ]]; then
      echo
      if [[ -n $missing ]]; then
        echo '  設備還沒好：'
        sed 's/^/    - /' <<< "$missing"
        printf '  >>> 好了這裡會更新（Ctrl-C 取消）'
      else
        printf '  設備都就緒。\n  >>> 都確認了按 Enter 啟動（Ctrl-C 取消）'
      fi
      shown=$missing
    fi

    status=0
    read -r -t 1 || status=$?
    if (( status > 128 )); then continue; fi             # 這一秒沒有按
    if (( status )); then die '沒有讀到確認（輸入已結束），不啟動'; fi
    missing=$(checks task "$tree" ${vars[@]+"${vars[@]}"}) || { shown=none; continue; }      # 剛好這一秒斷線的也不啟動
    [[ -n $PREPARE ]] || break
    echo '  等錄影、飛控參數快照（幾秒，先別拔網路線）'
    mission_prepared
    [[ -s $WORK/warnings ]] || break
    echo '  上面的警告是剛剛才出來的，看過再按一次 Enter'
    shown=none
  done

  # 從這裡開始，斷線不能影響任務，Ctrl-C 要把它停下來。
  # trap 成指令（不是 ''）：下面的程式照樣收得到訊號、會結束，回到這裡再處理
  trap 'ctrl_c=1' INT
  trap ':' HUP TERM
  docker rm "$MISSION_NAME" > /dev/null 2>&1 || true            # 上一次任務留下的（已結束）
  docker compose --profile mission run --no-deps -d --name "$MISSION_NAME" -e ORCA_GIT="$(session_git_version)" \
    mission mission "$tree" --run-name "$run" --start-delay "$delay" ${vars[@]+"${vars[@]}"} > /dev/null < /dev/null || status=$?
  if (( status && ! ctrl_c )); then die '任務沒有啟動（看上面的錯誤）'; fi
  if (( ! ctrl_c )); then
    set +e                          # 斷線後印不出東西，不要因此停下來
    cat << EOF

任務已在背景啟動，$delay 秒後開始。現在可以拔網路線、放船下水。
  切出這次的 rosbag：./slice.sh --match $run
以下是任務的輸出。Ctrl-C 會中止任務、上鎖；拔掉網路線、關掉終端機的話任務照樣繼續：

EOF
    docker logs -f "$MISSION_NAME"
    (( ctrl_c )) || exit 0
  fi

  trap '' INT HUP TERM              # 中止到一半斷線、又按一次 Ctrl-C，都要做完
  set +e
  # 剛好在啟動任務的時候按的話，容器可能晚一點才出現，多看幾次
  for _ in 1 2 3; do
    if busy "$PROJECT" > /dev/null; then
      echo
      echo '收到 Ctrl-C，中止任務'
      env_stop
      exit 130
    fi
    sleep 1
  done
  cancel_mission
}

cancel_mission() {
  trap '' INT
  echo
  echo '已取消，沒有任務在跑'
  if [[ -n $(container "$PROJECT" recorder) ]]; then echo '錄影還開著：再跑一次會接著錄，不跑了用 ./down.sh 收工'; fi
  exit 130
}

# 背景的準備：飛控還沒連上就一直等；已經取消了（WORK 刪掉了）就不等
prepare_mission() {
  wait_for '開始錄影' 30 '看 docker compose logs recorder' session_recording "$SESSION"
  until checks ok 飛控; do
    [[ -d $WORK ]] || exit 1
    sleep 1
  done
  session_started
}

# 背景的做完了，把它的警告印出來。沒錄到影就不啟動任務
mission_prepared() {
  local status=0
  wait "$PREPARE" || status=$?
  PREPARE=
  if [[ -s $WORK/warnings ]]; then echo; cat "$WORK/warnings"; fi >&2
  if (( status )); then die '沒有開始錄影，或場次的資料沒收齊，不啟動任務'; fi
}

# ---------- 在船上沒有意義的 ----------

env_view() { die '船上沒有螢幕，在筆電上跑 deploy/view.sh'; }
env_update() { die '在筆電上跑：船上的程式一律從筆電更新過來'; }
