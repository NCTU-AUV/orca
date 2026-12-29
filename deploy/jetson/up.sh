#!/usr/bin/env bash
# Jetson：開場次（或沿用）、起服務、開始全程錄影，等飛控、相機、偵測、錄影就緒。在 Jetson 上跑。
# 起的服務：camera、bottom_camera、object_detector、fc_adapter、kill_switch、ball_dropper（放球的電磁鐵）、dvl、recorder（全程 rosbag）、
# marker_log（標記）、foxglove。
# 映像不存在或過期才 build；沒重 build 的話，已經在跑的容器不動（不重開，mavros 的連線不會斷）。
#
#   ./up.sh            # 自動判斷要不要 build
#   ./up.sh --build    # 不管指紋，全部重 build
#   ./up.sh --no-camera
#                      # 沒有相機時：不起 camera、bottom_camera、object_detector（在跑的也停掉），不等相機和偵測，
#                      # 不 build 偵測的映像、不轉 TensorRT 引擎。只測飛控、kill switch、遙控時用。
#                      # 也可以用環境變數 NO_CAMERA=1，teleop.sh、mission.sh 會帶給它們呼叫的 up.sh：
#                      #   NO_CAMERA=1 ./teleop.sh
#   ./up.sh --no-kill-switch
#                      # 暫時：不起 kill_switch（在跑的也停掉）、不等 /kill_switch，飛控不會被它鎖住。只給遙控用：
#                      #   NO_KILL_SWITCH=1 ./teleop.sh
#                      # 下一次不加這個選項的 up.sh（mission.sh 呼叫的也是）會再把它起來；mission.sh 不接受 NO_KILL_SWITCH=1。
#
# - 場次的規則（沿用、補救沒收尾的上一個場次）同 deploy/laptop/up.sh，寫在 ../common.sh 的 session_begin。
# - 偵測模型：要有 ml/rfdetr/weights/rfdetr-large.onnx（筆電上 ml/rfdetr/export_onnx.sh 匯出，sync.sh 帶過來）。
#   這台還沒有對應的 TensorRT 引擎就先轉（幾分鐘），轉完用 docs/sim/reference 的影像跟筆電上 PyTorch 版的
#   結果比對（ml/rfdetr/check_export.py），對不上就停下來，不會用一個錯的引擎下水。
# - 第一次 build 要下載 NVIDIA 的 l4t-tensorrt（約 1.5 GB）和 ROS 套件，Jetson 要能上網。
# - 新場次記下飛控 SD 卡上已有的 .BIN（info/fc_logs_start.txt），收尾時（down.sh、teleop.sh）只拉這個場次新增的。
#   經飛控 USB 的第二個序列埠（if02），在 fc_adapter 容器裡跑（../common.sh 的 fc_logs）。
set -euo pipefail
cd "$(dirname "$0")"
source ../../docker/build-hash.sh
source ../common.sh

CAMERA_SERVICES=(camera bottom_camera object_detector)
SERVICES=(fc_adapter ball_dropper dvl recorder marker_log foxglove)
WEIGHTS=../../ml/rfdetr/weights

FORCE=0
NO_CAMERA=${NO_CAMERA:-0}
NO_KILL_SWITCH=${NO_KILL_SWITCH:-0}
for arg in "$@"; do
  case $arg in
    --build) FORCE=1 ;;
    --no-camera) NO_CAMERA=1 ;;
    --no-kill-switch) NO_KILL_SWITCH=1 ;;
    *) echo "用法：$0 [--build] [--no-camera] [--no-kill-switch]" >&2; exit 2 ;;
  esac
done
[[ $NO_CAMERA == 1 ]] || SERVICES=("${CAMERA_SERVICES[@]}" "${SERVICES[@]}")
[[ $NO_KILL_SWITCH == 1 ]] || SERVICES=(kill_switch "${SERVICES[@]}")

if [[ $NO_CAMERA != 1 ]]; then
  for f in rfdetr-large.onnx rfdetr-large.json check_reference.json; do
    if [[ ! -f $WEIGHTS/$f ]]; then
      echo "沒有 ml/rfdetr/weights/$f：在筆電上跑 ml/rfdetr/export_onnx.sh，再 deploy/jetson/sync.sh" >&2
      exit 1
    fi
  done
fi

# ---------- 映像 ----------

RECREATE=0
if need_build orca-base "$ORCA_BASE_HASH"; then
  docker compose build fc_adapter                   # camera、fc_adapter、kill_switch、recorder、marker_log、foxglove、gui_tools 共用
  RECREATE=1
fi
if need_build orca-mission "$ORCA_MISSION_HASH"; then
  docker compose --profile mission build mission
fi
if [[ $NO_CAMERA != 1 ]] && need_build orca-perception-jetson "$ORCA_PERCEPTION_JETSON_HASH"; then
  docker compose build object_detector
  RECREATE=1
fi

# ---------- TensorRT 引擎 ----------

# in_detector_image <指令...>：在偵測的映像裡跑一次性的指令（不影響在跑的 object_detector）
in_detector_image() { docker compose run --rm --no-deps -T object_detector "$@" < /dev/null; }

if [[ $NO_CAMERA != 1 ]]; then
  # build_engine 的進度照樣印出來（tee 到 stderr），最後一行是引擎路徑
  ENGINE=$(in_detector_image ros2 run orca_perception build_engine /model/rfdetr-large.onnx | tee /dev/stderr | tail -n 1)
  CHECKED=$WEIGHTS/$(basename "$ENGINE").checked
  if [[ ! -f $CHECKED ]]; then
    echo "驗證 TensorRT 引擎（跟筆電上 PyTorch 版的結果比對）"
    if ! in_detector_image python3 /rfdetr/check_export.py trt "$ENGINE" --ref /model/check_reference.json; then
      echo "TensorRT 引擎的結果跟 PyTorch 版對不上（見上面）。不要用這個引擎下水；" \
        "刪掉 ml/rfdetr/weights/$(basename "$ENGINE") 重轉，或回報問題" >&2
      exit 1
    fi
    date '+%Y-%m-%d %H:%M:%S 驗證通過' > "$CHECKED"
  fi
fi

# ---------- 場次 ----------

session_begin

if [[ $NO_CAMERA == 1 ]]; then
  # 開機自啟或上一次 up.sh 起的相機容器：相機不在時只會一直重啟，在的話也讓出來給別的程式用
  echo "--no-camera：不起相機與偵測（${CAMERA_SERVICES[*]}），已在跑的停掉"
  docker compose stop "${CAMERA_SERVICES[@]}" > /dev/null 2>&1 || true
fi
if [[ $NO_KILL_SWITCH == 1 ]]; then
  # 開機自啟或上一次 up.sh 起的：磁鐵不在時它會一直把飛控鎖回去
  echo '--no-kill-switch：不起 kill_switch，已在跑的停掉。磁鐵移開不會上鎖，中止只能靠遙控的上鎖、QGC'
  docker compose stop kill_switch > /dev/null 2>&1 || true
fi
if (( RECREATE )); then
  docker compose up -d "${SERVICES[@]}"             # 映像或設定換了的容器重開，其他不動
else
  docker compose up -d --no-recreate "${SERVICES[@]}"
fi

wait_for '飛控連線' 60 '飛控的 USB 插好了嗎（ls /dev/serial/by-id/）？看 docker compose logs fc_adapter' fcu_connected
[[ $NO_KILL_SWITCH == 1 ]] || wait_for 'kill switch' 30 '看 docker compose logs kill_switch' has_topic /kill_switch
# 放球機構沒起來只警告、不擋：過門這類任務用不到它；投球（drop_ball、drop_test）會放不了球
( wait_for '放球機構' 20 '投球會放不了球。看 docker compose logs ball_dropper（腳位、pinmux）' has_topic /ball_dropper/holding ) || true
# DVL 沒有資料只提醒、不擋：遙控（MANUAL、STABILIZE）用不到深度。深度來源是 DVL（deploy/jetson/.env 的
# ORCA_DEPTH_SOURCE=dvl）時多等一下，還是沒有就講清楚後果：歸零會失敗，任務和定深的水池測試不會解鎖
dvl_ok() { [[ $(in_adapter timeout 5 ros2 topic echo --once /dvl/ok || true) == *'data: true'* ]]; }
DVL_HINT='DVL 有電、網路線接著、Jetson 有 192.168.50.x 的位址嗎（docs/jetson.md 的「DVL」）？看 docker compose logs dvl'
if [[ $(in_adapter printenv ORCA_DEPTH_SOURCE || true) == dvl ]]; then
  ( wait_for 'DVL 的深度' 20 "深度來源是 DVL（ORCA_DEPTH_SOURCE=dvl）但沒有 /dvl/depth：歸零會失敗、不能定深，只能用 MANUAL、STABILIZE 遙控。$DVL_HINT" dvl_ok ) || true
elif dvl_ok; then
  echo 'DVL：有資料（/dvl/depth）'
else
  echo "DVL：沒有資料，/dvl/depth 不會更新。$DVL_HINT" >&2
fi
if [[ $NO_CAMERA != 1 ]]; then
  wait_for '相機' 60 'D435i 插好了嗎？有沒有別的程式佔著（hw_check 的面板、~/rfdetr_jetson）？沒有相機時用 ./up.sh --no-camera。看 docker compose logs camera' \
    has_topic /camera/camera/color/camera_info
  wait_for '偵測' 120 '看 docker compose logs object_detector' has_topic /detections
fi
wait_for '開始錄影' 30 '看 docker compose logs recorder' session_recording "$SESSION"

session_after_ready
if (( NEW )); then
  if session_fc_logs_start "$SESSION"; then
    echo "飛控 SD 卡上已有 $(wc -l < "$SESSION_ROOT/$SESSION/info/fc_logs_start.txt") 個 .BIN，收尾時只拉這個場次新增的"
  else
    echo '列不出飛控 SD 卡上的 .BIN，收尾時不會自動拉。飛控 USB 的 if02 在嗎（ls /dev/serial/by-id/）？' \
      '有別的程式開著它嗎？' >&2
  fi
  session_mark up.sh "場次 $SESSION 開始（$(session_git_version)$([[ $NO_CAMERA == 1 ]] && echo '，沒有相機')$([[ $NO_KILL_SWITCH == 1 ]] && echo '，沒有 kill switch')）" > /dev/null \
    || echo '「場次開始」的標記沒發出去，看 docker compose logs marker_log' >&2
fi
echo "場次 $SESSION 錄影中。任務用 ./mission.sh，收工用 ./down.sh"
