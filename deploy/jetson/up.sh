#!/usr/bin/env bash
# Jetson：開場次（或沿用）、起服務、開始全程錄影，等飛控、相機、偵測、錄影就緒。在 Jetson 上跑。
# 起的服務：camera、bottom_camera、object_detector、fc_adapter、kill_switch、ball_dropper（放球的電磁鐵）、recorder（全程 rosbag）、
# marker_log（標記）、foxglove。
# 映像不存在或過期才 build；沒重 build 的話，已經在跑的容器不動（不重開，mavros 的連線不會斷）。
# 上一次 build 完、還沒重開容器就中斷的話，這次會補重開。任務在跑時一律不重開容器，只印警告。
#
#   ./up.sh            # 自動判斷要不要 build
#   ./up.sh --build    # 不管指紋，全部重 build
#
# - 場次的規則（沿用、補救沒收尾的上一個場次）同 deploy/laptop/up.sh，寫在 ../common.sh 的 session_begin。
# - 偵測模型：要有 ml/rfdetr/weights/rfdetr-large.onnx（筆電上 ml/rfdetr/export_onnx.sh 匯出，sync.sh 帶過來）。
#   這台還沒有對應的 TensorRT 引擎，或模型換過了，就先轉（幾分鐘），轉完用 docs/sim/reference 的影像跟筆電上
#   PyTorch 版的結果比對（ml/rfdetr/check_export.py），對不上就停下來，不會用一個錯的引擎下水。
# - 第一次 build 要下載 NVIDIA 的 l4t-tensorrt（約 1.5 GB）和 ROS 套件，Jetson 要能上網。
# - 新場次記下飛控 SD 卡上已有的 .BIN（info/fc_logs_start.txt），收尾時（down.sh、teleop.sh）只拉這個場次新增的。
#   經飛控 USB 的第二個序列埠（if02），在 fc_adapter 容器裡跑（../common.sh 的 fc_logs）。
set -euo pipefail
cd "$(dirname "$0")"
source ../../docker/build-hash.sh
source ../common.sh

SERVICES=(camera bottom_camera object_detector fc_adapter kill_switch ball_dropper recorder marker_log foxglove)
WEIGHTS=../../ml/rfdetr/weights

FORCE=0
case "${1:-}" in
  '') ;;
  --build) FORCE=1 ;;
  *) echo "用法：$0 [--build]" >&2; exit 2 ;;
esac

for f in rfdetr-large.onnx rfdetr-large.json check_reference.json; do
  if [[ ! -f $WEIGHTS/$f ]]; then
    echo "沒有 ml/rfdetr/weights/${f}：在筆電上跑 ml/rfdetr/export_onnx.sh，再 deploy/jetson/sync.sh" >&2
    exit 1
  fi
done

# 換了權重、還沒重新匯出 ONNX 的話，Jetson 會一直用舊的模型。只提醒，不擋。
# .json 沒有 weights_sha256 的是舊版 export_onnx.sh 匯出的，權重都是 rfdetr-v2 那一份
WANT=$(sed -n 's/^SHA256=//p' ../../ml/rfdetr/fetch_weights.sh 2> /dev/null || true)
HAVE=$(sed -n 's/.*"weights_sha256": *"\([0-9a-f]*\)".*/\1/p' "$WEIGHTS/rfdetr-large.json" 2> /dev/null || true)
if [[ -n $WANT && ${HAVE:-0c8eccf88c103515d8616087738252aef2e6c69e9a1ff06bb184a28adba9c2c8} != "$WANT" ]]; then
  echo '警告：偵測的 ONNX 不是從 fetch_weights.sh 指定的權重匯出的，可能是舊的模型。不是故意換的話，在筆電上跑 ml/rfdetr/fetch_weights.sh、ml/rfdetr/export_onnx.sh，再 deploy/jetson/sync.sh' >&2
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
if need_build orca-perception-jetson "$ORCA_PERCEPTION_JETSON_HASH"; then
  docker compose build object_detector
  RECREATE=1
fi

# ---------- TensorRT 引擎 ----------

# in_detector_image <指令...>：在偵測的映像裡跑一次性的指令（不影響在跑的 object_detector）
in_detector_image() { docker compose run --rm --no-deps -T object_detector "$@" < /dev/null; }

# 這台沒有對應的引擎才會轉。進度照樣印出來（tee 到 stderr），最後一行是引擎路徑
build_engine() {
  in_detector_image ros2 run orca_perception build_engine /model/rfdetr-large.onnx | tee /dev/stderr | tail -n 1
}
# 刪掉舊引擎和驗證紀錄再轉。不用它的 --force：轉到一半中斷的話舊引擎還在，下次會拿它去驗證
rebuild_engine() {
  rm -f "$WEIGHTS/$(basename "$ENGINE")" "$CHECKED"
  build_engine > /dev/null
}
check_engine() {
  echo "驗證 TensorRT 引擎（跟筆電上 PyTorch 版的結果比對）"
  in_detector_image python3 /rfdetr/check_export.py trt "$ENGINE" --ref /model/check_reference.json
}

# 引擎的檔名只有 GPU 和 TensorRT 版本，看不出是哪一份模型轉的。驗證通過時把模型三個檔（ONNX、類別名稱、參考答案）的
# 指紋寫進 .checked，之後指紋不同就是模型換過了（sync.sh 帶來新的），要重轉、重驗證
MODEL_SUM=$(cd "$WEIGHTS" && sha256sum rfdetr-large.onnx rfdetr-large.json check_reference.json | sha256sum | cut -c1-64)
ENGINE=$(build_engine)
CHECKED=$WEIGHTS/$(basename "$ENGINE").checked
CHECKED_SUM=$(sed -n 's/.*sha256=//p' "$CHECKED" 2> /dev/null || true)
if [[ $CHECKED_SUM != "$MODEL_SUM" ]]; then
  if mission_running; then
    echo '任務在跑，引擎這次不轉也不驗證（會跟任務搶 GPU）。偵測模型換過的話，任務結束後再跑一次 ./up.sh' >&2
  else
    # 在跑的 object_detector（開機自動起的）可能載著舊引擎：先停掉，下面 up 的時候重新載入
    docker compose stop object_detector
    REBUILT=0
    if [[ -n $CHECKED_SUM ]]; then
      echo '偵測模型換過了，重轉 TensorRT 引擎（幾分鐘）'
      rebuild_engine
      REBUILT=1
    fi
    until check_engine; do
      if (( REBUILT )); then
        echo '重轉過的 TensorRT 引擎，結果還是跟 PyTorch 版對不上（見上面）。不要用這個引擎下水；' \
          '在筆電上重新匯出（ml/rfdetr/export_onnx.sh）、sync.sh 之後再跑一次，或回報問題' >&2
        exit 1
      fi
      # 沒有指紋就不知道引擎是哪一份模型轉的（舊版的紀錄、上次驗證沒過或中斷，之後又換了模型），重轉一次再比對
      echo '結果對不上，引擎可能是別份模型轉的：重轉 TensorRT 引擎再比對一次（幾分鐘）'
      rebuild_engine
      REBUILT=1
    done
    date "+%Y-%m-%d %H:%M:%S 驗證通過 sha256=$MODEL_SUM" > "$CHECKED"
  fi
fi

# ---------- 場次 ----------

session_begin

if STALE=$(stale_containers "${SERVICES[@]}"); then
  echo "這些服務的容器還在用舊的映像，重開：$STALE"
  RECREATE=1
fi
if (( RECREATE )) && mission_running; then
  echo '任務在跑（船可能在水裡），容器不重開，照舊的映像繼續跑。任務結束後再跑一次 ./up.sh' >&2
  RECREATE=0
fi
if (( RECREATE )); then
  docker compose up -d "${SERVICES[@]}"             # 映像或設定換了的容器重開，其他不動
else
  docker compose up -d --no-recreate "${SERVICES[@]}"
fi

wait_for '飛控連線' 60 '飛控的 USB 插好了嗎（ls /dev/serial/by-id/）？看 docker compose logs fc_adapter' fcu_connected
wait_for 'kill switch' 30 '看 docker compose logs kill_switch' has_topic /kill_switch
# 放球機構沒起來只警告、不擋：過門這類任務用不到它；投球（drop_ball、drop_test）會放不了球
( wait_for '放球機構' 20 '投球會放不了球。看 docker compose logs ball_dropper（腳位、pinmux）' has_topic /ball_dropper/holding ) || true
wait_for '相機' 60 'D435i 插好了嗎？有沒有別的程式佔著（hw_check 的面板、~/rfdetr_jetson）？看 docker compose logs camera' \
  has_topic /camera/camera/color/camera_info
wait_for '偵測' 120 '看 docker compose logs object_detector' has_topic /detections
wait_for '開始錄影' 30 '看 docker compose logs recorder' session_recording "$SESSION"

session_after_ready
if (( NEW )); then
  if session_fc_logs_start "$SESSION"; then
    echo "飛控 SD 卡上已有 $(wc -l < "$SESSION_ROOT/$SESSION/info/fc_logs_start.txt") 個 .BIN，收尾時只拉這個場次新增的"
  else
    echo '列不出飛控 SD 卡上的 .BIN，收尾時不會自動拉。飛控 USB 的 if02 在嗎（ls /dev/serial/by-id/）？' \
      '有別的程式開著它嗎？' >&2
  fi
  session_mark up.sh "場次 $SESSION 開始（$(session_git_version)）" > /dev/null \
    || echo '「場次開始」的標記沒發出去，看 docker compose logs marker_log' >&2
fi
echo "場次 $SESSION 錄影中。任務用 ./mission.sh，收工用 ./down.sh"
