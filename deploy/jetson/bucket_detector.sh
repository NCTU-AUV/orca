#!/usr/bin/env bash
# bucket_detector 容器裡跑的：這台還沒有桶子模型的 TensorRT 引擎就轉一個（幾分鐘），跟筆電上 PyTorch 版的結果比對，
# 對不上就不用它；然後開偵測節點。引擎和驗證紀錄（.checked）在 ml/bottom_bucket/weights/。
set -euo pipefail
ONNX=/model/bucket_v2_6k.onnx
for f in "$ONNX" "${ONNX%.onnx}.json" /model/check_reference.json; do
  if [[ ! -f $f ]]; then
    echo "沒有 ml/bottom_bucket/weights/${f##*/}：在筆電上跑 ml/bottom_bucket/export_onnx.sh、deploy/update.sh，再 docker compose restart bucket_detector"
    exec sleep infinity             # 不要結束：會一直重開、洗掉這行
  fi
done

# 引擎的檔名看不出是哪一份模型轉的，所以記下模型的指紋，換過就重轉
sum=$(cat "$ONNX" "${ONNX%.onnx}.json" /model/check_reference.json | sha256sum | cut -c1-64)
engine=$(ros2 run orca_perception build_engine "$ONNX" | tail -n 1)
if [[ $(cat "$engine.checked" 2> /dev/null) != "$sum" ]]; then
  if ! python3 /rfdetr/check_export.py trt "$engine" --ref /model/check_reference.json; then
    echo '結果對不上，重轉一次再比對（幾分鐘）'
    rm -f "$engine" "$engine.checked"
    engine=$(ros2 run orca_perception build_engine "$ONNX" | tail -n 1)
    if ! python3 /rfdetr/check_export.py trt "$engine" --ref /model/check_reference.json; then
      echo '重轉過還是對不上，不用這個引擎。在筆電上重新匯出（ml/bottom_bucket/export_onnx.sh）'
      exec sleep infinity
    fi
  fi
  echo "$sum" > "$engine.checked"
fi

exec ros2 run orca_perception detector --ros-args -r __node:=bucket_detector \
  -p weights:="$ONNX" -p detections_topic:=/detections/bucket -p threshold:=0.21 -p raw_topic:=none \
  -p image_topics:='[/bottom_camera/image_raw]' -p annotated_topics:='[/detections/bucket_image]'
