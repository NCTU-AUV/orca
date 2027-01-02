#!/usr/bin/env bash
# 在筆電上跑：把桶子模型 weights/bucket_v2_6k.pth 匯出成 ONNX（給 Jetson 轉 TensorRT），並驗證匯出的結果。
#
#   ml/bottom_bucket/export_onnx.sh
#
# 產生（都在 weights/，不進 git；Jetson 由 deploy/update.sh 帶過去）：
#   bucket_v2_6k.onnx       輸入 1×3×512×512
#   check_reference.json    PyTorch 版在 check_images/（底部相機的真照片）上的結果，Jetson 上用來比對 TensorRT
#
# 做法、用的映像跟 ml/rfdetr/export_onnx.sh 一樣。驗證對不上就不算成功，留下的檔案不要用。
set -euo pipefail
cd "$(dirname "$0")/../.."
ROOT=$PWD
ml/bottom_bucket/fetch_weights.sh
if ! docker image inspect orca-perception > /dev/null 2>&1; then
  (cd deploy/laptop && docker compose build object_detector)
fi
if ! docker image inspect orca-rfdetr-export > /dev/null 2>&1; then
  docker build -t orca-rfdetr-export - << 'DOCKERFILE'
FROM orca-perception
RUN pip3 install --no-cache-dir "rfdetr[onnx]==1.12.0" onnxruntime "numpy<2"
DOCKERFILE
fi

docker run --rm --gpus all --entrypoint bash \
  -v "$ROOT/ml/bottom_bucket/weights:/model" \
  -v "$ROOT/ml/rfdetr:/rfdetr:ro" \
  -v "$ROOT/src/orca_perception:/orca_perception:ro" \
  -v "$ROOT/ml/bottom_bucket/check_images:/images:ro" \
  -v orca_torch-cache:/root/.cache \
  orca-rfdetr-export -c '
set -eo pipefail
source /opt/ros/humble/setup.bash
export PYTHONPATH=/orca_perception:$PYTHONPATH PYTHONDONTWRITEBYTECODE=1
python3 - << PY
import json, os, shutil, tempfile
from orca_perception.detector import load_model
size = json.load(open("/model/bucket_v2_6k.json"))["resolution"]
with tempfile.TemporaryDirectory() as d:
    path = load_model("/model/bucket_v2_6k.pth").model.export(output_dir=d, shape=(size, size), verbose=False)
    shutil.copyfile(path or next(os.path.join(d, f) for f in os.listdir(d) if f.endswith(".onnx")), "/model/bucket_v2_6k.onnx")
PY
python3 /rfdetr/check_export.py reference /images --weights /model/bucket_v2_6k.pth --out /model/check_reference.json
python3 /rfdetr/check_export.py onnx /model/bucket_v2_6k.onnx --ref /model/check_reference.json
'
# 容器用 root 寫的，改回自己的
docker run --rm --entrypoint chown -v "$ROOT/ml/bottom_bucket/weights:/model" orca-rfdetr-export -R "$(id -u):$(id -g)" /model
ls -la ml/bottom_bucket/weights/
