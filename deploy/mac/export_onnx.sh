#!/usr/bin/env bash
# 在 Mac 上把 RF-DETR 權重匯出成 ONNX（給 Jetson 轉 TensorRT）並驗證。產生的檔案、比對的方法同 ml/rfdetr/export_onnx.sh：
#   deploy/mac/export_onnx.sh [輸入邊長，預設 704]
# 那支要 orca-perception 映像（arm64 要下載約 3 GB 的 CUDA 套件）；這裡用 py.sh 的 PyTorch，不需要 Docker。
#
# - 三個檔先放暫存資料夾，驗證通過才換掉 ml/rfdetr/weights/ 裡的：中途失敗時，update.sh 不會把新舊混在一起的檔案帶上船。
# - 換了權重才跑：Mac 和 Ubuntu 匯出的 ONNX 內容一樣、位元組不同，Jetson 的 up.sh 會當成換了模型，重轉引擎（幾分鐘）。
set -euo pipefail
export SIZE=${1:-704}
cd "$(dirname "$0")/../.."
ROOT=$PWD
WEIGHTS=$ROOT/ml/rfdetr/weights

if [[ ! -f $WEIGHTS/checkpoint_best_total.pth ]]; then
  ml/rfdetr/fetch_weights.sh
fi
mkdir -p deploy/mac/.native
WORK=$(mktemp -d "$ROOT/deploy/mac/.native/export.XXXXXX")
trap 'rm -rf "$WORK"' EXIT
mkdir "$WORK/model"
ln -s "$WEIGHTS/checkpoint_best_total.pth" "$WORK/model/"
ln -s "$ROOT/docs/sim/reference" "$WORK/images"

# 匯出的程式直接拿 ml/rfdetr/export_onnx.sh 裡的（python3 - << EOF 到 EOF），容器裡的 /model 換成暫存資料夾的 model
sed -n '/^python3 - << EOF/,/^EOF$/p' ml/rfdetr/export_onnx.sh | sed -e '1d;$d' -e 's#"/model#"model#g' > "$WORK/export.py"
if [[ ! -s $WORK/export.py ]]; then
  echo '在 ml/rfdetr/export_onnx.sh 裡找不到匯出的程式：它的寫法改過，這支要跟著改' >&2; exit 1
fi

# rfdetr 在 Mac 上預設用 GPU。這裡都用 CPU：比對的另一邊（ONNX Runtime）也是 CPU，而且不跟模擬搶 GPU
on_cpu() {
  "$ROOT/deploy/mac/py.sh" -W ignore -c '
import functools, runpy, sys
import rfdetr
rfdetr.RFDETRLarge = functools.partial(rfdetr.RFDETRLarge, device="cpu")
sys.argv = sys.argv[1:]
runpy.run_path(sys.argv[0], run_name="__main__")' "$@"
}
CHECK=$ROOT/ml/rfdetr/check_export.py
export ORCA_PERCEPTION=$ROOT/src/orca_perception
cd "$WORK"
on_cpu export.py
on_cpu "$CHECK" reference images --size "$SIZE" --out reference.json --weights model/checkpoint_best_total.pth
# Jetson 的容器把 docs/sim/reference 掛在 /images，up.sh 照這裡記的路徑找影像
sed 's#"path": "images/#"path": "/images/#' reference.json > model/check_reference.json
on_cpu "$CHECK" onnx model/rfdetr-large.onnx --ref model/check_reference.json --images images

mv model/rfdetr-large.onnx model/rfdetr-large.json model/check_reference.json "$WEIGHTS/"
ls -la "$WEIGHTS/"
