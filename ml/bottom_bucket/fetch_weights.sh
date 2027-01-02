#!/usr/bin/env bash
# 下載底部相機的桶子模型 v2_6k 到 ml/bottom_bucket/weights/，並檢查 sha256。bucket_detector 容器把這個目錄掛成 /model。
#   bucket_v2_6k.pth    權重（筆電、模擬直接用）
#   bucket_v2_6k.json   偵測節點讀的說明：哪一種模型、類別、輸入大小、框不切到畫面內（圓心可以在畫面外）
# Jetson 用的 ONNX 由 export_onnx.sh 從它匯出。
set -euo pipefail
cd "$(dirname "$0")"
URL=https://github.com/NCTU-AUV/orca/releases/download/bottom-bucket-data/v2_6k_checkpoint_best_total.pth
SHA256=0f5820f94a8ce905e32e59e9bd2601a2f80e27f2aa55f258e36491e5221520d2
OUT=weights/bucket_v2_6k.pth

mkdir -p weights
cat > "${OUT%.pth}.json" << JSON
{"model": "small", "class_names": ["blue_drum", "red_drum", "ball"], "resolution": 512, "clip": false,
 "source": "v2_6k_checkpoint_best_total.pth", "rfdetr": "1.12.0", "weights_sha256": "$SHA256"}
JSON
if [ -f "$OUT" ] && echo "$SHA256  $OUT" | sha256sum -c --quiet - 2>/dev/null; then
  echo "already up to date: $OUT"; exit 0
fi
curl -fL --progress-bar -o "$OUT.part" "$URL"
echo "$SHA256  $OUT.part" | sha256sum -c --quiet -
mv "$OUT.part" "$OUT"
echo "ok: $OUT"
