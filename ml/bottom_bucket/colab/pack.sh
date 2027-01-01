#!/bin/bash
# pack.sh：把 get_data.py 準備好的圖、訓練程式、v2 起點打包成 pack.tar，給 run.sh 傳到 Colab。任何一步失敗就停
set -eo pipefail; cd "$(dirname "$0")"; N=stage_$(date +%m%d_%H%M%S); mkdir "$N"
cp -R ../data/coco "$N/data"; cp -R ../data/coco_mini "$N/data_mini"; cp ../train/*.py runner.py ../data/v2small.pth "$N/"
COPYFILE_DISABLE=1 tar --no-xattrs -cf pack.part -C "$N" .; mv pack.part pack.tar; ls -la pack.tar
