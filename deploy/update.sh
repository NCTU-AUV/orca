#!/usr/bin/env bash
# 把這台電腦上的程式更新到船上（Jetson），包含還沒 commit 的修改。在筆電上跑：
#
#   ./update.sh
#
# 船上的程式會變成跟這台一模一樣，所以先列出船上哪些檔案會被蓋掉、刪掉，問過才做。紀錄（logs/）不會動。
# 偵測模型（ml/rfdetr/weights/）不會跟著換：兩邊不一樣時會列出各是哪一版，輸入 m 才換成這台的。
# 下次開始操控或跑任務時，需要重 build 的話船會自己 build（要幾分鐘，Dockerfile 改過的話更久、要上網）。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
start "$@"
no_args
env_update
