#!/usr/bin/env bash
# 在筆電上跑：把整個 repo（含 .git）同步到 RPi 的 ~/workspace/orca，並把 RPi 的時鐘對成筆電的時間。
#
#   deploy/rpi/sync.sh            # 同步＋對時
#   deploy/rpi/sync.sh --time     # 只對時（RPi 重開機後、開場次前）
#
# - 筆電是開發機、RPi 只跑：RPi 上的程式一律從這裡同步過去，不要直接在 RPi 上改
#  （--delete 會把 RPi 上多出來的檔案刪掉）。連同 .git 一起同步，場次紀錄的程式版本（info/git.txt）才對得上。
# - 不同步、也不會刪的：各跑法的 logs/（場次紀錄）、模型權重（RPi 不跑偵測）、筆電的模擬與編輯器暫存。
# - 對時：RPi 沒有 RTC 電池，沒網路時開機後的時間是錯的。經 sudo 呼叫 setup.sh 裝的 /usr/local/sbin/orca-set-time
#   （免密碼），誤差是 ssh 的單程延遲（網路線直連，遠小於 1 秒）。對完記下 RPi 的開機 ID，up.sh 靠它判斷這次開機對過時。
#   RPi 連得上網、NTP 已經對上時不動。
set -euo pipefail
cd "$(dirname "$0")/../.."
HOST=${RPI_HOST:-rpi}
DEST=workspace/orca

settime() {
  if [[ $(ssh -o BatchMode=yes "$HOST" timedatectl show -p NTPSynchronized --value) == yes ]]; then
    echo "$HOST 的 NTP 已對上，不對時"
    return 0
  fi
  if ssh -o BatchMode=yes "$HOST" \
      "sudo -n /usr/local/sbin/orca-set-time $(date +%s) > /dev/null && cat /proc/sys/kernel/random/boot_id > ~/.orca-clock-set"; then
    echo "$HOST 的時鐘已對成筆電的時間（$(ssh -o BatchMode=yes "$HOST" date '+%F %T')）"
  else
    echo "$HOST 對時失敗：setup.sh 跑過了嗎（ssh -t $HOST $DEST/deploy/rpi/setup.sh）？" >&2
    return 1
  fi
}

case ${1:-} in
  --time) settime; exit ;;
  '') ;;
  *) echo "用法：$0 [--time]" >&2; exit 2 ;;
esac

rsync -a --delete --info=stats1 \
  --exclude '/deploy/*/logs/' \
  --exclude '/ml/*/weights/' \
  --exclude '__pycache__/' --exclude '*.pyc' --exclude '.pytest_cache/' \
  --exclude '/.vscode/' \
  --exclude '/sim/worlds/generated/' \
  ./ "$HOST:$DEST/"
echo "已同步到 $HOST:~/$DEST（$(git rev-parse --short HEAD)$(git diff --quiet HEAD || echo '+未提交的修改')）"
settime || true
