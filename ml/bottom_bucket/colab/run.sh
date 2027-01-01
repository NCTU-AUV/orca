#!/bin/bash
# run.sh <等機器的分鐘數> '<RUNS>' [最多幾小時，預設 9] ：排機器 → 上傳 → 訓練 → 拿回結果 → 關機器（不管成功失敗都會關，開著就一直扣點）
# 有任何一個模型沒拿到就回傳 1。GPU 可以用環境變數 GPUS 改
export PATH=$HOME/.local/bin:$PATH; cd "$(dirname "$0")"; s=bucket; C=${C:-$PWD}; W=${W:-30}
say(){ echo "$(date +%H:%M:%S) $*"; }
names=$(python3 -I -c "import ast,sys; print(*[r[0] for r in ast.literal_eval(sys.argv[1])])" "$2") && [ -n "$names" ] || { say "RUNS 寫錯了"; exit 1; }
colab sessions 2>&1 | grep -q "^\[$s\]" && { say "已經有一台叫 $s 的機器，先確認它在做什麼"; exit 1; }
PACK=$(shasum -a 256 pack.tar | cut -d' ' -f1); [ ${#PACK} = 64 ] || exit 1; B=/content/b_${PACK:0:8}
listed() { o=$(perl -e 'alarm 40; exec @ARGV' colab sessions 2>&1); echo "$o" | grep -qE '^\[[^ ]+\] [^ ]+ \||No active sessions' || return 2; echo "$o" | grep -q "^\[$s\]"; }      # 0 還開著、1 確定沒有、2 問不到（斷網，不能當成關了）
stop() {
  for i in $(seq 1 ${STOPS:-120}); do perl -e 'alarm 60; exec @ARGV' colab stop -s $s 2>&1 | tail -1; listed; [ $? = 1 ] && { say "$s 確定關了"; colab usage 2>&1 | head -4; return; }; say "還沒確定關掉，再試"; sleep $W; done
  say "!!! $s 關不掉，會一直扣點"
}
trap stop EXIT; trap '' HUP; trap 'exit 1' INT TERM
fetch() { for i in 1 2 3 4 5 6 7 8; do rm -f "$2.part"; colab download -s $s "$1" "$2.part" > /dev/null 2>&1; [ -s "$2.part" ] && { mv "$2.part" "$2"; return 0; }; [ -n "$3" ] && [ $i -ge $3 ] && break; sleep $W; done; say "拿不到 $1"; return 1; }
$C/get.sh $s $1 ${GPUS:-L4 A100 T4} || exit 1
up() { for i in 1 2 3 4 5 6 7 8; do o=$(colab upload -s $s "$1" "$2" 2>&1); echo "$o" | grep -q Uploaded && return 0; say "$1 第 $i 次沒傳成：$(echo "$o" | tail -1 | cut -c1-200)"; sleep $W; done; return 1; }
rm -rf parts; mkdir parts; split -b 50m pack.tar parts/$PACK.       # 工具把整個檔塞進一個請求，超過約 150 MB 就傳不上去
say "上傳 $(ls parts | wc -l | tr -d ' ') 塊"; for f in parts/*; do up $f /content/$(basename $f) || { say "上傳失敗"; exit 1; }; done
for f in vm poll; do printf "PACK='%s'\nRUNS=%s\n" $PACK "$2" | cat - $f.py > ${f}_run.py; done
say 準備; for i in 1 2 3; do o=$(colab exec -s $s --timeout 0 -f vm_run.py 2>&1); echo "$o"; echo "$o" | grep -q "^STARTED" && break; echo "$o" | grep -q "AssertionError" && exit 1; sleep $W; done
echo "$o" | grep -q "^STARTED" || { say 沒有開始訓練; exit 1; }
miss=0; got=" "
take() {
  n=$1; got="$got$n "; for x in $n $n.log; do [ -e out/$x ] && mv out/$x out/$x.old_$(date +%m%d_%H%M%S); done; mkdir -p out/$n
  fetch $B/out/$n.log out/$n.log 3; fetch $B/out/$n/run_config.json out/$n/run_config.json 3; fetch $B/out/$n/metrics.csv out/$n/metrics.csv 3
  if fetch $B/out/$n/checkpoint_best_total.pth out/$n/checkpoint_best_total.pth; then say "$n 收到了 $(du -h out/$n/checkpoint_best_total.pth | cut -f1)"; else fetch $B/out/$n/checkpoint_best_ema.pth out/$n/checkpoint_best_ema.pth; miss=1; say "!!! $n 沒有拿到完整的模型"; fi
  fetch $B/out/$n/last_ema.pth out/$n/last_ema.pth 3; echo $PACK > out/$n/pack.sha256
}
say 訓練; end=$((SECONDS + ${3:-9} * 3600)); bad=0
while [ $SECONDS -lt $end ]; do
  o=$(perl -e "alarm 480; exec @ARGV" caffeinate -i colab exec -s $s --timeout 0 -f poll_run.py 2>&1); say "$o"
  for n in $names; do case "$got" in *" $n "*) ;; *) echo "$o" | grep -qE "(^| )$n exit" && take $n;; esac; done
  case "$(echo "$o" | grep -o '^STATE [a-z]*\|STATE [a-z]*$' | tail -1)" in
    'STATE done') break;; 'STATE dead') say "訓練程式不見了"; break;; 'STATE running') bad=0;;
    *) bad=$((bad + 1)); say "連不上（第 $bad 次），訓練應該還在跑"; [ $bad -ge ${BAD:-240} ] && break; sleep $W;; esac
done
for n in $names; do case "$got" in *" $n "*) ;; *) take $n;; esac; done
say "$([ $miss = 0 ] && echo 完成 || echo 有模型沒拿到)"; ls -la $(for n in $names; do echo out/$n; done); exit $miss
