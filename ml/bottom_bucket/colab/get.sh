#!/bin/bash
# get.sh <session> <minutes> <gpu> ... : asks for the GPUs in turn, about every 2 minutes, until one comes (only one GPU machine per account is possible)
export PATH=$HOME/.local/bin:$PATH COLAB_CLI_ASSIGN_RETRIES=0; s=$1; end=$((SECONDS+$2*60)); shift 2; lim(){ perl -e 'alarm shift; exec @ARGV' "$@"; }
while [ $SECONDS -lt $end ]; do
  for g in "$@"; do
    o=$(lim 100 colab new -s $s --gpu $g 2>&1); a=$(echo "$o" | grep -oE "HTTP [0-9]+|READY|rejected|refused|timed out" | head -1); echo "$(date +%H:%M:%S) $g ${a:-$(echo "$o" | tail -1 | cut -c1-120)}"
    l=$(lim 25 colab sessions 2>&1); if echo "$l" | grep -q "^\[$s\]"; then echo "GOT $l"; lim 25 colab usage 2>&1 | head -3; exit 0; fi
  done; sleep 45
done; echo "NO MACHINE"; exit 1
