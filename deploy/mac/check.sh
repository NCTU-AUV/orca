#!/usr/bin/env bash
# push 之前跑：在 ros:humble 容器裡執行 GitHub CI 的每一步，內容直接讀 .github/workflows/build.yml，CI 改了這裡跟著變。
# 再加上 CI 沒有的 Mac 部分：遙控視窗、macOS 上的程式、會直接在 Mac 上跑的 deploy/ 腳本。
#   ./check.sh
# 只要有 OrbStack 就能跑，沒裝過模擬的 git worktree 也可以（這時跳過 macOS 上的程式）。
# 測的是目前的工作目錄（含還沒 commit 的修改，不含 .gitignore 的檔案）。每一步各用一個容器同時跑。
# 跟 CI 的差別：這裡是 arm64（跟 Jetson 一樣），GitHub 是 x86。CI 不跑模擬，這裡也不跑；模擬用 deploy/mission.sh sim。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../lib/target.sh"
which_target sim
load_env
need_docker
cd "$ROOT"
caffeinate -i -w $$ &         # 用電池時不要跑到一半睡著
OUT=$MAC_DIR/.native/check
rm -rf "$OUT"; mkdir -p "$OUT"

git ls-files -coz --exclude-standard | while IFS= read -r -d '' f; do [[ -e $f || -L $f ]] && printf '%s\0' "$f"; done \
  | tar --null -T - --no-xattrs --no-mac-metadata -cf "$OUT/src.tar"
NEW=$(git ls-files -o --exclude-standard)
if [[ -n $NEW ]]; then
  printf '還沒 git add 的檔案（CI 看不到，記得加）：\n'; sed 's/^/  /' <<< "$NEW"
fi

# 容器裡：展開原始碼，列出或執行 workflow 裡第 N 個 run 步驟
cat > "$OUT/step.py" <<'PY'
import os, subprocess, sys, yaml
steps = [s for job in yaml.safe_load(open('/w/.github/workflows/build.yml'))['jobs'].values()
         for s in job['steps'] if 'run' in s]
if sys.argv[1] == 'list':
    print('\n'.join(s.get('name', s['run'].splitlines()[0]) for s in steps))
else:
    s = steps[int(sys.argv[1])]
    shell = ['bash', '-eo', 'pipefail'] if s.get('shell') == 'bash' else ['sh', '-e']     # 同 GitHub Actions
    sys.exit(subprocess.run([*shell, '-c', s['run']], cwd='/w').returncode)
PY
box() { docker run --rm -v "$OUT:/in:ro" ros:humble bash -c "mkdir /w && tar -xf /in/src.tar -C /w && cd /w && $1"; }
step() { box "exec python3 /in/step.py $1"; }

mac_window() { box 'apt-get update && apt-get install -y python3-pygame && .github/ros-tests.sh deploy/mac/tests'; }
mac_native() { "$MAC_ENV/bin/python3" deploy/mac/tests/check_native.py; }
mac_scripts() { env PATH=/usr/bin:/bin:/usr/sbin:/sbin /bin/bash deploy/tests/test_scripts.sh laptop; }

NAMES=() PIDS=() FAILED=0
start() { NAMES+=("$1"); "${@:2}" > "$OUT/$((${#NAMES[@]} - 1)).log" 2>&1 & PIDS+=($!); }
STEPS=$(step list)
i=0
while IFS= read -r name; do start "$name" step $((i++)); done <<< "$STEPS"
start 'Mac：遙控視窗' mac_window
start 'Mac：deploy/ 裡在筆電上跑的腳本' mac_scripts
if [[ -x $MAC_ENV/bin/gz ]]; then start 'Mac：macOS 上的程式' mac_native; fi
for i in "${!NAMES[@]}"; do
  if wait "${PIDS[$i]}"; then
    echo "通過  ${NAMES[$i]}"
  else
    FAILED=1
    echo "失敗  ${NAMES[$i]}（完整輸出：deploy/mac/.native/check/$i.log）"; tail -25 "$OUT/$i.log" | sed 's/^/      /'
  fi
done
if [[ ! -x $MAC_ENV/bin/gz ]]; then echo '跳過  Mac：macOS 上的程式（這份沒裝過模擬）'; fi
exit "$FAILED"
