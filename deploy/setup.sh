#!/usr/bin/env bash
# 新電腦第一次用：檢查這台缺什麼，告訴你怎麼裝。可以重複跑，全部打勾就好了。
#
#   ./setup.sh
#
# 不會自己動系統設定。會先問、你同意才做的只有：Mac 上安裝模擬（約 6 GB，都裝在 deploy/mac 裡）、
# 在船上的 Jetson 上做一次性設定（deploy/jetson/install.sh，要 sudo）。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/target.sh"
which_target "$@"
if (( $# )); then usage_error "不用給參數：$1"; fi
source "$DEPLOY/lib/remote.sh"          # 檢查連不連得到船
MISSING=0

# check <項目> <沒有的話怎麼辦> <條件（指令）...>
check() {
  local what=$1 how=$2
  shift 2
  if "$@" > /dev/null 2>&1; then echo "  ✓ $what"; return 0; fi
  echo "  ✗ $what"
  sed 's/^/      /' <<< "$how"
  MISSING=$((MISSING + 1))
  return 1
}
has() { command -v "$1"; }

if [[ $MACHINE == jetson ]]; then
  echo '這台是船上的 Jetson。一次性設定會裝 Docker、改功耗模式、開機固定時脈，要 sudo 密碼。做過的步驟會略過。'
  read -r -p '  按 Enter 開始（Ctrl-C 取消）' || die '取消'
  exec "$DEPLOY/jetson/install.sh"
fi

mac_native() { [[ -x $DEPLOY/mac/.native/bin/ardusub && -x $DEPLOY/mac/.pixi/envs/gz/bin/gz ]]; }
nvidia() { docker info --format '{{json .Runtimes}}' | grep '"nvidia"' || has nvidia-container-runtime-hook; }

if [[ $MACHINE == mac ]]; then
  echo '這台：Mac'
  echo
  echo '跑模擬、開遙控視窗要的'
  TOOLS=1
  check '編譯器（Command Line Tools）' '跑 xcode-select --install' \
    test -x /Library/Developer/CommandLineTools/usr/bin/clang++ || TOOLS=0
  check 'OrbStack（Docker）' '到 https://orbstack.dev/download 下載，裝好後打開一次' test -d /Applications/OrbStack.app || true
  if (( TOOLS )) && ! mac_native && [[ -t 0 ]]; then
    echo '  ✗ 模擬（Gazebo、ArduSub、偵測）'
    read -r -p '      要現在安裝嗎？約 6 GB、幾分鐘。輸入 y 再按 Enter：' answer || answer=''
    if [[ $answer == y || $answer == Y ]]; then "$DEPLOY/mac/install.sh"; fi
  fi
  check '模擬（Gazebo、ArduSub、偵測）' '再跑一次 ./setup.sh，問要不要安裝時輸入 y（約 6 GB）' mac_native || true
else
  echo '這台：Ubuntu 筆電'
  echo
  echo '跑模擬、舊機體要的'
  if check 'Docker' '照 https://docs.docker.com/engine/install/ubuntu/ 安裝' has docker; then
    check '不用 sudo 就能跑 docker' $'跑 sudo usermod -aG docker $USER，再登出重新登入。\n已經做過的話，看 Docker 有沒有開：sudo systemctl start docker' \
      docker_ok || true
    check 'docker compose' '跑 sudo apt install docker-compose-plugin' docker compose version || true
    check 'NVIDIA Container Toolkit' \
      '照 https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html 安裝' nvidia || true
  fi
  check 'xhost（開視窗）' '跑 sudo apt install x11-xserver-utils' has xhost || true
fi

echo
echo '操作真船（Jetson）要的'
check 'rsync（更新程式、拉紀錄）' '跑 sudo apt install rsync' has rsync || true
if check "ssh 認得 $BOAT" "在 ~/.ssh/config 加上這三行，IP 和帳號問管 Jetson 的人：
  Host $BOAT
    HostName <Jetson 的 IP>
    User <Jetson 上的帳號>" boat_configured; then
  check "連得到 ${BOAT}，不用打密碼" "船要開機、接上網路線。第一次用這台電腦的話，放上金鑰（沒有金鑰先跑 ssh-keygen -t ed25519，一路按 Enter）：
  ssh-copy-id $BOAT" "${BOAT_SSH[@]}" -o BatchMode=yes "$BOAT" true || true
fi

echo
if (( MISSING )); then
  echo "還有 $MISSING 項打 ✗ 的，照著做完再跑一次 ./setup.sh。只用其中一種（模擬或真船）的話，只看那一段就好。"
  exit 1
fi
echo '都好了。試試看：./up.sh sim'
