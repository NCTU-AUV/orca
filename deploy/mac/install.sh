#!/usr/bin/env bash
# 在 Mac 上安裝模擬的 macOS 原生部分（第一次用時 deploy/setup.sh 會問要不要跑，約 6 GB）。
# 之後 pixi.toml、plugins/、ArduPilot 版本改過，起模擬時會自動再跑一次
#（--if-changed）；sim/plugins 改過則由 host/supervisor.py 重編。
#   1. pixi（版本鎖定，裝在 .native/bin，不動系統與 shell 設定）
#   2. 原生環境：Gazebo Harmonic（.pixi/envs/gz）、PyTorch 與 RF-DETR（.pixi/envs/infer）、分析工具（.pixi/envs/tools）
#   3. ArduSub SITL：版本讀 docker/sim.Dockerfile，跟 Linux 模擬、實機一致
#   4. gz 外掛：ArduPilotPlugin、OrcaThrustCurve（sim/plugins/thrust_curve）；修正 Gazebo 在 macOS 上問題的小程式
#   5. RF-DETR 權重（ml/rfdetr/fetch_weights.sh）
# 重跑只做有變的部分。Docker 映像不在這裡 build，開模擬時會做。
# 要跟 macOS 內建的 bash 3.2 相容：這時還沒有新的 bash。
set -euo pipefail
cd "$(dirname "$0")"
MAC=$PWD
ROOT=$(cd ../.. && pwd)
NATIVE=$MAC/.native
JOBS=${JOBS:-8}
PIXI_VERSION=v0.87.0
PIXI_SHA256=7883851c1e442d13745b3a1c83c18a760869e55519e6e85177c359faf48d29f1

if [[ $(uname -s) != Darwin || $(uname -m) != arm64 ]]; then
  echo '這支只給 Apple 晶片的 Mac 用' >&2; exit 1
fi
# 編譯器用 Command Line Tools。裝了 Xcode.app 但還沒同意授權時，系統的 git、clang 會全部罷工，指定它就不受影響
if [[ ! -x /Library/Developer/CommandLineTools/usr/bin/clang++ ]]; then
  echo '缺編譯器：先跑 xcode-select --install' >&2; exit 1
fi
export DEVELOPER_DIR=/Library/Developer/CommandLineTools

# 內容跟上次一樣就跳過：fresh <名稱> <內容>；做完用 done_with 記下來
fresh() { [[ -f $NATIVE/stamp/$1 && $(cat "$NATIVE/stamp/$1") == "$2" ]]; }
done_with() { printf '%s' "$2" > "$NATIVE/stamp/$1"; }
dockerfile_arg() { sed -n "s/^ARG $1=//p" "$ROOT/docker/sim.Dockerfile"; }
inputs() {      # 裝出來的東西由這些決定：inputs [pixi.lock]
  { cat install.sh pixi.toml "$@" plugins/*; dockerfile_arg ARDUPILOT_TAG; dockerfile_arg ARDUPILOT_GAZEBO_REF; } \
    | shasum -a 256 | cut -c1-16
}
if [[ ${1:-} == --if-changed ]]; then
  if fresh inputs "$(inputs pixi.lock)"; then exit 0; fi
  echo 'macOS 原生部分的設定改過了，更新'
fi

mkdir -p "$NATIVE/bin" "$NATIVE/src" "$NATIVE/build" "$NATIVE/stamp"
echo '*' > "$NATIVE/.gitignore"       # 切到沒有 deploy/mac 的舊分支時，git add、git clean 也不要碰它
done_with inputs unfinished           # 中途失敗的話，換回原本的分支也要重做
BEFORE=$(inputs)

echo '== 1/5 pixi'
if ! fresh pixi "$PIXI_VERSION"; then
  curl -fL --progress-bar -o "$NATIVE/pixi.tar.gz" \
    "https://github.com/prefix-dev/pixi/releases/download/$PIXI_VERSION/pixi-aarch64-apple-darwin.tar.gz"
  echo "$PIXI_SHA256  $NATIVE/pixi.tar.gz" | shasum -a 256 -c - > /dev/null
  tar -xzf "$NATIVE/pixi.tar.gz" -C "$NATIVE/bin" pixi
  rm "$NATIVE/pixi.tar.gz"
  done_with pixi "$PIXI_VERSION"
fi

echo '== 2/5 原生環境（Gazebo、PyTorch、分析工具）'
"$NATIVE/bin/pixi" install --all --manifest-path "$MAC/pixi.toml"
ENV=$MAC/.pixi/envs/gz
export PATH="$ENV/bin:$PATH"

echo '== 3/5 ArduSub'
TAG=$(dockerfile_arg ARDUPILOT_TAG)
if ! fresh ardusub "$TAG" || [[ ! -x $NATIVE/bin/ardusub ]]; then
  SRC=$NATIVE/src/ardupilot-$TAG
  if [[ ! -f $SRC/.complete ]]; then
    rm -rf "$SRC"
    git -c advice.detachedHead=false clone -q --depth 1 --branch "$TAG" https://github.com/ArduPilot/ardupilot "$SRC"
    git -C "$SRC" submodule update -q --init --recursive --depth 1 --jobs 8
    touch "$SRC/.complete"
  fi
  # -no_fixup_chains：AP_FWVersion 是 packed 結構，裡面的指標沒有對齊，新的 Apple 連結器預設不接受；
  # ArduPilot 原本用 -ld_classic 繞過，Xcode 新版已經拿掉那個連結器
  (cd "$SRC" && export LDFLAGS=-Wl,-no_fixup_chains \
    && python ./waf configure --board sitl > "$NATIVE/ardusub.log" 2>&1 \
    && python ./waf sub -j"$JOBS" >> "$NATIVE/ardusub.log" 2>&1) \
    || { tail -20 "$NATIVE/ardusub.log" >&2; echo "ArduSub 編譯失敗，完整紀錄：$NATIVE/ardusub.log" >&2; exit 1; }
  cp "$SRC/build/sitl/bin/ardusub" "$NATIVE/bin/ardusub.new"
  mv "$NATIVE/bin/ardusub.new" "$NATIVE/bin/ardusub"        # 直接蓋掉的話，正在跑的那個會當掉
  done_with ardusub "$TAG"
fi

echo '== 4/5 gz 外掛'
REF=$(dockerfile_arg ARDUPILOT_GAZEBO_REF)
AG=$NATIVE/src/ardupilot_gazebo
if ! fresh ardupilot_gazebo "$REF" || [[ ! -d $AG ]]; then
  rm -rf "$AG"
  git -c advice.detachedHead=false clone -q --depth 1 --branch "$REF" https://github.com/ArduPilot/ardupilot_gazebo "$AG"
  done_with ardupilot_gazebo "$REF"
fi
build_plugin() {   # <名稱> <原始碼目錄> [cmake 參數...]
  local name=$1 src=$2; shift 2
  { cmake -S "$src" -B "$NATIVE/build/$name" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DCMAKE_CXX_COMPILER=/usr/bin/clang++ -DCMAKE_PREFIX_PATH="$ENV" \
      -DCMAKE_INSTALL_RPATH="$ENV/lib" -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON "$@" \
    && cmake --build "$NATIVE/build/$name" -j "$JOBS"; } > "$NATIVE/$name.log" 2>&1 \
    || { tail -20 "$NATIVE/$name.log" >&2; echo "$name 編譯失敗，完整紀錄：$NATIVE/$name.log" >&2; exit 1; }
}
build_plugin ardupilot_plugin "$MAC/plugins" -DARDUPILOT_GAZEBO="$AG"
build_plugin thrust_curve "$ROOT/sim/plugins/thrust_curve"
clang -dynamiclib -fobjc-arc -O2 -framework AppKit -o "$NATIVE/build/libhide_ogre_window.dylib" "$MAC/plugins/hide_ogre_window.m"
clang -dynamiclib -O2 -o "$NATIVE/build/libinet_ntoa.dylib" "$MAC/plugins/inet_ntoa.c"

echo '== 5/5 RF-DETR 權重'
# 自動更新時不動現有的權重：可能是故意放別的來試（不一樣的話開模擬時會提醒）
if [[ ${1:-} != --if-changed || ! -f $ROOT/ml/rfdetr/weights/checkpoint_best_total.pth ]]; then
  "$ROOT/ml/rfdetr/fetch_weights.sh"
fi
# 安裝到一半時來源又變了（git pull）就不記，下次再做一遍。pixi.lock 例外：pixi install 自己會更新它
if [[ $(inputs) == "$BEFORE" ]]; then done_with inputs "$(inputs pixi.lock)"; fi

echo
echo "完成。ArduSub ${TAG}、ardupilot_gazebo $(git -C "$AG" rev-parse --short HEAD)（${REF}）"
