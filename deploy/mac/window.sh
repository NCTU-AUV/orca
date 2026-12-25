# 遙控視窗（host/teleop_window.m）：編譯、打開。用 source 載入，給 teleop.sh（模擬）、jetson_teleop.sh（實機）用。
# 不需要 OrbStack、pixi，macOS 內建的 bash 3.2 也能跑。

# open_window：打開視窗，WINDOW_PORT 是它在 127.0.0.1 聽的埠。第一次跑、程式改過之後先編譯。
# 這個腳本結束時視窗一定關掉：視窗沒了連線就斷，keyboard.py 會收尾、上鎖
open_window() {
  local mac app bin src font log
  mac=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
  src=$mac/host/teleop_window
  font=$mac/host/OCRA.ttf
  app="$mac/.native/teleop/Orca Teleop.app/Contents"
  bin="$app/MacOS/Orca Teleop"
  log=$mac/.native/teleop.log
  if [[ ! $bin -nt $src.m || ! $bin -nt $src.plist || ! $bin -nt $font ]]; then
    mkdir -p "$app/MacOS" "$app/Resources"
    cp "$src.plist" "$app/Info.plist"
    cp "$font" "$app/Resources/"
    # 裝了 Xcode.app 但還沒同意授權時，系統的 git、clang 會罷工；有 Command Line Tools 就用它的
    if [[ -z ${DEVELOPER_DIR:-} && -x /Library/Developer/CommandLineTools/usr/bin/clang ]]; then
      export DEVELOPER_DIR=/Library/Developer/CommandLineTools
    fi
    /usr/bin/clang -fobjc-arc -O2 -Wall -Wextra -Wno-unused-parameter -framework AppKit -o "$bin.new" "$src.m"
    mv "$bin.new" "$bin"
  fi
  exec 3< <(exec "$bin" 2> "$log" < /dev/null)
  if ! read -r -u 3 WINDOW_PORT WINDOW_PID; then
    echo '視窗開不起來：' >&2; tail -5 "$log" >&2
    return 1
  fi
  trap 'kill "$WINDOW_PID" 2> /dev/null || true' EXIT
}
