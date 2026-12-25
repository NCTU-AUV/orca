# 隨機佈局：用 source 載入（run.sh、mission.sh、referee_check.sh、detect_sweep.sh 都用它）。
#
#   random_layout <世界檔>    SEED 沒設：原樣印出 <世界檔>（固定佈局）
#                             SEED=<數字> 或 SEED=random：用 tools/sim/layout.py 照 SAUVC 2027 規則抽一個佈局，
#                             產生 sim/worlds/generated/<世界>_seed<N>.sdf，印出它（相對 sim/worlds 的路徑）
#
# 用法：WORLD=$(random_layout "$WORLD")（失敗時 set -e 會讓腳本停下來）。
# 目前只有決賽主場地（sauvc_final.sdf）有隨機佈局，其他世界設了 SEED 會報錯。
# 佈局的說明印在標準錯誤；真值在旁邊的 .layout.json，裁判會把它寫進 logs/referee/ 的紀錄。
random_layout() {
  if [[ -z ${SEED:-} ]]; then
    echo "$1"
    return 0
  fi
  python3 "$(dirname "${BASH_SOURCE[0]}")/../../tools/sim/layout.py" "$1" --seed "$SEED"
}

# 出發位置：用 source 載入後
#   start_point <世界檔>      START 沒設：原樣印出 <世界檔>
#                             START=drop：用 tools/sim/start_at.py 改成從投完球的位置（藍 drum 正上方）出發，
#                             產生 sim/worlds/generated/<世界>_drop.sdf，印出它。要在 random_layout 之後呼叫
# 用法：WORLD=$(start_point "$WORLD")
start_point() {
  if [[ -z ${START:-} ]]; then
    echo "$1"
    return 0
  fi
  python3 "$(dirname "${BASH_SOURCE[0]}")/../../tools/sim/start_at.py" "$1" --at "$START"
}

# 直接在 Mac 上跑的話：沒有 NVIDIA、X11，而且會把 deploy/mac 起的模擬換掉。deploy/mac 的腳本會先設 ORCA_HOST_IP
if [[ $(uname -s) == Darwin && -z ${ORCA_HOST_IP:-} ]]; then
  echo 'Mac 上改用 deploy/mac/ 底下的同名腳本（run.sh、mission.sh、referee_check.sh、detect_sweep.sh），見 deploy/mac/README.md' >&2
  exit 1
fi
