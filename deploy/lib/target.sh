# deploy/ 的每支指令（up.sh、teleop.sh、mission.sh…）都用 source 載入這支：判斷這台是哪種電腦、要操作誰，載入那個環境。
#
#   ./teleop.sh          真船：新機體（Jetson）。沒寫就是它；寫 real 也一樣
#   ./teleop.sh sim      模擬
#   ./teleop.sh old      真船：舊機體（筆電＋RPi），只能在 Ubuntu 筆電上
#
# 環境（load_env 選一個）：
#   jetson/env.sh        真船，就在船上的 Jetson 裡跑
#   lib/remote.sh        真船，從筆電操作：連到船上跑同一支指令
#   laptop/env.sh        舊機體，在 Ubuntu 筆電上
#   sim/env.sh           模擬，在 Ubuntu 上
#   mac/env.sh           模擬，在 Mac 上：載入 sim/env.sh，再換掉不一樣的部分
#
# 每個環境都提供同一組動作，指令檢查完參數就呼叫它。要改某個環境的行為，改它的 env.sh，不要在指令裡判斷是哪台：
#   env_up  env_teleop  env_mission  env_stop  env_down  env_view  env_logs  env_status  env_update
#   只有真船：env_mark  env_slice  env_fc_logs  env_pool_test　　只有 Jetson：env_qgc  env_autostart
# 動作要直接呼叫，不要接在 if、||、&& 後面：bash 在那些地方會忽略 set -e，中間失敗了照樣往下跑。
#
# 要能在 macOS 內建的 bash 3.2 上跑：空陣列要寫成 ${a[@]+"${a[@]}"}；變數後面接全形標點時要有大括號。
DEPLOY=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ROOT=$(dirname "$DEPLOY")
SIM_PROJECT=orca-sitl                 # compose 的專案名稱：模擬
REAL_PROJECT=orca                     # 真船（deploy/jetson、deploy/laptop 都是這個）
SELF=$(cd "$(dirname "$0")" && pwd)/${0##*/}      # 跑的是哪一支。之後會換目前目錄，先記下來
source "$DEPLOY/lib/containers.sh"

die() { echo "$*" >&2; exit 1; }
usage_error() { echo "$*" >&2; echo "用法：$0 --help" >&2; exit 2; }
# 檔頭的註解就是說明
usage() { awk 'NR == 1 { next } /^#/ { sub(/^# ?/, ""); print; next } { exit }' "$SELF"; }

# ---------- 偵測模型的版本 ----------

# wanted_model：repo 指定的權重（ml/rfdetr/fetch_weights.sh）的 sha256。沒有那支就是空的
wanted_model() { sed -n 's/^SHA256=//p' "$ROOT/ml/rfdetr/fetch_weights.sh" 2> /dev/null || true; }

# exported_model < rfdetr-large.json：ONNX 是從哪份權重匯出的（sha256）。
# 沒有 weights_sha256 的是舊版 export_onnx.sh 匯出的，權重都是 rfdetr-v2 那一份
exported_model() {
  local sha
  sha=$(sed -n 's/.*"weights_sha256": *"\([0-9a-f]*\)".*/\1/p')
  echo "${sha:-0c8eccf88c103515d8616087738252aef2e6c69e9a1ff06bb184a28adba9c2c8}"
}

# ---------- 這台電腦、要操作誰 ----------

# 測試時用 ORCA_MACHINE 指定
machine() {
  if [[ -n ${ORCA_MACHINE:-} ]]; then echo "$ORCA_MACHINE"
  elif [[ -e /etc/nv_tegra_release ]]; then echo jetson
  elif [[ $(uname -s) == Darwin ]]; then echo mac
  else echo ubuntu
  fi
}

# start "$@"：每支指令的第一步。印出現在操作的是誰，載入那個環境
start() {
  which_target "$@"
  # 從筆電連到船上再跑同一支、teleop.sh 自己叫 up.sh 的時候，前面印過了
  if [[ -z ${ORCA_FROM_LAPTOP:-}${QUIET:-} ]]; then banner; fi
  load_env
}

# which_target "$@"：設定 MACHINE（mac｜ubuntu｜jetson）、TARGET（sim｜real｜old）、ARGS（剩下的參數）。
# --help 在這裡就結束，後面什麼都不會做
which_target() {
  local a
  for a in "$@"; do
    if [[ $a == -h || $a == --help ]]; then usage; exit 0; fi
  done
  MACHINE=$(machine)
  if [[ $MACHINE == mac ]]; then PATH=$PATH:$HOME/.orbstack/bin; fi
  TARGET=real
  case ${1:-} in sim|real|old) TARGET=$1; shift ;; esac
  ARGS=(${1+"$@"})

  if [[ $MACHINE == jetson && $TARGET != real ]]; then
    die '這台是船上的 Jetson，只能操作它自己。模擬、舊機體在筆電上跑'
  fi
  if [[ $TARGET == old && $MACHINE != ubuntu ]]; then
    die '舊機體（筆電＋RPi）只能用 Ubuntu 筆電操作'
  fi
  # 也可以用環境變數：WORLD=… ./mission.sh sim。設了這些卻沒寫 sim，多半是忘了，不要連到船
  if [[ -n ${WORLD:-}${SEED:-}${START:-} ]]; then
    if [[ $TARGET != sim ]]; then
      usage_error "設了 WORLD、SEED 或 START，這些只有模擬用得到。要跑模擬的話：$0 sim …"
    fi
    SIM_CHANGED=1
  fi
}

# load_env：照 MACHINE、TARGET 載入環境，目前目錄切到 deploy/<環境>/（compose.yaml、logs/ 都在那裡）。
# T：訊息裡叫人跑下一支指令時接在後面的，例如 ./down.sh$T 是「./down.sh」或「./down.sh sim」
load_env() {
  T=" $TARGET"
  case $TARGET-$MACHINE in
    sim-mac) ENV=mac ;;
    sim-*) ENV=sim ;;
    old-*) ENV=laptop ;;
    real-jetson) ENV=jetson T='' ;;
    real-*)
      T=''
      cd "$DEPLOY"
      source lib/remote.sh
      return ;;
  esac
  cd "$DEPLOY/$ENV"
  source ./env.sh
}

banner() {
  local text='' color='' off=''
  case $TARGET in
    sim) text='模擬' ;;
    real) text='真船（Jetson）' ;;
    old) text='真船（舊機體：筆電＋RPi）' ;;
  esac
  if [[ -t 1 ]]; then
    off=$'\033[0m'
    if [[ $TARGET == sim ]]; then color=$'\033[1;30;42m'; else color=$'\033[1;37;41m'; fi
  fi
  echo "${color} 現在操作的是：${text} ${off}"
}

# ---------- 參數 ----------

no_args() { if (( ${#ARGS[@]} )); then usage_error "不認識的參數：${ARGS[0]}"; fi; }
# need_value "$@"：$1 這個選項後面要有值
need_value() { [[ $# -ge 2 && -n $2 && $2 != --* ]] || usage_error "$1 後面要給值"; }
is_number() { [[ $1 =~ ^[0-9]+(\.[0-9]+)?$ ]]; }
# 紀錄、標記這類只有真船有的指令
not_sim() { if [[ $TARGET == sim ]]; then usage_error "$1"; fi; }

SIM_CHANGED=0          # 有沒有指定場地。沒指定就沿用已經開著的模擬

# sim_option "$@"：$1 是模擬的選項就記下來，用掉幾個參數放在 USED；不是的話回傳 1
sim_option() {
  case $1 in --world|--seed|--start|--no-gui) ;; *) return 1 ;; esac
  if [[ $TARGET != sim ]]; then usage_error "$1 是模擬的選項。要跑模擬的話：$0 sim …"; fi
  if [[ $1 == --no-gui ]]; then GUI=0; USED=1; return 0; fi
  need_value "$@"
  USED=2
  SIM_CHANGED=1
  case $1 in
    --world)
      case $2 in
        pool) WORLD=orca_pool.sdf ;;
        qual) WORLD=sauvc_qual.sdf ;;
        final) WORLD=sauvc_final.sdf ;;
        *.sdf) WORLD=$2 ;;
        *) usage_error "沒有這個場地：$2（pool 空池、qual 資格賽、final 決賽）" ;;
      esac ;;
    --seed)
      [[ $2 == random || $2 =~ ^[0-9]+$ ]] || usage_error "--seed 要是數字或 random：$2"
      SEED=$2 ;;
    --start)
      case $2 in
        drop|drum|before_drop|flare|flare_avoid) START=$2 ;;
        *) usage_error "沒有這個出發位置：$2（drop、drum、before_drop、flare、flare_avoid）" ;;
      esac ;;
  esac
}

need_display() {
  if [[ -z ${DISPLAY:-} ]]; then die '沒有 DISPLAY，開不了視窗。在筆電桌面上的終端機跑'; fi
}

# show_newest <資料夾>：印出裡面最近的一份紀錄（名稱最後面是時間）
show_newest() {
  local last
  last=$(find "$1/" -mindepth 1 -maxdepth 1 -type d 2> /dev/null | sed 's|.*/||' \
    | awk 'match($0, /[0-9]+_[0-9]+$/) { print substr($0, RSTART) " " $0 }' | sort | tail -n 1 | cut -d' ' -f2)
  if [[ -z $last ]]; then echo "還沒有紀錄（$1/）"; else echo "最近的一次：$1/$last/"; fi
}
