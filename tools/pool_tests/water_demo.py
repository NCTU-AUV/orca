#!/usr/bin/env python3
"""下水展示（拍影片用）：下潛 → 慢慢往前開 → 停在水裡，拿開 kill switch 的磁鐵，船上鎖浮上來。

沒有深度計也能跑：全程 STABILIZE（飛控自穩、航向由飛控鎖住，yaw 指令是 0），垂直方向是開迴路：
先用 --dive 往下推 --dive-s 秒下潛，之後改用 --hold 把船壓在水裡（浮力是正的，--hold 要比抵消浮力的量大一點，
定深時量到約 0.16）。不切 ALT_HOLD（沒深度計切不進去）、不呼叫 /auv_adapter/zero（它要深度），
所以 CSV 的深度欄沒有意義；GPS 在水下收不到，也用不上。

流程：
  1. 檢查：飛控連線、adapter 在跑、飛控上鎖、收得到 /kill_switch
  2. 檢查清單，按 Enter；確認 kill switch 是「正常」（磁鐵放上了）
  3. 倒數 --countdown 秒（開始錄影）→ STABILIZE、解鎖
  4. 往下推 --dive-s 秒 → 邊壓著邊往前（--surge）--forward-s 秒 → 停下、壓著，等 kill switch
  5. 拿開磁鐵：kill_switch 讓飛控上鎖，船浮上來，程式收尾（MANUAL、全 0、上鎖）結束
  --wait 秒內沒有 kill 就自己上鎖。任何時候 Ctrl-C：上鎖，船浮上來。途中拿開磁鐵也一樣結束。

用法（RPi 上，deploy/rpi）：
  KILL_SWITCH=1 ./up.sh                        # kill_switch 服務預設不起，要這樣開（已經在跑的服務不動）
  ./pool_test.sh water_demo                    # 預設值
  ./pool_test.sh water_demo --dive 0.35 --hold 0.25 --surge 0.1   # 沉不下去、太快沉底、太快時調整
  ./pool_test.sh water_demo -h                 # 所有參數

每一段開始插一筆標記（/session/marker），剪片時對照 rosbag 和 markers.csv 找時間點。
"""
import argparse
import os
import signal
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from orca_msgs.msg import AuvControl
from orca_session.session import Marker, git_version, log_dir
from water_common import Tester, on_ctrl_z, wait_until

STABILIZE = AuvControl.MODE_STABILIZE

CHECKLIST = [
    '船浮在水面、靜止，前方有至少 2 m 的空間',
    '繩子綁好；kill switch 的磁鐵放上了，拿磁鐵的人準備好',
    '攝影機準備好（倒數時開始錄）',
    'QGC 的 joystick 關閉',
]

p = argparse.ArgumentParser(description='下潛、往前、等 kill switch，說明見檔頭',
                            formatter_class=argparse.ArgumentDefaultsHelpFormatter)
p.add_argument('--dive', type=float, default=0.3, help='下潛時往下推的推力（0～1）')
p.add_argument('--dive-s', type=float, default=2.0, help='下潛推幾秒')
p.add_argument('--hold', type=float, default=0.22,
               help='下潛後壓在水裡的推力（0～1），比抵消浮力的約 0.16 大一點：船會慢慢往下，不會浮上來')
p.add_argument('--surge', type=float, default=0.15,
               help='往前的推力（0～1，×400 µs 是每顆推進器偏離中位的量；0.1 以下落在推進器死區附近）')
p.add_argument('--forward-s', type=float, default=5.0, help='往前開幾秒')
p.add_argument('--wait', type=float, default=30.0, help='停下後等 kill switch 幾秒，沒等到就自己上鎖')
p.add_argument('--countdown', type=int, default=5, help='按 Enter 後倒數幾秒才解鎖')
args = p.parse_args()
for name in ('dive', 'hold', 'surge'):
    if not 0 <= getattr(args, name) <= 0.6:
        p.error(f'--{name} 要在 0 ~ 0.6 之間')


def stage(t, mark, seconds, label):
    """維持目前的指令 seconds 秒。中途上鎖（kill switch、failsafe）就提早結束，回傳 False。"""
    mark(label)
    t.hold(seconds, label, until=lambda: not t.armed(), armed=False)
    return t.armed()


def disarmed_reason(t):
    return '拿開磁鐵，kill switch 上鎖' if t.kill else '飛控自己上鎖了（failsafe？看 QGC 或 fc_adapter 的 log）'


def body(t, mark):
    t.sending = True
    if not t.set_mode(STABILIZE):
        return f'沒有切進 STABILIZE（目前 {t.state.mode}）'
    if not t.arm(True):
        return '解鎖失敗（看 QGC 的 PreArm 訊息）'
    print('已解鎖')

    t.heave = -args.dive
    if not stage(t, mark, args.dive_s, f'下潛：heave {-args.dive:+.2f}，{args.dive_s:.1f} 秒'):
        return disarmed_reason(t)
    t.heave, t.surge = -args.hold, args.surge
    if not stage(t, mark, args.forward_s, f'往前：surge {args.surge:+.2f}、heave {-args.hold:+.2f}，'
                                          f'{args.forward_s:.1f} 秒'):
        return disarmed_reason(t)
    t.surge = 0.0
    print('\n>>> 拿開 kill switch 的磁鐵 <<<\n')
    if not stage(t, mark, args.wait, f'停下，等 kill switch（最多 {args.wait:.0f} 秒）'):
        return disarmed_reason(t)
    return f'{args.wait:.0f} 秒內沒有 kill，自己上鎖'


def main():
    signal.signal(signal.SIGTSTP, on_ctrl_z)
    # 不讓 rclpy 處理 Ctrl-C：它預設會先關掉 ROS，結束時的 DISARM 就送不出去
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    run_name = time.strftime('water_demo_%Y%m%d_%H%M%S')
    folder = log_dir('pool_tests')
    os.makedirs(folder, exist_ok=True)
    log_path = os.path.join(folder, f'{run_name}.csv')
    t = Tester('water_demo', log_path)
    t.kill = None
    t.create_subscription(Bool, '/kill_switch', lambda m: setattr(t, 'kill', m.data), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(t)
    threading.Thread(target=executor.spin, daemon=True).start()
    print(f'記錄到 {log_path}')
    mark = Marker(t, 'pool_test')
    mark(f'{run_name} 開始（{git_version()}）', wait=1.0)

    started = False
    outcome = '沒開始'
    try:
        if not wait_until(lambda: t.state is not None and t.state.connected, 5.0):
            print('收不到 /mavros/state 或飛控沒連線，mavros 有在跑嗎？')
            return
        if not wait_until(t.adapter_alive, 3.0):
            print('沒收到 adapter 送的 MANUAL_CONTROL，adapter 有在跑嗎？')
            return
        if t.armed():
            print('飛控是解鎖狀態，先上鎖再跑')
            return
        if not wait_until(lambda: t.kill is not None, 3.0):
            print('收不到 /kill_switch：kill_switch 服務沒開，用 KILL_SWITCH=1 ./up.sh 開')
            return
        print('開始前確認：')
        for item in CHECKLIST:
            print(f'  - {item}')
        input('  >>> 都確認了按 Enter（Ctrl-C 取消）')
        if t.kill:
            print('kill switch 讀到 kill（磁鐵沒放上？），解鎖會馬上被鎖回去。放上磁鐵再跑')
            return
        # CSV 在有零點後才開始記（Tester.on_log）。不經 adapter 歸零（它要深度），只記下目前的值，
        # 讓 CSV 有資料、航向以這時為 0
        t.yaw0 = t.yaw_enu
        t.surface = t.fc_depth if t.fc_depth is not None else 0.0
        for i in range(args.countdown, 0, -1):
            print(f'  {i}…')
            time.sleep(1.0)
        started = True
        outcome = body(t, mark)
        print(f'\n結束：{outcome}')
    except KeyboardInterrupt:
        outcome = 'Ctrl-C 中止'
        print('\nCtrl-C，中止')
    except RuntimeError as e:
        outcome = f'出錯：{e}'
        print(f'\n{e}')
    finally:
        if started:
            t.finish()
        print(f'記錄在 {log_path}')
        mark(f'{run_name} 結束：{outcome}')
        time.sleep(0.3)     # 讓最後幾筆指令、結束的標記送出去
        executor.shutdown()
        t.f.close()
        rclpy.shutdown()


main()
