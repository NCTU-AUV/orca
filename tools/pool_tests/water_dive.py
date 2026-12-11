#!/usr/bin/env python3
"""下潛、壓深的推力測試（沒有深度計時找 water_qual.py 的 --dive、--dive-s、--hold）。

全程 STABILIZE，垂直方向開迴路：用 --dive 往下推 --dive-s 秒，之後一直用 --hold 壓著，
看船是慢慢浮上來（--hold 太小）、慢慢沉（太大），還是大致停住。Ctrl-C 結束：上鎖，船浮上來。
拿開 kill switch 的磁鐵、超過 --max-s 也一樣結束。三個數值在啟動時給，要換就 Ctrl-C 再跑一次。

用法（Jetson，deploy/jetson，接著網路線）：
  ./pool_test.sh water_dive --dive 0.3 --dive-s 2 --hold 0.2
  ./pool_test.sh water_dive -h

CSV 的深度欄沒有意義（沒有深度計）；vertical_out 是飛控實際的垂直出力，可以對照有沒有被自穩吃掉。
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
    '船浮在水面、靜止，下方沒有障礙',
    '網路線接著；kill switch 的磁鐵放上了',
    'QGC 的 joystick 關閉',
]

p = argparse.ArgumentParser(description='下潛、壓深的推力測試，說明見檔頭',
                            formatter_class=argparse.ArgumentDefaultsHelpFormatter)
p.add_argument('--dive', type=float, default=0.3, help='下潛時往下推的推力（0～1）')
p.add_argument('--dive-s', type=float, default=2.5, help='下潛推幾秒')
p.add_argument('--hold', type=float, default=0.27, help='下潛後壓在水裡的推力（0～1）')
p.add_argument('--max-s', type=float, default=120.0, help='壓深最多幾秒，到了自己上鎖')
p.add_argument('--countdown', type=int, default=3, help='按 Enter 後倒數幾秒才解鎖')
args = p.parse_args()
for name in ('dive', 'hold'):
    if not 0 <= getattr(args, name) <= 0.6:
        p.error(f'--{name} 要在 0 ~ 0.6 之間')


def on_hup(signum, frame):
    # 網路線斷掉、ssh 斷線時收到 SIGHUP：當成 Ctrl-C，走收尾上鎖
    raise KeyboardInterrupt


def body(t, mark):
    t.sending = True
    if not t.set_mode(STABILIZE):
        return f'沒有切進 STABILIZE（目前 {t.state.mode}）'
    if not t.arm(True):
        return '解鎖失敗（看 QGC 的 PreArm 訊息）'
    print('已解鎖')
    t.heave = -args.dive
    label = f'下潛：heave {-args.dive:+.2f}，{args.dive_s:.1f} 秒'
    mark(label)
    t.hold(args.dive_s, label, until=lambda: not t.armed(), armed=False)
    if t.armed():
        t.heave = -args.hold
        label = f'壓深：heave {-args.hold:+.2f}，Ctrl-C 結束（最多 {args.max_s:.0f} 秒）'
        mark(label)
        t.hold(args.max_s, label, until=lambda: not t.armed(), armed=False)
    if t.armed():
        return f'{args.max_s:.0f} 秒到，自己上鎖'
    return '拿開磁鐵，kill switch 上鎖' if t.kill else '飛控自己上鎖了（failsafe？）'


def main():
    signal.signal(signal.SIGTSTP, on_ctrl_z)
    signal.signal(signal.SIGHUP, on_hup)
    # 不讓 rclpy 處理 Ctrl-C：它預設會先關掉 ROS，結束時的 DISARM 就送不出去
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    run_name = time.strftime('water_dive_%Y%m%d_%H%M%S')
    folder = log_dir('pool_tests')
    os.makedirs(folder, exist_ok=True)
    log_path = os.path.join(folder, f'{run_name}.csv')
    t = Tester('water_dive', log_path)
    t.kill = None
    t.create_subscription(Bool, '/kill_switch', lambda m: setattr(t, 'kill', m.data), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(t)
    threading.Thread(target=executor.spin, daemon=True).start()
    print(f'記錄到 {log_path}')
    print(f'參數：dive {args.dive}、dive-s {args.dive_s}、hold {args.hold}、max-s {args.max_s}')
    mark = Marker(t, 'pool_test')
    mark(f'{run_name} 開始（{git_version()}）dive {args.dive} dive_s {args.dive_s} hold {args.hold}',
         wait=1.0)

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
            print('收不到 /kill_switch：kill_switch 服務沒在跑')
            return
        print('開始前確認：')
        for item in CHECKLIST:
            print(f'  - {item}')
        input('  >>> 都確認了按 Enter（Ctrl-C 取消）')
        if t.kill:
            print('kill switch 讀到 kill（磁鐵沒放上？），解鎖會馬上被鎖回去。放上磁鐵再跑')
            return
        # 不經 adapter 歸零（它要深度），只記下目前的值，讓 CSV 有資料
        t.yaw0 = t.yaw_enu
        t.surface = t.fc_depth if t.fc_depth is not None else 0.0
        for i in range(args.countdown, 0, -1):
            print(f'  {i}…')
            time.sleep(1.0)
        started = True
        outcome = body(t, mark)
        print(f'\n結束：{outcome}')
    except KeyboardInterrupt:
        outcome = 'Ctrl-C 結束'
        print('\nCtrl-C，結束')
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
