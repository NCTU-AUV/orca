#!/usr/bin/env python3
"""SAUVC 預審影片的動作（rulebook §6）：下潛 → 直走 → 順時針轉 180° → 開回來 → 停在水裡等 kill switch。

影片要求：40～45 秒、至少 20 秒不接線地在水下游，期間要下潛、直走、順時針轉 180°、游回來；
還要拍到有人在水下操作 kill switch，推進器立刻停。這裡把兩件事串成一次連續的動作：
開回來後停在水裡，潛水員拿開磁鐵，船上鎖浮上來。

這是深度計不能用時的替代品。深度計正常時用行為樹 qual_video（src/orca_mission/trees/qual_video.yaml，
定深、定向、推算距離），影片會好看很多。

沒有深度計也能跑：全程 STABILIZE（飛控自穩；yaw 指令是 0 時飛控鎖住當下的航向），垂直方向是開迴路：
先用 --dive 往下推 --dive-s 秒下潛，之後用 --hold 把船壓在水裡（浮力是正的，--hold 要剛好抵消浮力）。
轉向是這個程式自己做的閉迴路：讀 IMU 的航向，累計轉過的角度，用比例控制送 yaw 轉速指令，
進入 ±--turn-tol 後送 0，交給飛控鎖住。累計角度（不是 wrap 後的航向），所以一定順時針轉，不會走捷徑。
adapter 的目標航向（target_yaw）只在 ALT_HOLD 有效，沒有深度計切不進去，所以不用。

流程：
  1. 檢查：飛控連線、adapter 在跑、飛控上鎖、收得到 /kill_switch
  2. 檢查清單，按 Enter（--yes 不等，給背景執行用）
  3. 倒數 --countdown 秒（放船下水、船頭朝前、開始錄影）→ 記下航向當 0、確認磁鐵在 → STABILIZE、解鎖
  4. 下潛 --dive-s 秒 → 直走 --forward-s 秒 → 停 --pause-s 秒 → 順時針轉 180° → 停 --pause-s 秒
     → 往回直走 --back-s 秒 → 停在水裡，等 kill switch
  5. 拿開磁鐵：kill_switch 讓飛控上鎖，船浮上來，程式收尾（MANUAL、全 0、上鎖）結束
  --wait 秒內沒有 kill 就自己上鎖。途中拿開磁鐵、Ctrl-C、SIGTERM 都是上鎖、浮上來。

用法（Jetson，deploy/jetson；下水後 Wi-Fi 會斷，用 --bg 在背景跑）：
  ./pool_test.sh --bg water_qual --countdown 60 --hold 0.2     # 背景跑，60 秒內放船下水
  ./pool_test.sh water_qual --hold 0.2                         # 前景跑（接著線、岸上試）
  ./pool_test.sh water_qual -h                                 # 所有參數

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
from water_common import Tester, on_ctrl_z, wait_until, wrap

STABILIZE = AuvControl.MODE_STABILIZE

CHECKLIST = [
    '船頭朝池子的長邊；前方至少 --forward-s 秒能走的距離，轉彎處兩側有空間',
    '繩子拿掉前確認 kill switch 的磁鐵放上了，潛水員準備好拿磁鐵',
    '攝影機準備好（倒數時開始錄）',
    'QGC 的 joystick 關閉',
]

p = argparse.ArgumentParser(description='SAUVC 預審影片的動作，說明見檔頭',
                            formatter_class=argparse.ArgumentDefaultsHelpFormatter)
p.add_argument('--dive', type=float, default=0.3, help='下潛時往下推的推力（0～1）')
p.add_argument('--dive-s', type=float, default=2, help='下潛推幾秒')
p.add_argument('--hold', type=float, default=0.25, help='下潛後壓在水裡的推力（0～1），剛好抵消浮力的量')
p.add_argument('--surge', type=float, default=0.25,
               help='直走的推力（0～1；0.1 以下落在推進器死區附近）')
p.add_argument('--forward-s', type=float, default=20.0, help='去程直走幾秒')
p.add_argument('--back-s', type=float, default=20.0, help='回程直走幾秒（預設跟 --forward-s 一樣）')
p.add_argument('--pause-s', type=float, default=1.5, help='轉彎前後各停幾秒（讓船停下、航向穩定）')
p.add_argument('--turn-yaw', type=float, default=0.3, help='轉彎時 yaw 指令的上限（0～1）')
p.add_argument('--turn-min', type=float, default=0.15, help='還沒轉到時 yaw 指令的下限（推進器死區）')
p.add_argument('--turn-kp', type=float, default=0.01, help='轉彎的比例增益（每度誤差給多少 yaw 指令）')
p.add_argument('--turn-tol', type=float, default=8.0, help='轉到 180° ± 幾度就算轉完')
p.add_argument('--turn-timeout', type=float, default=15.0, help='轉彎最多幾秒，轉不到就照樣往回走')
p.add_argument('--wait', type=float, default=30.0, help='開回來後等 kill switch 幾秒，沒等到就自己上鎖')
p.add_argument('--countdown', type=int, default=5, help='按 Enter 後倒數幾秒才解鎖')
p.add_argument('--yes', action='store_true', help='不等 Enter（背景執行用，pool_test.sh --bg 會加）')
args = p.parse_args()
if args.back_s is None:
    args.back_s = args.forward_s
for name in ('dive', 'hold', 'surge', 'turn_yaw', 'turn_min'):
    if not 0 <= getattr(args, name) <= 0.6:
        p.error(f'--{name.replace("_", "-")} 要在 0 ~ 0.6 之間')
if args.turn_min > args.turn_yaw:
    p.error('--turn-min 不能大於 --turn-yaw')


class Disarmed(Exception):
    """途中上鎖（kill switch、failsafe），流程結束。"""


def stage(t, mark, seconds, label):
    """維持目前的指令 seconds 秒。中途上鎖就丟 Disarmed。"""
    mark(label)
    t.hold(seconds, label, until=lambda: not t.armed(), armed=False)
    if not t.armed():
        raise Disarmed


def turn_clockwise(t, mark, angle=180.0):
    """順時針轉 angle 度：累計航向的變化量做比例控制，回傳實際轉了幾度。

    yaw 指令為正 = 順時針（跟 water_common 的航向同號）。累計而不是看 wrap 後的航向，
    所以誤差在 ±180 附近也不會選錯方向，過衝時會往回修。
    """
    label = f'順時針轉 {angle:.0f}°'
    mark(label)
    t.step = label
    print(f'--- {label}')
    turned = 0.0
    last = t.heading()
    t0 = time.monotonic()
    inside_since = None
    next_print = 0.0
    while True:
        now = time.monotonic()
        if not t.armed():
            raise Disarmed
        h = t.heading()
        if h is not None and last is not None:
            turned += wrap(h - last)
        last = h if h is not None else last
        err = angle - turned
        if now - t0 > 3.0 and turned < -30.0:
            t.yaw = 0.0
            raise RuntimeError(f'往逆時針轉了 {-turned:.0f}°：yaw 指令的方向跟預期相反，中止')
        if abs(err) <= args.turn_tol:
            t.yaw = 0.0
            inside_since = inside_since or now
            if now - inside_since >= 0.5:
                break
        else:
            inside_since = None
            cmd = min(args.turn_yaw, max(args.turn_min, abs(args.turn_kp * err)))
            t.yaw = cmd if err > 0 else -cmd
        if now - t0 > args.turn_timeout:
            t.yaw = 0.0
            print(f'  {args.turn_timeout:.0f} 秒內沒轉到（轉了 {turned:.0f}°），照樣往回走')
            break
        if now >= next_print:
            next_print = now + 0.5
            print(f'  {now - t0:5.1f}s  已轉 {turned:+6.1f}°  {t.status()}')
        time.sleep(0.05)
    t.yaw = 0.0
    msg = f'轉完：{turned:.0f}°，{time.monotonic() - t0:.1f} 秒'
    print(f'  {msg}')
    mark(msg)
    return turned


def body(t, mark):
    t.sending = True
    if not t.set_mode(STABILIZE):
        return f'沒有切進 STABILIZE（目前 {t.state.mode}）'
    if not t.arm(True):
        return '解鎖失敗（看 QGC 的 PreArm 訊息）'
    print('已解鎖')
    hold = -args.hold
    try:
        t.heave = -args.dive
        stage(t, mark, args.dive_s, f'下潛：heave {-args.dive:+.2f}，{args.dive_s:.1f} 秒')
        t.heave, t.surge = hold, args.surge
        stage(t, mark, args.forward_s, f'去程：surge {args.surge:+.2f}、heave {hold:+.2f}，{args.forward_s:.1f} 秒')
        t.surge = 0.0
        stage(t, mark, args.pause_s, '停下')
        turned = turn_clockwise(t, mark)
        stage(t, mark, args.pause_s, '停下')
        t.surge = args.surge
        stage(t, mark, args.back_s, f'回程：surge {args.surge:+.2f}，{args.back_s:.1f} 秒')
        t.surge = 0.0
        print('\n>>> 拿開 kill switch 的磁鐵 <<<\n')
        stage(t, mark, args.wait, f'停在水裡，等 kill switch（最多 {args.wait:.0f} 秒）')
    except Disarmed:
        if t.kill:
            return '拿開磁鐵，kill switch 上鎖'
        return '飛控自己上鎖了（failsafe？看 QGC 或 fc_adapter 的 log）'
    return f'{args.wait:.0f} 秒內沒有 kill，自己上鎖（轉了 {turned:.0f}°）'


def on_term(signum, frame):
    # 背景執行時只能用 SIGINT／SIGTERM 中止（pool_test.sh --stop、docker stop），都當成 Ctrl-C
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGTSTP, on_ctrl_z)
    signal.signal(signal.SIGTERM, on_term)
    # 不讓 rclpy 處理 Ctrl-C：它預設會先關掉 ROS，結束時的 DISARM 就送不出去
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    run_name = time.strftime('water_qual_%Y%m%d_%H%M%S')
    folder = log_dir('pool_tests')
    os.makedirs(folder, exist_ok=True)
    log_path = os.path.join(folder, f'{run_name}.csv')
    t = Tester('water_qual', log_path)
    t.kill = None
    t.create_subscription(Bool, '/kill_switch', lambda m: setattr(t, 'kill', m.data), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(t)
    threading.Thread(target=executor.spin, daemon=True).start()
    print(f'記錄到 {log_path}')
    print('參數：' + '  '.join(f'{k}={v}' for k, v in vars(args).items()))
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
            print('收不到 /kill_switch：kill_switch 服務沒在跑')
            return
        print('開始前確認：')
        for item in CHECKLIST:
            print(f'  - {item}')
        if not args.yes:
            input('  >>> 都確認了按 Enter（Ctrl-C 取消）')
        for i in range(args.countdown, 0, -1):
            if i <= 10 or i % 10 == 0:
                print(f'  {i}…' + ('（磁鐵還沒放上）' if t.kill else ''), flush=True)
            time.sleep(1.0)
        if t.kill:
            outcome = 'kill switch 讀到 kill（磁鐵沒放上），不解鎖'
            print(outcome)
            return
        # 不經 adapter 歸零（它要深度），只記下目前的值：CSV 從這時開始記、航向以這時為 0
        t.yaw0 = t.yaw_enu
        t.surface = t.fc_depth if t.fc_depth is not None else 0.0
        started = True
        outcome = body(t, mark)
        print(f'\n結束：{outcome}')
    except KeyboardInterrupt:
        outcome = '中止（Ctrl-C／SIGTERM）'
        print('\n中止')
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
