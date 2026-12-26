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
  --wait 秒內沒有 kill 就自己上鎖。途中拿開磁鐵、Ctrl-C、deploy/stop.sh 都是上鎖、浮上來。

用法（Jetson，deploy/jetson；下水後 Wi-Fi 會斷，用 --bg 在背景跑）：
  deploy/pool_test.sh --bg water_qual --countdown 60 --hold 0.2     # 背景跑，60 秒內放船下水
  deploy/pool_test.sh water_qual --hold 0.2                         # 前景跑（接著線、岸上試）
  deploy/pool_test.sh water_qual -h                                 # 所有參數

每一段開始插一筆標記（/session/marker），剪片時對照 rosbag 和 markers.csv 找時間點。
"""
import argparse
import time

from water_common import Disarmed, run, wrap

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
p.add_argument('--back-s', type=float, help='回程直走幾秒，不給就跟 --forward-s 一樣')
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


def turn_clockwise(t, angle=180.0):
    """順時針轉 angle 度：累計航向的變化量做比例控制，回傳實際轉了幾度。

    yaw 指令為正 = 順時針（跟 water_common 的航向同號）。累計而不是看 wrap 後的航向，
    所以誤差在 ±180 附近也不會選錯方向，過衝時會往回修。
    """
    label = f'順時針轉 {angle:.0f}°'
    t.mark(label)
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
    t.mark(msg)
    return turned


def body(t):
    if not t.stabilize():
        return False
    hold = -args.hold
    t.heave = -args.dive
    t.stage(args.dive_s, f'下潛：heave {-args.dive:+.2f}，{args.dive_s:.1f} 秒')
    t.heave, t.surge = hold, args.surge
    t.stage(args.forward_s, f'去程：surge {args.surge:+.2f}、heave {hold:+.2f}，{args.forward_s:.1f} 秒')
    t.surge = 0.0
    t.stage(args.pause_s, '停下')
    turned = turn_clockwise(t)
    t.stage(args.pause_s, '停下')
    t.surge = args.surge
    t.stage(args.back_s, f'回程：surge {args.surge:+.2f}，{args.back_s:.1f} 秒')
    t.surge = 0.0
    print('\n>>> 拿開 kill switch 的磁鐵 <<<\n')
    t.stage(args.wait, f'停在水裡，等 kill switch（最多 {args.wait:.0f} 秒）')
    return f'{args.wait:.0f} 秒內沒有 kill，自己上鎖（轉了 {turned:.0f}°）'


run('water_qual', body, checklist=CHECKLIST, depth=False, kill_switch=True, countdown=args.countdown, ask=not args.yes,
    note=' '.join(f'{k}={v}' for k, v in vars(args).items() if k not in ('yes', 'countdown')))
