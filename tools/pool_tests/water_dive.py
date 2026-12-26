#!/usr/bin/env python3
"""下水測試：量下潛、壓深要多少推力（沒有深度計時，找 water_qual.py 的 --dive、--dive-s、--hold）。

全程 STABILIZE，垂直方向開迴路：用 --dive 往下推 --dive-s 秒，之後一直用 --hold 壓著，
看船是慢慢浮上來（--hold 太小）、慢慢沉（太大），還是大致停住。Ctrl-C 結束：上鎖，船浮上來。
拿開 kill switch 的磁鐵、超過 --max-s 也一樣結束。三個數值在啟動時給，要換就 Ctrl-C 再跑一次。

用法（Jetson，deploy/jetson，接著網路線）：
  deploy/pool_test.sh water_dive --dive 0.3 --dive-s 2 --hold 0.2
  deploy/pool_test.sh water_dive -h

CSV 的深度欄沒有意義（沒有深度計）；vertical_out 是飛控實際的垂直出力，可以對照有沒有被自穩吃掉。
"""
import argparse

from water_common import run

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


def body(t):
    if not t.stabilize():
        return False
    t.heave = -args.dive
    t.stage(args.dive_s, f'下潛：heave {-args.dive:+.2f}，{args.dive_s:.1f} 秒')
    t.heave = -args.hold
    t.stage(args.max_s, f'壓深：heave {-args.hold:+.2f}，Ctrl-C 結束（最多 {args.max_s:.0f} 秒）')
    return f'{args.max_s:.0f} 秒到，自己上鎖'


run('water_dive', body, checklist=CHECKLIST, depth=False, kill_switch=True, countdown=args.countdown,
    note=f'dive {args.dive} dive_s {args.dive_s} hold {args.hold}')
