#!/usr/bin/env python3
"""下水測試：校正模擬參數用的固定動作（系統辨識，控制來源：自主程式）。

每個軸都從靜止開始，用固定大小推一段時間再放開：
- 起步的加速度 → 質量（含附加質量）
- 推到穩定的速度 → 阻力
- 放開後的減速 → 阻力和質量的比值。這時推進器在中位、推力是 0，跟推力曲線準不準無關
同一支腳本可以原封不動在模擬跑，兩邊的紀錄直接比。

段落（照參數給的順序跑，預設 still surge sway yaw heave free）：
  still  上鎖、浮在水面靜止：量 IMU、深度計的雜訊
  surge  DEPTH_HOLD 定深、鎖航向。每個幅度：靜止 → 往前推 → 放開 → 往後推 → 放開
  sway   同上，往右、往左
  yaw    DEPTH_HOLD 定深，給轉速指令。每個幅度：靜止 → 右轉 → 放開 → 左轉 → 放開
         閉迴路：PWM 由飛控的轉速控制器決定；放開時飛控會主動煞停，鎖住當下的航向。
         飛控會把最後一筆目標航向保留 5 秒，這段時間不理轉速指令，所以第一次靜止至少 6 秒
  heave  STABILIZE（heave 是推力）。先放開、浮回水面，之後每個幅度：
         終端機列出船接下來會做什麼、現場要確認什麼，按 Enter 才開始 →
         水面靜止 → 往下推 → 放開、浮上來。放開後船還會往下滑（模擬裡 0.5 m/s 時滑了 0.4 m），
         所以「目前深度 + 以 --heave-brake 減速到停還要滑的距離」到 --heave-limit 就提早放開
  free   上鎖，用手把船壓歪再放開，看 roll、pitch 怎麼自己回正。
         每一次都先在終端機列出要怎麼壓，一人壓船、一人按 Enter，按下後馬上放手

每個幅度都一來一回（前後、左右、右轉左轉），船大致回到原位，小池子不會撞牆、繩子不會纏。
幅度和秒數依池子大小用參數調：先單跑一段、用小幅度，看船會移動多遠。

標記：每一段開始插一筆（/session/marker，錄進 rosbag 和場次的 markers.csv），格式固定，方便程式切段：
  sysid: <段落> <動作> <指令值> <預定秒數>      例如「sysid: surge push +0.30 5」
  動作：rest（靜止）、settle（下潛、等深度穩定）、push（推）、release（指令歸 0）、
        pitch／roll（free 段，用手壓歪的方向）
  正負號照 AuvControl：前、右、上、右轉為正。每段實際的長度看下一筆標記（heave 的 push 可能提早結束）。
資料以 rosbag（/mavros/rc/out 是 8 顆推進器的 PWM、/mavros/imu/data、/mavros/global_position/rel_alt，
都是 20 Hz）和飛控的 .BIN 為主；這支程式的 CSV 只有 5 Hz，給現場看。

用法（容器內；實機用 deploy/*/pool_test.sh water_sysid [參數...]）：
  python3 /orca/tools/pool_tests/water_sysid.py                                # 全部段落
  python3 /orca/tools/pool_tests/water_sysid.py surge --amps 0.15 --push 1.5   # 先試一段小的
  python3 /orca/tools/pool_tests/water_sysid.py -h                             # 所有參數
任何時候 Ctrl-C：上鎖，船浮上來。
"""
import argparse
import time

from orca_msgs.msg import AuvControl
from orca_session.session import Marker
from water_common import DEPTH_HOLD, MANUAL, MAX_DEPTH, run, wrap

STABILIZE = AuvControl.MODE_STABILIZE
SECTIONS = ('still', 'surge', 'sway', 'yaw', 'heave', 'free')
DEADBAND = 0.1      # 幅度小於這個時，推進器偏離中位不到 40 µs，大多落在 T200 的死區（約 ±28 µs）
YAW_TARGET_S = 6.0  # 停送目標航向後，飛控還會照它鎖 5 秒（adapter 檔頭），等這麼久轉速指令才有效

p = argparse.ArgumentParser(
    description='校正模擬參數用的固定動作，說明見檔頭',
    formatter_class=argparse.ArgumentDefaultsHelpFormatter)
p.add_argument('sections', nargs='*', choices=SECTIONS, metavar='段落',
               help=f'要跑的段落，照給的順序；不給就是全部：{" ".join(SECTIONS)}')
p.add_argument('--depth', type=float, default=0.25, help='surge、sway、yaw 定深的深度（m）')
p.add_argument('--amps', type=float, nargs='+', default=[0.15, 0.3],
               help='surge、sway 的推力幅度（0～1，×400 µs 是每顆推進器偏離中位的量）')
p.add_argument('--yaw-amps', type=float, nargs='+', default=[0.15, 0.3],
               help='yaw 的轉速指令（0～1，約 ×150°/s：ACRO_YAW_P × 45°。模擬裡 0.3 約 40°/s，0.15 卡在死區附近只有約 10°/s）')
p.add_argument('--heave-amps', type=float, nargs='+', default=[0.2, 0.3],
               help='heave 往下推的推力幅度（0～1）')
p.add_argument('--push', type=float, default=5.0, help='每次推幾秒（heave 可能提早放開）')
p.add_argument('--release', type=float, default=4.0, help='surge、sway、yaw 推完放開後等幾秒')
p.add_argument('--rest', type=float, default=3.0, help='每個幅度開始前靜止幾秒')
p.add_argument('--settle', type=float, default=15.0, help='下潛後等深度穩定幾秒')
p.add_argument('--heave-limit', type=float, default=0.30,
               help='heave 往下推時，預估會滑到的深度超過這裡就提早放開（m）')
p.add_argument('--heave-brake', type=float, default=0.2,
               help='預估放開後往下滑的減速度（m/s²）：越小越早放開。看結果的「最深」調整')
p.add_argument('--rise', type=float, default=5.0, help='放開垂直推力後，等船浮上來幾秒')
p.add_argument('--still', type=float, default=10.0, help='still 段靜止幾秒')
p.add_argument('--free', type=float, default=10.0, help='free 段放手後記幾秒')
args = p.parse_args()
args.sections = args.sections or list(SECTIONS)   # default 不能寫在 add_argument：3.12 會拿整個 list 去比 choices

if not 0 < args.depth <= MAX_DEPTH or not 0 < args.heave_limit <= MAX_DEPTH:
    p.error(f'--depth、--heave-limit 要在 0 ~ {MAX_DEPTH} m 之間')
if args.heave_brake <= 0:
    p.error('--heave-brake 要大於 0')
for name in ('amps', 'yaw_amps', 'heave_amps'):
    if not all(0 < a <= 1 for a in getattr(args, name)):
        p.error(f'--{name.replace("_", "-")} 要在 0 ~ 1 之間')
small = [a for a in args.amps + args.heave_amps if a < DEADBAND]
if small:
    print(f'注意：幅度 {small} 小於 {DEADBAND}，推進器大多在死區裡，推力很小或是 0')


def estimate():
    """預計的秒數（不含等人按 Enter、切模式、解鎖的時間）。"""
    pair = args.rest + 2 * (args.push + args.release)
    sec = {'still': args.still, 'surge': len(args.amps) * pair, 'sway': len(args.amps) * pair,
           'yaw': len(args.yaw_amps) * pair + max(0.0, YAW_TARGET_S - args.rest),
           'heave': args.rise + len(args.heave_amps) * (args.rest + args.push + args.rise),
           'free': 2 * args.free}
    total = sum(sec[s] for s in args.sections)
    if {'surge', 'sway', 'yaw'} & set(args.sections):
        total += args.settle
    return total


def seg(t, mark, section, action, seconds, value=0.0, axis=None, until=None, armed=True):
    """一段：把 axis 設成 value，插標記，維持 seconds 秒。回傳 hold() 的 [(秒數, 深度, 航向)]。"""
    if axis:
        setattr(t, axis, value)
    mark(f'{section} {action} {value:+.2f} {seconds:g}')
    return t.hold(seconds, f'{section} {action} {value:+.2f}', until=until, armed=armed)


def ask(lines):
    """在終端機列出實機接下來要做什麼、現場要準備什麼，按 Enter 才繼續。

    等待時背景照常送目前的指令（都是 0），已解鎖的話船就停在原地不出力。
    """
    print()
    for line in lines:
        print(f'  {line}')
    input('  >>> 準備好按 Enter 開始（Ctrl-C 中止：上鎖，船浮上來）')


def zero_cmd(t):
    t.surge = t.sway = t.heave = t.yaw = 0.0


def disarm(t, mark, section):
    """上鎖（已經上鎖就不動），等船浮上來。"""
    if not t.armed():
        return
    zero_cmd(t)
    t.use_depth = t.use_yaw = False
    t.mode = MANUAL
    if not t.arm(False):
        raise RuntimeError('上鎖失敗')
    seg(t, mark, section, 'release', args.rise, armed=False)


def depth_hold(t, mark, section):
    """DEPTH_HOLD 定在 --depth、鎖住目前的航向。已經在定深就直接用。"""
    zero_cmd(t)
    h = t.heading()
    t.target_yaw = 0.0 if h is None else float(round(h))
    t.use_yaw = True
    t.target_depth = args.depth
    t.use_depth = True
    if t.armed() and t.state.mode == 'ALT_HOLD':
        return True
    if t.armed():       # heave 段之後是 STABILIZE
        if not t.set_mode(DEPTH_HOLD):
            print(f'沒有切進 ALT_HOLD（目前 {t.state.mode}）')
            return False
    elif not t.dive(args.depth):
        return False
    seg(t, mark, section, 'settle', args.settle)
    return True


def max_abs(values):
    values = [abs(v) for v in values]
    return max(values) if values else float('nan')


def still(t, mark):
    disarm(t, mark, 'still')
    seg(t, mark, 'still', 'rest', args.still, armed=False)


def horizontal(axis):
    def section(t, mark):
        if not depth_hold(t, mark, axis):
            return False
        for a in args.amps:
            seg(t, mark, axis, 'rest', args.rest, 0.0, axis)
            for v in (a, -a):
                samples = seg(t, mark, axis, 'push', args.push, v, axis)
                samples += seg(t, mark, axis, 'release', args.release, 0.0, axis)
                yaw_dev = max_abs(wrap(h - t.target_yaw) for _, _, h in samples if h is not None)
                depth_dev = max_abs((d - args.depth) * 100 for _, d, _ in samples if d is not None)
                t.report.append(f'{axis} {v:+.2f}：航向最大偏離 {yaw_dev:.0f}°，深度最大偏離 {depth_dev:.1f} cm')
        return True
    return section


def yaw(t, mark):
    if not depth_hold(t, mark, 'yaw'):
        return False
    t.use_yaw = False       # 不用目標航向，adapter 才會送轉速指令
    for i, a in enumerate(args.yaw_amps):
        seg(t, mark, 'yaw', 'rest', max(args.rest, YAW_TARGET_S) if i == 0 else args.rest, 0.0, 'yaw')
        for v in (a, -a):
            h0 = t.heading()
            seg(t, mark, 'yaw', 'push', args.push, v, 'yaw')
            h1 = t.heading()
            seg(t, mark, 'yaw', 'release', args.release, 0.0, 'yaw')
            h2 = t.heading()
            if None not in (h0, h1, h2):
                turn = wrap(h1 - h0)
                t.report.append(f'yaw {v:+.2f}：推 {args.push:g} 秒轉了 {turn:+.0f}°'
                                f'（平均 {turn / args.push:+.0f}°/s），放開後又轉 {wrap(h2 - h1):+.0f}°')
    return True


def heave(t, mark):
    zero_cmd(t)
    t.use_depth = t.use_yaw = False
    t.sending = True
    if not t.set_mode(STABILIZE):
        print(f'沒有切進 STABILIZE（目前 {t.state.mode}）')
        return False
    if not t.armed() and not t.arm(True):
        print('解鎖失敗')
        return False
    seg(t, mark, 'heave', 'release', args.rise, 0.0, 'heave')     # 從定深放開，浮回水面
    for a in args.heave_amps:
        ask([f'heave {-a:+.2f}：船在水面靜止 {args.rest:g} 秒 → 往下推最多 {args.push:g} 秒'
             f'（預估會滑過 {args.heave_limit:.2f} m 就提早放開）→ 放開，自己浮上來（{args.rise:g} 秒）',
             '確認：船浮在水面、靜止，下面沒有人和東西，繩子放鬆'])
        seg(t, mark, 'heave', 'rest', args.rest, 0.0, 'heave')
        sink = Sinking(t)
        samples = seg(t, mark, 'heave', 'push', args.push, -a, 'heave', until=sink)
        pushed = samples[-1][0] if samples else 0.0
        samples += seg(t, mark, 'heave', 'release', args.rise, 0.0, 'heave')
        t.report.append(f'heave {-a:+.2f}：推 {pushed:.1f} 秒'
                        + (f'（預估會超過上限，提早放開；當時 {sink.depth:.2f} m、往下 {sink.speed:.2f} m/s）'
                           if sink.stopped else '')
                        + f'，最深 {max_abs(d for _, d, _ in samples if d is not None):.2f} m')
    return True


class Sinking:
    """heave 往下推時當 hold() 的 until：預估會滑到的深度超過 --heave-limit 就回傳 True。

    下沉速度用最近 0.5 秒的深度差估（深度計約 20 Hz，模擬約 4 Hz），
    預估深度 = 目前深度 + 速度² / (2 × --heave-brake)。
    """

    def __init__(self, t):
        self.t = t
        self.history = []       # [(時間, 深度)]
        self.depth = self.speed = None
        self.stopped = False

    def __call__(self):
        d = self.t.depth()
        if d is None:
            return False
        now = time.monotonic()
        self.history.append((now, d))
        while now - self.history[0][0] > 0.5:
            self.history.pop(0)
        t0, d0 = self.history[0]
        speed = max(0.0, (d - d0) / (now - t0)) if now - t0 > 0.2 else 0.0
        if d + speed ** 2 / (2 * args.heave_brake) >= args.heave_limit:
            self.depth, self.speed, self.stopped = d, speed, True
        return self.stopped


def free(t, mark):
    disarm(t, mark, 'free')
    for axis, how in (('pitch', '船頭往下壓約 20°'), ('roll', '右側往下壓約 20°')):
        ask([f'free {axis}：船已上鎖。一人把{how}、壓住不動',
             f'按 Enter 的人喊「放」，壓船的人馬上放手，之後不要再碰船（記 {args.free:g} 秒）'])
        seg(t, mark, 'free', axis, args.free, armed=False)


RUN = {'still': still, 'surge': horizontal('surge'), 'sway': horizontal('sway'),
       'yaw': yaw, 'heave': heave, 'free': free}


def body(t):
    mark = Marker(t, 'sysid')
    for name in args.sections:
        if RUN[name](t, mark) is False:
            return False


print(f'段落：{" ".join(args.sections)}，預計約 {estimate() / 60:.1f} 分鐘'
      '（不含切模式、解鎖、heave 和 free 等人按 Enter 的時間）')
run('water_sysid', body)
