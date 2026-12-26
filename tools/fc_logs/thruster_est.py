#!/usr/bin/env python3
"""thruster_est：從 .BIN 估每顆推進器的推力、電流、轉速（電變不回傳，只能用 PWM 查表估）。

    python3 thruster_est.py /sessions/<場次>                        # fc_logs/ 底下全部的 .BIN
    python3 thruster_est.py /sessions/<場次> --bin 00000014.BIN
    python3 thruster_est.py /path/to/00000014.BIN                    # 單一個檔，不在場次裡（沒有 ROS 時間）

平常不用手動跑：Jetson 的 teleop.sh、down.sh 拉完 .BIN 後會跑（../../deploy/lib/session.sh 的 session_fc_logs_finish），
也可以 ./fc_logs.sh est [場次]。要 pymavlink（orca-base 映像裡有）。

做法：
- 電變是 Blue Robotics Basic ESC，只吃 PWM、不回傳資料，所以用 .BIN 的 RCOU（C1～C8，每顆推進器實際收到的 PWM，
  10 Hz）和 BAT 的電壓，查 T200 的官方性能表（t200_performance.csv，由 t200_table.py 轉出），
  PWM（每 4 µs）和電壓（10～20 V，每 2 V）兩個方向線性內插。
- C1～C8 = SERVO1～8 = ArduSub 的 motor 1～8（SERVOn_FUNCTION 33～40）。哪一顆在船上哪裡見 sim/models/orca/model.sdf。
- 電壓用 BAT（第 0 顆電池）在那個時間點的 Volt（線性內插）；.BIN 沒有 BAT（例如 SITL）就用 --volt。
  超出 10～20 V 時用最近的那張表（算筆數，結束時印出來）。
- PWM 0（沒輸出）當作停止；1100～1900 以外的夾到範圍內。

限制（數字是「估計」，不是量測）：
- 表是繫留（推進器固定不動、水不流）、穩態量的。船在走時進水速度讓實際推力、電流變小；PWM 突然變化時
  馬達還沒跟上。電池電壓是在飛控量的，到電變之前的線上還有壓降。
- 所以輸出同時放了 BAT 量到的總電流（curr_meas_a）和估出來的 8 顆總和（curr_est_a），兩者差多少就是估計
  準不準的參考（量到的還包含 Jetson、相機等其他用電，如果它們接同一顆電池）。

輸出 <場次>/fc_logs/<編號>/thrusters.csv（單一個檔時寫在 .BIN 旁邊的 <編號>/）：
  ros_time（有 info/fc_time.csv 才有）、TimeUS、volt、curr_meas_a、curr_est_a，
  每顆 m<n>_pwm、m<n>_force_n、m<n>_current_a、m<n>_rpm（推力、轉速反轉為負）。
結束時每個 .BIN 印一段摘要：每顆的平均、最大電流與最大推力，以及量到與估計的平均總電流。
"""
import argparse
import bisect
import csv
import glob
import os
import sys

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)        # 用 python3 -I 跑時 sys.path 沒有這個資料夾
from bin_time import MARGIN_S, load_segments, pick_segment  # noqa: E402

TABLE = os.path.join(HERE, 't200_performance.csv')
N_MOTORS = 8
QTYS = ('force_n', 'current_a', 'rpm')


class T200:
    """T200 性能表：(電壓, PWM) → 推力、電流、轉速，雙線性內插。"""

    def __init__(self, path=TABLE):
        rows = {}
        with open(path, newline='') as f:
            for r in csv.DictReader(line for line in f if not line.startswith('#')):
                rows[(float(r['voltage_v']), int(r['pwm_us']))] = tuple(float(r[q]) for q in QTYS)
        self.volts = sorted({v for v, _ in rows})
        self.pwms = sorted({p for _, p in rows})
        self.rows = rows
        self.clamped_volt = 0

    @staticmethod
    def _bracket(grid, x):
        """grid 上包住 x 的兩點與權重（x 夾在範圍內）。"""
        x = min(max(x, grid[0]), grid[-1])
        i = min(bisect.bisect_right(grid, x), len(grid) - 1)
        lo, hi = grid[i - 1], grid[i]
        return lo, hi, (x - lo) / (hi - lo) if hi != lo else 0.0

    def lookup(self, pwm, volt):
        if not pwm:
            return 0.0, 0.0, 0.0
        if not self.volts[0] <= volt <= self.volts[-1]:
            self.clamped_volt += 1
        v0, v1, wv = self._bracket(self.volts, volt)
        p0, p1, wp = self._bracket(self.pwms, pwm)
        out = []
        for k in range(len(QTYS)):
            a = self.rows[(v0, p0)][k] * (1 - wp) + self.rows[(v0, p1)][k] * wp
            b = self.rows[(v1, p0)][k] * (1 - wp) + self.rows[(v1, p1)][k] * wp
            out.append(a * (1 - wv) + b * wv)
        return tuple(out)


def read_bin(path):
    """回傳 (RCOU 列 [(TimeUS, [C1..C8])], BAT 列 [(TimeUS, Volt, Curr)], ATT 的 TimeUS)。"""
    m = mavutil.mavlink_connection(path, dialect='ardupilotmega')
    rcou, bat, att_us = [], [], []
    while True:
        msg = m.recv_match(type=['RCOU', 'BAT', 'ATT'])
        if msg is None:
            break
        t = msg.get_type()
        if t == 'RCOU':
            rcou.append((msg.TimeUS, [getattr(msg, f'C{i}') for i in range(1, N_MOTORS + 1)]))
        elif t == 'BAT':
            if getattr(msg, 'Inst', getattr(msg, 'Instance', 0)) == 0:
                bat.append((msg.TimeUS, msg.Volt, msg.Curr))
        else:
            att_us.append(msg.TimeUS)
    return rcou, bat, att_us


def interp(ts, vals, t):
    """ts 遞增；在 t 的線性內插（範圍外取端點）。"""
    i = bisect.bisect_left(ts, t)
    if i <= 0:
        return vals[0]
    if i >= len(ts):
        return vals[-1]
    w = (t - ts[i - 1]) / (ts[i] - ts[i - 1]) if ts[i] != ts[i - 1] else 0.0
    return vals[i - 1] * (1 - w) + vals[i] * w


def estimate(name, rcou, bat, out_dir, seg, volt_default, table):
    """rcou、bat 是 read_bin 的結果；seg 是 fc_time.csv 的一段（None：不算 ROS 時間、不篩範圍）。"""
    if not rcou:
        print(f'{name}.BIN：沒有 RCOU，跳過', file=sys.stderr)
        return False
    bat_t = [b[0] for b in bat]
    volts = [b[1] for b in bat]
    currs = [b[2] for b in bat]
    if not bat:
        print(f'{name}.BIN：沒有 BAT（電壓），一律用 {volt_default} V（--volt）', file=sys.stderr)
    if seg:
        lo, hi = seg['boot_start_s'] - MARGIN_S, seg['boot_end_s'] + MARGIN_S
        off, k = seg['offset_s'], 1 + seg['drift_ppm'] * 1e-6
    table.clamped_volt = 0

    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, 'thrusters.csv')
    header = ['ros_time', 'TimeUS', 'volt', 'curr_meas_a', 'curr_est_a']
    for i in range(1, N_MOTORS + 1):
        header += [f'm{i}_pwm', f'm{i}_force_n', f'm{i}_current_a', f'm{i}_rpm']
    n = 0
    sum_cur = [0.0] * N_MOTORS
    max_cur = [0.0] * N_MOTORS
    max_force = [0.0] * N_MOTORS
    sum_meas = sum_est = 0.0
    n_meas = 0
    dropped = 0
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        for us, pwms in rcou:
            s = us / 1e6
            if seg and not lo <= s <= hi:
                dropped += 1
                continue
            volt = interp(bat_t, volts, us) if bat else volt_default
            meas = interp(bat_t, currs, us) if bat else None
            est = [table.lookup(p, volt) for p in pwms]
            total = sum(e[1] for e in est)
            row = [f'{off + k * s:.6f}' if seg else '', us, f'{volt:.3f}',
                   '' if meas is None else f'{meas:.3f}', f'{total:.3f}']
            for i, (p, (fn, cur, rpm)) in enumerate(zip(pwms, est)):
                row += [p, f'{fn:.3f}', f'{cur:.3f}', f'{rpm:.0f}']
                sum_cur[i] += cur
                max_cur[i] = max(max_cur[i], cur)
                max_force[i] = max(max_force[i], abs(fn))
            w.writerow(row)
            n += 1
            sum_est += total
            if meas is not None:
                sum_meas += meas
                n_meas += 1

    print(f'{name}.BIN → {out}（{n} 筆，{n / 10:.0f} 秒'
          + (f'，場次的開機時間範圍外 {dropped} 筆沒輸出' if dropped else '')
          + ('' if seg else '，沒有 ROS 時間') + '）')
    if table.clamped_volt:
        print(f'  有 {table.clamped_volt} 次查表時電壓超出 {table.volts[0]:g}～{table.volts[-1]:g} V，'
              '用最近的那張表', file=sys.stderr)
    if n:
        print('  推進器  平均電流 A  最大電流 A  最大推力 N')
        for i in range(N_MOTORS):
            print(f'  m{i + 1}      {sum_cur[i] / n:9.2f}  {max_cur[i]:9.2f}  {max_force[i]:9.1f}')
        meas_txt = f'{sum_meas / n_meas:.2f} A' if n_meas else '沒有（.BIN 沒有 BAT）'
        print(f'  總電流平均：量到 {meas_txt}，估計（8 顆推進器）{sum_est / n:.2f} A')
    return True


def main():
    ap = argparse.ArgumentParser(description='.BIN → 每顆推進器的推力、電流、轉速（查 T200 性能表估計）')
    ap.add_argument('target', help='場次資料夾（例如 /sessions/20261205_101500），或單一個 .BIN')
    ap.add_argument('--bin', nargs='*', help='場次裡只估這些檔（fc_logs/ 底下的檔名），預設全部')
    ap.add_argument('--segment', type=int, help='指定用 fc_time.csv 的第幾段（同 bin_time.py）')
    ap.add_argument('--all', action='store_true', help='場次的開機時間範圍外的資料也輸出（同 bin_time.py）')
    ap.add_argument('--volt', type=float, default=16.0, help='.BIN 沒有 BAT 時用的電壓（預設 16）')
    args = ap.parse_args()
    table = T200()

    if os.path.isfile(args.target):
        path = args.target
        name = os.path.splitext(os.path.basename(path))[0]
        rcou, bat, _ = read_bin(path)
        out_dir = os.path.join(os.path.dirname(os.path.abspath(path)), name)
        return 0 if estimate(name, rcou, bat, out_dir, None, args.volt, table) else 1

    logdir = os.path.join(args.target, 'fc_logs')
    files = ([os.path.join(logdir, b) for b in args.bin] if args.bin
             else sorted(glob.glob(os.path.join(logdir, '*.BIN'))))
    if not files:
        print(f'{logdir} 底下沒有 .BIN', file=sys.stderr)
        return 1
    tpath = os.path.join(args.target, 'info', 'fc_time.csv')
    segs = load_segments(tpath) if os.path.exists(tpath) else None
    if segs is None:
        print(f'沒有 {tpath}（./fc_logs.sh time 會產生），輸出不帶 ROS 時間', file=sys.stderr)

    fail = 0
    for path in files:
        name = os.path.splitext(os.path.basename(path))[0]
        rcou, bat, att_us = read_bin(path)
        seg = None
        if segs:
            if args.segment:
                seg = next((s for s in segs if int(s['segment']) == args.segment), None)
                counts = []
            else:
                seg, counts = pick_segment(segs, att_us)
            if seg is None:
                print(f'{os.path.basename(path)}：對不到 fc_time.csv 的哪一段（每段的 ATT 筆數 {counts}），'
                      '用 --segment 指定', file=sys.stderr)
                fail += 1
                continue
            if args.all:
                seg = dict(seg, boot_start_s=float('-inf'), boot_end_s=float('inf'))
        out_dir = os.path.join(logdir, name)
        if not estimate(name, rcou, bat, out_dir, seg, args.volt, table):
            fail += 1
    return 1 if fail else 0


if __name__ == '__main__':
    sys.exit(main())
