#!/usr/bin/env python3
"""船上收到的時間（up.sh --comms-monitor 的紀錄）跟這台發送的時間比對，算每一輪的漏包。不需要 ROS。

    ../../deploy/logs.sh                 # 先把船上的紀錄拉回來
    python3 c01b_compare.py              # 最近一個有水下通訊紀錄的場次，對 logs/ 裡所有的發送紀錄
    python3 c01b_compare.py <rx_….csv>… [--send <send_….csv>…]    # 自己指定

兩台電腦的時鐘不一定一樣：拿內容相同的「收到 − 發送」，找最多包一致的時間差，當作時鐘差＋傳輸延遲
（兩個分不開，所以這裡不列延遲）。一輪要在 monitor 開著的時候發才會算。
每一包的對照寫進 rx 紀錄旁邊的 compare_<時間>.csv，時間都換成這台的時鐘。
"""
import argparse
import csv
import glob
import os
import sys
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
SESSIONS = os.path.join(HERE, '..', '..', 'deploy', 'jetson', 'logs', 'session')
WINDOW_S = 1.5      # 時間差在這個範圍內算同一包（發送間隔預設 3 秒）
ALIVE_S = 5.0       # rx_monitor 每隔這麼久寫一行 alive


def read(path):
    with open(path, encoding='utf-8') as f:
        return [r for r in csv.DictReader(f) if None not in r.values()]     # 斷電時最後一行可能只寫到一半


def clock(t):
    return datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]


def find_offset(sent, got):
    """→ (收到 − 發送的時間差, 對得上幾包)。一樣多的時候選時鐘差比較小的。"""
    diffs = sorted(t1 - t0 for t0, data in sent for t1, d in got if d == data)
    best, start = (0, 0.0, 0.0), 0
    for end, d in enumerate(diffs):
        while d - diffs[start] > WINDOW_S:
            start += 1
        middle = diffs[(start + end) // 2]
        best = max(best, (end - start + 1, -abs(middle), middle))
    return best[2], best[0]


def ranges(numbers):
    """[4, 9, 10, 11] → '#4、#9～#11'，順便算最長連續幾個。"""
    groups = []
    for n in numbers:
        if groups and n == groups[-1][1] + 1:
            groups[-1][1] = n
        else:
            groups.append([n, n])
    return ('、'.join(f'#{a}' if a == b else f'#{a}～#{b}' for a, b in groups),
            max((b - a + 1 for a, b in groups), default=0))


def newest_session():
    files = glob.glob(os.path.join(SESSIONS, '*', 'comms', 'rx_*.csv'))
    if not files:
        sys.exit('沒有船上的紀錄：先 deploy/up.sh --comms-monitor 測，再用 deploy/logs.sh 拉回來')
    last = max(os.path.dirname(f) for f in files)
    return sorted(f for f in files if os.path.dirname(f) == last)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('rx', nargs='*', help='船上的 rx_*.csv')
    ap.add_argument('--send', nargs='+', help='發送的 send_*.csv（預設 logs/ 裡全部）')
    a = ap.parse_args()
    rx_files = a.rx or newest_session()
    send_files = a.send or sorted(glob.glob(os.path.join(HERE, 'logs', 'send_*.csv')))

    got, covered = [], []                   # 收到的 (時間, 內容)；monitor 開著的時段
    for path in rx_files:
        rows = read(path)
        if rows:
            covered.append((float(rows[0]['time_serial']), float(rows[-1]['time_serial']) + ALIVE_S))
        got += [(float(r['time_serial']), r['data_hex']) for r in rows if r['kind'] in ('text', 'byte')]
    runs = [(p, [(int(r['n']), float(r['time']), r['data_hex']) for r in read(p)]) for p in send_files]
    offset, agree = find_offset([(t, d) for _, run in runs for _, t, d in run], got)

    print('船上的紀錄：' + '、'.join(os.path.relpath(p) for p in rx_files))
    if agree:
        print(f'時間差（船的時鐘 − 這台的時鐘 ＋ 傳輸延遲）：{offset:.1f} 秒，{agree} 包一致')
        if agree < 5:
            print('  對得上的太少，時間差不一定可靠')
    else:
        print('一包都對不上，當作兩台時鐘一樣')

    used, table = set(), []
    counted = []
    for path, run in runs:
        name = os.path.basename(path)
        run = [(n, t, d) for n, t, d in run if any(s <= t + offset <= e for s, e in covered)]
        if not run:
            if a.send:
                print(f'\n{name}　略過：發送的時候船上沒有在記')
            continue
        lost = []
        for n, t, data in run:
            hit = next((i for i, (t1, d) in enumerate(got)
                        if i not in used and d == data and abs(t1 - t - offset) <= WINDOW_S), None)
            if hit is None:
                lost.append(n)
            else:
                used.add(hit)
            table.append([name, n, data, clock(t), '' if hit is None else clock(got[hit][0] - offset),
                          '漏' if hit is None else '收到'])
        counted.append((name, run, lost))

    for name, run, lost in counted:
        # 這一輪期間收到、但對不到任何一包的：水裡傳錯
        begin, end = run[0][1] + offset - WINDOW_S, run[-1][1] + offset + WINDOW_S
        wrong = sum(1 for i, (t, _) in enumerate(got) if i not in used and begin <= t <= end)
        text, longest = ranges(lost)
        ok = len(run) - len(lost)
        print(f'\n{name}（{clock(run[0][1])[:8]} 起）　發 {len(run)}　收到 {ok}（{ok / len(run):.0%}）　'
              f'最長連續漏 {longest}　傳錯 {wrong}')
        if lost:
            print(f'  漏：{text}')
    if not counted:
        sys.exit('\n沒有一輪是在船上有在記的時候發的')

    first = rx_files[0]
    out = os.path.join(os.path.dirname(first), os.path.basename(first).replace('rx_', 'compare_', 1))
    with open(out, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['run', 'n', 'data_hex', 'sent', 'received_minus_offset', 'result'])
        w.writerows(table)
    print(f'\n每一包的對照：{os.path.relpath(out)}')


if __name__ == '__main__':
    main()
