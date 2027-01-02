#!/usr/bin/env python3
"""測試節點：訂閱 /comms/rx、/comms/flare_order，印出何時收到什麼。在筆電上用 ./run.sh monitor 啟動；
船上是 deploy/up.sh --comms-monitor（c01b_monitor 服務，寫進場次的 comms/），收工後用 c01b_compare.py 比對。

c01b_send.py 在同一台跑的時候，拿它最新的紀錄（logs/send_*.csv）比對，算延遲和漏包；
發送端開始新的一輪，或這裡按 Ctrl-C 時印出統計。每一則也寫進 logs/rx_<時間>.csv，
另外每 5 秒一行 alive，證明這段時間 monitor 開著（一包都沒收到時才分得出是漏掉還是沒在記）。
"""
import csv
import glob
import json
import os
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

import c01b

LOGS = os.environ.get('C01B_LOGS') or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ALIVE_S = 5.0
MAX_DELAY_S = 10.0      # 發送後超過這麼久才收到的，不算同一包


def clock(t):
    return datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]


class Run:
    """一輪發送（一個 send_*.csv）的收包統計。"""

    def __init__(self, path, ports):
        self.path = path
        self.got = {p: {} for p in ports}           # rx1 → {第幾次發送: 延遲}
        self.wrong = dict.fromkeys(ports, 0)        # 收到了，但跟發送的內容對不上

    def sent(self):
        with open(self.path, encoding='utf-8') as f:
            return [(int(r['n']), float(r['time']), r['data_hex']) for r in csv.DictReader(f) if r['data_hex']]

    def match(self, port, t, data_hex):
        """→ (第幾次發送, 延遲, 到目前漏幾包)；對不上是 None。"""
        sent = self.sent()
        for n, t0, data in reversed(sent):
            if data == data_hex and 0 <= t - t0 <= MAX_DELAY_S:
                self.got[port].setdefault(n, t - t0)
                return n, t - t0, sum(1 for m, _, _ in sent if m < n and m not in self.got[port])
        self.wrong[port] += 1
        return None

    def report(self):
        sent = [n for n, _, _ in self.sent()]
        print(f'\n==== {os.path.basename(self.path)}：發了 {len(sent)} 包')
        for p, got in self.got.items():
            lost = [n for n in sent if n not in got]
            d = sorted(got.values())
            delay = f'延遲 {d[0]:.2f}／{d[len(d) // 2]:.2f}／{d[-1]:.2f} s（最小／中位／最大）' if d else '沒收到'
            print(f'  {p}  收到 {len(got)}  漏 {len(lost)}{"（#" + "、#".join(map(str, lost)) + "）" if lost else ""}'
                  f'  內容不對 {self.wrong[p]}  {delay}')
        both = [n for n in sent if not any(n in got for got in self.got.values())]
        print(f'  全部都漏 {len(both)}\n', flush=True)


class Monitor(Node):
    def __init__(self):
        super().__init__('c01b_rx_monitor')
        self.ports = [k for k in c01b.load_ports() if k != 'tx']
        self.started = time.time()
        self.run, self.last = None, {}
        os.makedirs(LOGS, exist_ok=True)
        path = os.path.join(LOGS, datetime.now().strftime('rx_%Y%m%d_%H%M%S.csv'))
        self.file = open(path, 'w', newline='', encoding='utf-8')
        owner = os.stat(LOGS)
        os.chown(path, owner.st_uid, owner.st_gid)  # 容器裡是 root，檔案還給資料夾的主人
        self.csv = csv.writer(self.file)
        self.csv.writerow(['time_serial', 'time_topic', 'port', 'kind', 'text', 'data_hex', 'raw_hex', 'sent_n', 'delay_s'])
        self.create_subscription(String, '/comms/rx', self.on_rx, 100)
        self.create_subscription(String, '/comms/flare_order', self.on_order, LATCHED)
        self.create_timer(0.5, self.find_run)
        self.create_timer(ALIVE_S, self.alive)
        self.alive()
        print(f'等 /comms/rx…　紀錄 {path}', flush=True)

    def alive(self):
        now = f'{time.time():.3f}'
        self.csv.writerow([now, now, '', 'alive', '', '', '', '', ''])
        self.file.flush()

    def find_run(self):
        """發送端開了新的一輪：印出上一輪的統計，從頭算。只看這個節點啟動之後的。"""
        files = sorted(glob.glob(os.path.join(LOGS, 'send_*.csv')))
        if files and (not self.run or files[-1] != self.run.path) and os.path.getmtime(files[-1]) >= self.started:
            self.finish()
            self.run = Run(files[-1], self.ports)

    def on_rx(self, msg):
        now = time.time()
        self.find_run()
        m = json.loads(msg.data)
        port, t = m['port'], m['t']
        hit = self.run.match(port, t, m['hex']) if self.run and m['kind'] in ('text', 'byte') else None
        gap = f'距上一包 {t - self.last[port]:.1f} s' if port in self.last else '第一包'
        self.last[port] = t
        if hit:
            note = f'#{hit[0]}  延遲 {hit[1]:.2f} s  {gap}  漏 {hit[2]}'
        elif m['kind'] in ('text', 'byte'):
            note = f'{gap}{"  ← 跟發送的內容對不上" if self.run else ""}'
        else:
            note = f'{gap}  ← {"封包錯誤或狀態異常" if m["kind"] == "bad" else "不是通訊資料"} [{m["raw"]}]'
        print(f'{clock(t)}  {port}  {m["text"] or m["hex"]:<8}  {note}', flush=True)
        self.csv.writerow([f'{t:.3f}', f'{now:.3f}', port, m['kind'], m['text'], m['hex'], m['raw'],
                           hit[0] if hit else '', f'{hit[1]:.3f}' if hit else ''])
        self.file.flush()

    def on_order(self, msg):
        print(f'{clock(time.time())}  /comms/flare_order = 「{msg.data}」', flush=True)

    def finish(self):
        if self.run:
            self.run.report()


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
