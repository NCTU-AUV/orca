#!/usr/bin/env python3
"""從 tx 那顆 C01B 發送，直接在筆電上跑，不需要 ROS。

    python3 c01b_send.py --byte 05          # 單位元組（十六進位），指令已確認
    python3 c01b_send.py RBY                # 多位元組，發一次
    python3 c01b_send.py RBY -n 20          # 每 3 秒發一次，共 20 次（-n 0：一直發到 Ctrl-C）
    python3 c01b_send.py --test 50          # 50 包有編號的，量漏包率：A001～A050，下一輪換 B001…

每次發送記在 logs/send_<時間>.csv，rx_monitor 拿它算延遲和漏包。
流程見 docs/c01b.md。岸上（模組不在水裡）只發一兩次看有沒有回覆，不要連續發：換能器在空氣中能不能長時間發射沒有資料。
"""
import argparse
import csv
import glob
import os
import sys
import time
from datetime import datetime

import serial

import c01b

LOGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')


def clock(t):
    return datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]


def is_ack(frame, single):
    return frame.ok and (frame.type == c01b.ACK_BYTE and frame.status == 0 if single else frame.raw == c01b.TEXT_ACK)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    what = ap.add_mutually_exclusive_group(required=True)
    what.add_argument('text', nargs='?', help='要發的文字，例如 RBY')
    what.add_argument('--byte', metavar='HEX', type=lambda s: bytes([int(s, 16)]), help='發單位元組，例如 05')
    what.add_argument('--test', metavar='N', type=int, help='發 N 包有編號的')
    ap.add_argument('-n', type=int, default=1, help='發幾次（預設 1；0 = 一直發）')
    ap.add_argument('--interval', type=float, default=3.0, help='每幾秒發一次（預設 3）')
    a = ap.parse_args()

    count = a.test if a.test else a.n
    single = a.byte is not None
    name = c01b.load_ports()['tx']
    path = c01b.find_port(name)
    if not path:
        sys.exit(f'找不到 tx 的串口（{name}）：轉接頭插了嗎？ls /dev/serial/by-id/')
    try:
        dev = c01b.open_port(path)
    except serial.SerialException as e:
        sys.exit(f'打不開 {path}：{e}')

    os.makedirs(LOGS, exist_ok=True)
    # 每一輪換一個字母：同一次下水測好幾輪時，才分得出收到的是哪一輪的
    letter = chr(ord('A') + len(glob.glob(os.path.join(LOGS, 'send_*.csv'))) % 26)
    log = os.path.join(LOGS, datetime.now().strftime('send_%Y%m%d_%H%M%S_%f.csv'))
    print(f'從 {os.path.realpath(path)} 發送，紀錄 {log}')
    parser, sent, acked = c01b.Parser(), 0, 0
    with dev, open(log, 'x', newline='', encoding='utf-8') as f:
        out = csv.writer(f)
        out.writerow(['n', 'time', 'data_hex'])
        try:
            while count == 0 or sent < count:
                sent += 1
                data = a.byte if single else (f'{letter}{sent:03d}' if a.test else a.text).encode()
                raw = c01b.send_byte(data[0]) if single else c01b.send_text(data)
                t = time.time()
                out.writerow([sent, f'{t:.3f}', c01b.hx(data)])
                f.flush()                           # 先寫再發：rx_monitor 收到時要查得到
                dev.write(raw)
                print(f'{clock(t)}  #{sent}  {c01b.text_of(data) or c01b.hx(data)}  [{c01b.hx(raw)}]', flush=True)
                got, end = False, time.monotonic() + a.interval
                while time.monotonic() < end:
                    for fr in parser.feed(dev.read(256)):
                        ack = not got and is_ack(fr, single)
                        got = got or ack
                        print(f'              {"模組回覆正常" if ack else "模組送來"}  [{c01b.hx(fr.raw)}]', flush=True)
                    if got and sent == count:
                        break
                    time.sleep(0.01)
                acked += got
                if not got:
                    print('              沒有回覆：檢查供電、接線，或這個指令模組不認得', flush=True)
        except KeyboardInterrupt:
            print()
        except (ValueError, serial.SerialException, OSError) as e:
            sys.exit(f'發送中斷：{e}')
    print(f'發了 {sent} 次，模組回覆 {acked} 次')


if __name__ == '__main__':
    main()
