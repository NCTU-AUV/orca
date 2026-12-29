#!/usr/bin/env python3
"""假的 DVL：開一個 TCP 埠，照 Nortek DVL 資料埠的格式送 DF21，給沒有 DVL 時測 dvl_node 和下游用。

送的是實機錄下來的一筆 DF21（src/orca_dvl/test/data/jetson_burst.bin 的最後一筆：靜置水中、有鎖到底部），
只改壓力欄位再重算 checksum，其他欄位（序號 101345、溫度、四束距離）照舊。連上時先送歡迎字串，跟實機一樣。

用法：
  python3 tools/dvl/fake_dvl.py                          # 127.0.0.1:9002，8 Hz，深度固定 0.30 m
  python3 tools/dvl/fake_dvl.py --depth 0.5 --wave 0.1 20    # 0.5 m 上下 0.1 m、週期 20 秒的正弦
  python3 tools/dvl/fake_dvl.py --burst 2 5              # 送 2 秒、停 5 秒（停之前送 CONFIRM、OK），
                                                         # 模擬 DVL 收到中斷指令後斷斷續續的樣子
  ros2 run orca_dvl dvl_node --ros-args -p host:=127.0.0.1 -p port:=9002

深度換算成壓力用淡水 997 kg/m³（dvl_node 的預設）。一次只服務一個連線，斷了等下一個。Ctrl-C 結束。
"""
import argparse
import math
import os
import socket
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
try:
    import orca_dvl.df21
except ImportError:         # 沒裝 orca_dvl：在 repo 裡直接跑，或容器的映像還沒重 build（src 掛在 /opt/orca_ws/src）
    for root in (os.path.join(HERE, '..', '..', 'src', 'orca_dvl'), '/opt/orca_ws/src/orca_dvl'):
        if os.path.isdir(root):
            sys.path.insert(0, root)
            break
from orca_dvl import df21
from orca_dvl.df21 import ID_DF21, Stream, checksum, depth_m

CAPTURE = os.path.join(os.path.dirname(os.path.abspath(df21.__file__)), '..', 'test', 'data', 'jetson_burst.bin')
WELCOME = b'\r\nNortek 101345 Data Interface\r\n'


def template(path):
    with open(path, 'rb') as f:
        records = [v[1] for k, v in Stream().feed(f.read()) if k == 'record' and v[0] == ID_DF21]
    return bytearray(records[-1])


def packet(payload):
    head = struct.pack('<BBBBHH', 0xA5, 10, ID_DF21, 0x10, len(payload), checksum(payload))
    return head + struct.pack('<H', checksum(head)) + payload


def serve(conn, args, payload):
    conn.sendall(WELCOME)
    bar_per_m = 1.0 / depth_m(1.0)
    start = time.monotonic()
    n = 0
    while True:
        t = n / args.rate
        if args.burst and t % sum(args.burst) >= args.burst[0]:
            off_end = (t // sum(args.burst) + 1) * sum(args.burst)
            conn.sendall(b'CONFIRM\r\nOK\r\n')
            n = math.ceil(off_end * args.rate)
            time.sleep(max(0.0, start + n / args.rate - time.monotonic()))
            continue
        depth = args.depth
        if args.wave:
            depth += args.wave[0] * math.sin(2 * math.pi * t / args.wave[1])
        struct.pack_into('<f', payload, 32, max(0.0, depth) * bar_per_m)    # 實機的壓力不會是負的
        conn.sendall(packet(bytes(payload)))
        n += 1
        time.sleep(max(0.0, start + n / args.rate - time.monotonic()))


def main():
    ap = argparse.ArgumentParser(description='假的 Nortek DVL 資料埠（DF21）')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=9002)
    ap.add_argument('--rate', type=float, default=8.0, help='每秒幾筆（實機是 8）')
    ap.add_argument('--depth', type=float, default=0.30, help='深度 [m]')
    ap.add_argument('--wave', type=float, nargs=2, metavar=('AMP', 'PERIOD'), help='疊一個正弦：振幅 [m]、週期 [s]')
    ap.add_argument('--burst', type=float, nargs=2, metavar=('ON', 'OFF'), help='送 ON 秒、停 OFF 秒')
    ap.add_argument('--capture', default=CAPTURE, help='拿哪個擷取檔的最後一筆 DF21 當範本')
    args = ap.parse_args()

    payload = template(args.capture)
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.host, args.port))
    server.listen(1)
    print(f'假的 DVL 在 {args.host}:{args.port}，{args.rate:g} Hz，深度 {args.depth:.2f} m', flush=True)
    try:
        while True:
            conn, peer = server.accept()
            print(f'{peer[0]}:{peer[1]} 連上', flush=True)
            try:
                with conn:
                    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    serve(conn, args, payload)
            except OSError:
                print('連線斷了，等下一個', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == '__main__':
    main()
