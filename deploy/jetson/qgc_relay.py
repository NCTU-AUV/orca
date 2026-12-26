#!/usr/bin/env python3
"""mavproxy ↔ 岸上 QGC 的 UDP 轉送（qgc.sh enable 裝成使用者服務 orca-qgc-relay），只用標準函式庫。

    mavproxy --out=udp:127.0.0.1:14570 ─> 這裡 ─> Wi-Fi 廣播 <broadcast>:14550 ─> 筆電的 QGC
                                            <─ QGC 回的封包（送到這台的 14555）─> 轉回 mavproxy

- 廣播：筆電在 Wi-Fi 上的 IP 是 DHCP 配的，不用先知道；QGC 預設就聽 UDP 14550。
- 收到某台 QGC 的封包後，改成直接送給它（Wi-Fi 廣播用最低速率、不重送，比較容易掉包）；
  它 5 秒沒送東西來（QGC 每秒送 heartbeat）就當它走了，沒有 QGC 時回到廣播。
- Wi-Fi 介面自動找（/sys/class/net/*/wireless），環境變數 QGC_IFACE 可以指定。廣播位址每 2 秒重讀一次，
  Wi-Fi 晚連上、換位址都跟得上；Wi-Fi 沒連上時封包直接丟掉。
"""
import fcntl
import os
import select
import socket
import struct
import time

FC_PORT = 14570     # mavproxy 送來的
LOCAL_PORT = 14555  # 對 Wi-Fi 收發用的埠，QGC 回到這裡
GCS_PORT = 14550    # QGC 聽的埠
GCS_TIMEOUT = 5.0
SIOCGIFBRDADDR = 0x8919


def log(msg):
    print(msg, flush=True)


def wifi_iface():
    if os.environ.get('QGC_IFACE'):
        return os.environ['QGC_IFACE']
    for name in sorted(os.listdir('/sys/class/net')):
        if os.path.isdir(f'/sys/class/net/{name}/wireless'):
            return name
    return None


def broadcast_addr(iface):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        req = struct.pack('256s', iface.encode()[:15])
        return socket.inet_ntoa(fcntl.ioctl(s.fileno(), SIOCGIFBRDADDR, req)[20:24])
    except OSError:  # 介面不在、沒有 IPv4 位址
        return None
    finally:
        s.close()


def main():
    fc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fc.bind(('127.0.0.1', FC_PORT))
    net = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    net.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    net.bind(('0.0.0.0', LOCAL_PORT))

    mavproxy = None  # mavproxy 的來源位址，QGC 的封包送回這裡
    gcs = {}         # QGC 的位址 -> 最後收到的時間
    bcast = None
    next_check = 0.0
    log(f'127.0.0.1:{FC_PORT} <-> 0.0.0.0:{LOCAL_PORT} <-> QGC :{GCS_PORT}')

    while True:
        ready, _, _ = select.select([fc, net], [], [], 1.0)
        now = time.monotonic()

        if now >= next_check:
            next_check = now + 2.0
            iface = wifi_iface()
            b = broadcast_addr(iface) if iface else None
            if b != bcast:
                log(f'廣播位址：{b}（{iface}）' if b else f'Wi-Fi 沒有 IPv4 位址（{iface}），先不送')
                bcast = b
            for addr, t in list(gcs.items()):
                if now - t > GCS_TIMEOUT:
                    del gcs[addr]
                    log(f'QGC {addr[0]}:{addr[1]} {GCS_TIMEOUT:.0f} 秒沒消息，移除' + ('' if gcs else '，改回廣播'))

        if fc in ready:
            data, mavproxy = fc.recvfrom(65535)
            dests = list(gcs) or ([(bcast, GCS_PORT)] if bcast else [])
            for d in dests:
                try:
                    net.sendto(data, d)
                except OSError:  # Wi-Fi 斷了、換位址中
                    pass

        if net in ready:
            data, addr = net.recvfrom(65535)
            if addr not in gcs:
                log(f'QGC 連上：{addr[0]}:{addr[1]}，改成直接送給它')
            gcs[addr] = now
            if mavproxy:
                fc.sendto(data, mavproxy)


if __name__ == '__main__':
    main()
