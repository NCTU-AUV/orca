#!/usr/bin/env python3
"""mavproxy ↔ 岸上 QGC 的 UDP 轉送（qgc.sh enable 裝成使用者服務 orca-qgc-relay），只用標準函式庫。

    mavproxy --out=udp:127.0.0.1:14570 ─> 這裡 ─> 有線或 Wi-Fi 廣播 <broadcast>:14550 ─> 筆電的 QGC
                                            <─ QGC 回的封包（送到這台的 14555）─> 轉回 mavproxy

- 廣播：筆電的 IP 是 DHCP 配的，不用先知道；QGC 預設就聽 UDP 14550。
- 收到某台 QGC 的封包後，改成直接送給它（Wi-Fi 廣播用最低速率、不重送，比較容易掉包）；
  它 5 秒沒送東西來（QGC 每秒送 heartbeat）就當它走了，沒有 QGC 時回到廣播。
- 從哪張網卡廣播：有線接著 router（有預設路由）就走有線，否則走 Wi-Fi；環境變數 QGC_IFACE 可以指定。
  DVL 之類直接接在有線孔的裝置沒有預設路由，不會被選到。每 2 秒重看一次，拔插網路線、Wi-Fi 晚連上、換位址都跟得上。
  直接送給 QGC 時由系統的路由決定，兩邊都通時也是有線優先（NetworkManager 給有線的 metric 比較小）。
- 送不出去（Wi-Fi 塞住、都沒連上）就丟掉，不等：等的話 QGC 看到的會是好幾秒前的資料，也會卡住整個轉送。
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
SNDBUF = 32768      # 排隊等送的上限（kernel 會再加倍），正常時約 0.1 秒的量
SIOCGIFBRDADDR = 0x8919
IP_PKTINFO = 8      # Python 3.10 的 socket 沒有這個常數


def log(msg):
    print(msg, flush=True)


def is_wifi(iface):
    return os.path.isdir(f'/sys/class/net/{iface}/wireless')


def broadcast_addr(iface):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        req = struct.pack('256s', iface.encode()[:15])
        return socket.inet_ntoa(fcntl.ioctl(s.fileno(), SIOCGIFBRDADDR, req)[20:24])
    except OSError:  # 介面不在、沒有 IPv4 位址
        return None
    finally:
        s.close()


def find_broadcast():
    """從哪張網卡廣播、廣播位址：(網卡, 位址)，沒有就是 None"""
    want = os.environ.get('QGC_IFACE')
    defaults, subnets = [], []
    with open('/proc/net/route') as f:
        next(f)
        for line in f:
            iface, dest, gateway, flags, _, _, metric, mask = line.split()[:8]
            dest, gateway, flags, mask = (int(x, 16) for x in (dest, gateway, flags, mask))
            if not flags & 1 or (want and iface != want):
                continue
            if dest == mask == 0:
                defaults.append((is_wifi(iface), int(metric), iface, gateway))
            elif gateway == 0:
                subnets.append((iface, dest, mask))
    # 一張網卡可以有好幾個位址（orin 的有線另有 169.254.x.x），要 router 所在的那個網段
    for _, _, iface, gateway in sorted(defaults):
        for i, dest, mask in subnets:
            if i == iface and gateway & mask == dest:
                return iface, socket.inet_ntoa(struct.pack('=L', dest | ~mask & 0xffffffff))
    # 沒有 router 的 Wi-Fi、QGC_IFACE 指定的網卡
    for iface in [want] if want else filter(is_wifi, sorted(os.listdir('/sys/class/net'))):
        addr = broadcast_addr(iface)
        if addr:
            return iface, addr
    return None


def send_broadcast(sock, data, iface, addr):
    # 有線、Wi-Fi 在同一個網段時廣播位址一樣，要指定從哪張網卡出去（struct in_pktinfo）
    pktinfo = struct.pack('i4s4s', socket.if_nametoindex(iface), bytes(4), bytes(4))
    sock.sendmsg([data], [(socket.IPPROTO_IP, IP_PKTINFO, pktinfo)], 0, (addr, GCS_PORT))


def main():
    fc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fc.bind(('127.0.0.1', FC_PORT))
    net = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    net.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    net.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SNDBUF)
    net.setblocking(False)
    net.bind(('0.0.0.0', LOCAL_PORT))

    mavproxy = None  # mavproxy 的來源位址，QGC 的封包送回這裡
    gcs = {}         # QGC 的位址 -> 最後收到的時間
    bcast = None     # (網卡, 廣播位址)
    next_check = 0.0
    log(f'127.0.0.1:{FC_PORT} <-> 0.0.0.0:{LOCAL_PORT} <-> QGC :{GCS_PORT}')

    while True:
        ready, _, _ = select.select([fc, net], [], [], 1.0)
        now = time.monotonic()

        if now >= next_check:
            next_check = now + 2.0
            b = find_broadcast()
            if b != bcast:
                log(f'廣播位址：{b[1]}（{b[0]}）' if b else '有線、Wi-Fi 都沒有 IPv4 位址，先不送')
                bcast = b
            for addr, t in list(gcs.items()):
                if now - t > GCS_TIMEOUT:
                    del gcs[addr]
                    log(f'QGC {addr[0]}:{addr[1]} {GCS_TIMEOUT:.0f} 秒沒消息，移除' + ('' if gcs else '，改回廣播'))

        if fc in ready:
            data, mavproxy = fc.recvfrom(65535)
            try:
                if not gcs and bcast:
                    send_broadcast(net, data, *bcast)
            except OSError:  # 塞住、網路斷了、換位址中
                pass
            for d in gcs:
                try:
                    net.sendto(data, d)
                except OSError:
                    pass

        if net in ready:
            try:
                data, addr = net.recvfrom(65535)
            except OSError:  # 封包損壞，讀的時候已經沒東西了
                continue
            if addr not in gcs:
                log(f'QGC 連上：{addr[0]}:{addr[1]}，改成直接送給它')
            gcs[addr] = now
            if mavproxy:
                fc.sendto(data, mavproxy)


if __name__ == '__main__':
    main()
