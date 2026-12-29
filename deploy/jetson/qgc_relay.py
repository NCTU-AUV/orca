#!/usr/bin/env python3
"""mavproxy ↔ 岸上 QGC 的 UDP 轉送（qgc.sh enable 裝成使用者服務 orca-qgc-relay），只用標準函式庫。

    mavproxy --out=udp:127.0.0.1:14570 ─> 這裡 ─> 廣播 <broadcast>:14550（Wi-Fi、有線都送）─> 筆電的 QGC
                                            <─ QGC 回的封包（送到這台的 14555）─> 轉回 mavproxy

- 廣播：筆電的 IP 是 DHCP（Wi-Fi）或自動配的 169.254.x.x（網路線），不用先知道；QGC 預設就聽 UDP 14550。
  每張實體網卡（/sys/class/net/*/device，不含 docker、橋接）各送一份，環境變數 QGC_IFACE 可以指定
  （逗號分隔）。位址每 2 秒重讀一次，晚連上、換位址都跟得上；網卡沒有 IPv4 位址時不送。
- 收到某台 QGC 的封包後，改成直接送給它（Wi-Fi 廣播用最低速率、不重送，比較容易掉包）；
  它 15 秒沒送東西來（QGC 每秒送 heartbeat）就當它走了，沒有 QGC 時回到廣播。
  不要調回 5 秒：Jetson 的 USB 網卡偶爾連掉幾秒的封包，5 秒時每 6～13 秒就移除一次 QGC、改回廣播，
  廣播又掉包，QGC 就一直斷線重連（2026-12-12 在 orin2 量到）。
- 有線優先：筆電同時插網路線又連 Wi-Fi 時，QGC 從兩邊都收到廣播、兩邊都回，會變成兩個 QGC 位址。
  有線那邊有 QGC 就只送給有線的，QGC 從 Wi-Fi 回的封包也不轉給飛控（是同一份的重複，轉了指令會送兩次）。
  網路線拔掉 15 秒後自動改走 Wi-Fi。來源屬於哪張網卡用網段判斷，不屬於任何一張的當成 Wi-Fi。
"""
import fcntl
import os
import select
import socket
import struct
import time

FC_PORT = 14570     # mavproxy 送來的
LOCAL_PORT = 14555  # 對網路收發用的埠，QGC 回到這裡
GCS_PORT = 14550    # QGC 聽的埠
GCS_TIMEOUT = 15.0
SIOCGIFADDR = 0x8915
SIOCGIFBRDADDR = 0x8919
SIOCGIFNETMASK = 0x891b


def log(msg):
    print(msg, flush=True)


def net_ifaces():
    if os.environ.get('QGC_IFACE'):
        return [n for n in os.environ['QGC_IFACE'].split(',') if n]
    return sorted(n for n in os.listdir('/sys/class/net') if os.path.exists(f'/sys/class/net/{n}/device'))


def ifreq(iface, req):
    """網卡的 IPv4 位址／廣播位址／遮罩（主要位址那組），沒有就是 None"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        return fcntl.ioctl(s.fileno(), req, struct.pack('256s', iface.encode()[:15]))[20:24]
    except OSError:  # 介面不在、沒有 IPv4 位址
        return None
    finally:
        s.close()


def read_links():
    """{網卡: (位址, 遮罩, 廣播位址, 有線?)}，只列有 IPv4 位址的"""
    links = {}
    for iface in net_ifaces():
        addr, mask, bcast = (ifreq(iface, r) for r in (SIOCGIFADDR, SIOCGIFNETMASK, SIOCGIFBRDADDR))
        if addr and mask and bcast:
            wired = not os.path.isdir(f'/sys/class/net/{iface}/wireless')
            links[iface] = (addr, mask, socket.inet_ntoa(bcast), wired)
    return links


def on_wired(ip, links):
    src = socket.inet_aton(ip)
    for addr, mask, _, wired in links.values():
        if all(a & m == s & m for a, m, s in zip(addr, mask, src)):
            return wired
    return False


def describe(links):
    return '、'.join(f'{b}（{i}，{"有線" if w else "Wi-Fi"}）' for i, (_, _, b, w) in links.items()) or '沒有'


def main():
    fc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fc.bind(('127.0.0.1', FC_PORT))
    net = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    net.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    net.bind(('0.0.0.0', LOCAL_PORT))

    mavproxy = None  # mavproxy 的來源位址，QGC 的封包送回這裡
    gcs = {}         # QGC 的位址 -> [最後收到的時間, 有線?]
    active = []      # 現在直接送的 QGC（有線的優先）
    links = {}
    next_check = 0.0
    log(f'127.0.0.1:{FC_PORT} <-> 0.0.0.0:{LOCAL_PORT} <-> QGC :{GCS_PORT}')

    def pick():
        nonlocal active
        wired = [a for a, (_, w) in gcs.items() if w]
        new = sorted(wired or gcs)
        if new != active:
            if new:
                log('直接送給 ' + '、'.join(f'{a[0]}:{a[1]}（{"有線" if gcs[a][1] else "Wi-Fi"}）' for a in new))
            else:
                log('沒有 QGC，改回廣播')
            active = new

    while True:
        ready, _, _ = select.select([fc, net], [], [], 1.0)
        now = time.monotonic()

        if now >= next_check:
            next_check = now + 2.0
            new_links = read_links()
            if new_links != links:
                log(f'廣播位址：{describe(new_links)}')
                links = new_links
            for addr, (t, _) in list(gcs.items()):
                if now - t > GCS_TIMEOUT:
                    del gcs[addr]
                    log(f'QGC {addr[0]}:{addr[1]} {GCS_TIMEOUT:.0f} 秒沒消息，移除')
            pick()

        if fc in ready:
            data, mavproxy = fc.recvfrom(65535)
            dests = active or [(b, GCS_PORT) for _, _, b, _ in links.values()]
            for d in dests:
                try:
                    net.sendto(data, d)
                except OSError:  # 網路斷了、換位址中
                    pass

        if net in ready:
            data, addr = net.recvfrom(65535)
            if addr not in gcs:
                log(f'QGC 連上：{addr[0]}:{addr[1]}')
                gcs[addr] = [now, on_wired(addr[0], links)]
                pick()
            gcs[addr][0] = now
            if mavproxy and addr in active:
                fc.sendto(data, mavproxy)


if __name__ == '__main__':
    main()
