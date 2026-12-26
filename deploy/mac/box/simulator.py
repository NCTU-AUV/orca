#!/usr/bin/env python3
"""Mac 的 simulator 容器：叫 macOS 開 Gazebo、ArduSub（host/supervisor.py），自己跑 mavproxy。

代替 sim/start.sh。對其他服務來說沒有差別：MAVLink 一樣送到本機 UDP 14551（mavros）、14550（QGroundControl，
在 macOS 上），輸出一樣有飛控的訊息（mission.sh 等「MAG0 initial yaw alignment complete」）。
模擬、mavproxy 任何一個結束，容器就結束；容器結束，macOS 上的模擬就關掉。
"""
import json
import os
import signal
import socket
import subprocess
import sys
import threading

HOST = 'host.docker.internal'
PORT = int(os.environ.get('ORCA_MAC_PORT', '5790'))


def main():
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    try:
        s = socket.create_connection((HOST, PORT), 10)
    except OSError as e:
        sys.exit(f'連不到 macOS 上的 supervisor（{e}）。請用 deploy/up.sh sim 或 deploy/mission.sh sim 啟動')
    s.settimeout(None)
    s.sendall(json.dumps({
        'cmd': 'sim', 'world': os.environ['WORLD'], 'underwater': os.environ.get('UNDERWATER', '1'),
        'gui': os.environ.get('MAC_GUI', '0'), 'gz_ip': os.environ['ORCA_HOST_IP'],
        'gz_partition': os.environ['GZ_PARTITION']}).encode() + b'\n')
    proxy = None
    try:
        for line in s.makefile('r', errors='replace'):
            if line.strip() != '@READY':
                print(line, end='', flush=True)
                continue
            os.makedirs('/logs/mavproxy', exist_ok=True)
            qgc = socket.gethostbyname(HOST)
            # 參數同 sim/start.sh，只差飛控、QGC 在 macOS 上
            proxy = subprocess.Popen(
                ['mavproxy.py', f'--master=tcp:{HOST}:5760', f'--out=udp:{qgc}:{os.environ.get("QGC_PORT", "14550")}',
                 f'--out=udp:127.0.0.1:{os.environ.get("MAVROS_PORT", "14551")}', '--daemon', '--non-interactive'],
                cwd='/logs/mavproxy')
            # mavproxy 結束就關掉連線，讓上面的 for 跳出來
            threading.Thread(target=lambda: (proxy.wait(), s.shutdown(socket.SHUT_RDWR)), daemon=True).start()
    finally:
        if proxy and proxy.poll() is None:
            proxy.terminate()
            proxy.wait()
    sys.exit('模擬結束了')


if __name__ == '__main__':
    main()
