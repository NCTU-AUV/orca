#!/usr/bin/env python3
"""用 MAVFTP 列出、下載飛控 SD 卡上的 DataFlash 紀錄（/APM/LOGS/*.BIN）。
deploy/lib/session.sh 呼叫（down.sh、teleop.sh、fc_logs.sh），平常不用手動跑。兩種跑法：

    # RPi（deploy/laptop）：deploy/rpi-relay/deploy.sh 複製到 RPi 的 ~/workspace/fc-logs/，筆電經 ssh 呼叫
    ~/mavproxy-venv/bin/python ~/workspace/fc-logs/fc_logs.py list
    ~/mavproxy-venv/bin/python ~/workspace/fc-logs/fc_logs.py get <目的資料夾> <編號>...
    # Jetson（deploy/jetson）：在 fc_adapter 容器裡跑，直接開飛控 USB 的第二個序列埠（if02）
    python3 /orca/tools/fc_logs/fc_logs.py --device /dev/serial/by-id/usb-AET_..._-if02 list

- --device 是 pymavlink 的連線字串。預設 udpin:127.0.0.1:14551：RPi 上 mavproxy.service 的
  --out=udp:127.0.0.1:14551（原本給 RPi 上的 mavros，那個容器停用後沒人用）。同一時間只能有一個程式綁這個埠。
  Jetson 上 mavros 佔著 if00，所以用 if02（飛控的另一個 MAVLink 通道），不跟 mavros 搶。
  同一個序列埠同一時間也只能有一個程式開，所以兩個指令不能同時跑。
- RPi 上用 mavproxy-venv 的 pymavlink，Jetson 用 orca-base 映像裡的（docker/base.Dockerfile）。
  2026-11-19 經 RPi 實測約 420 KiB/s，跟 LOG_REQUEST_DATA（約 370 KiB/s）差不多，兩種下載的檔逐位元組相同。
- 飛控解鎖時拒絕下載：ArduPilot 解鎖時本來就不給下載 log，而且下載會佔用 USB 的頻寬。
- 上鎖後 15 秒內飛控還在寫（ArduPilot 上鎖後會多記 15 秒），所以先等要下載的檔大小 2 秒內不變
  （最多 30 秒）再下載，免得拉到寫一半的檔。
- 先寫成 <編號>.BIN.part，下載成功才改名，目的資料夾裡的 .BIN 一定是完整的。
- stdout：list 每行「編號 大小」，get 每行「編號 大小 秒數」。其他訊息、錯誤在 stderr。
"""
import argparse
import logging
import os
import re
import sys
import time

from pymavlink import mavutil
from pymavlink.mavftp import MAVFTP, FtpError, MAVFTPSettings

DEVICE = 'udpin:127.0.0.1:14551'
LOG_DIR = '/APM/LOGS'
BAUD = 115200     # 序列埠才用得到；USB CDC 不看鮑率
FC_SYS, FC_COMP = 1, 1
# mavros 是 255/240，用別的 component，MAVFTP 只收發給自己的回覆
SRC_SYS, SRC_COMP = 255, 191
# 列檔的總時限。飛控每頁只回約 10 個檔，而且越後面的頁越慢：2026-12-29 實測 262 個檔要 21 秒，
# pymavlink 預設的 5 秒不夠。飛控真的沒回應時，MAVFTP 的閒置偵測（idle_detection_time）會先結束，不會等滿
LIST_TIMEOUT = 90.0


class LogFTP(MAVFTP):
    """cmd_list 沒有參數可以改時限，在這裡換掉。"""

    def process_ftp_reply(self, operation_name, timeout=5):
        if operation_name == 'ListDirectory':
            timeout = LIST_TIMEOUT
        return super().process_ftp_reply(operation_name, timeout)


def connect(device):
    """連上飛控，回傳 (連線, 是否解鎖)。"""
    m = mavutil.mavlink_connection(device, baud=BAUD, source_system=SRC_SYS, source_component=SRC_COMP)
    end = time.time() + 10
    while time.time() < end:
        hb = m.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
        if hb and hb.get_srcSystem() == FC_SYS and hb.get_srcComponent() == FC_COMP:
            m.target_system, m.target_component = FC_SYS, FC_COMP
            return m, bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    sys.exit(f'10 秒內沒收到飛控的心跳（{device}）：飛控有接上嗎？RPi 的話 mavproxy.service 有在跑嗎？'
             '（或另一個 fc_logs.py 正在用同一個埠）')


def list_logs(ftp, log_dir):
    ret = ftp.cmd_list([log_dir])
    if ret.error_code != FtpError.Success:
        sys.exit(f'列不出 {log_dir}（{ret.error_code.name}）')
    logs = [(int(e.name[:8]), e.size_b) for e in ftp.list_result
            if not e.is_dir and re.fullmatch(r'\d{8}\.BIN', e.name)]
    return sorted(logs)


def wait_stable(ftp, log_dir, nums, timeout=30.0):
    prev = None
    end = time.time() + timeout
    while True:
        sizes = {n: s for n, s in list_logs(ftp, log_dir) if n in nums}
        if sizes == prev:
            return
        if time.time() > end:
            print(f'{timeout:.0f} 秒內檔案大小還在變，照樣下載', file=sys.stderr)
            return
        prev = sizes
        time.sleep(2.0)


def main():
    ap = argparse.ArgumentParser(description='列出、下載飛控的 .BIN')
    ap.add_argument('--device', default=DEVICE, help=f'pymavlink 的連線字串（預設 {DEVICE}）')
    ap.add_argument('--log-dir', default=LOG_DIR, help=f'飛控上的 log 資料夾（預設 {LOG_DIR}；SITL 是 logs）')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('list', help='列出 SD 卡上的 .BIN')
    g = sub.add_parser('get', help='下載 .BIN')
    g.add_argument('dest', help='存到這個資料夾')
    g.add_argument('nums', type=int, nargs='+', help='log 編號（檔名的數字）')
    args = ap.parse_args()

    logging.basicConfig(level=logging.WARNING, format='%(message)s')   # pymavlink 的 INFO 太多
    m, armed = connect(args.device)
    if args.cmd == 'get' and armed:
        sys.exit('飛控解鎖中，不下載。上鎖後再試')
    # 跟 MAVFTP 的預設一樣，只把 burst_read_size 從 80 加到上限 239：實測 1.5 MB 的檔 5.4 s → 3.7 s
    settings = MAVFTPSettings([
        ('debug', int, 0), ('pkt_loss_tx', int, 0), ('pkt_loss_rx', int, 0), ('max_backlog', int, 5),
        ('burst_read_size', int, 239), ('write_size', int, 80), ('write_qsize', int, 5),
        ('idle_detection_time', float, 3.7), ('read_retry_time', float, 1.0), ('retry_time', float, 0.5),
    ])
    ftp = LogFTP(m, target_system=FC_SYS, target_component=FC_COMP, settings=settings)

    if args.cmd == 'list':
        for num, size in list_logs(ftp, args.log_dir):
            print(num, size)
        return 0

    os.makedirs(args.dest, exist_ok=True)
    wait_stable(ftp, args.log_dir, set(args.nums))
    fail = 0
    for num in args.nums:
        local = os.path.join(args.dest, f'{num:08d}.BIN')
        part = local + '.part'
        t0 = time.time()
        ftp.cmd_get([f'{args.log_dir}/{num:08d}.BIN', part])
        # timeout=0：不限總時間（大檔要好幾分鐘），卡住由 MAVFTP 自己的閒置偵測處理
        ret = ftp.process_ftp_reply('get', timeout=0)
        if ret.error_code != FtpError.Success or not os.path.exists(part):
            print(f'{num:08d}.BIN 下載失敗（{ret.error_code.name}）', file=sys.stderr)
            if os.path.exists(part):
                os.remove(part)
            fail += 1
            continue
        os.replace(part, local)
        print(num, os.path.getsize(local), f'{time.time() - t0:.1f}', flush=True)
    m.close()
    return 1 if fail else 0


if __name__ == '__main__':
    sys.exit(main())
