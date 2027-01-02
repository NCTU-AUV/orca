"""DYP-C01B 水聲模組的 UART 封包（115200 8N1）與串口設定，收發共用，不碰 ROS。

封包：位址(01) 類型 總長 狀態／參數… 資料 校驗（前面所有 byte 的和 mod 256）

    發  6A  單位元組  01 6A 07 01 FF <1 byte> <校驗>       隊友的紀錄裡有
    發  6E  多位元組  01 6E <總長> 01 FF <資料> <校驗>     2027-01-01 水下實測可用
    收  8A  單位元組的發送回覆（狀態 00 = 正常）
    收  8B  收到單位元組
    收  8E  收到多位元組。總長 5（沒有資料）是開始接收的通知，之後每個 byte 約 0.22 秒才收完。
            發送端的回覆也是 8E（01 8E 06 00 00 95）

校驗只保護模組到電腦這一段：水裡傳錯時，模組照收到的（錯的）內容算校驗，一樣會通過。
封包的例子來自 https://github.com/russelltu/DYP-C01B-Underwater-Localization 的紀錄。
"""
import glob
import os
import time
from collections import namedtuple

import serial
import yaml

BAUD = 115200
SEND_BYTE, SEND_TEXT = 0x6A, 0x6E
ACK_BYTE, RECV_BYTE, RECV_TEXT = 0x8A, 0x8B, 0x8E
TEXT_ACK = bytes.fromhex('018E06000095')
MAX_TEXT = 18                       # 收到的封包最長 23（隊友的程式），扣掉頭 4、校驗 1
LENGTHS = {ACK_BYTE: (6, 6), RECV_BYTE: (6, 6), 0x8C: (11, 11), 0x8D: (13, 13), RECV_TEXT: (5, 23)}
GAP_S = 0.4                         # 封包收到一半停這麼久就丟掉
PORTS_FILE = os.environ.get('C01B_PORTS') or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ports.yaml')

Frame = namedtuple('Frame', 'type status data raw ok')      # ok：校驗正確


def hx(data):
    return data.hex(' ').upper()


def text_of(data):
    """印得出來的 ASCII 就回傳文字，否則空字串。"""
    return data.decode('ascii') if data and all(32 <= b < 127 for b in data) else ''


def packet(command, data):
    body = bytes([0x01, command, 6 + len(data), 0x01, 0xFF]) + data
    return body + bytes([sum(body) % 256])


def send_byte(value):
    return packet(SEND_BYTE, bytes([value]))


def send_text(data):
    if not 1 <= len(data) <= MAX_TEXT:
        raise ValueError(f'長度要 1～{MAX_TEXT} byte，現在 {len(data)}')
    return packet(SEND_TEXT, data)


class Parser:
    """串口的 byte 流 → Frame。封包會被切成幾段、或幾個黏在一起，所以要自己找開頭。"""

    def __init__(self):
        self.buf = bytearray()
        self.last = 0.0

    def feed(self, chunk, now=None):
        now = time.monotonic() if now is None else now
        frames = []
        if self.buf and now - self.last > GAP_S:    # 前一包沒收完就斷了：把剩下的清掉，不要接到新的後面
            self.parse(frames, final=True)
        if chunk:
            self.last = now
            self.buf += chunk
            self.parse(frames)
        return frames

    def parse(self, frames, final=False):
        buf = self.buf
        while len(buf) >= 3:
            low, high = LENGTHS.get(buf[1], (1, 0))
            n = buf[2]
            if buf[0] != 0x01 or not low <= n <= high:
                del buf[0]
                continue
            if len(buf) < n:
                if not final:
                    return
                del buf[0]
                continue
            raw = bytes(buf[:n])
            ok = sum(raw[:-1]) % 256 == raw[-1]
            frames.append(Frame(raw[1], raw[3], raw[4:-1], raw, ok))
            del buf[:n if ok else 1]                # 校驗錯：長度也可能是錯的，只跳過一個 byte 重找
        if final:
            buf.clear()


def flare_order(data):
    """收到的資料是紅黃藍各一次（RBY、R-B-Y，大小寫不拘）就回傳 'R-B-Y'，否則 None。
    只錯一個字母不會變成另一種順序，所以水裡傳錯的會被擋掉。"""
    letters = text_of(data).upper().replace('-', '')
    return '-'.join(letters) if sorted(letters) == ['B', 'R', 'Y'] else None


def load_ports():
    with open(PORTS_FILE, encoding='utf-8') as f:
        return {k: str(v) for k, v in yaml.safe_load(f).items()}


def find_port(name):
    """轉接頭的序號（或裝置路徑）→ 現在的裝置路徑；沒插是 None。"""
    if name.startswith('/'):
        return name if os.path.exists(name) else None
    return next(iter(sorted(glob.glob(f'/dev/serial/by-id/*_{glob.escape(name)}-if*'))), None)


def open_port(path):
    """exclusive：同一個串口被兩個程式打開時，第二個直接報錯（不然兩邊各搶到一半的資料）。"""
    return serial.Serial(path, BAUD, timeout=0, write_timeout=1.0, exclusive=True)
