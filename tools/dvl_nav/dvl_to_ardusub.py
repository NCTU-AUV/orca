#!/usr/bin/env python3
"""把 DVL（Nortek DVL1000）量到的速度送給 ArduSub，讓 EKF 有水平位置，POSHOLD 才進得去。

    python3 tools/dvl_nav/dvl_to_ardusub.py --dvl 192.168.50.2:9002 --fc udpin:127.0.0.1:14552

- 讀 DVL 資料埠的 DF21（二進位的底部追蹤），每筆換成一則 MAVLink 的 VISION_POSITION_DELTA。
- 只收 DVL 的資料，不對它下指令；對飛控也只送這一種訊息，不解鎖、不切模式、不改參數。
- 沒鎖到池底的那幾筆不送。飛控 5 秒收不到就自己停止水平定位，不會拿舊的速度一直算。
- 飛控要先設好 poshold.parm 裡的參數。說明見 README.md。

只用標準函式庫和 pymavlink，不需要 ROS。
"""
import argparse
import dataclasses
import math
import os
import socket
import struct
import sys
import time

SYNC, HEADER_SIZE, FAMILY, ID_DF21 = 0xA5, 10, 0x10, 0x1B
MAX_PAYLOAD = 8192
HEADER = struct.Struct('<BBBBHHH')

PERIOD_S = 0.125            # DVL 設定 8 Hz；第一筆、中斷之後的那一筆用這個當間隔
MAX_GAP_S = 0.5             # 兩筆隔超過這麼久就當作中斷過
MAX_FOM = 0.05              # 品質值（速度的估計誤差，m/s）比這個大就不送。正常約 0.0005，無效是 10
MAX_SPEED = 3.0             # 船跑不到這麼快，超過就是量錯
XY_VALID = 0b11 << 12       # status 的 bit 12、13：X、Y 速度有效
Z1_VALID, Z2_VALID = 1 << 14, 1 << 15


# ---------- DVL 的封包 ----------

def checksum(data):
    """Nortek 的 16-bit checksum：0xB58C 加上每個 little-endian 的 16-bit word，多出來的一個 byte 放高位。"""
    n = len(data) // 2
    total = 0xB58C + sum(struct.unpack_from(f'<{n}H', data))
    if len(data) % 2:
        total += data[-1] << 8
    return total & 0xFFFF


class Stream:
    """TCP 收到的位元組餵進來，拿回完整的 DF21 資料區。封包會被拆開或黏在一起，沒收齊的留到下一次。"""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        self.buf.extend(chunk)
        out = []
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                self.buf.clear()
                return out
            del self.buf[:start]
            if len(self.buf) < HEADER_SIZE:
                return out
            _, size, record, family, length, data_sum, header_sum = HEADER.unpack_from(self.buf)
            if (size != HEADER_SIZE or family != FAMILY or length > MAX_PAYLOAD
                    or checksum(self.buf[:HEADER_SIZE - 2]) != header_sum):
                del self.buf[:1]        # 不是表頭，是剛好等於 0xA5 的內容
                continue
            if len(self.buf) < HEADER_SIZE + length:
                return out
            payload = bytes(self.buf[HEADER_SIZE:HEADER_SIZE + length])
            if checksum(payload) != data_sum:
                del self.buf[:1]
                continue
            del self.buf[:HEADER_SIZE + length]
            if record == ID_DF21:
                out.append(payload)


@dataclasses.dataclass
class BottomTrack:
    clock: float            # DVL 自己的時鐘，當天的秒數
    status: int
    sound_speed: float      # DVL 換算速度時用的聲速 m/s
    temperature: float      # 水溫 °C
    velocity: tuple         # X 前、Y 右、Z1 下、Z2 下 [m/s]。無效時是 -32.768
    fom: tuple              # 同上四個的品質值 [m/s]
    age: float              # 收到時，這個速度是多久以前量的 [s]


def parse(payload):
    """DF21 版本 1 的資料區 → BottomTrack。不是這個版本就回傳 None。"""
    if len(payload) < 196 or payload[0] != 1:
        return None
    hour, minute, second, tick = struct.unpack_from('<3BH', payload, 9)
    status, = struct.unpack_from('<I', payload, 20)
    sound_speed, temperature = struct.unpack_from('<2f', payload, 24)
    return BottomTrack(
        clock=hour * 3600 + minute * 60 + second + tick * 1e-4, status=status,
        sound_speed=sound_speed, temperature=temperature,
        velocity=struct.unpack_from('<4f', payload, 132), fom=struct.unpack_from('<4f', payload, 148),
        age=-struct.unpack_from('<f', payload, 180)[0])


# ---------- 換成飛控要的 ----------

def fresh_water_sound_speed(t):
    """淡水的聲速 [m/s]，t 是水溫 °C（Marczak 1997，0～95 °C）。"""
    return (1.402385e3 + 5.038813 * t - 5.799136e-2 * t ** 2 + 3.287156e-4 * t ** 3
            - 1.398845e-6 * t ** 4 + 2.787860e-9 * t ** 5)


def body_velocity(msg, yaw_deg=0.0, fresh_water=True):
    """船身座標（前、右、下）的速度 [m/s]；這一筆不能用就回傳 None。

    yaw_deg：DVL 相對船頭往右轉了幾度。fresh_water：照水溫修正聲速（DVL 設成固定 1500 時才需要）。
    """
    if msg.status & XY_VALID != XY_VALID:
        return None
    zs = [v for v, bit in zip(msg.velocity[2:], (Z1_VALID, Z2_VALID)) if msg.status & bit]
    if not zs:
        return None
    x, y, z = msg.velocity[0], msg.velocity[1], sum(zs) / len(zs)
    if not all(math.isfinite(v) and abs(v) < MAX_SPEED for v in (x, y, z)):
        return None
    if not max(msg.fom[:2]) < MAX_FOM:
        return None
    k = 1.0
    if fresh_water and 0.0 < msg.temperature < 45.0 and msg.sound_speed > 0:
        k = fresh_water_sound_speed(msg.temperature) / msg.sound_speed
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return k * (c * x - s * y), k * (s * x + c * y), k * z


class Converter:
    """一筆一筆的 BottomTrack → VISION_POSITION_DELTA 的欄位。"""

    def __init__(self, yaw_deg=0.0, fresh_water=True):
        self.yaw_deg, self.fresh_water = yaw_deg, fresh_water
        self.last_clock = None

    def __call__(self, msg):
        gap = None if self.last_clock is None else (msg.clock - self.last_clock) % 86400
        self.last_clock = msg.clock
        v = body_velocity(msg, self.yaw_deg, self.fresh_water)
        if v is None:
            return None
        # 飛控只用「位移 ÷ 時間」，所以時間不用很準，兩邊用同一個就好
        dt = gap if gap and 0.02 < gap <= MAX_GAP_S else PERIOD_S
        return dict(time_delta_usec=round(dt * 1e6), angle_delta=(0.0, 0.0, 0.0),
                    position_delta=tuple(a * dt for a in v), confidence=100.0)


# ---------- 主程式 ----------

def log(text):
    print(time.strftime('%H:%M:%S'), text, flush=True)


def open_dvl(address):
    host, _, port = address.rpartition(':')
    sock = socket.create_connection((host, int(port)), timeout=3)
    sock.settimeout(3)
    return sock


def run(args):
    os.environ['MAVLINK20'] = '1'
    os.environ['MAVLINK_DIALECT'] = 'ardupilotmega'
    from pymavlink import mavutil
    fc = mavutil.mavlink_connection(args.fc, source_system=1, autoreconnect=True,
                                    source_component=mavutil.mavlink.MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY)
    log(f'等飛控（{args.fc}）')
    while fc.recv_match(type='HEARTBEAT', blocking=True, timeout=5) is None:
        log('還沒收到飛控的心跳')
    log('飛控連上了')
    convert = Converter(args.yaw, not args.keep_sound_speed)
    locked, sent, total, report, warned = None, 0, 0, time.monotonic(), False
    while True:
        try:
            sock = open_dvl(args.dvl)
        except OSError as e:
            log(f'連不上 DVL {args.dvl}：{e}，2 秒後重試')
            time.sleep(2)
            continue
        log(f'DVL 連上了（{args.dvl}）')
        stream = Stream()
        try:
            while True:
                chunk = sock.recv(4096)
                if not chunk:
                    raise OSError('DVL 關閉了連線')
                for payload in stream.feed(chunk):
                    msg = parse(payload)
                    if msg is None:
                        continue
                    total += 1
                    delta = convert(msg)
                    if delta is not None:
                        fc.mav.vision_position_delta_send(int(time.time() * 1e6), **delta)
                        sent += 1
                        if not warned and not 0.05 < msg.age < 0.19:
                            warned = True
                            log(f'注意：DVL 的速度晚了 {msg.age * 1e3:.0f} ms，跟 VISO_DELAY_MS 的設定對不上')
                    if (delta is not None) != locked:
                        locked = delta is not None
                        log('有鎖到池底，開始送速度' if locked else '沒鎖到池底，先不送')
                while fc.recv_msg() is not None:        # 飛控送來的用不到，讀掉才不會塞住
                    pass
                if time.monotonic() - report > 10:
                    log(f'最近 {total} 筆，送出 {sent} 筆（{100 * sent / max(total, 1):.0f}%）')
                    sent, total, report = 0, 0, time.monotonic()
        except OSError as e:
            log(f'DVL 斷線：{e or "3 秒沒有資料"}，重連')
        finally:
            sock.close()
            locked = None


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--dvl', default='192.168.50.2:9002', help='DVL 的位址:埠（預設 %(default)s）')
    p.add_argument('--fc', default='udpin:127.0.0.1:14552', help='飛控的 MAVLink，pymavlink 的寫法（預設 %(default)s）')
    p.add_argument('--yaw', type=float, default=0.0, help='DVL 相對船頭往右轉了幾度（預設 0）')
    p.add_argument('--keep-sound-speed', action='store_true', help='不要照淡水、水溫修正聲速')
    try:
        run(p.parse_args())
    except KeyboardInterrupt:
        sys.exit(0)


if __name__ == '__main__':
    main()
