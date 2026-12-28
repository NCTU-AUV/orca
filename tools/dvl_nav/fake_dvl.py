"""假的 DVL：把模擬裡船的真實速度包成跟 DVL1000 一樣的 DF21 封包，從 TCP 送出來。給 poshold_sim.py 用。

特性照 2026-12-12 實機下水的錄影檔（42,283 筆）：
- 8 Hz；送出來的是 143 ms 前的速度；
- 聲速固定用 1500 m/s 換算，22.65 °C 的淡水裡速度會高估約 0.65%；
- 離池底太近會失鎖，失鎖的比例照 LOCK 表；失鎖時速度是 -32.768、品質值是 10。
"""
import random
import socket
import struct
import threading
import time

from dvl_to_ardusub import FAMILY, HEADER_SIZE, ID_DF21, SYNC, checksum, fresh_water_sound_speed

RATE_HZ = 8
AGE_S = 0.143
NOISE = 0.005               # 每筆速度的雜訊（標準差，m/s）
TEMPERATURE = 22.65
SOUND_SPEED = 1500.0
SERIAL = 101345
ALL_VALID, NO_LOCK = 0x200FFFFF, 0x20000000
# (離池底不到幾公尺, 有鎖到的比例)
LOCK = ((0.05, 0.02), (0.10, 0.23), (0.15, 0.56), (0.30, 0.79), (float('inf'), 0.99))


def packet(clock, velocity=None, age=AGE_S, number=SERIAL):
    """一個完整的 DF21 封包（表頭＋資料區）。velocity 是（前、右、下）m/s，None = 沒鎖到池底。"""
    p = bytearray(212)
    whole = int(clock)
    struct.pack_into('<BxI6BH', p, 0, 1, number, 126, 11, 28, whole // 3600 % 24, whole // 60 % 60, whole % 60,
                     int((clock - whole) * 1e4))
    struct.pack_into('<I', p, 20, NO_LOCK if velocity is None else ALL_VALID)
    struct.pack_into('<2f', p, 24, SOUND_SPEED, TEMPERATURE)
    if velocity is None:
        v, fom = (-32.768,) * 4, (10.0,) * 4
    else:
        k = SOUND_SPEED / fresh_water_sound_speed(TEMPERATURE)
        x, y, z = (a * k for a in velocity)
        v, fom = (x, y, z, z), (0.0007, 0.0007, 0.0003, 0.0003)
    struct.pack_into('<4f4f', p, 132, *v, *fom)
    struct.pack_into('<4f', p, 180, *(-age,) * 4)
    head = struct.pack('<BBBBHH', SYNC, HEADER_SIZE, ID_DF21, FAMILY, len(p), checksum(p))
    return head + struct.pack('<H', checksum(head)) + bytes(p)


class FakeDvl:
    """truth(t)：回傳 t 時（time.monotonic）DVL 所在位置的（前、右、下）速度和離池底幾公尺，還沒有就回傳 None。"""

    def __init__(self, truth, seed=0, age=AGE_S):
        self.truth, self.age, self.random = truth, age, random.Random(seed)
        self.locked = True              # 設成 False 就一直失鎖
        self.lock_ratio = None          # 設成 0～1 就不看離池底多遠，固定用這個比例
        self.server = socket.create_server(('127.0.0.1', 0))
        self.address = '127.0.0.1:%d' % self.server.getsockname()[1]
        threading.Thread(target=self.serve, daemon=True).start()

    def lock(self, altitude):
        if not self.locked:
            return False
        ratio = self.lock_ratio
        if ratio is None:
            ratio = next(r for limit, r in LOCK if altitude < limit)
        return self.random.random() < ratio

    def serve(self):
        while True:
            conn, _ = self.server.accept()
            try:
                conn.sendall(b'\r\nNortek %d Data Interface\r\n' % SERIAL)
                due = time.monotonic()
                while True:
                    due += 1 / RATE_HZ
                    time.sleep(max(0.0, due - time.monotonic()))
                    now = self.truth(time.monotonic() - self.age)
                    if now is None:
                        continue
                    velocity, altitude = now
                    if self.lock(altitude):
                        v = [a + self.random.gauss(0, NOISE) for a in velocity]
                    else:
                        v = None
                    conn.sendall(packet(time.time() % 86400, v, self.age))
            except OSError:
                pass
            finally:
                conn.close()
