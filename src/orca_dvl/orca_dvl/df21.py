"""Nortek DVL 的資料串流：切封包、解 DF21（底部追蹤）、壓力換算深度。這個檔案不 import ROS，可以單獨測。

DVL 的 TCP 資料埠（9002）是位元組串流，裡面有三種東西：
- 文字行：連上時的歡迎字串（`Nortek <序號> Data Interface`），以及儀器收到中斷指令時印的 `CONFIRM`、`OK`；
- 二進位封包：10 bytes 的表頭 + 資料區，表頭和資料區各有一個 16-bit checksum；
- DF21（record ID 0x1B）是底部追蹤，資料區 212 bytes；啟動量測時還會先送一筆設定字串（ID 0xA0）。

封包表頭（little-endian）：
  0 sync 0xA5｜1 表頭長度（10）｜2 record ID｜3 family（0x10）｜4-5 資料區長度｜6-7 資料區 checksum｜8-9 表頭 checksum

DF21 版本 1 的資料區（偏移從資料區起點算，little-endian；出處是 Nortek DVL Integrator's Guide）：
  0 版本｜2 序號 u32｜6 年（1900 起算）、月（0 起算）、日、時、分、秒｜12 100 微秒 u16｜16 error u32｜20 status u32
  24 聲速 f32 [m/s]｜28 溫度 f32 [°C]｜32 壓力 f32 [bar]
  36 四束的速度｜52 四束到底部的垂直距離｜68 四束的 FOM｜132 X、Y、Z1、Z2 速度｜148 X、Y、Z1、Z2 的 FOM
序號、時間、聲速、溫度、壓力用實機（序號 101345）的擷取檔對過（test/data/）。四束的距離讀值合理（靜置水中
0.5～0.7 m），還沒用尺對過；速度只確認過無效時是 -32.768，方向和正負號還沒驗證。

壓力是 bar，而且已經扣掉儀器裡存的壓力偏移（GETUSER 的 POFF，dbar；網頁 Instrument Settings 的 Pressure Offset）。
偏移是原廠預設的 9.5 時，水面的讀值約 0.06～0.08 bar（大氣壓 - 偏移），不是 0。偏移比當下的大氣壓大時，
水面附近算出來是負的，儀器輸出 0（實機在偏移 10.30 時整段都是 0.0000，沒有雜訊），深度在那段沒有反應。
"""
import dataclasses
import struct

SYNC = 0xA5
HEADER_SIZE = 10
FAMILY = 0x10
ID_DF21 = 0x1B
ID_STRING = 0xA0
MAX_PAYLOAD = 8192          # 設定字串那筆約 3.6 kB；再大就當成是雜訊剛好通過表頭檢查
MAX_TEXT = 256
INVALID_VELOCITY = -32.0    # 無效的速度是 -32.768

HEADER = struct.Struct('<BBBBHHH')


def checksum(data):
    """Nortek 的 16-bit checksum：0xB58C 加上每個 little-endian 的 16-bit word；多出來的一個 byte 放高位。"""
    total = 0xB58C
    words = len(data) // 2
    if words:
        total += sum(struct.unpack_from(f'<{words}H', data))
    if len(data) % 2:
        total += data[-1] << 8
    return total & 0xFFFF


def depth_m(pressure_bar, density=997.0, gravity=9.80665):
    """壓力（bar，相對壓力）換算成水深 [m]。淡水 997 kg/m³ 時 1 dbar 約 1.023 m。"""
    return pressure_bar * 1e5 / (density * gravity)


@dataclasses.dataclass
class Df21:
    version: int
    serial: int
    device_time: tuple          # (年, 月, 日, 時, 分, 秒, 微秒)，儀器自己的時鐘，沒有跟主機同步
    error: int
    status: int
    sound_speed: float          # m/s
    temperature: float          # °C
    pressure: float             # bar（已扣掉儀器的壓力偏移）
    beam_velocity: tuple = ()   # 以下只有版本 1 才解
    beam_distance: tuple = ()   # m，到底部的垂直距離；沒有鎖到底部時是 0
    beam_fom: tuple = ()
    velocity: tuple = ()        # X、Y、Z1、Z2 [m/s]；無效時是 -32.768
    fom: tuple = ()

    def depth(self, density=997.0, gravity=9.80665):
        return depth_m(self.pressure, density, gravity)

    def altitudes(self):
        """有鎖到底部的那幾束的距離 [m]。"""
        return [d for d in self.beam_distance if d > 0.0]


def parse_df21(payload):
    """DF21 的資料區 → Df21；太短回傳 None。"""
    if len(payload) < 36:
        return None
    year, month, day, hour, minute, second, tick = struct.unpack_from('<6BH', payload, 6)
    error, status = struct.unpack_from('<II', payload, 16)
    sound_speed, temperature, pressure = struct.unpack_from('<3f', payload, 24)
    msg = Df21(version=payload[0], serial=struct.unpack_from('<I', payload, 2)[0],
               device_time=(1900 + year, month + 1, day, hour, minute, second, tick * 100),
               error=error, status=status, sound_speed=sound_speed,
               temperature=temperature, pressure=pressure)
    if msg.version == 1 and len(payload) >= 164:
        msg.beam_velocity = struct.unpack_from('<4f', payload, 36)
        msg.beam_distance = struct.unpack_from('<4f', payload, 52)
        msg.beam_fom = struct.unpack_from('<4f', payload, 68)
        msg.velocity = struct.unpack_from('<4f', payload, 132)
        msg.fom = struct.unpack_from('<4f', payload, 148)
    return msg


class Stream:
    """把收到的位元組餵進來，拿回切好的東西。TCP 會把封包拆開或黏在一起，沒收齊的留到下一次。

    feed() 回傳一串 (種類, 內容)：
      ('record', (record ID, 資料區 bytes))   checksum 都對的封包
      ('text', 字串)                          封包以外的一行文字（歡迎字串、CONFIRM、OK）
    bad 是資料區 checksum 不對而丟掉的封包數。
    """

    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()
        self.bad = 0

    def feed(self, chunk):
        self.buf.extend(chunk)
        out = []
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                self._text(self.buf, out)
                self.buf.clear()
                break
            if start:
                self._text(self.buf[:start], out)
                del self.buf[:start]
            if len(self.buf) < HEADER_SIZE:
                break
            _, size, record_id, family, length, data_sum, header_sum = HEADER.unpack_from(self.buf)
            if (size != HEADER_SIZE or family != FAMILY or length > MAX_PAYLOAD
                    or checksum(bytes(self.buf[:HEADER_SIZE - 2])) != header_sum):
                del self.buf[:1]        # 不是表頭：這個 0xA5 是雜訊或別的封包的內容
                continue
            end = HEADER_SIZE + length
            if len(self.buf) < end:
                break
            payload = bytes(self.buf[HEADER_SIZE:end])
            if checksum(payload) != data_sum:
                self.bad += 1
                del self.buf[:1]
                continue
            del self.buf[:end]
            out.append(('record', (record_id, payload)))
        return out

    def _text(self, data, out):
        """封包以外的位元組：湊成一行一行的文字，不可見的字元丟掉。"""
        for byte in data:
            if byte in (0x0A, 0x0D):
                if self.text:
                    out.append(('text', self.text.decode('ascii')))
                    self.text.clear()
            elif 0x20 <= byte < 0x7F and len(self.text) < MAX_TEXT:
                self.text.append(byte)
