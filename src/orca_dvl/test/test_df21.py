"""df21.py 的測試：用實機（序號 101345）錄下來的位元組回放。不需要 ROS、不需要 DVL。

test/data/：
  mac_capture.bin    2026-12-11 20:54 在 Mac 上錄的：歡迎字串 + 5 筆 DF21
  jetson_burst.bin   2026-12-11 23:05 在 Jetson 上錄的：16 筆 DF21（靜置水中，靠近水面），接著 CONFIRM、OK
"""
import os
import struct

import pytest

from orca_dvl.df21 import ID_DF21, Stream, checksum, depth_m, parse_df21

DATA = os.path.join(os.path.dirname(__file__), 'data')


def load(name):
    with open(os.path.join(DATA, name), 'rb') as f:
        return f.read()


def decode(data, step=None):
    """整段（或每次 step bytes）餵進 Stream，回傳 (DF21 清單, 文字行清單, Stream)。"""
    stream = Stream()
    step = step or len(data)
    items = [item for i in range(0, len(data), step) for item in stream.feed(data[i:i + step])]
    records = [parse_df21(payload) for kind, (record_id, payload) in
               ((k, v) for k, v in items if k == 'record') if record_id == ID_DF21]
    return records, [v for k, v in items if k == 'text'], stream


def packet(record_id, payload):
    head = struct.pack('<BBBBHH', 0xA5, 10, record_id, 0x10, len(payload), checksum(payload))
    return head + struct.pack('<H', checksum(head)) + payload


def test_mac_capture():
    records, text, stream = decode(load('mac_capture.bin'))
    assert text == ['Nortek 101345 Data Interface']
    assert [round(r.pressure, 4) for r in records] == [0.0039, 0.0023, 0.0014, 0.0007, 0.0014]
    assert {r.serial for r in records} == {101345}
    assert {r.version for r in records} == {1}
    assert records[0].device_time == (2026, 12, 11, 12, 52, 50, 125800)
    assert records[0].sound_speed == 1500.0
    assert records[0].temperature == pytest.approx(22.773, abs=1e-3)
    assert stream.bad == 0 and not stream.buf


def test_jetson_burst_with_confirm():
    records, text, stream = decode(load('jetson_burst.bin'))
    assert len(records) == 16
    assert text == ['CONFIRM', 'OK']
    assert {r.serial for r in records} == {101345}
    assert all(r.pressure == 0.0 for r in records)          # 靠近水面、壓力偏移 10.30：被截在 0
    assert records[0].altitudes() == []                     # 剛恢復量測，還沒鎖到底部
    assert all(0.3 < d < 2.0 for d in records[-1].altitudes()) and len(records[-1].altitudes()) == 4
    assert all(v < -32.0 for v in records[0].velocity)      # 無效的速度
    assert all(abs(v) < 0.05 for v in records[-1].velocity)  # 靜置：速度接近 0
    assert stream.bad == 0 and not stream.buf


@pytest.mark.parametrize('step', [1, 7, 37, 222, 1000])
def test_split_anywhere(step):
    """TCP 怎麼拆都要解出一樣的結果。"""
    whole = decode(load('mac_capture.bin') + load('jetson_burst.bin'))
    parts = decode(load('mac_capture.bin') + load('jetson_burst.bin'), step)
    assert [r.pressure for r in parts[0]] == [r.pressure for r in whole[0]]
    assert len(parts[0]) == 21
    assert parts[1] == whole[1] == ['Nortek 101345 Data Interface', 'CONFIRM', 'OK']


def test_corrupt_packet_dropped():
    data = bytearray(load('jetson_burst.bin'))
    data[222 + 100] ^= 0xFF                                  # 第 2 筆的資料區壞一個 byte
    records, _, stream = decode(bytes(data))
    assert len(records) == 15
    assert stream.bad == 1


def test_noise_and_other_records():
    payload = bytes(212)
    data = b'\xa5\xa5\x00junk\xa5\n' + packet(0xA0, b'\x10GETCLOCKSTR\r\n') + packet(ID_DF21, payload) + b'\xa5'
    stream = Stream()
    items = stream.feed(data)
    assert [v[0] for k, v in items if k == 'record'] == [0xA0, ID_DF21]
    assert bytes(stream.buf) == b'\xa5'                      # 還沒收齊的表頭留著


def test_short_payload():
    assert parse_df21(bytes(20)) is None


def test_depth():
    assert depth_m(0.0) == 0.0
    assert depth_m(0.1) == pytest.approx(1.0228, abs=1e-3)   # 1 dbar，淡水
    assert depth_m(0.1, density=1025.0) == pytest.approx(0.9948, abs=1e-3)
