#!/usr/bin/env python3
"""dvl_to_ardusub.py 的單元測試，不到一秒，不用模擬、不用 DVL：

    deploy/mac/py.sh tools/dvl_nav/test_dvl_to_ardusub.py
"""
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dvl_to_ardusub as dvl  # noqa: E402
import fake_dvl  # noqa: E402

# 2026-12-12 實機的兩筆資料區：船往前開（指令是往前 0.3）、沒鎖到池底
FORWARD = bytes.fromhex(
    '0124e18b01007e0b0b133a237218040000000000ffff0f200080bb442022b5413945c73db9c1013eba3a883d5fdc17be7a0fb9bd'
    '2359bb3e2359bb3e0773d53eec165a3e77b801395a79753a68a87639e2bcc739eb951f3c3433203c7dd0203c0fbe1d3c29e011be'
    '55d611be80cc11bea7fd11be1de9f939e346243a37994b3a983f3939e810b83ed5e3c93d024e43bc44cc57bc86e5633a81e5633a'
    '99e619392365123a7dd0203c7dd0203c7dd0203c3433203c80cc11be80cc11be80cc11be55d611be37994b3a37994b3a37994b3a'
    'e346243a')
NO_LOCK = bytes.fromhex(
    '0124e18b01007e0b0b120a36cc09040000000000000000200080bb44e01ab54166f7e43d6f1203c26f1203c26f1203c26f1203c2'
    '000000000000000000000000000000000000204100002041000020410000204181b72d3ceb951f3ca2f81e3ca62c303c2c3e10be'
    '452011be1a2a11beda1610be2134153b1de9f9397544ab39dfb1323b6f1203c26f1203c26f1203c26f1203c20000204100002041'
    '0000204100002041a62c303ca62c303c81b72d3ca62c303cda1610beda1610be2c3e10beda1610bedfb1323bdfb1323b2134153b'
    'dfb1323b')


class RealPackets(unittest.TestCase):
    def test_forward(self):
        msg = dvl.parse(FORWARD)
        self.assertAlmostEqual(msg.clock, 19 * 3600 + 58 * 60 + 35 + 0.6258, places=3)
        self.assertAlmostEqual(msg.age, 0.143, delta=0.002)
        self.assertAlmostEqual(msg.temperature, 22.6, delta=0.1)
        x, y, z = dvl.body_velocity(msg, fresh_water=False)
        self.assertAlmostEqual(x, 0.3595, places=4)
        self.assertAlmostEqual(y, 0.0986, places=4)
        self.assertAlmostEqual(z, (-0.01192 - 0.01317) / 2, places=4)

    def test_sound_speed(self):
        self.assertAlmostEqual(dvl.fresh_water_sound_speed(20), 1482.3, delta=0.3)
        msg = dvl.parse(FORWARD)
        raw, fixed = dvl.body_velocity(msg, fresh_water=False), dvl.body_velocity(msg)
        self.assertAlmostEqual(fixed[0] / raw[0], 0.9935, delta=0.0005)

    def test_no_lock(self):
        self.assertIsNone(dvl.body_velocity(dvl.parse(NO_LOCK)))


class Velocity(unittest.TestCase):
    def msg(self, **change):
        msg = dvl.parse(fake_dvl.packet(100.0, (0.2, 0.0, 0.0))[dvl.HEADER_SIZE:])
        for k, v in change.items():
            setattr(msg, k, v)
        return msg

    def test_mounting_yaw(self):
        # DVL 往右轉了 90 度：它的「前」是船的「右」
        x, y, _ = dvl.body_velocity(self.msg(), yaw_deg=90)
        self.assertAlmostEqual(x, 0, places=5)
        self.assertAlmostEqual(y, 0.2, places=5)

    def test_one_vertical_beam_pair_is_enough(self):
        msg = self.msg(status=fake_dvl.ALL_VALID & ~dvl.Z2_VALID, velocity=(0.1, 0.0, 0.05, -32.768))
        self.assertAlmostEqual(dvl.body_velocity(msg, fresh_water=False)[2], 0.05)

    def test_rejected(self):
        for change in (dict(status=fake_dvl.ALL_VALID & ~(1 << 12)), dict(fom=(10.0,) * 4),
                       dict(fom=(float('nan'),) * 4), dict(velocity=(float('nan'), 0, 0, 0)),
                       dict(velocity=(4.0, 0, 0, 0)),
                       dict(status=fake_dvl.ALL_VALID & ~dvl.Z1_VALID & ~dvl.Z2_VALID)):
            self.assertIsNone(dvl.body_velocity(self.msg(**change)), change)


class Conversion(unittest.TestCase):
    def test_delta_over_time_is_the_velocity(self):
        convert = dvl.Converter()
        # 正常、中間掉一筆、斷了 10 秒、過午夜
        for clock in (86000.0, 86000.125, 86000.375, 86010.0, 86399.9, 0.025 + 86400 * 0):
            out = convert(dvl.parse(fake_dvl.packet(clock, (0.3, -0.1, 0.05))[dvl.HEADER_SIZE:]))
            dt = out['time_delta_usec'] * 1e-6
            self.assertTrue(0.02 < dt <= dvl.MAX_GAP_S, (clock, dt))
            for got, want in zip(out['position_delta'], (0.3, -0.1, 0.05)):
                self.assertAlmostEqual(got / dt, want, places=4)


class Framing(unittest.TestCase):
    def test_split_joined_and_noise(self):
        data = b'\r\nNortek 101345 Data Interface\r\n\xa5\xa5\x0a' + b'CONFIRM\r\nOK\r\n'.join(
            fake_dvl.packet(i, (0.1 * i, 0, 0)) for i in range(4))
        for size in (1, 7, 100, len(data)):
            stream, got = dvl.Stream(), []
            for i in range(0, len(data), size):
                got += stream.feed(data[i:i + size])
            self.assertEqual([round(dvl.parse(p).clock) for p in got], [0, 1, 2, 3], size)

    def test_corrupted_payload_is_dropped(self):
        bad = bytearray(fake_dvl.packet(1, (0.1, 0, 0)))
        bad[100] ^= 0xFF
        got = dvl.Stream().feed(bytes(bad) + fake_dvl.packet(2, (0.1, 0, 0)))
        self.assertEqual([round(dvl.parse(p).clock) for p in got], [2])

    def test_real_payload_checksum_matches_the_fake_framing(self):
        head = struct.pack('<BBBBHH', dvl.SYNC, 10, dvl.ID_DF21, dvl.FAMILY, 212, dvl.checksum(FORWARD))
        self.assertEqual(dvl.Stream().feed(head + struct.pack('<H', dvl.checksum(head)) + FORWARD), [FORWARD])

    def test_other_versions_are_ignored(self):
        self.assertIsNone(dvl.parse(b'\x02' + FORWARD[1:]))
        self.assertIsNone(dvl.parse(FORWARD[:100]))


if __name__ == '__main__':
    unittest.main()
