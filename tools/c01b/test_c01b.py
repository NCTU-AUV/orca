#!/usr/bin/env python3
"""不需要硬體的測試。./run.sh test（容器裡，全部）；python3 test_c01b.py（主機上，只測封包）。

TestPackets：拿隊友 2026-12 的真實紀錄測組包、拆包。
TestRos：用假串口（pty）扮演三顆 C01B，真的啟動發送程式、接收節點、測試節點。
"""
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import tty
import unittest

import c01b

try:
    import rclpy  # noqa: F401
    ROS = True
except ImportError:
    ROS = False

HERE = os.path.dirname(os.path.abspath(__file__))


def b(s):
    return bytes.fromhex(s)


class TestPackets(unittest.TestCase):
    def feed(self, *chunks):
        p = c01b.Parser()
        return [f for i, c in enumerate(chunks) for f in p.feed(b(c), now=i * 0.03)]

    def test_send(self):
        self.assertEqual(c01b.send_byte(5), b('01 6A 07 01 FF 05 77'))          # 紀錄裡的指令
        self.assertEqual(c01b.send_byte(0x3F), b('01 6A 07 01 FF 3F B1'))
        self.assertEqual(c01b.send_text(b'RBY'), b('01 6E 09 01 FF 52 42 59 65'))
        self.assertRaises(ValueError, c01b.send_text, b'x' * 19)

    def test_split_and_merged(self):
        split = self.feed('01 8E 09 00 4F', '52 43 41 BD')
        self.assertEqual([f.data for f in split], [b'ORCA'])
        merged = self.feed('01 8E 05 00 94 01 8E 09 00 4F 52 43 41 BD')
        self.assertEqual([f.data for f in merged], [b'', b'ORCA'])

    def test_garbage_and_bad_checksum(self):
        frames = self.feed('FF 00 01 8E 09 00 4F 52 43 41 BE 01 8B 06 00 05 97')
        self.assertEqual([(f.ok, f.data) for f in frames], [(False, b'ORCA'), (True, b'\x05')])

    def test_truncated_is_dropped(self):
        p = c01b.Parser()
        self.assertEqual(p.feed(b('01 8E 09 00 4F'), now=0.0), [])
        self.assertEqual([f.data for f in p.feed(b('01 8B 06 00 05 97'), now=1.0)], [b'\x05'])

    def test_order(self):
        self.assertEqual(c01b.flare_order(b'RBY'), 'R-B-Y')
        self.assertEqual(c01b.flare_order(b'y-b-r'), 'Y-B-R')
        for bad in (b'', b'RB', b'RBB', b'RB\x00', b'ORCA', b'RBYR'):
            self.assertIsNone(c01b.flare_order(bad), bad)
        # 水裡傳錯一個 byte（紀錄裡的 ORC\0）：校驗會過，要靠內容擋
        corrupted = self.feed('01 8E 09 00 4F 52 43 00 7C')[0]
        self.assertTrue(corrupted.ok)
        for i in range(3):
            for v in range(256):
                wrong = bytearray(b'RBY')
                wrong[i] = v
                self.assertIn(c01b.flare_order(bytes(wrong)), (None, 'R-B-Y'))


class TestCompare(unittest.TestCase):
    """船上的時鐘慢 1 小時又 37.2 秒；第二輪整輪沒收到；第三輪發的時候 monitor 已經關了。"""

    def test_runs(self):
        folder = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, folder)
        skew, rows, sends = -3637.2, [], []
        rows += [(1000 + skew + i * 5, 'alive', '') for i in range(80)]         # 1000～1400
        for start, letter in ((1010, 'A'), (1200, 'B'), (1500, 'C')):
            path = f'{folder}/send_{letter}.csv'
            sends.append(path)
            with open(path, 'w') as f:
                f.write('n,time,data_hex\n')
                for n in range(1, 21):
                    t, data = start + n * 3, f'{letter}{n:03d}'.encode()
                    f.write(f'{n},{t},{c01b.hx(data)}\n')
                    if letter == 'A' and n not in (4, 9, 10, 11):
                        rows.append((t + skew + 1.17 + n % 3 * 0.01, 'text', c01b.hx(data)))
                    if letter == 'A' and n == 9:                                # 傳錯：編號變了
                        rows.append((t + skew + 1.17, 'text', c01b.hx(b'A00\x00')))
        rx = f'{folder}/rx_1.csv'
        with open(rx, 'w') as f:
            f.write('time_serial,time_topic,port,kind,text,data_hex,raw_hex,sent_n,delay_s\n')
            f.writelines(f'{t},{t},rx1,{kind},,{data},,,\n' for t, kind, data in sorted(rows))
        out = subprocess.run([sys.executable, os.path.join(HERE, 'c01b_compare.py'), rx, '--send', *sends],
                             capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertRegex(out.stdout, r'-3636\.0 秒')
        self.assertRegex(out.stdout, r'send_A\.csv.*發 20　收到 16（80%）　最長連續漏 3　傳錯 1')
        self.assertIn('漏：#4、#9～#11', out.stdout)
        self.assertRegex(out.stdout, r'send_B\.csv.*發 20　收到 0（0%）　最長連續漏 20　傳錯 0')
        self.assertRegex(out.stdout, r'send_C\.csv.*略過')
        with open(f'{folder}/compare_1.csv', encoding='utf-8') as f:
            self.assertEqual(len(f.readlines()), 41)


class FakeC01B:
    """三顆假的 C01B：tx 收到發送指令就回覆，延遲之後讓 rx1、rx2 收到。damage(port, data) 可以改內容或丟掉（None）。"""

    def __init__(self, folder):
        self.folder, self.master = folder, {}
        self.damage = lambda port, data: data
        for name in ('tx', 'rx1', 'rx2'):
            self.plug(name)
        with open(os.path.join(folder, 'ports.yaml'), 'w') as f:
            f.writelines(f'{n}: {folder}/{n}\n' for n in ('tx', 'rx1', 'rx2'))
        threading.Thread(target=self.serve, daemon=True).start()

    def plug(self, name):
        master, slave = os.openpty()
        tty.setraw(slave)
        os.symlink(os.ttyname(slave), f'{self.folder}/{name}')
        self.master[name] = (master, slave)

    def unplug(self, name):
        os.unlink(f'{self.folder}/{name}')
        for fd in self.master.pop(name):
            os.close(fd)

    def serve(self):
        buf = b''
        while True:
            buf += os.read(self.master['tx'][0], 256)
            while len(buf) >= 3 and len(buf) >= buf[2]:
                raw, buf = buf[:buf[2]], buf[buf[2]:]
                assert raw[3:5] == b'\x01\xff' and sum(raw[:-1]) % 256 == raw[-1], raw
                text = raw[1] == c01b.SEND_TEXT
                os.write(self.master['tx'][0], c01b.TEXT_ACK if text else b('01 8A 06 00 00 91'))
                threading.Timer(0.15, self.deliver, (text, raw[5:-1])).start()

    def deliver(self, text, data):
        for port in ('rx1', 'rx2'):
            got = self.damage(port, data)
            if got is None or port not in self.master:
                continue
            body = bytes([1, c01b.RECV_TEXT if text else c01b.RECV_BYTE, 5 + len(got), 0]) + got
            raw = body + bytes([sum(body) % 256])
            fd = self.master[port][0]
            if text:
                os.write(fd, b('01 8E 05 00 94'))
            os.write(fd, raw[:4])               # 切成兩段送
            time.sleep(0.03)
            os.write(fd, raw[4:])


@unittest.skipUnless(ROS, '沒有 ROS，用 ./run.sh test')
class TestRos(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        for f in os.listdir(HERE):              # 複製一份跑，logs 才不會跟真的混在一起
            if f.endswith('.py'):
                shutil.copy(os.path.join(HERE, f), self.dir)
        self.fake = FakeC01B(self.dir)
        self.env = {**os.environ, 'C01B_PORTS': f'{self.dir}/ports.yaml'}
        self.procs = {n: self.start(n) for n in ('c01b_receiver.py', 'rx_monitor.py')}
        self.wait('rx_monitor.py', 'flare_order = 「」')
        self.wait('c01b_receiver.py', 'rx2 接上')
        time.sleep(1.0)                         # 等 /comms/rx 的訂閱接上

    def start(self, name):
        with open(f'{self.dir}/{name}.log', 'w') as out:
            return subprocess.Popen([sys.executable, '-u', name], cwd=self.dir, env=self.env,
                                    stdout=out, stderr=subprocess.STDOUT)

    def log(self, name):
        with open(f'{self.dir}/{name}.log', encoding='utf-8') as f:
            return f.read()

    def wait(self, name, text, count=1, timeout=15):
        end = time.monotonic() + timeout
        while self.log(name).count(text) < count:
            self.assertLess(time.monotonic(), end, f'等不到「{text}」×{count}：\n{self.log(name)}')
            time.sleep(0.05)

    def send(self, *args):
        r = subprocess.run([sys.executable, 'c01b_send.py', *args], cwd=self.dir, env=self.env,
                           capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        time.sleep(0.8)
        return r.stdout

    def finish(self):
        for p in self.procs.values():
            p.send_signal(signal.SIGINT)
        for name, p in self.procs.items():
            p.wait(10)
            self.assertNotIn('Traceback', self.log(name), self.log(name))
        print(self.log('rx_monitor.py'))
        return self.log('rx_monitor.py')

    def tearDown(self):
        for p in self.procs.values():
            p.kill()
        shutil.rmtree(self.dir)

    def test_counts_loss_and_corruption(self):
        def damage(port, data):
            if (port, data) in (('rx1', b'A003'), ('rx1', b'A007'), ('rx2', b'A007')):
                return None                     # 漏掉
            return b'A00\x00' if (port, data) == ('rx2', b'A005') else data
        self.fake.damage = damage
        self.assertIn('發了 20 次，模組回覆 20 次', self.send('--test', '20', '--interval', '0.4'))
        log = self.finish()
        self.assertRegex(log, r'rx1  收到 18  漏 2（#3、#7）  內容不對 0')
        self.assertRegex(log, r'rx2  收到 18  漏 2（#5、#7）  內容不對 1')
        self.assertIn('全部都漏 1', log)

    def test_order_byte_and_replug(self):
        self.assertIn('模組回覆 1 次', self.send('--byte', '05'))
        self.fake.damage = lambda port, data: b'RB\x00' if port == 'rx1' else data
        self.send('RBY')                        # rx1 傳錯，rx2 補上
        self.wait('rx_monitor.py', 'flare_order = 「R-B-Y」')
        self.fake.damage = lambda port, data: b'BRY' if port == 'rx1' else data
        self.send('YBR')                        # 兩顆不一樣：不發
        self.wait('c01b_receiver.py', '不採用')
        self.fake.damage = lambda port, data: data
        self.fake.unplug('rx2')
        self.wait('c01b_receiver.py', 'rx2 斷線')
        self.send('BYR')                        # 只剩 rx1
        self.wait('rx_monitor.py', 'flare_order = 「B-Y-R」')
        self.fake.plug('rx2')
        self.wait('c01b_receiver.py', 'rx2 接上', count=2)
        self.send('YRB')
        log = self.finish()
        self.assertEqual(re.findall(r'flare_order = 「(.*)」', log), ['', 'R-B-Y', 'B-Y-R', 'Y-R-B'])
        self.assertEqual(len(re.findall(r'rx2  YRB', log)), 1)
        self.assertEqual(log.count('發了 1 包'), 5)        # 緊接著發的兩次是各自的一輪
        self.assertRegex(log, r'rx1  05 ')

    def test_cleared_when_armed(self):
        import rclpy
        from mavros_msgs.msg import State
        from rclpy.qos import qos_profile_sensor_data
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('fake_mavros')
        pub = node.create_publisher(State, '/mavros/state', qos_profile_sensor_data)
        while not pub.get_subscription_count():
            time.sleep(0.05)

        def state(armed):
            for _ in range(5):
                pub.publish(State(armed=armed))
                time.sleep(0.1)

        state(False)
        self.send('RBY')
        self.wait('rx_monitor.py', 'flare_order = 「R-B-Y」')
        state(True)                             # 解鎖：清掉
        self.wait('rx_monitor.py', 'flare_order = 「」', count=2)
        self.send('BYR')                        # 解鎖後收到的留著，上鎖也不清
        state(True)
        state(False)
        log = self.finish()
        self.assertEqual(re.findall(r'flare_order = 「(.*)」', log), ['', 'R-B-Y', '', 'B-Y-R'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
