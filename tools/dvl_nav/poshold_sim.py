#!/usr/bin/env python3
"""在模擬裡測「DVL 接進 ArduSub 之後，POSHOLD 進不進得去、定不定得住」。Mac 上跑（要先裝好模擬：deploy/setup.sh）：

    deploy/mac/py.sh tools/dvl_nav/poshold_sim.py                  # 全部，同時跑，約 1 分半
    deploy/mac/py.sh tools/dvl_nav/poshold_sim.py hold no_dvl      # 只跑這幾個

每個情境各開一組自己的 Gazebo（沒有畫面）和 ArduSub，跟船上同一版韌體、同一份船的模型。
fake_dvl.py 照實機的特性送 DVL 封包，由 dvl_to_ardusub.py（之後在船上跑的同一支）轉給 ArduSub。
不用 Docker，也不會碰到 deploy/up.sh sim 的設定；但要先 deploy/down.sh sim，不能同時開。

船的真實位置來自模擬（SIM_STATE 的速度累加），不是 EKF 的估計。紀錄在 deploy/sim/logs/dvl_nav/<時間>/<情境>/。
"""
import argparse
import csv
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / 'deploy' / 'mac' / 'host')]
os.environ['MAVLINK20'] = '1'
os.environ['MAVLINK_DIALECT'] = 'ardupilotmega'

from pymavlink import mavutil  # noqa: E402

from fake_dvl import FakeDvl  # noqa: E402
from supervisor import ENV, NATIVE, gz_env, patched  # noqa: E402

M = mavutil.mavlink
MANUAL, STABILIZE, ALT_HOLD, POSHOLD = 19, 0, 2, 16
FLOOR = 1.6                 # 泳池的水深（sim/models/pool）
DVL_BELOW = 0.2             # DVL 在船身原點下方幾公尺，同 poshold.parm 的 VISO_POS_Z
DEPTH = 0.6                 # 測試的深度
PUSH_N = 10                 # 推船的力
REL, CONST = M.ESTIMATOR_POS_HORIZ_REL, M.ESTIMATOR_CONST_POS_MODE


def angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Boat:
    """一組模擬：gz server、ArduSub、假 DVL、轉送程式，加上一個一直送搖桿的地面站。"""

    def __init__(self, name, number, out, dvl=True, params=(), dvl_params=True, bridge=()):
        self.name, self.dir = name, out / name
        self.dir.mkdir(parents=True)
        self.procs, self.lock = [], threading.Lock()
        self.stick = [0, 0, 500, 0]         # 前、右、上（500 = 不動）、右轉
        self.truth, self.mode, self.armed, self.flags = [], None, False, 0
        self.texts, self.events, self.running = [], [], True
        self.n = self.e = 0.0
        self.clock = []                     # (現在的時間, 飛控的時間)，看模擬有沒有跑慢
        port = 9002 + 10 * number

        # 自己的船模型（換掉跟 ArduSub 接的埠）、世界（加上推船用的外掛）
        shutil.copytree(ROOT / 'sim' / 'models' / 'orca', self.dir / 'models' / 'orca')
        sdf = self.dir / 'models' / 'orca' / 'model.sdf'
        sdf.write_text(sdf.read_text().replace('<fdm_port_in>9002<', f'<fdm_port_in>{port}<'))
        world = self.dir / 'pool.sdf'
        world.write_text((ROOT / 'sim' / 'worlds' / 'orca_pool.sdf').read_text().replace(
            '</world>', '<plugin filename="gz-sim-apply-link-wrench-system" '
                        'name="gz::sim::systems::ApplyLinkWrench"/></world>'))
        self.env = gz_env({'gz_ip': '127.0.0.1', 'gz_partition': f'dvl_nav_{os.getpid()}_{number}'})
        self.env['GZ_SIM_RESOURCE_PATH'] = f"{self.dir / 'models'}:{self.env['GZ_SIM_RESOURCE_PATH']}"
        self.gz = [str(ENV / 'bin' / 'ruby'), str(ENV / 'bin' / 'gz')]
        self.spawn('gz', [*self.gz, 'sim', '-s', '-r', '-v', '2', str(world)], patched(self.env, 'inet_ntoa'))

        defaults = [ROOT / 'firmware' / 'ardusub' / 'sitl.parm']
        if dvl_params:
            defaults.append(HERE / 'poshold.parm')
        extra = self.dir / 'extra.parm'
        # 船上的羅盤目前是關的（COMPASS_USE 0），照樣關
        extra.write_text('\n'.join(['COMPASS_USE 0', 'COMPASS_USE2 0', 'COMPASS_USE3 0', *params]) + '\n')
        defaults.append(extra)
        self.spawn('ardusub', [str(NATIVE / 'bin' / 'ardusub'), '-S', '-w', '--model', 'JSON', '--speedup', '1',
                               '--defaults', ','.join(map(str, defaults)), f'-I{number}'], self.env)
        tcp = 5760 + 10 * number
        self.gcs = self.connect(tcp, 255)               # SERIAL0：操控
        self.watch = self.connect(tcp + 2, 254)         # SERIAL1：看真實位置、EKF 的狀態
        for target in (self.gcs_loop, self.watch_loop, self.stick_loop):
            threading.Thread(target=target, daemon=True).start()
        self.dvl = FakeDvl(self.dvl_truth, seed=number)
        if dvl:
            self.spawn('bridge', [sys.executable, '-u', str(HERE / 'dvl_to_ardusub.py'), '--dvl', self.dvl.address,
                                  '--fc', f'tcp:127.0.0.1:{tcp + 3}', *bridge], os.environ.copy())

    def spawn(self, name, cmd, env):
        log = open(self.dir / f'{name}.log', 'wb')
        self.procs.append(subprocess.Popen(cmd, env=env, cwd=self.dir, stdin=subprocess.DEVNULL, stdout=log,
                                           stderr=subprocess.STDOUT, start_new_session=True))

    @staticmethod
    def connect(port, system):
        end = time.monotonic() + 30
        while True:
            try:
                return mavutil.mavlink_connection(f'tcp:127.0.0.1:{port}', source_system=system, retries=0)
            except OSError:
                if time.monotonic() > end:
                    raise
                time.sleep(0.2)

    # ---------- 背景 ----------

    def gcs_loop(self):
        while self.running:
            msg = self.gcs.recv_match(blocking=True, timeout=1)
            if msg is None or msg.get_srcComponent() != 1:
                continue
            if msg.get_type() == 'HEARTBEAT':
                if msg.custom_mode != self.mode:
                    self.note(f'模式 {msg.custom_mode}')
                self.mode, self.armed = msg.custom_mode, bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            elif msg.get_type() == 'SYSTEM_TIME':
                self.clock.append((time.monotonic(), msg.time_boot_ms / 1000))
            elif msg.get_type() == 'STATUSTEXT':
                if msg.id and msg.chunk_seq and self.texts:       # 長訊息分好幾則送，接在上一則後面
                    self.texts[-1] += msg.text
                else:
                    self.texts.append(msg.text)
                self.note(f'飛控：{msg.text}')

    def watch_loop(self):
        asked = 0
        while self.running:
            if time.monotonic() - asked > 5:
                asked = time.monotonic()
                for i, hz in ((M.MAVLINK_MSG_ID_SIM_STATE, 50), (M.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 10)):
                    self.watch.mav.command_long_send(1, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, i, 1e6 / hz,
                                                     0, 0, 0, 0, 0)
            msg = self.watch.recv_match(type=['SIM_STATE', 'EKF_STATUS_REPORT'], blocking=True, timeout=1)
            if msg is None:
                continue
            t = time.monotonic()
            if msg.get_type() == 'EKF_STATUS_REPORT':
                if (msg.flags ^ self.flags) & (REL | CONST):
                    self.note('EKF ' + ('有水平位置' if msg.flags & REL else '沒有水平位置'))
                self.flags = msg.flags
                continue
            v = (msg.vn, msg.ve, msg.vd)
            with self.lock:
                if self.truth:
                    dt = min(t - self.truth[-1][0], 0.1)
                    last = self.truth[-1][2]
                    self.n += (v[0] + last[0]) / 2 * dt
                    self.e += (v[1] + last[1]) / 2 * dt
                self.truth.append((t, (self.n, self.e, -msg.alt), v, (msg.roll, msg.pitch, msg.yaw),
                                   (msg.xgyro, msg.ygyro, msg.zgyro), self.mode, self.flags))

    def stick_loop(self):
        beat = 0
        while self.running:
            if time.monotonic() - beat > 0.9:
                beat = time.monotonic()
                self.gcs.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            x, y, z, r = self.stick
            self.gcs.mav.manual_control_send(1, x, y, z, r, 0)
            time.sleep(0.05)

    def dvl_truth(self, t):
        """假 DVL 問的：t 時 DVL 那個位置的船身速度、離池底多遠。"""
        with self.lock:
            row = next((r for r in reversed(self.truth) if r[0] <= t), None)
        if row is None:
            return None
        _, pos, (vn, ve, vd), (roll, pitch, yaw), (p, q, _), *_ = row
        cr, sr, cp, sp, cy, sy = (f(a) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
        x = cp * cy * vn + cp * sy * ve - sp * vd
        y = (sr * sp * cy - cr * sy) * vn + (sr * sp * sy + cr * cy) * ve + sr * cp * vd
        z = (cr * sp * cy + sr * sy) * vn + (cr * sp * sy - sr * cy) * ve + cr * cp * vd
        return (x + q * DVL_BELOW, y - p * DVL_BELOW, z), FLOOR - pos[2] - DVL_BELOW

    def speed(self):
        """模擬跑得多快：1 = 跟真實時間一樣。電腦太忙會變慢，DVL 的延遲就不準。"""
        (t0, b0), (t1, b1) = self.clock[0], self.clock[-1]
        return (b1 - b0) / (t1 - t0) if t1 - t0 > 5 else float('nan')

    # ---------- 操作 ----------

    def note(self, text):
        self.events.append((time.monotonic(), text))

    def wait(self, what, ok, timeout):
        end = time.monotonic() + timeout
        while not ok():
            if time.monotonic() > end:
                raise TimeoutError(f'{timeout} 秒內沒有{what}。飛控說過：{self.texts[-4:]}')
            time.sleep(0.05)

    def try_mode(self, mode, timeout=3):
        """要求切模式，回傳（有沒有切成, 飛控的說明）。"""
        said = len(self.texts)
        self.gcs.mav.command_long_send(1, 1, M.MAV_CMD_DO_SET_MODE, 0, 1, mode, 0, 0, 0, 0, 0)
        try:
            self.wait('切成模式', lambda: self.mode == mode, timeout)
        except TimeoutError:
            return False, '；'.join(self.texts[said:])
        return True, ''

    def arm(self):
        end = time.monotonic() + 40
        while not self.armed:
            if time.monotonic() > end:
                raise TimeoutError(f'解鎖不了。飛控說過：{self.texts[-4:]}')
            self.gcs.mav.command_long_send(1, 1, M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
            time.sleep(1)

    def dive(self):
        """ALT_HOLD 下潛到 DEPTH，停穩。"""
        ok, why = self.try_mode(ALT_HOLD)
        if not ok:
            raise RuntimeError(f'進不了 ALT_HOLD：{why}')
        self.arm()
        self.stick[2] = 250
        self.wait('潛到定點', lambda: self.now()[1][2] > DEPTH - 0.08, 15)
        self.stick[2] = 500
        time.sleep(3)

    def push(self, seconds):
        """從船的旁邊往東推。"""
        entity = 'name: "orca::base_link", type: LINK'
        topic = '/world/orca_pool/wrench/'
        self.note(f'推 {PUSH_N} N')
        subprocess.run([*self.gz, 'topic', '-t', topic + 'persistent', '-m', 'gz.msgs.EntityWrench', '-p',
                        f'entity: {{{entity}}}, wrench: {{force: {{x: {PUSH_N}}}}}'], env=self.env, check=True,
                       capture_output=True, timeout=15)
        time.sleep(seconds)
        subprocess.run([*self.gz, 'topic', '-t', topic + 'clear', '-m', 'gz.msgs.Entity', '-p', entity],
                       env=self.env, check=True, capture_output=True, timeout=15)
        self.note('不推了')

    def now(self):
        with self.lock:
            return self.truth[-1]

    def since(self, t):
        with self.lock:
            return [r for r in self.truth if r[0] >= t]

    def off(self, t, origin):
        """從 t 到現在，離 origin 最遠幾公尺、現在幾公尺。"""
        d = [math.dist(r[1][:2], origin) for r in self.since(t)]
        return max(d), d[-1]

    def close(self):
        self.running = False
        time.sleep(1.2)                 # 讓收訊息的執行緒先結束，不然關掉 ArduSub 時會一直抱怨斷線
        for p in reversed(self.procs):
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        time.sleep(1)
        for p in self.procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)        # ArduSub 等不到 Gazebo 時不理 SIGTERM
            p.wait()
        if not self.truth:
            return
        start = self.truth[0][0]
        with open(self.dir / 'truth.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow('t north east depth vn ve vd roll pitch yaw mode ekf_flags'.split())
            for t, pos, v, att, _, mode, flags in self.truth:
                w.writerow([f'{t - start:.3f}', *(f'{a:.4f}' for a in (*pos, *v, *att)), mode, flags])
        (self.dir / 'events.txt').write_text(''.join(f'{t - start:7.2f}  {text}\n' for t, text in self.events))


# ---------- 情境：回傳（過了沒, 結果的說明）----------

def start(boat):
    boat.wait('飛控的狀態', lambda: boat.mode is not None and boat.truth and boat.flags, 40)


def no_dvl(boat):
    """船上現在的設定、沒有 DVL：應該進不了 POSHOLD"""
    start(boat)
    boat.dive()
    ok, why = boat.try_mode(POSHOLD)
    return not ok and 'requires position' in why, f'POSHOLD {"進去了" if ok else "被拒絕"}：{why}'


def no_depth(boat):
    """有 DVL、沒有深度計（船上現在的狀況）：應該還是進不了 POSHOLD"""
    boat.wait('EKF 用上 DVL', lambda: boat.flags & REL, 60)
    ok, why = boat.try_mode(POSHOLD)
    return not ok and 'Depth sensor' in why, f'EKF 有水平位置，但 POSHOLD {"進去了" if ok else "被拒絕"}：{why}'


def late(boat):
    """VISO_DELAY_MS 設成 210：EKF 應該永遠不開始用 DVL"""
    start(boat)
    time.sleep(40)
    return not boat.flags & REL, 'EKF ' + ('有水平位置' if boat.flags & REL else '40 秒都沒有水平位置')


def enter(boat):
    t = time.monotonic()
    boat.wait('EKF 用上 DVL', lambda: boat.flags & REL, 60)
    boat.note(f'EKF 開始用 DVL，等了 {time.monotonic() - t:.0f} 秒')
    boat.dive()
    ok, why = boat.try_mode(POSHOLD)
    if not ok:
        raise RuntimeError(f'進不了 POSHOLD：{why}')
    time.sleep(3)


def pushed(boat, seconds=8, rest=8):
    t, origin = time.monotonic(), boat.now()[1][:2]
    boat.push(seconds)
    during, _ = boat.off(t, origin)
    time.sleep(rest)
    return during, boat.off(t, origin)[1]


def hold(boat):
    """進 POSHOLD：不動 15 秒、被推 8 秒、往前開再放開"""
    enter(boat)
    t, origin = time.monotonic(), boat.now()[1][:2]
    time.sleep(15)
    still, _ = boat.off(t, origin)
    during, after = pushed(boat)
    begin = boat.now()[1][:2]
    boat.note('往前開')
    boat.stick[0] = 400
    time.sleep(3)
    boat.stick[0] = 0
    boat.note('放開')
    time.sleep(3)
    t, stop = time.monotonic(), boat.now()[1][:2]
    time.sleep(5)
    settled, _ = boat.off(t, stop)
    depth = [r[1][2] for r in boat.since(t)]
    good = still < 0.15 and after < 0.25 and settled < 0.15 and boat.mode == POSHOLD
    return good, (f'不動 15 秒最多漂 {still * 100:.0f} cm；推 {PUSH_N} N 時最多偏 {during * 100:.0f} cm，'
                  f'放開 8 秒後偏 {after * 100:.0f} cm；往前開了 {math.dist(begin, stop):.1f} m，'
                  f'放開後 5 秒漂 {settled * 100:.0f} cm；深度變化 {(max(depth) - min(depth)) * 100:.0f} cm')


def turn(boat):
    """在 POSHOLD 裡原地右轉約 180 度，位置要留在原地"""
    enter(boat)
    t, origin, yaw = time.monotonic(), boat.now()[1][:2], boat.now()[3][2]
    boat.stick[3] = 400
    turned, last = 0.0, yaw
    while turned < math.pi * 0.95 and time.monotonic() - t < 15:
        time.sleep(0.05)
        now = boat.now()[3][2]
        turned, last = turned + angle(now - last), now
    boat.stick[3] = 0
    time.sleep(8)
    far, end = boat.off(t, origin)
    return turned > 2.5 and end < 0.2, (f'轉了 {math.degrees(turned):.0f} 度，過程最多偏 {far * 100:.0f} cm，'
                                       f'最後偏 {end * 100:.0f} cm')


def crooked(boat):
    """故意把 DVL 的方向設錯 90 度：應該定不住（確認這套測試抓得到錯）"""
    enter(boat)
    during, after = pushed(boat)
    return after > 0.5, f'推的時候最多偏 {during * 100:.0f} cm，放開 8 秒後偏 {after * 100:.0f} cm'


def alt_hold(boat):
    """對照組：同樣的推力，只定深（ALT_HOLD）不定位"""
    start(boat)
    boat.dive()
    during, after = pushed(boat)
    return during > 0.5, f'推 {PUSH_N} N 時最多偏 {during * 100:.0f} cm，放開 8 秒後偏 {after * 100:.0f} cm'


def shallow(boat):
    """離池底近、每筆只有 79% 有效（實機 0.15～0.30 m 時的比例）"""
    enter(boat)
    boat.dvl.lock_ratio = 0.79
    t, origin = time.monotonic(), boat.now()[1][:2]
    time.sleep(15)
    still, _ = boat.off(t, origin)
    during, after = pushed(boat)
    return still < 0.2 and after < 0.3 and boat.mode == POSHOLD, (
        f'不動 15 秒最多漂 {still * 100:.0f} cm；推的時候最多偏 {during * 100:.0f} cm，8 秒後偏 {after * 100:.0f} cm')


def dropout(boat):
    """定位到一半失鎖：先 3 秒，再 13.5 秒（實機最長的一次）"""
    enter(boat)
    origin, out = boat.now()[1][:2], []
    for seconds in (3, 13.5):
        t = time.monotonic()
        boat.note(f'失鎖 {seconds} 秒')
        boat.dvl.locked = False
        lost = None
        while time.monotonic() - t < seconds:
            if lost is None and not boat.flags & REL:
                lost = time.monotonic() - t
            time.sleep(0.05)
        far, _ = boat.off(t, origin)
        boat.dvl.locked = True
        boat.note('恢復')
        t = time.monotonic()
        boat.wait('恢復水平位置', lambda: boat.flags & REL, 30)
        back = time.monotonic() - t
        time.sleep(6)
        out.append(f'失鎖 {seconds} 秒：漂 {far * 100:.0f} cm，'
                   + (f'{lost:.1f} 秒後 EKF 停止定位，恢復後 {back:.1f} 秒重新有位置' if lost else 'EKF 一直有位置')
                   + f'，模式還是 {"POSHOLD" if boat.mode == POSHOLD else boat.mode}')
    t, origin = time.monotonic(), boat.now()[1][:2]
    time.sleep(6)
    again, _ = boat.off(t, origin)
    return again < 0.15 and boat.mode == POSHOLD, '；'.join(out) + f'；之後 6 秒漂 {again * 100:.0f} cm'


SCENARIOS = {
    'no_dvl': (no_dvl, dict(dvl=False, dvl_params=False)),
    'no_depth': (no_depth, dict(params=('SIM_BARO_COUNT 0',))),
    'late': (late, dict(params=('VISO_DELAY_MS 210',))),
    'hold': (hold, {}),
    'turn': (turn, {}),
    'crooked': (crooked, dict(bridge=('--yaw', '90'))),
    'alt_hold': (alt_hold, dict(dvl=False, dvl_params=False)),
    'shallow': (shallow, {}),
    'dropout': (dropout, {}),
}


def play(name, number, out, results):
    run, options = SCENARIOS[name]
    boat = None
    try:
        boat = Boat(name, number, out, **options)
        ok, text = run(boat)
        speed = boat.speed()
        if not speed > 0.95:
            ok, text = False, text + f'；模擬只有真實時間的 {speed:.2f} 倍，這次不算'
        results[name] = (ok, text)
    except Exception as e:  # 一個情境出錯，其他的照跑
        results[name] = (False, f'{type(e).__name__}：{e}')
    finally:
        if boat:
            boat.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('names', nargs='*', metavar='情境', help='、'.join(SCENARIOS))
    names = p.parse_args().names or list(SCENARIOS)
    for name in names:
        if name not in SCENARIOS:
            p.error(f'沒有「{name}」這個情境。有：{"、".join(SCENARIOS)}')
    if subprocess.run(['pgrep', '-x', 'ardusub'], capture_output=True).returncode == 0:
        sys.exit('已經有模擬在跑。先 deploy/down.sh sim，再跑一次')
    out = ROOT / 'deploy' / 'sim' / 'logs' / 'dvl_nav' / time.strftime('%Y%m%d_%H%M%S')
    results, began = {}, time.monotonic()
    threads = [threading.Thread(target=play, args=(n, i, out, results)) for i, n in enumerate(names)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    for name in names:
        ok, text = results[name]
        print(f'{"✓" if ok else "✗"} {name}：{SCENARIOS[name][0].__doc__}\n    {text}')
    print(f'花了 {time.monotonic() - began:.0f} 秒。紀錄在 {out.relative_to(ROOT)}')
    sys.exit(0 if all(ok for ok, _ in results.values()) else 1)


if __name__ == '__main__':
    main()
