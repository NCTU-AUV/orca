#!/usr/bin/env python3
"""macOS 端的管理程式：替容器開關 Gazebo、ArduSub SITL，並讓 RF-DETR 推論服務一直開著。

Linux 上這些都在 simulator 容器裡（sim/start.sh）；Mac 的容器用不到 GPU，所以搬到 macOS 原生跑。
simulator 容器（box/simulator.py）連進來就開始模擬，連線斷掉（容器停止、重建）就關掉模擬，
所以 docker compose 的 up、stop、--force-recreate 效果跟 Linux 上一樣，deploy/sim/mission.sh 不用改。

只聽 127.0.0.1（OrbStack 會把容器的 host.docker.internal 轉過來）。一行一個 JSON：
    {"cmd": "sim", "world": "sauvc_qual.sdf", "underwater": "1", "gui": "0", "gz_ip": "...", "gz_partition": "..."}
    {"cmd": "gui"}      Gazebo 視窗被關掉了就再開一個（run.sh）
    {"cmd": "ping"}     回 {"root": ..., "pid": ..., "rev": 啟動時程式的指紋}，common.sh 靠它判斷要不要重開
    {"cmd": "quit"}     關掉模擬與自己
sim 連線之後一直回傳文字：各程式的輸出；ArduSub 可以連了會有一行 @READY。
由 common.sh 的 native_up 啟動，down.sh 結束。
"""
import json
import os
import signal
import socket
import subprocess
import threading
import time
from pathlib import Path

MAC = Path(__file__).resolve().parent.parent
ROOT = MAC.parent.parent
ENV = MAC / '.pixi' / 'envs' / 'gz'
INFER_PYTHON = MAC / '.pixi' / 'envs' / 'infer' / 'bin' / 'python3'    # 跟 Gazebo 分開，見 pixi.toml
NATIVE = MAC / '.native'
WORLDS = ROOT / 'sim' / 'worlds'
REV = os.environ.get('ORCA_MAC_REV', '')
LOGS = ROOT / 'deploy' / 'sim' / 'logs' / 'sim'     # 跟 Linux 的 simulator 容器（/logs）同一個地方
PORT = int(os.environ.get('ORCA_MAC_PORT', '5790'))
MAVLINK_PORT = 5760                         # ArduSub SITL 的 SERIAL0
GZ_DISCOVERY_PORTS = (10317, 10318)         # gz-transport 找 topic、service 用的 UDP 埠


def udp_socket(addr, port):
    """跟 gz-transport 一樣可以共用埠的 UDP socket。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    try:
        s.bind((addr, port))
    except OSError:
        s.close()
        raise
    return s


def check_discovery_ports():
    for port in GZ_DISCOVERY_PORTS:
        try:
            udp_socket('', port).close()
        except OSError as e:
            raise ValueError(f'UDP {port} 被佔用，Gazebo 沒辦法跟容器通訊（{e}）。先跑 deploy/mac/down.sh 再重來') from e


def gz_env(req):
    env = dict(os.environ)
    env.update(
        GZ_IP=req['gz_ip'], GZ_PARTITION=req['gz_partition'],
        GZ_SIM_RESOURCE_PATH=str(ROOT / 'sim' / 'models'),
        GZ_SIM_SYSTEM_PLUGIN_PATH=f'{NATIVE}/build/ardupilot_plugin:{NATIVE}/build/thrust_curve',
        GZ_CONFIG_PATH=str(ENV / 'share' / 'gz'),
        # conda 改寫安裝路徑時在後面補了空字元，gz-rendering 編進去的外掛路徑接上檔名會壞掉
        # （unable to find Metal Rendering Subsystem），所以明確指定
        OGRE2_RESOURCE_PATH=str(ENV / 'lib' / 'OGRE-Next'),
        GZ_RENDERING_RESOURCE_PATH=str(ENV / 'share' / 'gz' / 'gz-rendering8'))
    return env


def patched(env, *libs):
    """載入修正 Gazebo 的小程式（plugins/）。要直接用 ruby 執行 gz：經過 #!/usr/bin/env 的話 macOS 會拿掉 DYLD_* 變數。"""
    return {**env, 'DYLD_INSERT_LIBRARIES': ':'.join(str(NATIVE / 'build' / f'lib{lib}.dylib') for lib in libs)}


def build_thrust_curve(env):
    """sim/plugins 改過就重編，跟 Linux 上每次都會 build 映像一樣。沒改的話 0.02 秒。"""
    r = subprocess.run([str(ENV / 'bin' / 'cmake'), '--build', str(NATIVE / 'build' / 'thrust_curve')], env=env,
                       stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if r.returncode:
        raise ValueError('sim/plugins/thrust_curve 編譯失敗：\n' + r.stdout.decode(errors='replace')[-3000:])


def world_file(req):
    path = (WORLDS / req['world']).resolve()
    if WORLDS not in path.parents or not path.is_file():
        raise ValueError(f'沒有這個世界檔：sim/worlds/{req["world"]}')
    if str(req.get('underwater', '1')) != '0':
        return path
    # 同 sim/start.sh：拿掉 UNDERWATER:BEGIN 到 UNDERWATER:END 之間的水面、水體霧
    keep, out = True, []
    for line in path.read_text().splitlines(keepends=True):
        if 'UNDERWATER:BEGIN' in line:
            keep = False
        if keep:
            out.append(line)
        if 'UNDERWATER:END' in line:
            keep = True
    clear = NATIVE / 'run' / path.name
    clear.parent.mkdir(parents=True, exist_ok=True)
    clear.write_text(''.join(out))
    return clear


class Sim:
    """一次模擬：gz server、（選用）gz GUI、ardusub。server、ardusub 任何一個結束就整個結束。"""

    def __init__(self, req, emit):
        self.emit = emit
        self.lock = threading.Lock()
        self.core, self.all = [], []
        self.gui, self.stopped = None, False
        check_discovery_ports()
        world, env = world_file(req), gz_env(req)
        self.gz, self.env = [str(ENV / 'bin' / 'ruby'), str(ENV / 'bin' / 'gz'), 'sim'], env
        build_thrust_curve(env)
        self.spawn('gz', [*self.gz, '-s', '-r', '-v', '3', str(world)], patched(env, 'inet_ntoa'), core=True)
        if str(req.get('gui', '0')) == '1':
            self.gui = self.spawn_gui()
        run = LOGS / 'ardusub'
        run.mkdir(parents=True, exist_ok=True)
        # 參數同 sim/start.sh
        self.ardusub = self.spawn('ardusub', [
            str(NATIVE / 'bin' / 'ardusub'), '-S', '-w', '--model', 'JSON', '--speedup', '1',
            '--defaults', str(ROOT / 'firmware' / 'ardusub' / 'sitl.parm'), '-I0'], env, core=True, cwd=run,
            log=run / 'ardusub.out')
        # 用電池時，沒人碰的 Mac 幾分鐘就睡著，任務會莫名逾時。闔上螢幕還是會睡
        self.spawn('caffeinate', ['/usr/bin/caffeinate', '-i', '-w', str(self.ardusub.pid)], env)

    def spawn(self, name, cmd, env, core=False, cwd=None, log=None):
        out = open(log, 'wb') if log else subprocess.PIPE
        p = subprocess.Popen(cmd, env=env, cwd=cwd, stdin=subprocess.DEVNULL, stdout=out,
                             stderr=subprocess.STDOUT, start_new_session=True)
        if log:
            out.close()
        else:
            threading.Thread(target=self.pump, args=(name, p), daemon=True).start()
        self.all.append((name, p))
        if core:
            self.core.append((name, p))
        return p

    def spawn_gui(self):
        return self.spawn('gui', [*self.gz, '-g', '-v', '2'], patched(self.env, 'inet_ntoa', 'hide_ogre_window'))

    def reopen_gui(self):
        """視窗關掉了（不影響模擬）就再開一個。一開始沒開視窗的不管：GUI=0 改成 GUI=1 時，compose 會重建 simulator，整個重開。"""
        with self.lock:
            if self.gui and self.gui.poll() is not None and not self.stopped:
                self.gui = self.spawn_gui()

    def pump(self, name, p):
        for line in p.stdout:
            self.emit(f'[{name}] ' + line.decode(errors='replace').rstrip())

    def listening(self):
        r = subprocess.run(['/usr/sbin/lsof', '-nP', '-a', '-p', str(self.ardusub.pid),
                            f'-iTCP:{MAVLINK_PORT}', '-sTCP:LISTEN'], capture_output=True)
        return r.returncode == 0

    def dead(self):
        """已經結束的核心程式：(名稱, 結束碼)，都還在跑就是 None。"""
        for name, p in self.core:
            if p.poll() is not None:
                return name, p.returncode
        return None

    def stop(self):
        with self.lock:
            self.stopped = True
            # 直接 KILL，它們都沒有要收尾的東西。Gazebo 的訊號 handler 會配置記憶體，SIGINT 剛好落在 malloc 途中時
            # macOS 會讓它當掉、跳出「ruby 意外結束」；ardusub 等不到 Gazebo 的資料時不理 SIGTERM
            for _, p in self.all:
                if p.poll() is None:
                    try:
                        os.killpg(p.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
            for _, p in self.all:
                p.wait()


class Supervisor:
    def __init__(self):
        self.sim = None
        self.sim_lock = threading.Lock()
        self.infer = None
        self.quit = threading.Event()

    # ---- 推論服務：掛了就重開
    def keep_infer(self):
        weights = ROOT / 'ml' / 'rfdetr' / 'weights' / 'checkpoint_best_total.pth'
        while not self.quit.is_set():
            if weights.is_file():
                self.infer = subprocess.Popen([str(INFER_PYTHON), '-u', str(MAC / 'host' / 'infer_server.py'),
                                               str(weights)], stdin=subprocess.DEVNULL)
                self.infer.wait()
                if not self.quit.is_set():
                    print(f'infer_server 結束（{self.infer.returncode}），5 秒後重開', flush=True)
            self.quit.wait(5)

    # ---- 一條連線
    def handle(self, conn):
        with conn:
            try:
                f = conn.makefile('rb')
                req = json.loads(f.readline() or b'{}')
                cmd = req.get('cmd')
                if cmd == 'ping':
                    conn.sendall(json.dumps({'root': str(ROOT), 'pid': os.getpid(), 'rev': REV},
                                            ensure_ascii=False).encode() + b'\n')
                elif cmd == 'gui':
                    with self.sim_lock:
                        if self.sim:
                            self.sim.reopen_gui()
                    conn.sendall(b'{"ok": true}\n')
                elif cmd == 'quit':
                    conn.sendall(b'{"ok": true}\n')
                    self.quit.set()
                elif cmd == 'sim':
                    self.run_sim(conn, req)
            except (OSError, ValueError, KeyError) as e:
                print(f'連線錯誤：{type(e).__name__} {e}', flush=True)

    def run_sim(self, conn, req):
        send_lock = threading.Lock()

        def emit(line):
            try:
                with send_lock:
                    conn.sendall(line.encode() + b'\n')
            except OSError:
                pass

        with self.sim_lock:
            if self.sim:                    # 同時只能有一個（UDP 9002、TCP 5760）
                self.sim.stop()
            try:
                sim = self.sim = Sim(req, emit)
            except (OSError, ValueError) as e:
                emit(f'[mac] 開不起來：{e}')
                return
        print(f'模擬開始：{req["world"]}', flush=True)
        conn.settimeout(0.3)
        ready = False
        try:
            while not self.quit.is_set():
                dead = sim.dead()
                if dead:
                    emit(f'[mac] {dead[0]} 結束了（結束碼 {dead[1]}），模擬停止')
                    print(f'{dead[0]} 結束了（結束碼 {dead[1]}）', flush=True)
                    break
                if not ready and sim.listening():
                    ready = True
                    emit('@READY')
                try:
                    if conn.recv(256) == b'':
                        break               # 容器停了
                except TimeoutError:
                    pass
        except OSError:
            pass
        finally:
            sim.stop()
            print('模擬停止', flush=True)

    def main(self):
        try:
            os.setsid()         # 離開終端機的行程群組：mission.sh 按 Ctrl-C 時，船要先浮上來，模擬不能跟著停
        except PermissionError:
            pass
        for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
            signal.signal(s, lambda *_: self.quit.set())
        # OrbStack 會把容器開的埠也開在 macOS 上。容器裡的 gz 程式（相機橋接、裁判）比 Gazebo 早起來時，
        # 探索用的埠就被它佔走，Gazebo 綁不到、兩邊互相找不到。先在 127.0.0.1 佔著，OrbStack 就不會轉；
        # Gazebo 綁的是所有位址而且可以共用，不受影響
        self.held = [udp_socket('127.0.0.1', port) for port in GZ_DISCOVERY_PORTS]
        server = socket.create_server(('127.0.0.1', PORT))
        server.settimeout(0.5)
        threading.Thread(target=self.keep_infer, daemon=True).start()
        print(f'supervisor {os.getpid()} 聽 127.0.0.1:{PORT}', flush=True)
        try:
            while not self.quit.is_set():
                try:
                    conn, _ = server.accept()
                except TimeoutError:
                    continue
                conn.settimeout(None)
                threading.Thread(target=self.handle, args=(conn,), daemon=True).start()
        finally:
            server.close()
            if self.sim:
                self.sim.stop()
            if self.infer and self.infer.poll() is None:
                self.infer.terminate()
                self.infer.wait()


if __name__ == '__main__':
    Supervisor().main()
