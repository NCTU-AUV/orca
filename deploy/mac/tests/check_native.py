#!/usr/bin/env python3
"""macOS 原生部分的測試：supervisor 的開關與更新、down.sh 關不關得乾淨、自動更新、修正 Gazebo 的小程式、推論服務換權重、
遙控 Jetson 時 Mac 這一端。

    deploy/mac/.pixi/envs/gz/bin/python3 deploy/mac/tests/check_native.py [TestSim.test_gui ...]

跑真的 up.sh、env.sh、supervisor.py，在一份暫存的 repo 裡，Gazebo、ArduSub、docker 都是假的，埠也不同，
可以跟真的模擬同時跑。約 20 秒。../check.sh 會跑這個；檔名不是 test_ 開頭，容器裡的 pytest 才不會收進去。
"""
import contextlib
import hashlib
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

MAC = Path(__file__).resolve().parent.parent
REPO = MAC.parent.parent
CLANG = ['/usr/bin/clang', '-Wall', '-Wextra', '-Wno-unused-parameter', '-Werror']

DOCKER = '''#!/bin/bash
echo "$*" >> "$FAKE/docker.log"
case "$*" in
  info*) [[ ! -f $FAKE/no_docker ]] ;;
  *'--entrypoint hostname '*) echo 192.168.0.2 ;;
  'ps --no-trunc '*orca-sitl*) cat "$FAKE/running" 2> /dev/null || true ;;
  'ps -q '*project=orca-sitl*) [[ ! -f $FAKE/open ]] || echo id ;;      # 模擬的容器開著
  'inspect -f '*) printf '%s\n' WORLD=orca_pool.sdf MAC_GUI=1 ;;
  'logs id') echo 'MAG0 initial yaw alignment complete' ;;
  'exec id '*' /mavros/state') echo 'connected: true' ;;
  'exec id pgrep '*) exit 1 ;;
  'image inspect orca-base') exit 1 ;;
esac
'''


LOAD = 'source ./lib/target.sh; which_target sim; load_env'


def free_port():
    with socket.create_server(('127.0.0.1', 0)) as s:
        return s.getsockname()[1]


def wait_until(ok, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if ok():
            return True
        time.sleep(0.02)
    return False


def script(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(0o755)


def copy(root, *names):
    for name in names:
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        (shutil.copytree if (REPO / name).is_dir() else shutil.copy)(REPO / name, root / name)


def fake_window(mac):
    """假的遙控視窗：印出埠和 PID，等著被關掉。"""
    script(mac / '.native/teleop/Orca Teleop.app/Contents/MacOS/Orca Teleop',
           '#!/bin/bash\necho "50000 $$"\nfor _ in {1..150}; do sleep 0.2; done\n')
    for name in ('teleop_window.m', 'teleop_window.plist', 'OCRA.ttf'):     # 比較舊，才不會重新編譯
        os.utime(mac / 'host' / name, (0, 0))


class Case(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name).resolve()


class TestSim(Case):
    """路徑裡有中文和空格，而且經過連結進來。"""

    def setUp(self):
        super().setUp()
        self.root, self.mac = self.tmp / '工作 區', self.tmp / '工作 區' / 'deploy' / 'mac'
        copy(self.root, 'deploy/lib', 'deploy/up.sh', 'deploy/mission.sh', 'deploy/teleop.sh', 'deploy/down.sh',
             'deploy/mac/env.sh', 'deploy/mac/window.sh', 'deploy/mac/host', 'deploy/sim/env.sh', 'docker',
             'src/orca_mission/trees', 'ml/rfdetr/fetch_weights.sh')
        (self.root / 'sim/worlds').mkdir(parents=True)
        (self.root / 'sim/worlds/orca_pool.sdf').touch()
        (self.root / '.dockerignore').touch()
        self.supervisor = self.mac / 'host/supervisor.py'
        text = self.supervisor.read_text()
        assert 'GZ_DISCOVERY_PORTS = (10317, 10318)' in text
        self.supervisor.write_text(text.replace('GZ_DISCOVERY_PORTS = (10317, 10318)', 'GZ_DISCOVERY_PORTS = ()'))

        bin, native = self.mac / '.pixi/envs/gz/bin', self.mac / '.native'
        script(bin / 'docker', DOCKER)
        script(bin / 'route', '#!/bin/bash\necho "  interface: bridge100"\n')
        script(bin / 'ipconfig', '#!/bin/bash\necho 192.168.0.1\n')
        script(bin / 'cmake', '#!/bin/bash\n[[ ! -f $FAKE/broken ]] || { echo "error: 寫錯了"; exit 1; }\n')
        script(bin / 'gz', '')
        (bin / 'python3').symlink_to(sys.executable)
        # 假的 Gazebo、ArduSub 要是真的執行檔：native_down 用執行檔找它們
        (self.tmp / 'stub.c').write_text('#include <unistd.h>\nint main(void) { for (;;) pause(); }\n')
        (native / 'bin').mkdir(parents=True)
        subprocess.run([*CLANG, '-o', bin / 'ruby', self.tmp / 'stub.c'], check=True)
        shutil.copy(bin / 'ruby', native / 'bin/ardusub')
        (native / 'build').mkdir()
        subprocess.run([*CLANG, '-dynamiclib', '-o', native / 'build/libinet_ntoa.dylib', MAC / 'plugins/inet_ntoa.c'],
                       check=True)
        shutil.copy(native / 'build/libinet_ntoa.dylib', native / 'build/libhide_ogre_window.dylib')
        script(self.mac / 'install.sh', '''#!/bin/bash
echo "$*" >> "$FAKE/install.log"
cd "$(dirname "$0")"
if [[ -f $FAKE/new_version ]]; then for f in .native/bin/ardusub .pixi/envs/gz/bin/ruby; do cp $f $f.new; mv $f.new $f; done; fi
''')
        (native / 'stamp').mkdir()
        (native / 'stamp/inputs').write_text('1')

        self.port = free_port()
        self.env = {'PATH': '/usr/bin:/bin:/usr/sbin:/sbin', 'HOME': str(self.tmp), 'LANG': 'zh_TW.UTF-8',
                    'ORCA_MAC_PORT': str(self.port), 'FAKE': str(self.tmp)}
        (self.tmp / 'link').symlink_to(self.root)
        self.addCleanup(self.kill_leftovers)
        self.addCleanup(self.bash, f'{LOAD}; native_down')

    def bash(self, command, **env):
        # 用 cd 進去，不用 cwd=：這樣 pwd 才會是經過連結的路徑，跟在終端機裡一樣
        return subprocess.run(['/bin/bash', '-c', f'cd "$FAKE/link/deploy"; {command}'], env={**self.env, **env},
                              stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              timeout=40)

    def up(self):
        r = self.bash(f'{LOAD}; need_compose; native_up')
        self.assertEqual(r.returncode, 0, r.stdout)
        return r.stdout

    def ask(self, request):
        with socket.create_connection(('127.0.0.1', self.port), 5) as s:
            s.sendall(json.dumps(request).encode() + b'\n')
            return json.loads(s.makefile().readline())

    def sim(self, gui='1'):
        """像 simulator 容器那樣連進來。"""
        s = socket.create_connection(('127.0.0.1', self.port), 5)
        self.addCleanup(s.close)
        s.sendall(json.dumps(dict(cmd='sim', world='orca_pool.sdf', gui=gui, gz_ip='127.0.0.1',
                                  gz_partition='test')).encode() + b'\n')
        return s

    def processes(self):
        """這份暫存 repo 開的程式：[(PID, 指令)]"""
        out = subprocess.run(['ps', '-axo', 'pid=,command='], stdout=subprocess.PIPE, text=True).stdout
        return [(int(line.split()[0]), line) for line in out.splitlines()
                if f'{self.mac}/' in line and 'check_native' not in line and ' -c ' not in line]

    def kill_leftovers(self):
        """測試沒過時，native_down 可能關不掉它們。"""
        for pid, _ in self.processes():
            with contextlib.suppress(ProcessLookupError):
                os.kill(pid, signal.SIGKILL)

    def running(self, text):
        return [pid for pid, line in self.processes() if text in line]

    def docker_log(self):
        return (self.tmp / 'docker.log').read_text()

    def test_reuse_and_restart(self):
        self.up()
        pid = self.ask({'cmd': 'ping'})['pid']
        self.assertEqual(self.up(), '')
        self.assertEqual(self.ask({'cmd': 'ping'})['pid'], pid)
        self.assertIn('--if-changed', (self.tmp / 'install.log').read_text())
        with self.supervisor.open('a') as f:
            f.write('# 改過\n')
        self.assertIn('改過了，重開', self.up())
        self.assertIn('compose stop simulator', self.docker_log())
        self.assertNotEqual(self.ask({'cmd': 'ping'})['pid'], pid)
        (self.mac / '.native/bin/ardusub').unlink()
        r = self.bash(f'{LOAD}; echo 載入成功; native_up')
        self.assertNotEqual(r.returncode, 0)
        self.assertIn('載入成功', r.stdout)
        self.assertIn('先跑 deploy/setup.sh', r.stdout)
        (self.tmp / 'docker.log').write_text('')
        r = self.bash('./mission.sh sim')
        self.assertNotEqual(r.returncode, 0)
        self.assertIn('先跑 deploy/setup.sh', r.stdout)
        self.assertNotRegex(self.docker_log(), '(?m)^compose')      # 不要 build 完映像才說

    def test_gui(self):
        """視窗關掉了，再跑一次 ./up.sh sim 只補開視窗。"""
        self.up()
        s = self.sim()
        self.assertTrue(wait_until(lambda: self.running(' -g ') and self.running('ardusub')))
        server, gui = self.running(' -s '), self.running(' -g ')
        environ = subprocess.run(['ps', 'eww', '-o', 'command=', '-p', str(server[0])], stdout=subprocess.PIPE,
                                 text=True).stdout
        self.assertIn('DYLD_INSERT_LIBRARIES', environ)
        (self.tmp / 'open').touch()
        run = lambda: self.bash('./up.sh sim')
        r = run()
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn('沿用已經開著的模擬', r.stdout)
        self.assertEqual(self.running(' -g '), gui)                 # 還開著：不會開第二個
        os.kill(gui[0], signal.SIGTERM)
        self.assertTrue(wait_until(lambda: not self.running(' -g ')))
        self.assertEqual(run().returncode, 0)
        self.assertEqual(len(self.running(' -g ')), 1)
        self.assertEqual(self.running(' -s '), server)              # 模擬沒有重來
        assertions = subprocess.run(['pmset', '-g', 'assertions'], stdout=subprocess.PIPE, text=True).stdout
        self.assertIn(f'{self.running("ardusub")[0]}', assertions)  # caffeinate -w <ardusub>
        s.close()
        self.assertTrue(wait_until(lambda: not self.running(' sim ') and not self.running('ardusub')))
        self.ask({'cmd': 'gui'})                                    # 模擬停了：不會開
        self.assertEqual(self.running(' -g '), [])
        self.sim(gui='0')
        self.assertTrue(wait_until(lambda: self.running(' -s ')))
        self.ask({'cmd': 'gui'})
        self.assertEqual(self.running(' -g '), [])

    def test_plugin_does_not_compile(self):
        self.up()
        (self.tmp / 'broken').touch()
        self.assertIn('寫錯了', self.sim().makefile().read())
        self.assertEqual(self.running(' sim '), [])

    def test_down(self):
        """supervisor 被 kill -9、OrbStack 沒開，都要關得乾淨。"""
        self.up()
        self.sim()
        self.assertTrue(wait_until(lambda: self.running(' -g ') and self.running('ardusub')))
        os.kill(self.ask({'cmd': 'ping'})['pid'], signal.SIGKILL)
        self.assertTrue(self.running(' -s '))
        # OrbStack 會替容器打開 Mac 上的檔案。只是開著檔案的程式不能一起砍掉
        with open(self.mac / '.native/bin/ardusub') as a, open(self.mac / '.pixi/envs/gz/bin/ruby') as b:
            reader = subprocess.Popen(['/bin/sleep', '60'], stdin=a, stdout=b)
        self.addCleanup(reader.wait)
        self.addCleanup(reader.kill)
        self.assertEqual(self.bash('./down.sh sim').returncode, 0)
        self.assertEqual(self.processes(), [])
        self.assertIsNone(reader.poll())
        # 當掉之後又更新了執行檔
        self.up()
        self.sim()
        self.assertTrue(wait_until(lambda: self.running(' -s ') and self.running('ardusub')))
        os.kill(self.ask({'cmd': 'ping'})['pid'], signal.SIGKILL)
        (self.tmp / 'new_version').touch()
        self.up()
        self.assertEqual(self.running(' -s ') + self.running('ardusub'), [])
        (self.tmp / 'no_docker').touch()
        r = self.bash('./down.sh sim')
        self.assertIn('OrbStack 沒開', r.stdout)
        self.assertEqual(self.processes(), [])

    def test_weights_warning(self):
        weights = self.root / 'ml/rfdetr/weights/checkpoint_best_total.pth'
        weights.parent.mkdir()
        weights.write_text('別的權重')
        self.assertIn('跟 repo 指定的版本不一樣', self.up())
        (self.root / 'ml/rfdetr/fetch_weights.sh').write_text(f'SHA256={hashlib.sha256(weights.read_bytes()).hexdigest()}\n')
        self.assertEqual(self.up(), '')

    def test_teleop_guard(self):
        """調 drum_cv、看行為樹時可以開；另一個 teleop、任務在跑時不行。"""
        fake_window(self.mac)
        (self.tmp / 'open').touch()
        for command, message in (
                ('"/entrypoint.sh python3 /orca/tools/cv/drum_cv.py --headless"', ''),
                ('"/entrypoint.sh py-trees-tree-watcher"', ''),
                ('"/entrypoint.sh mission gate_pass"', '任務還在跑'),
                ('"/entrypoint.sh python3 /mac/teleop_remote.py"', '鍵盤操控還在跑')):
            service = 'mission' if ' mission ' in command else 'gui_tools'
            (self.tmp / 'running').write_text(f'1a2b {service} {command}\n')
            (self.tmp / 'docker.log').write_text('')
            r = self.bash('./teleop.sh sim --gain 0.4')
            self.assertEqual(r.returncode, 1 if message else 0, r.stdout)
            self.assertIn(message, r.stdout)
            self.assertEqual('teleop_remote.py --max-depth 1.2 --gain 0.4' in self.docker_log(), not message)


class TestInstall(Case):
    """install.sh --if-changed：下載、編譯 Gazebo 外掛是假的。"""

    def setUp(self):
        super().setUp()
        self.mac, self.env = self.tmp / 'deploy/mac', self.tmp / 'deploy/mac/.pixi/envs/gz/bin'
        copy(self.tmp, 'deploy/mac/install.sh', 'deploy/mac/pixi.toml', 'deploy/mac/pixi.lock', 'deploy/mac/plugins',
             'docker/sim.Dockerfile')
        native = self.mac / '.native'
        args = dict(line[4:].split('=', 1) for line in (self.tmp / 'docker/sim.Dockerfile').read_text().splitlines()
                    if line.startswith('ARG ') and '=' in line)
        (native / 'stamp').mkdir(parents=True)
        (native / 'stamp/pixi').write_text(re.search('^PIXI_VERSION=(.*)', (self.mac / 'install.sh').read_text(), re.M)[1])
        (native / 'stamp/ardusub').write_text(args['ARDUPILOT_TAG'])
        (native / 'stamp/ardupilot_gazebo').write_text(args['ARDUPILOT_GAZEBO_REF'])
        (native / 'src/ardupilot_gazebo').mkdir(parents=True)
        script(native / 'bin/ardusub', '')
        script(native / 'bin/pixi', '#!/bin/bash\ncp "${@: -1}" "$FAKE/installed"\n'
                                    '[[ ! -f $FAKE/pull ]] || cat "$FAKE/pull" >> "${@: -1}"\n')
        script(self.env / 'cmake', '#!/bin/bash\n[[ ! -f $FAKE/broken ]]\n')
        script(self.env / 'git', '#!/bin/bash\necho 1234567\n')
        self.weights = self.tmp / 'ml/rfdetr/weights/checkpoint_best_total.pth'
        self.weights.parent.mkdir(parents=True)
        script(self.tmp / 'ml/rfdetr/fetch_weights.sh', f'#!/bin/bash\necho official > "{self.weights}"\n')

    def install(self, *args):
        r = subprocess.run(['/bin/bash', self.mac / 'install.sh', *args], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, text=True, timeout=40,
                           env={'PATH': '/usr/bin:/bin:/usr/sbin:/sbin', 'HOME': str(self.tmp), 'FAKE': str(self.tmp)})
        return r.returncode, r.stdout

    def assert_up_to_date(self):
        self.assertEqual(self.install('--if-changed'), (0, ''))
        self.assertEqual((self.tmp / 'installed').read_text(), (self.mac / 'pixi.toml').read_text())

    def test_weights(self):
        """自動更新不能蓋掉自己放的權重。"""
        self.assertEqual(self.install('--if-changed')[0], 0)
        self.assertEqual(self.weights.read_text(), 'official\n')     # 沒有就下載
        self.assert_up_to_date()
        self.weights.write_text('自己訓練的')
        with (self.mac / 'pixi.toml').open('a') as f:
            f.write('# 新版\n')
        code, out = self.install('--if-changed')
        self.assertEqual(code, 0, out)
        self.assertIn('更新', out)
        self.assertEqual(self.weights.read_text(), '自己訓練的')
        self.assert_up_to_date()
        self.install()                                             # 自己跑的話照舊
        self.assertEqual(self.weights.read_text(), 'official\n')

    def test_interrupted(self):
        """更新到一半失敗、又換回原本的分支：要重做，不能以為沒變。"""
        self.install()
        old = (self.mac / 'pixi.toml').read_text()
        (self.mac / 'pixi.toml').write_text(old + '# 別的分支\n')
        (self.tmp / 'broken').touch()
        self.assertNotEqual(self.install('--if-changed')[0], 0)
        (self.tmp / 'broken').unlink()
        (self.mac / 'pixi.toml').write_text(old)
        self.assertEqual(self.install('--if-changed')[0], 0)
        self.assert_up_to_date()

    def test_pulled_during_install(self):
        """安裝到一半時 git pull：下次要再做一遍。"""
        (self.tmp / 'pull').write_text('# 剛拉下來的\n')
        self.assertEqual(self.install()[0], 0)
        (self.tmp / 'pull').unlink()
        self.assertEqual(self.install('--if-changed')[0], 0)
        self.assert_up_to_date()


class TestJetson(Case):
    """從 Mac 遙控真船：視窗、ssh 是假的，船上是暫存資料夾。"""

    def test_teleop(self):
        remote = self.tmp / 'jetson/workspace/orca/deploy/teleop.sh'
        copy(self.tmp, 'deploy/lib', 'deploy/teleop.sh', 'deploy/mac/window.sh', 'deploy/mac/host')
        mac = self.tmp / 'deploy/mac'
        fake_window(mac)
        script(self.tmp / 'bin/ssh', '''#!/bin/bash
while [[ $1 == -* ]]; do case $1 in -o|-R) echo "$2" >> "$FAKE/ssh.log"; shift 2 ;; *) shift ;; esac; done
echo "$1" >> "$FAKE/ssh.log"; shift
cd "$FAKE/jetson" && exec bash -c "$*"
''')
        env = {'PATH': f'{self.tmp}/bin:/usr/bin:/bin:/usr/sbin:/sbin', 'HOME': str(self.tmp), 'FAKE': str(self.tmp),
               'LANG': 'zh_TW.UTF-8'}
        run = lambda: subprocess.run(['/bin/bash', self.tmp / 'deploy/teleop.sh', '--gain', '0.4'], env=env, text=True,
                                     stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=20)
        remote.parent.mkdir(parents=True)
        r = run()
        self.assertEqual(r.returncode, 1)
        self.assertIn('先跑 ./update.sh', r.stdout)
        script(remote, '#!/bin/bash\nprintf "[%s]" "$ORCA_WINDOW" "$@"\nexit 3\n')
        r = run()
        self.assertEqual(r.returncode, 3, r.stdout)
        self.assertIn('[127.0.0.1:50000][--gain][0.4]', r.stdout)
        log = (self.tmp / 'ssh.log').read_text().splitlines()
        self.assertIn('127.0.0.1:50000:127.0.0.1:50000', log)
        self.assertIn('orin', log)
        window = lambda: f'{mac}/.native/teleop' in subprocess.run(['ps', '-axo', 'command='], stdout=subprocess.PIPE,
                                                                   text=True).stdout
        self.assertTrue(wait_until(lambda: not window(), 3.0))      # 視窗要一起關掉，船才會上鎖


class TestPrograms(Case):
    def test_compile(self):
        for source in ('plugins/hide_ogre_window.m', 'host/teleop_window.m'):
            subprocess.run([*CLANG, '-fobjc-arc', '-fsyntax-only', MAC / source], check=True)

    def test_inet_ntoa(self):
        """兩條執行緒同時轉位址：系統的會壞，載入 plugins/inet_ntoa.c 之後不會。"""
        (self.tmp / 'race.c').write_text('''
#include <arpa/inet.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
static void *run(void *want) {
  struct in_addr address = {inet_addr(want)};
  long bad = 0;
  for (int i = 0; i < 1000000; i++) bad += strcmp(inet_ntoa(address), want) != 0;
  return (void *)bad;
}
int main(void) {
  pthread_t a, b;
  void *x, *y;
  pthread_create(&a, NULL, run, "192.168.139.2");
  pthread_create(&b, NULL, run, "10.0.0.1");
  pthread_join(a, &x);
  pthread_join(b, &y);
  printf("%ld\\n", (long)x + (long)y);
}
''')
        lib, race = self.tmp / 'lib.dylib', self.tmp / 'race'
        subprocess.run([*CLANG, '-dynamiclib', '-o', lib, MAC / 'plugins/inet_ntoa.c'], check=True)
        subprocess.run([*CLANG, '-O2', '-o', race, self.tmp / 'race.c'], check=True)
        bad = [int(subprocess.run([race], env=env, stdout=subprocess.PIPE, check=True).stdout)
               for env in ({}, {'DYLD_INSERT_LIBRARIES': str(lib)})]
        self.assertGreater(bad[0], 0)       # 哪天變成 0，表示 macOS 修好了，這個外掛可以拿掉
        self.assertEqual(bad[1], 0)

    def test_new_weights(self):
        """權重檔換過，偵測節點下次連上來時結束，讓 supervisor 重開。"""
        stubs = {'torch': 'float16 = 0\ndef autocast(*a, **k):\n    import contextlib\n    return contextlib.nullcontext()',
                 'numpy': '', 'PIL/__init__': '', 'PIL/Image': 'def new(*a): pass',
                 'rfdetr': 'class RFDETRLarge:\n    def __init__(self, pretrain_weights, **k):\n'
                           '        self.class_names = [open(pretrain_weights).read()]\n'
                           '    def predict(self, *a, **k): pass'}
        for name, text in stubs.items():
            path = self.tmp / 'stubs' / (name + '.py')
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
        weights, port = self.tmp / 'w.pth', free_port()
        weights.write_text('old')
        server = subprocess.Popen([sys.executable, '-u', MAC / 'host/infer_server.py', weights], stdout=subprocess.PIPE,
                                  env={'PYTHONPATH': str(self.tmp / 'stubs'), 'ORCA_MAC_INFER_PORT': str(port)})
        self.addCleanup(server.stdout.close)
        self.addCleanup(server.wait)
        self.addCleanup(server.kill)
        server.stdout.readline()            # 就緒
        for _ in range(2):
            with socket.create_connection(('127.0.0.1', port), 5) as s:
                self.assertIn(b'old', s.recv(100))
        self.assertIsNone(server.poll())
        weights.write_text('newer')
        with socket.create_connection(('127.0.0.1', port), 5) as s:
            self.assertEqual(s.recv(100), b'')
        self.assertEqual(server.wait(5), 0)


if __name__ == '__main__':
    unittest.main()
