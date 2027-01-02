#!/usr/bin/env python3
"""持續檢查船上的設備：飛控、kill switch、相機、偵測、放球機構有沒有接好、資料有沒有一直進來。

compose.yaml 的 checks 服務跑 `serve`：up.sh 起來之後就一直在跑，誰要知道現在的狀態就來問，馬上有答案，
不用每次重新連一輪。在容器裡問（docker exec <checks 容器> python3 /jetson/checks.py …）：

    checks.py wait                         # 等到設備就緒。必要的等不到就失敗，結束碼 1（up.sh）。--no-camera：不等相機和偵測
    checks.py show                         # 現在有哪些問題，一行一個；都好就不印（status.sh）
    checks.py ok 飛控                       # 這個設備好不好，只看結束碼
    checks.py task gate_pass -p depth=0.5  # 這個任務現在還缺什麼，一行一個；不缺結束碼 0，還缺 1（mission.sh）
    checks.py checklist gate_pass          # 這個任務的檢查清單，一行一項

- 任務缺什麼，用的是行為樹自己的 WaitReady（orca_mission），條件跟任務啟動後檢查的一樣。任務啟動後照樣會再檢查，
  這裡只是讓人在按 Enter 之前就看到。
- 差別是這裡看「現在還在不在送」：收到過、後來斷線的也算有問題。
- 只聽、不發任何指令。狀態改變時印一行（docker compose logs checks，也會存進場次的 containers.log）。
- 任務的程式、設定、這個檔案改過（update.sh），下次有人問的時候會自己重新載入。
"""
import argparse
import json
import math
import os
import socket
import socketserver
import sys
import threading
import time

SOCKET = os.environ.get('ORCA_CHECKS_SOCKET', '/tmp/orca-checks.sock')
START_LIMIT = 60.0      # serve 剛起來要載入 ROS，問的人最多等幾秒
STATE_STALE_S = 3.0     # /mavros/state 是 1 Hz
CAMERA_STALE_S = 2.0
DETECTIONS_STALE_S = 2.0
KILL_STALE_S = 1.0      # 10 Hz
OPTIONAL_LIMIT = 20.0   # 不必要的設備，serve 起來後最多等它幾秒

# 名稱 → (最多等幾秒, 沒等到時的提示)。None：沒有也能開工，只提醒
DEVICES = {
    '飛控': (60, '飛控的 USB 插好了嗎（ls /dev/serial/by-id/）？看 docker compose logs fc_adapter'),
    'kill switch': (30, '看 docker compose logs kill_switch'),
    '前相機': (60, 'D435i 插好了嗎？有沒有別的程式佔著（hw_check 的面板、~/rfdetr_jetson）？看 docker compose logs camera'),
    '偵測': (120, '看 docker compose logs object_detector'),
    '深度、航向': (None, '看 docker compose logs fc_adapter'),
    '底部相機': (None, '投球要用。看 docker compose logs bottom_camera'),
    '放球機構': (None, '投球會放不了球。看 docker compose logs ball_dropper（腳位、pinmux）'),
}

CAMERAS = ('前相機', '偵測', '底部相機')
# 有畫面、只是沒有內參：遙控、錄影、偵測都能用，所以起服務時只提醒。用到前視的任務由 WaitReady 擋（task）
UNCALIBRATED = '沒有內參（沒校正）'


# ---------- 問的人（只用標準函式庫，不載入 ROS，才快） ----------

def ask(request, limit=START_LIMIT):
    """問 serve 一次。還沒起來、正在重新載入就等一下再問。"""
    deadline = time.monotonic() + limit
    while True:
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
                s.settimeout(10.0)
                s.connect(SOCKET)
                s.sendall(json.dumps(request).encode() + b'\n')
                answer = json.loads(s.makefile().readline() or '{}')
            if answer:
                return answer
        except (OSError, ValueError):
            pass
        if time.monotonic() > deadline:
            sys.exit('檢查程式沒有回應。看 docker compose logs checks')
        time.sleep(0.2)


def wait(skip=()):
    t0, said = time.monotonic(), None
    while True:
        answer = ask({'cmd': 'show'})
        bad = {n: p for n, p in answer['problems'].items() if n not in skip}
        needed = [n for n in bad if DEVICES[n][0] and bad[n] != UNCALIBRATED]
        # 不必要的設備給它一點時間起來；serve 已經跑很久、還是沒有的話就是真的沒有，不用再等
        if not needed and (not bad or answer['uptime'] > OPTIONAL_LIMIT):
            break
        text = '、'.join(needed or bad)
        if text != said:
            print(f'等{text}', flush=True)
            said = text
        for name in needed:
            limit, hint = DEVICES[name]
            if time.monotonic() - t0 > limit:
                print(f'{limit} 秒內沒等到{name}：{bad[name]}。{hint}', file=sys.stderr)
                return 1
        time.sleep(0.5)
    print(f'設備就緒：{"、".join(n for n in DEVICES if n not in bad and n not in skip)}', flush=True)
    for name, problem in bad.items():
        hint = '用到這台相機的任務不會開始' if problem == UNCALIBRATED else DEVICES[name][1]
        print(f'注意，{name}：{problem}。{hint}', file=sys.stderr)
    return 0


def main():
    ap = argparse.ArgumentParser(description='持續檢查船上的設備')
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('serve', 'show'):
        sub.add_parser(name)
    sub.add_parser('wait').add_argument('--no-camera', action='store_true')
    sub.add_parser('ok').add_argument('device', choices=DEVICES)
    for name in ('task', 'checklist'):
        p = sub.add_parser(name)
        p.add_argument('tree')
        p.add_argument('-p', '--param', action='append', default=[])
    args = ap.parse_args()

    if args.cmd == 'serve':
        return serve()
    if args.cmd == 'wait':
        return wait(CAMERAS if args.no_camera else ())
    if args.cmd == 'show':
        for name, problem in ask({'cmd': 'show'}, limit=3.0)['problems'].items():
            print(f'{name}：{problem}')
        return 0
    if args.cmd == 'ok':
        return int(args.device in ask({'cmd': 'show'})['problems'])
    answer = ask({'cmd': args.cmd, 'tree': args.tree, 'params': args.param})
    if 'error' in answer:
        print(f'載入失敗：{answer["error"]}', file=sys.stderr)
        return 2
    for line in answer['lines']:
        print(line)
    return int(args.cmd == 'task' and bool(answer['lines']))


# ---------- 一直在跑的那個 ----------

def fingerprint():
    """任務的程式、設定、這個檔案有沒有改過。"""
    import orca_mission
    out = []
    for top in {os.path.dirname(os.path.realpath(orca_mission.__file__)), os.environ.get('ORCA_MISSION_CONFIG_DIR', '')}:
        for folder, _, files in os.walk(top):
            out += [os.path.join(folder, f) for f in files if f.endswith(('.py', '.yaml'))]
    return sorted((p, os.stat(p).st_mtime_ns, os.stat(p).st_size) for p in [*out, os.path.realpath(__file__)])


def close_on_exec():
    """讓開著的檔案在 execv 時關掉。

    Fast DDS 開的不會自己關，它在 /dev/shm 的鎖會留給重新載入後的程式：那個埠沒人在用卻一直鎖著，
    之後每個新開的 ROS 程式都會印 Failed init_port fastrtps_portXXXX: open_and_lock_file failed。
    """
    for fd in map(int, os.listdir('/proc/self/fd')):
        if fd > 2:
            try:
                os.set_inheritable(fd, False)
            except OSError:      # 列完之後剛好關掉的
                pass


def serve():
    import rclpy
    from mavros_msgs.msg import ManualControl, State
    from orca_mission.bt.behaviours import Context, WaitReady
    from orca_mission.bt.loader import build, find_tree, read
    from orca_mission.node import CONTROL_TOPIC, checklist_items, find_config, load_config, parse_overrides
    from orca_mission.perception import BUCKET_SOURCE, MAT_SOURCE, Perception
    from orca_mission.snapshot import Snapshot
    from orca_mission.vehicle import VehicleState
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Imu
    from std_msgs.msg import Bool, Float64
    from vision_msgs.msg import Detection2DArray

    loaded = fingerprint()
    cameras = load_config(find_config(None))[0]

    class Checks(Node):
        def __init__(self):
            super().__init__('checks')
            self.t0 = time.monotonic()
            self.vehicle = VehicleState()
            self.perception = Perception(cameras)
            self.seen = {}                  # 名稱 → 最後一次收到的時間（time.monotonic()）
            self.killed = self.holding = None
            self.frames = {}                # 給 Snapshot 的偵測，只有綠墊、桶子模型的（on_extra）
            self.controllers = self.droppers = 0
            self.said = None
            now = time.monotonic
            listen = self.create_subscription
            listen(State, '/mavros/state',
                   lambda m: self.vehicle.on_state(now(), m.connected, m.armed, m.mode), qos_profile_sensor_data)
            listen(Float64, '/mavros/global_position/rel_alt',
                   lambda m: self.vehicle.on_rel_alt(now(), m.data), qos_profile_sensor_data)
            listen(Imu, '/mavros/imu/data', self.on_imu, qos_profile_sensor_data)
            listen(ManualControl, '/mavros/manual_control/send', lambda m: self.vehicle.on_adapter(now()), 10)
            listen(Detection2DArray, '/detections', lambda m: self.seen.update(detections=now()), 10)
            listen(Detection2DArray, '/detections/mat', lambda m: self.on_extra(m, MAT_SOURCE), 10)
            listen(Detection2DArray, '/detections/bucket', lambda m: self.on_extra(m, BUCKET_SOURCE), 10)
            listen(Bool, '/kill_switch', self.on_kill, 10)
            listen(Bool, '/ball_dropper/holding', lambda m: setattr(self, 'holding', m.data),
                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            for cam in cameras:
                listen(CameraInfo, cam.info_topic, lambda m, cam=cam: self.on_camera(cam.name, m), qos_profile_sensor_data)
            self.create_timer(0.5, self.on_timer)

        def on_imu(self, m):
            q = m.orientation
            self.vehicle.on_orientation(time.monotonic(), q.x, q.y, q.z, q.w)

        def on_kill(self, m):
            self.killed = m.data
            self.seen['kill'] = time.monotonic()

        def on_extra(self, m, source):
            """投球開了 fill_min 時，WaitReady 要看得到底部的藍色比例；drop_ball_bucket 要收得到桶子模型。
            任務看的是拍攝時間，所以這裡也是（換成 snapshot() 的時鐘）：相機的時鐘不對的話，按 Enter 之前就要知道。"""
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            t = time.monotonic() - (self.get_clock().now().nanoseconds * 1e-9 - stamp)
            found = [(r.hypothesis.class_id, r.hypothesis.score, d.bbox.center.position.x, d.bbox.center.position.y,
                      d.bbox.size_x, d.bbox.size_y) for d in m.detections for r in d.results[:1]]
            self.perception.on_detections(t, m.header.frame_id, found, lambda t: math.nan, source)
            self.frames = self.perception.snapshot()        # 整個換掉：回答問題的是別的執行緒

        def on_camera(self, name, m):
            self.perception.on_camera_info(name, m.width, m.height, m.k)
            self.seen[name] = time.monotonic()

        def fresh(self, name, limit):
            return time.monotonic() - self.seen.get(name, -math.inf) < limit

        def snapshot(self):
            now, v = time.monotonic(), self.vehicle
            alive = {c.name for c in cameras if self.fresh(c.name, CAMERA_STALE_S)}
            return Snapshot(
                now=now, connected=v.connected and now - v.state_t < STATE_STALE_S, armed=v.armed, mode=v.mode,
                adapter_alive=v.adapter_alive(now), telemetry_ok=v.fresh(now),
                killed=self.killed if self.fresh('kill', KILL_STALE_S) else None,
                cameras_ready=frozenset(alive & set(self.perception.intrinsics)),
                cameras_uncalibrated=frozenset(alive & self.perception.uncalibrated),
                detections_t=self.seen.get('detections', -math.inf), frames=self.frames,
                dropper_holding=self.holding if self.droppers else None)

        def problems(self):
            """設備名稱 → 哪裡不對。只看接上了沒、有沒有在送，不看這個任務用不用得到。"""
            s, out = self.snapshot(), {}
            if not s.connected:
                out['飛控'] = '沒連線'
            elif not s.telemetry_ok:
                out['深度、航向'] = '收不到'
            elif not s.adapter_alive:
                out['深度、航向'] = 'adapter 沒在送 MANUAL_CONTROL'
            if s.killed is None:
                out['kill switch'] = '收不到 /kill_switch'
            for name, camera in ('前相機', 'front'), ('底部相機', 'bottom'):
                if camera in s.cameras_uncalibrated:
                    out[name] = UNCALIBRATED
                elif camera not in s.cameras_ready:
                    out[name] = '沒有畫面'
            if not self.fresh('detections', DETECTIONS_STALE_S):
                out['偵測'] = '沒有結果'
            if s.dropper_holding is None:
                out['放球機構'] = '沒有回報'
            return {name: out[name] for name in DEVICES if name in out}

        def on_timer(self):
            self.controllers = self.count_publishers(CONTROL_TOPIC)
            self.droppers = self.count_publishers('/ball_dropper/holding')
            bad = self.problems()
            if bad == self.said:
                return
            for name, problem in bad.items():
                if (self.said or {}).get(name) != problem:
                    self.get_logger().warn(f'{name}：{problem}')
            for name in self.said or {}:
                if name not in bad:
                    self.get_logger().info(f'{name}：好了')
            self.said = bad

        def missing(self, tree, params):
            """這棵樹的 WaitReady 現在還缺什麼。"""
            # WaitReady 是在任務裡跑的，任務自己也在發 /auv_control，所以這裡多算一個
            ctx = Context(kill_switch=os.environ.get('ORCA_KILL_SWITCH') == '1',
                          control_publishers=lambda: self.controllers + 1)
            root = build(read(find_tree(tree), parse_overrides(params)), ctx)
            snap = self.snapshot()
            return list(dict.fromkeys(
                m for node in root.iterate() if isinstance(node, WaitReady) for m in node.missing(snap)))

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            request = json.loads(self.rfile.readline() or '{}')
            cmd = request.get('cmd')
            if cmd in ('task', 'checklist') and fingerprint() != loaded:
                print('程式改過了，重新載入', flush=True)
                close_on_exec()
                os.execv(sys.executable, [sys.executable, *sys.argv])       # 問的人沒收到回答，會再問一次
            try:
                if cmd == 'show':
                    answer = {'problems': node.problems(), 'uptime': time.monotonic() - node.t0}
                elif cmd == 'task':
                    answer = {'lines': node.missing(request['tree'], request['params'])}
                else:
                    spec = read(find_tree(request['tree']), parse_overrides(request['params']))
                    answer = {'lines': checklist_items(spec['root'])}
            except Exception as e:      # 樹寫錯、-p 寫錯：告訴問的人，自己繼續跑
                answer = {'error': str(e)}
            self.wfile.write(json.dumps(answer, ensure_ascii=False).encode() + b'\n')

    class Server(socketserver.ThreadingUnixStreamServer):
        daemon_threads = True

    rclpy.init()
    node = Checks()
    if os.path.exists(SOCKET):
        os.unlink(SOCKET)
    server = Server(SOCKET, Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C、docker stop
        pass
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
