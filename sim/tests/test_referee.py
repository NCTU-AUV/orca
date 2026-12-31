#!/usr/bin/env python3
"""sim/referee.py 的計分規則，不用開模擬：gz 的模組換成假的，位姿與接觸訊息直接餵給真的 Referee。只需要 ROS（rclpy）：

    source /opt/ros/humble/setup.bash && python3 sim/tests/test_referee.py        # CI 也跑這個
    python3 -m pytest -q sim/tests/test_referee.py

道具的位置從世界檔讀。預期的分數照 docs/sim/world-2027.md 的「事件與計分」手寫，不引用 referee.py 的常數
（引用的話常數改錯了測試還是會過）。真的碰撞、感測器有沒有發訊息，由 referee_check.py 對著模擬驗。
"""
import json
import math
import os
import sys
import tempfile
import types
import xml.etree.ElementTree as ET
from types import SimpleNamespace as NS

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
SIM = os.path.join(ROOT, 'sim')


class FakeGz:
    """gz.transport13.Node：scene/info 回傳 Sim 準備好的場景，topic 由 Sim 直接呼叫 referee 的 callback。"""
    scene = None

    def subscribe(self, *_args):
        return True

    def request(self, *_args):
        return FakeGz.scene is not None, FakeGz.scene


for mod, names in {'gz': [], 'gz.msgs10': [], 'gz.msgs10.contacts_pb2': ['Contacts'], 'gz.msgs10.empty_pb2': ['Empty'],
                   'gz.msgs10.pose_v_pb2': ['Pose_V'], 'gz.msgs10.scene_pb2': ['Scene'], 'gz.transport13': []}.items():
    sys.modules[mod] = types.ModuleType(mod)
    for n in names:
        setattr(sys.modules[mod], n, type(n, (), {}))
sys.modules['gz.transport13'].Node = FakeGz
sys.path[:0] = [SIM, os.path.join(ROOT, 'tools', 'sim')]
import rclpy  # noqa: E402
import referee as R  # noqa: E402
import start_at  # noqa: E402

DT = 0.02           # referee 每 20 ms 判斷一次
SPEED = 0.5         # 移動船的速度 [m/s]
FINAL, QUAL = 'sauvc_final.sdf', 'sauvc_qual.sdf'


def parse_pose(text):
    x, y, z, roll, pitch, yaw = [float(v) for v in text.split()]
    assert roll == pitch == 0
    return (x, y, z), (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def gz_pose(pose, **kw):
    (x, y, z), (qw, qx, qy, qz) = pose
    return NS(position=NS(x=x, y=y, z=z), orientation=NS(w=qw, x=qx, y=qy, z=qz), **kw)


def stamp(t):
    return NS(stamp=NS(sec=int(t), nsec=int(round((t - int(t)) * 1e9))))


class Sim:
    """一個世界加一個真的 Referee。位置都用 arena 座標（同 world-2027.md 的表），z = 0 是水面。
    vehicle：船的出發位置，不給就用世界檔的。"""
    ref = None

    def __init__(self, world, vehicle=None):
        if Sim.ref:
            Sim.ref.destroy_node()
        if not rclpy.ok():
            os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
            rclpy.init()
        os.environ.update(WORLD=world, LOG_DIR='/nonexistent')
        root = ET.parse(os.path.join(SIM, 'worlds', world)).getroot().find('world')
        self.arena = parse_pose(root.find("frame[@name='arena']/pose").text)
        self.kinds, self.start = {}, {}
        for inc in root.iter('include'):
            kind = inc.findtext('uri').split('://')[1]
            if kind in ('water', 'poolside_cam'):      # 池邊相機往下看（有 pitch），跟計分無關
                continue
            name = inc.findtext('name') or R.model_name(kind)
            el = inc.find('pose')
            pose = parse_pose(el.text)
            self.kinds[name] = kind
            self.start[name] = R.compose(self.arena, pose) if el.get('relative_to') else pose
        if vehicle:
            self.start[R.VEHICLE] = self.world_pose(*vehicle), self.start[R.VEHICLE][1]
        self.t = 100.0
        self.boot()
        self.ref = Sim.ref = R.Referee()
        self.events, self.orders = [], []
        self.ref.pub_event = NS(publish=lambda m: self.events.append(json.loads(m.data)))
        self.ref.pub_order = NS(publish=lambda m: self.orders.append(m.data))
        self.touching = {}          # 船正在碰的東西：(模型, link) → 船的哪個 collision
        self.settle()

    def boot(self):
        """模擬剛開好的狀態。"""
        self.moved = {}             # 動過的東西（模型，或 (模型, link)）→ 位姿。dynamic_pose/info 只發動過的
        self.vehicle = self.start[R.VEHICLE]
        ball = self.start.get('dropper_ball')
        self.ball_offset = R.to_local(self.vehicle, ball[0]) if ball else None
        self.ids, models = {}, []
        for i, (name, pose) in enumerate(self.start.items()):
            self.ids[name] = 100 * i + 1
            links = []
            for j, link in enumerate(ET.parse(os.path.join(SIM, 'models', self.kinds[name], 'model.sdf')).iter('link')):
                self.ids[name, link.get('name')] = 100 * i + 2 + j
                xyz = [float(v) for v in (link.findtext('pose') or '0 0 0').split()[:3]]
                links.append(NS(id=100 * i + 2 + j, name=link.get('name'), pose=gz_pose((xyz, (1, 0, 0, 0)))))
            models.append(NS(id=100 * i + 1, name=name, pose=gz_pose(pose), link=links))
        FakeGz.scene = NS(model=models)

    def step(self, seconds=DT):
        for _ in range(max(1, round(seconds / DT))):
            self.t += DT
            poses = [gz_pose(self.vehicle, id=self.ids[R.VEHICLE])]
            if self.ball_offset and 'dropper_ball' not in self.moved:
                poses.append(gz_pose(R.compose(self.vehicle, (self.ball_offset, (1, 0, 0, 0))),
                                     id=self.ids['dropper_ball']))
            poses += [gz_pose(p, id=self.ids[k]) for k, p in self.moved.items()]
            self.ref.on_poses(NS(header=stamp(self.t), pose=poses))
            for (model, link), part in self.touching.items():
                self.contact(model, link, part)
            self.ref.tick()

    def settle(self):
        """fetch_scene 每秒跑一次；拿到場景之前 referee 不判斷。"""
        self.step()
        self.ref.fetch_scene()
        self.step(0.1)

    def contact(self, model, link, part='orca::bumper_link::tube'):
        assert (model, link) in self.ids, f'{model} 沒有 {link} 這個 link'
        msg = NS(header=stamp(self.t), contact=[NS(collision1=NS(name=part), position=[],
                                                   collision2=NS(name=f'{model}::{link}::collision'))])
        (self.ref.on_ball_contacts if part.startswith('dropper_ball') else self.ref.on_contacts)(msg)

    def touch(self, model, link, seconds=0.2, part='orca::bumper_link::tube'):
        """碰著 seconds 秒，再離開 1 秒（超過 0.5 秒，下一次就算另一次）。"""
        self.touching[model, link] = part
        self.step(seconds)
        del self.touching[model, link]
        self.step(1.0)

    def world_pose(self, x, y, z):
        return R.compose(self.arena, ((x, y, z), (1, 0, 0, 0)))[0]

    def put(self, x, y, z):
        """瞬移（set_pose）。"""
        self.vehicle = self.world_pose(x, y, z), self.vehicle[1]
        self.step()

    def go(self, x, y, z):
        """等速直線移動過去。"""
        a, b = self.vehicle[0], self.world_pose(x, y, z)
        n = max(1, math.ceil(math.dist(a, b) / (SPEED * DT)))
        for i in range(1, n + 1):
            self.vehicle = tuple(p + (q - p) * i / n for p, q in zip(a, b)), self.vehicle[1]
            self.step()

    def drop_flare(self, colour):
        """flare 頂端的球掉到池底。"""
        self.moved[f'flare_{colour}', 'ball'] = (0.3, 0.0, 0.03), (1, 0, 0, 0)
        self.step(0.1)

    def drop_ball(self, x, y, z):
        """放球：球離開船，停在 (x, y, z)。"""
        self.moved['dropper_ball'] = self.world_pose(x, y, z), (1, 0, 0, 0)
        self.step(1.5)

    def pass_gate(self):
        """從 2 m 前沿中線穿過導航門，走到 2 m 後。"""
        x, y, z = self.at('gate')
        self.put(x, y - 2, z + 0.9)
        self.go(x, y + 2, z + 0.9)

    def at(self, name):
        """模型在 arena 座標的位置。"""
        return R.to_local(self.arena, self.start[name][0])

    def drum(self, kind):
        return self.at(next(n for n, k in self.kinds.items() if k == kind))

    def got(self, event):
        return [e for e in self.events if e['event'] == event]

    def points(self, event):
        return [e['points'] for e in self.got(event)]

    @property
    def score(self):
        return self.events[-1]['score']


# ---------------------------------------------------------------- 導航門、罰分、abort
def test_gate_pass():
    s = Sim(FINAL)
    assert s.orders == ['']                                 # flare 順序：還沒告知
    s.pass_gate()
    assert s.points('gate_passed') == [15] and s.score == 15
    assert s.orders == ['', 'R-B-Y']                        # 過了門才告知，世界檔寫 red blue yellow
    s.pass_gate()                                           # 再穿一次不再加分
    assert s.score == 15 and len(s.got('gate_passed')) == 2


def test_gate_pass_sampled_exactly_on_the_plane():
    s = Sim(FINAL)
    x, y, z = s.at('gate')
    (wx, wy, wz), _ = s.start['gate']                       # 世界的 +x = arena 的 +y
    s.put(x, y - 0.5, z + 0.9)
    for i in range(-25, 51):
        s.vehicle = (wx + i * 0.02, wy, wz + 0.9), s.vehicle[1]
        if i == 0:
            assert R.to_local(s.start['gate'], s.vehicle[0])[1] == 0.0
        s.step()
    assert s.points('gate_passed') == [15] and s.score == 15


def test_beside_or_above_the_gate_is_a_miss():
    for dx, dz in ((1.0, 0.9), (-1.0, 0.9), (0.0, 1.7)):    # 開口是中線左右 0.75 m、池底往上約 1.48 m
        s = Sim(FINAL)
        x, y, z = s.at('gate')
        s.put(x + dx, y - 2, z + dz)
        s.go(x + dx, y + 2, z + dz)
        assert not s.got('gate_passed') and len(s.got('gate_missed')) == 1 and s.score == 0, (dx, dz)
        assert s.orders == ['']


def test_whole_vehicle_has_to_pass_the_gate():
    s = Sim(FINAL)
    x, y, z = s.at('gate')
    s.put(x, y - 2, z + 0.9)
    s.go(x, y + 0.1, z + 0.9)                               # 船的中心過去了，船身還沒
    s.step(1.0)
    assert not s.got('gate_passed') and s.score == 0
    s.go(x, y + 1, z + 0.9)
    assert s.score == 15


def test_gate_touch_costs_2_each_time():
    s = Sim(FINAL)
    s.pass_gate()
    s.touch('gate', 'port_post')
    s.touch('gate', 'top_bar')
    assert s.points('penalty_gate') == [-2, -2] and s.score == 15 - 4


def test_interrupted_contact_within_half_a_second_is_one_touch():
    s = Sim(FINAL)
    for _ in range(3):
        s.contact('gate', 'port_post')
        s.step(0.4)
    assert s.points('penalty_gate') == [-2]


def test_five_floor_or_wall_touches_abort():
    s = Sim(FINAL)
    s.pass_gate()
    for link in ('floor_deep', 'wall_y25', 'floor_slope', 'wall_x50'):
        s.touch('pool', link)
    assert s.points('penalty_floor_wall') == [-5] * 4 and not s.got('abort') and s.score == 15 - 20
    s.touch('pool', 'wall_y0')
    assert s.score == 15 - 25
    assert [e['reason'] for e in s.got('abort')] == ['floor_wall_touches']
    s.drop_flare('red')                                     # abort 之後不再計分
    assert s.points('flare_ball_dropped') == [0] and s.score == 15 - 25


def test_more_than_ten_seconds_on_floor_or_wall_abort():
    s = Sim(FINAL)
    s.touch('pool', 'floor_deep', 6.0)
    s.touch('pool', 'wall_y0', 3.0)
    assert not s.got('abort')                               # 累計約 9 秒
    s.touch('pool', 'floor_deep', 2.0)
    assert [e['reason'] for e in s.got('abort')] == ['floor_wall_time'] and s.score == -15


def test_ball_counts_as_the_vehicle_only_while_attached():
    s = Sim(FINAL)
    part = 'dropper_ball::ball::collision'
    s.touch('pool', 'floor_deep', part=part)
    assert s.points('penalty_floor_wall') == [-5]
    x, y, _ = s.at('orca')
    s.drop_ball(x, y, -1.98)
    s.touch('pool', 'floor_deep', part=part)
    assert s.points('penalty_floor_wall') == [-5]


def test_orange_flare_aborts():
    s = Sim(FINAL)
    s.pass_gate()
    s.touch('orange_flare', 'tube')
    assert [e['reason'] for e in s.got('abort')] == ['orange_flare']
    s.drop_flare('red')
    s.touch('gate', 'port_post')
    assert s.score == 15                                    # 拿到的留著，之後不加也不扣


# ---------------------------------------------------------------- flare
def test_flares_in_the_announced_order():
    s = Sim(FINAL)
    s.pass_gate()
    for c in ('red', 'blue', 'yellow'):
        s.drop_flare(c)
    assert s.points('flare_ball_dropped') == [20, 20, 20] and s.points('flare_order_bonus') == [60]
    assert s.score == 15 + 60 + 60


def test_flares_in_the_wrong_order():
    s = Sim(FINAL)
    s.pass_gate()
    for c in ('blue', 'red', 'yellow'):
        s.drop_flare(c)
    assert s.points('flare_ball_dropped') == [20, 20, 20] and s.points('flare_order_bonus') == [0]
    assert s.score == 15 + 60


def test_nothing_counts_before_the_gate():
    s = Sim(FINAL)
    for c in ('red', 'blue', 'yellow'):
        s.drop_flare(c)
    x, y, z = s.drum('drum_red_pinger')
    s.drop_ball(x, y, z + 0.03)
    assert [e['counted'] for e in s.got('flare_ball_dropped') + s.got('ball_in_drum')] == [False] * 4
    assert s.score == 0


def test_start_after_navigation():
    """START=drop 的世界：導航當作完成，一開始就告知順序，flare 照算分。"""
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(SIM, 'worlds', FINAL)) as f:
            text, _ = start_at.to_drop(f.read())
        path = os.path.join(tmp, 'drop.sdf')
        with open(path, 'w') as f:
            f.write(text)
        s = Sim(path)
    assert s.orders == ['', 'R-B-Y']
    s.drop_flare('red')
    assert s.score == 20
    s.pass_gate()
    assert s.score == 20


# ---------------------------------------------------------------- 投球
def test_ball_in_drum():
    for kind, points in (('drum_blue', 30), ('drum_red_pinger', 50), ('drum_red', 10)):
        s = Sim(FINAL)
        s.pass_gate()
        x, y, z = s.drum(kind)
        s.drop_ball(x + 0.1, y, z + 0.03)
        assert len(s.got('ball_released')) == 1
        assert [(e['drum'], e['points']) for e in s.got('ball_in_drum')] == [(kind, points)]
        assert s.score == 15 + points


def test_ball_beside_or_on_the_rim_of_the_drum_misses():
    for dx, dz in ((0.5, 0.0), (0.0, 0.5)):                 # drum 口徑約 60 cm、高 30 cm
        s = Sim(FINAL)
        s.pass_gate()
        x, y, z = s.drum('drum_blue')
        s.drop_ball(x + dx, y, z + dz)
        assert not s.got('ball_in_drum') and len(s.got('ball_missed')) == 1 and s.score == 15, (dx, dz)


# ---------------------------------------------------------------- 上浮
def surface(gate=True, touched=False, dx=0.0):
    s = Sim(FINAL)
    if gate:
        s.pass_gate()
    x, y, z = s.at('surfacing_square')
    s.put(x + dx, y, z - 1.0)
    if touched:
        s.touch('surfacing_square', 'frame')
    s.go(x + dx, y, -0.21)                                  # 船浮著時原點在水面下 0.21 m
    s.step(1.5)
    assert [e['reason'] for e in s.got('run_ended')] == ['surfaced']
    return s


def test_surfacing():
    assert surface().score == 15 + 5 + 20
    assert surface(touched=True).score == 15 + 5
    assert surface(dx=0.8).score == 15 + 5                  # 船身超出框（內緣的一半約 0.95 m、半個船長 0.28 m）
    assert surface(gate=False).score == 5


def test_surfacing_needs_a_dive_and_one_second():
    s = Sim(FINAL)
    s.step(3.0)                                             # 出發時浮在水面
    x, y, _ = s.at('orca')
    s.go(x, y, -1.0)
    s.go(x, y, -0.21)
    s.step(0.5)
    s.go(x, y, -1.0)
    assert not s.got('surfaced')
    s.go(x, y, -0.21)
    s.step(1.5)
    assert s.points('surfaced') == [5]


# ---------------------------------------------------------------- 資格賽
def qualify():
    """出發時船尾貼著第 2 道的牆，下潛到 0.7 m。"""
    s = Sim(QUAL)
    s.contact('pool', 'wall_x0')                       # 出發前貼著牆不算碰池壁
    s.step(0.5)
    assert len(s.got('start_wall_touch')) == 1 and not s.got('qualification_failed')
    x, y, _ = s.at('orca')
    s.go(x, y, -0.7)
    return s


def cross_q_gate(s, to_x, offset=0.0):
    _, y, _ = s.at('q_gate_2')
    x = R.to_local(s.arena, s.vehicle[0])[0]
    s.go(x, y + offset, -0.7)
    s.go(to_x, y + offset, -0.7)


def test_qualification_there_and_back():
    s = qualify()
    cross_q_gate(s, 12.0)
    assert s.score == 1
    cross_q_gate(s, 8.0)
    assert s.points('gate_passed') == [1, 1] and s.score == 2
    assert [(e['reason'], e['qual_points']) for e in s.got('run_ended')] == [('completed', 2)]


def test_qualification_keeps_the_point_after_surfacing():
    s = qualify()
    cross_q_gate(s, 12.0)
    s.go(12.0, 12.0, -0.21)
    s.step(1.5)
    assert s.score == 1 and [(e['reason'], e['qual_points']) for e in s.got('run_ended')] == [('surfaced', 1)]


def test_qualification_beside_the_gate():
    s = qualify()
    cross_q_gate(s, 12.0, offset=1.0)
    assert len(s.got('gate_missed')) == 1 and s.score == 0


def test_qualification_any_touch_fails():
    for model, link in (('q_gate_2', 'port_post'), ('q_gate_2', 'float_bar'), ('pool', 'floor_slope'),
                        ('pool', 'wall_y0')):
        s = qualify()
        s.go(5.0, 12.0, -0.7)
        s.touch(model, link)
        assert len(s.got('qualification_failed')) == 1, (model, link)
        cross_q_gate(s, 12.0)
        assert s.score == 0


def test_qualification_must_touch_the_wall_at_start():
    s = Sim(QUAL, vehicle=(0.5, 12.0, -0.21))               # 船尾離牆 25 cm
    s.go(2.0, 12.0, -0.7)
    assert not s.got('start_wall_touch') and [e['reason'] for e in s.got('qualification_failed')] == ['no_wall_touch_at_start']


# ---------------------------------------------------------------- 重新開始
def test_simulator_restart_forgets_the_last_run():
    """只重開 simulator（模擬時間倒退）：計分從頭來，上一次掉過球的 flare 這次照算分。"""
    s = Sim(FINAL)
    for _ in range(2):
        s.pass_gate()
        s.drop_flare('yellow')
        assert s.points('flare_ball_dropped') == [20] and s.score == 15 + 20
        s.t = 1.0
        s.boot()
        s.settle()
        assert '模擬重開' in s.got('reset')[-1]['reason'] and s.score == 0
        s.events = []


def test_manual_reset_does_not_count_a_fallen_flare_again():
    """/sim/referee/reset：模擬沒有重開，已經掉下來的球不再算。"""
    s = Sim(FINAL)
    s.pass_gate()
    s.drop_flare('yellow')
    s.ref.request_reset('測試')
    s.step(0.1)
    s.pass_gate()
    s.step(0.5)
    assert len(s.got('flare_ball_dropped')) == 1 and s.score == 15


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for t in tests:
        t()
        print(f'ok  {t.__name__}')
