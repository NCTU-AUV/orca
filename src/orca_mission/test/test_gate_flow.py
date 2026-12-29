"""過門的行為樹（trees/gate_pass.yaml）在平面模型裡跑。

流程：下潛 → 航向鎖住、只用 sway 平移對準（CenterGate）→ 接近（直到完全看不到門）→ 盲走 → 停
→ U-turn（TurnTo 180°）→ 不看門往回直走（二次過門）→ 上浮。
其餘情境：跟丟、逾時、資料中斷。

    cd src/orca_mission && python3 -m pytest test/
"""
import copy
import math
import os

import pytest
import yaml
from py_trees.common import Status

from harness import CX, GATE_W, W, Done, Harness, World
from orca_mission.bt.loader import read
from orca_mission.task_runner import Mode
from orca_mission.tasks.gate import CenterGate
from orca_mission.vehicle import wrap

TREES = os.path.join(os.path.dirname(__file__), '..', 'trees')
GATE_PASS = os.path.join(TREES, 'gate_pass.yaml')
ORDER = ['Dive', 'CenterGate', 'ApproachGate', 'Cruise', 'Hold', 'TurnTo', 'Cruise']
FIRST = 5               # 前 5 段是第一次過門（U-turn 之前）
RETURN_S = 12.0         # gate_pass.yaml 的 return_s


def spec_with(**task_params):
    """gate_pass.yaml，把某些執行器的參數換掉：spec_with(CenterGate={'tol': 0.5})。"""
    spec = read(GATE_PASS)

    def walk(node):
        node.update(task_params.get(node['type'], {}))
        for c in node.get('children', []):
            walk(c)
        if 'child' in node:
            walk(node['child'])
    walk(spec['root'])
    return read(copy.deepcopy(spec))


def seg_cmds(segs):
    return [c for _, cmds in segs for _, c in cmds]


def duration(seg):
    return seg[1][-1][0] - seg[1][0][0]


def assert_passed(h, yaw0=0.0):
    """yaw0：歸零時的世界航向。"""
    w = h.world
    assert h.status == Status.SUCCESS, h.logs
    assert w.cross_y is not None, '沒有通過門的平面'
    assert abs(w.cross_y) < GATE_W / 2 - 0.3, f'通過時偏離門中心 {w.cross_y:+.2f} m'
    assert not w.surged_blind
    assert h.task_order() == ORDER, h.task_order()
    segs = h.segments()
    first, (_, turn), back = segs[:FIRST], segs[FIRST], segs[FIRST + 1]
    # 第一次過門：航向從解鎖起就鎖在歸零時的 0°，不轉
    assert {round(c.target_yaw, 6) for c in seg_cmds(first)} == {0.0}
    assert all(c.surge == 0 and c.sway == 0 for t in ('Dive', 'Hold') for c in h.cmds(t))
    assert all(c.surge == 0 for c in h.cmds('CenterGate'))      # 對準完才往前
    assert all(c.sway == 0 for c in h.cmds('Cruise'))
    assert all(abs(c.target_depth - 0.30) < 1e-9 for c in seg_cmds(segs))
    # U-turn：原地轉 180°，轉速受 Shaper 限制；之後照轉完的航向往回直走 return_s 秒，二次過門
    assert all(c.surge == 0 and c.sway == 0 for _, c in turn)
    yaws = [c.target_yaw for _, c in turn]
    assert max(abs(wrap(b - a)) for a, b in zip(yaws, yaws[1:])) <= 30.0 * 0.05 + 1e-6
    assert {round(c.target_yaw, 6) for _, c in back[1]} == {-180.0}
    assert all(c.surge == 0.2 for _, c in back[1])
    assert duration(back) == pytest.approx(RETURN_S, abs=0.15)
    assert abs(wrap(w.yaw - (yaw0 + 180.0))) < 2.0
    assert w.cross_back_y is not None, '回程沒有穿回門的平面'
    assert abs(w.cross_back_y) < GATE_W / 2 - 0.3, f'回程偏離門中心 {w.cross_back_y:+.2f} m'
    # 結束：Finish 節點上鎖（上浮）
    assert h.runner.mode == Mode.FINISH and not h.armed


def lateral_when_centered(h):
    """CenterGate 結束、ApproachGate 開始那一刻，船偏離門中線多少 [m]（船頭方向 = 世界航向）。"""
    t0 = next(t for t, name, _ in h.trace if name == 'ApproachGate')
    return h.lateral_at[round(t0, 3)]


def run(world, spec=GATE_PASS):
    h = Harness(world, spec)
    h.lateral_at = {}
    h.ahead_at = {}
    h.yaw_at = {}
    step = world.step

    def logged(cmd):        # 記錄每一步「門中心在船頭方向的左右偏離」與「前方還有多遠」
        c, s = math.cos(math.radians(world.yaw)), math.sin(math.radians(world.yaw))
        dx, dy = world.gate_xy[0] - world.x, world.gate_xy[1] - world.y
        h.lateral_at[round(h.t, 3)] = -dx * s + dy * c
        h.ahead_at[round(h.t, 3)] = dx * c + dy * s
        h.yaw_at[round(h.t, 3)] = world.yaw
        step(cmd)
    world.step = logged
    h.run()
    return h


def test_straight_ahead():
    h = run(World(gate_xy=(6.0, 0.0)))
    assert_passed(h)
    assert all(c.sway == 0 for c in h.cmds('CenterGate'))      # 本來就在中線上：不用平移


def test_gate_on_the_right_sways_right():
    h = run(World(gate_xy=(6.0, 2.0)))
    assert_passed(h)
    assert max(c.sway for c in h.cmds('CenterGate')) > 0       # 門在右邊 → 往右平移
    assert abs(lateral_when_centered(h)) <= 0.1 * GATE_W + 0.05


def test_gate_on_the_left_sways_left():
    h = run(World(gate_xy=(7.0, -1.5)))
    assert_passed(h)
    assert min(c.sway for c in h.cmds('CenterGate')) < 0
    assert abs(lateral_when_centered(h)) <= 0.1 * GATE_W + 0.05


def test_small_offset_uses_min_sway():
    """偏離只比門檻大一點（0.25 m ≈ 0.17 門寬）：sway 至少 sway_min，很快就對準，不會卡到 give_up_s。"""
    h = run(World(gate_xy=(6.0, 0.25)))
    assert_passed(h)
    moving = [c.sway for c in h.cmds('CenterGate') if c.sway != 0]
    assert moving and min(moving) >= CenterGate.Params().sway_min - 1e-9                # 增益算出來只有約 0.04
    center = h.segments()[1][1]
    assert center[-1][0] - center[0][0] < 10.0
    assert not any('秒內沒對準' in line for line in h.logs), h.logs


def test_center_min_sway_is_above_thruster_deadband():
    """sway_min 不大於推進器死區的話，快對準時船幾乎不動，慢慢蹭。"""
    config = yaml.safe_load(open(os.path.join(TREES, '..', 'config', 'orca.yaml'), encoding='utf-8'))
    assert CenterGate.Params().sway_min > config['odometry']['deadband'] * 1.2


def test_flickering_gate_does_not_restart_centering():
    """已經對準、門的偵測一閃一閃（每看到 1 秒斷 0.2 秒）：計時不重來，不會停在原地一直等。"""
    steady = Harness(World((6.0, 0.0)), read(GATE_PASS))
    steady.run()
    world = World((6.0, 0.0))
    see, n = world.see, [0]

    def flicker():
        n[0] += 1
        return None if world.x < 0.5 and n[0] % 12 < 2 else see()
    world.see = flicker
    h = Harness(world, read(GATE_PASS))
    h.run()
    assert h.status == Status.SUCCESS, h.logs
    assert duration(h.segments()[1]) < duration(steady.segments()[1]) + 1.0
    assert all(c.sway == 0 for c in h.cmds('CenterGate'))


def test_heading_off_keeps_heading():
    """歸零時船頭偏右 10°：不轉回來，照鎖住的航向平移、斜著過門。"""
    h = run(World(gate_xy=(6.0, 1.0), yaw=10.0))
    assert_passed(h, yaw0=10.0)
    first_cruise = h.segments()[3][1]
    assert abs(h.yaw_at[round(first_cruise[-1][0], 3)] - 10.0) < 1.0


def test_center_tol_from_vars():
    """center_tol 放鬆到 0.5 門寬：還沒完全對準就往前，靠 ApproachGate 的 sway 拉回來。"""
    h = run(World(gate_xy=(8.0, 0.5)), read(GATE_PASS, {'center_tol': 0.5}))
    assert_passed(h)
    assert all(c.sway == 0 for c in h.cmds('CenterGate'))      # 0.5 m < 0.75 m：一開始就算對準
    assert max(c.sway for c in h.cmds('ApproachGate')) > 0


def test_approach_until_gate_gone_then_blind_7s():
    """門框超過畫面寬 × 0.7 也不盲走，繼續接近；模型 1 m 內才看不到門，看不到之後才盲走預設的 7 秒。"""
    h = run(World(gate_xy=(6.0, 0.0)))
    assert_passed(h)
    assert any('近距離完全看不到門' in line for line in h.logs), h.logs
    approach = [t for t, name, _ in h.trace if name == 'ApproachGate']
    cruise = [t for t, _ in h.segments()[3][1]]
    # 門框寬 0.7 大約在 1.55 m；ApproachGate 不看寬度，要到 1 m 內、看不到門之後才開始盲走
    assert h.ahead_at[round(approach[-1], 3)] < h.world.min_range
    assert any(c.surge > 0 for t, name, c in h.trace if name == 'ApproachGate' and h.ahead_at[round(t, 3)] < 1.5)
    assert cruise[-1] - cruise[0] == pytest.approx(7.0, abs=0.15)


class PartialBoxWorld(World):
    """門大到兩根柱子都超出畫面時，偵測只框到中間一小塊（寬 0.2 畫面寬），之後才完全看不到。"""

    def see(self):
        seen = super().see()
        if seen is not None and seen[1] >= W - 1:
            return CX, 0.2 * W
        return seen


def test_last_boxes_narrow_still_counts_as_close():
    """最後幾幀的框變窄：用看過最寬的門框判斷近距離，照樣盲走，不會當成遠距離跟丟停下來。"""
    h = run(PartialBoxWorld(gate_xy=(6.0, 0.0)))
    assert_passed(h)
    assert any('近距離完全看不到門（最後門框寬 0.20、最寬 0.9' in line for line in h.logs), h.logs
    assert not any('遠距離跟丟' in line for line in h.logs), h.logs


def test_lost_when_close_goes_blind():
    # 2.2 m 外就看不到門，模型速度 0.3 m/s：盲走 8 秒才走得到門
    h = Harness(World(gate_xy=(6.0, 0.5), min_range=2.2), read(GATE_PASS, {'pass_s': 8.0}))
    h.run()
    assert_passed(h)
    assert any('近距離完全看不到門' in line for line in h.logs), h.logs


def test_no_gate_never_moves():
    h = Harness(World(has_gate=False), GATE_PASS)
    h.run()
    assert h.status == Status.FAILURE
    assert any('沒看到目標' in line for line in h.logs), h.logs
    assert all(c.surge == 0 and c.sway == 0 for _, _, c in h.trace)
    assert abs(h.world.x) < 1e-6
    assert h.runner.mode == Mode.FINISH and not h.armed      # 失敗也一定上鎖


def test_lost_far_away_stops_and_aborts():
    h = Harness(World(gate_xy=(9.0, 0.0), min_range=6.0), GATE_PASS)
    h.run()
    assert h.status == Status.FAILURE
    assert any('遠距離跟丟' in line for line in h.logs), h.logs
    assert h.world.x < 9.0 - 3.0, h.world.x                     # 沒有盲衝過去


def test_dive_timeout():
    """池子只有 0.10 m 深：下潛 40 秒逾時（行為樹的 Timeout），中止。"""
    h = Harness(World(max_depth=0.10), GATE_PASS)
    h.run()
    assert h.status == Status.FAILURE
    assert any('下潛 逾時' in line for line in h.logs), h.logs
    assert h.task_order() == ['Dive']
    assert 40.0 <= h.t < 50.0


def test_state_lost_aborts():
    """解鎖後飛控不再回報深度、航向：執行器 2 秒後失敗。"""
    h = Harness(World(), GATE_PASS)
    while h.vehicle.yaw0 is None or not h.armed:
        h.run(max_s=h.t + 0.5)
    h.telemetry = False
    h.run(max_s=h.t + 20)
    assert h.status == Status.FAILURE
    assert any('收不到飛控的深度或航向' in line for line in h.logs), h.logs
    assert not h.armed


def test_no_telemetry_never_arms():
    """一直收不到深度、航向：等就緒說出缺什麼、逾時，不解鎖。"""
    h = Harness(World(), read(GATE_PASS, {'ready_timeout': 3}), telemetry=False)
    h.run(max_s=20)
    assert h.status == Status.FAILURE
    assert any('收不到深度或航向' in line for line in h.logs), h.logs
    assert h.runner.mode == Mode.IDLE and not h.armed


def test_telemetry_lost_before_arming():
    """就緒之後、解鎖之前遙測斷了（歸零照樣成功，adapter 記得舊的）：不解鎖。"""
    h = Harness(World(), GATE_PASS)

    class SlowZero(Done):
        def done(self):
            h.telemetry = False
            return h.t > 3.0                # 等到最後一筆深度、航向過期
    for node in h.root.iterate():
        if type(node).__name__ == 'Zero':
            node.ctx.zero = lambda: SlowZero((True, '歸零'))
    h.run(max_s=30)
    assert h.status == Status.FAILURE
    assert any('收不到深度、航向' in line for line in h.logs), h.logs
    assert h.task_order() == [] and not any('已解鎖' in line for line in h.logs), h.logs


def test_override_vars():
    spec = read(GATE_PASS, {'depth': 0.5, 'pass_s': 3})
    h = Harness(World(), spec)
    h.run()
    assert h.status == Status.SUCCESS, h.logs
    assert all(abs(c.target_depth - 0.5) < 1e-9 for c in h.cmds('Cruise'))
    segs = h.segments()
    assert duration(segs[3]) == pytest.approx(3.0, abs=0.15)


def test_return_s_from_vars():
    """return_s 改成 20：U-turn 之後往回走 20 秒才上浮，走得比預設遠。"""
    h = run(World(gate_xy=(6.0, 0.0)), read(GATE_PASS, {'return_s': 20}))
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ORDER
    assert duration(h.segments()[-1]) == pytest.approx(20.0, abs=0.15)
    assert h.world.x < 6.0 - 3.0                                # 穿回門之後又走了好幾公尺


def test_smoke_tree_without_gate():
    """smoke_test.yaml：沒有門 → Selector 走「往前」那一支；轉向 90° 再轉回來。"""
    h = Harness(World(has_gate=False), os.path.join(TREES, 'smoke_test.yaml'))
    h.run()
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == ['Dive', 'TurnTo', 'Cruise', 'TurnTo', 'Dive']
    assert h.world.x == pytest.approx(0.0, abs=0.3) and h.world.y > 0.5     # 往右舷走了一段
    yaws = [c.target_yaw for c in h.cmds('TurnTo')]
    steps = [abs(b - a) for a, b in zip(yaws, yaws[1:])]
    assert max(steps) <= 30.0 * 0.05 + 1e-6                     # Shaper 限制轉速 30°/s
