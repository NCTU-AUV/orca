"""原地轉頭找門、轉回歸零航向、平移到門前面的過門（trees/gate_pass_yaw.yaml）在平面模型裡跑。

流程：下潛 → 原地轉 yaw 找門（FindGate，記下門的方位；找不到就往前走一段再找）→ 轉回歸零時的航向
（TurnTo 0°）→ 鎖住 → sway 往門那邊平移到門正前方（CenterGate，門不在畫面裡就照門的方位找）→ 接近
→ 盲走 → 停 → 上浮。
閃橘色 flare 的情境在 test_avoid_flow.py；接近、盲走的細節跟 gate_pass.yaml 一樣（test_gate_flow.py）。

    cd src/orca_mission && python3 -m pytest test/
"""
import math
import os

import pytest
from py_trees.common import Status

from harness import GATE_W, Harness, World
from orca_mission.bt.loader import read
from orca_mission.task_runner import Mode
from orca_mission.vehicle import wrap

TREE = os.path.join(os.path.dirname(__file__), '..', 'trees', 'gate_pass_yaw.yaml')
ORDER = ['Dive', 'FindGate', 'TurnTo', 'CenterGate', 'ApproachGate', 'Cruise', 'Hold']
LOCKED = slice(3, 7)        # segments() 裡轉回歸零航向之後的區段（CenterGate … Hold）


def bearing_from_start(world):
    """起點看門中心的方位角，相對歸零時的船頭 [deg]（下潛、轉頭時船不會平移）。跑之前呼叫。"""
    gx, gy = world.gate_xy
    return wrap(math.degrees(math.atan2(gy, gx)) - world.yaw)


def run(world, spec=TREE):
    h = Harness(world, spec)
    h.yaw0 = world.yaw          # 歸零時的世界航向
    h.bearing0 = bearing_from_start(world)
    h.yaw_at = {}               # 每一步的世界航向
    step = world.step

    def logged(cmd):
        h.yaw_at[round(h.t, 3)] = world.yaw
        step(cmd)
    world.step = logged
    h.run()
    return h


def find_angles(h, hold=5):
    """FindGate 停下來看的方向（相對歸零時的航向），依序。送給飛控的目標航向有限速（Shaper），
    轉的途中會一點一點變；同一個值連續 hold 步以上才算停在那個方向。"""
    out, run_val, n = [], None, 0
    for c in h.cmds('FindGate') + [None]:
        y = None if c is None else round(c.target_yaw, 3)
        if y == run_val:
            n += 1
            continue
        if run_val is not None and n >= hold and (not out or out[-1] != run_val):
            out.append(run_val)
        run_val, n = y, 1
    return out


def assert_passed(h, order=ORDER):
    w = h.world
    segs = h.segments()[len(order) - len(ORDER):]     # 往前找門的那幾輪之後
    assert h.status == Status.SUCCESS, h.logs
    assert h.task_order() == order, h.task_order()
    assert w.cross_y is not None, '沒有通過門的平面'
    assert abs(w.cross_y) < GATE_W / 2 - 0.3, f'通過時偏離門中心 {w.cross_y:+.2f} m'
    assert not w.surged_blind
    # 下潛、找門、轉回來都在原地：不前進、不平移
    assert all(c.surge == 0 and c.sway == 0 for t in ('Dive', 'FindGate', 'TurnTo', 'Hold') for c in h.cmds(t))
    assert order[-1] == 'Hold' and 'TurnTo' not in order[len(order) - len(ORDER) + 3:]   # 過門之後就上浮，沒有 U-turn
    assert {round(c.target_yaw, 6) for c in h.cmds('Dive')} == {0.0}
    # 找到門的方位記下來了，跟起點看門的方位差不多（門框被畫面邊緣切到時會偏一點）
    found = [line for line in h.logs if '找到門：門中心在' in line]
    assert found, h.logs
    # 轉回歸零時的航向後鎖住：CenterGate … Hold 的目標航向都是 0°，船也真的停在那個航向
    yaws = {round(c.target_yaw, 6) for _, cmds in segs[LOCKED] for _, c in cmds}
    assert yaws == {0.0}, f'轉回來之後航向還在變：{sorted(yaws)}'
    after = [h.yaw_at[round(t, 3)] for _, cmds in segs[LOCKED] for t, _ in cmds]
    assert max(abs(wrap(y - h.yaw0)) for y in after) < 1.0
    assert all(c.surge == 0 for c in h.cmds('CenterGate'))      # 對準完才往前
    assert all(c.sway == 0 for c in h.cmds('Cruise'))
    assert all(abs(c.target_depth - 0.30) < 1e-9 for _, cmds in segs for _, c in cmds)
    assert w.cross_back_y is None                               # 沒有往回穿門
    assert h.runner.mode == Mode.FINISH and not h.armed


def test_straight_ahead_no_turn_no_sway():
    h = run(World(gate_xy=(6.0, 0.0)))
    assert_passed(h)
    assert find_angles(h) == [0.0]                              # 一開始就看得到：不轉
    assert all(c.sway == 0 for c in h.cmds('CenterGate'))


@pytest.mark.parametrize('gate_xy, side', [((6.0, 2.0), 1), ((7.0, -1.5), -1)], ids=['right', 'left'])
def test_gate_in_view_sways_toward_it(gate_xy, side):
    """門偏一邊、一開始就看得到：不轉頭，直接往門那邊 sway 平移到門正前方。"""
    h = run(World(gate_xy=gate_xy))
    assert_passed(h)
    assert find_angles(h) == [0.0]
    sways = [c.sway for c in h.cmds('CenterGate') if c.sway]
    assert sways and all(s * side > 0 for s in sways)


@pytest.mark.parametrize('gate_xy, angles, side', [
    ((4.0, 5.0), [0.0, 30.0], 1),               # 門在右前方 51°（兩根柱子都在視野外）：轉到 +30° 找到
    ((4.0, -5.0), [0.0, 30.0, -30.0], -1),      # 門在左前方 51°：先看 +30° 沒有，再看 −30° 找到
    ((3.0, 8.0), [0.0, 30.0, -30.0, 60.0], 1),  # 門在右前方 69°：轉到 +60° 才找到
], ids=['right-out-of-view', 'left-out-of-view', 'far-right'])
def test_gate_out_of_view_turns_to_find_then_sways(gate_xy, angles, side):
    """門一開始不在畫面裡：原地轉頭找到，轉回歸零航向後門又不在畫面裡，往門那邊 sway 找到再對準。"""
    w = World(gate_xy=gate_xy)
    assert w.see() is None                      # 歸零時的航向看不到門
    h = run(w)
    assert_passed(h)
    assert find_angles(h) == angles
    # 轉回來時門不在畫面裡：CenterGate 一開始就照門的方位、以 sway_max 往那邊平移找（不是停住等）
    assert h.cmds('CenterGate')[0].sway == pytest.approx(0.3 * side)
    # 大部分往門那邊（快對準時可能衝過頭一點再修回來）
    sways = [c.sway for c in h.cmds('CenterGate') if c.sway]
    assert sum(1 for s in sways if s * side > 0) > 0.8 * len(sways)


def test_heading_not_perpendicular_keeps_zero_heading():
    """歸零時船頭偏右 10°：照樣鎖在歸零時的航向（不會轉去正對門），斜著穿門。"""
    h = run(World(gate_xy=(6.0, 0.0), yaw=10.0))
    assert_passed(h)


def test_vars_reach_nodes():
    spec = read(TREE, {'find_angle': 60.0, 'find_step': 20.0, 'center_tol': 0.2})
    found = {}

    def walk(node):
        found[node['type']] = node
        for c in node.get('children', []) + ([node['child']] if 'child' in node else []):
            walk(c)
    walk(spec['root'])
    assert found['FindGate']['max_angle'] == 60.0 and found['FindGate']['step'] == 20.0
    assert found['CenterGate']['tol'] == 0.2 and found['CenterGate']['hint'] == '@gate_bearing'
    h = run(World(gate_xy=(4.0, 5.0)), spec)
    assert h.status == Status.SUCCESS, h.logs
    assert find_angles(h) == [0.0, 20.0]                        # 門在 51°：轉 20° 就看得到


def test_telemetry_gap_while_finding():
    """遙測在找門的時候斷 1.6 秒（TaskRunner 容忍 2 秒）：不管從哪一刻開始斷，都要找到門、過門，
    log 裡不能出現 NaN（記下的門方位是 NaN 的話，CenterGate 不知道往哪邊找）。"""
    for i in range(0, 40, 3):
        w = World(gate_xy=(4.0, 5.0))
        h = Harness(w, TREE)
        start = []
        step = w.step

        def gap(cmd):
            task = h.runner.running()
            if not start and task and task.name == 'FindGate':
                start.append(h.t)
            h.telemetry = not (start and 0.1 * i <= h.t - start[0] < 0.1 * i + 1.6)
            step(cmd)
        w.step = gap
        h.run()
        assert not any('nan' in line for line in h.logs), (i, h.logs)
        assert h.status == Status.SUCCESS, (i, h.logs)


def test_gate_too_far_moves_forward_then_finds():
    """起點看不到門（太遠，超過偵測距離）：轉一輪沒找到 → 轉回歸零航向、往前走 find_advance_s 秒 → 再找，
    看到了就照原本的流程過門。harness 的偵測距離比的是前方分量，轉 30° 時要也看不到，門要放得夠遠。"""
    w = World(gate_xy=(12.0, 0.5), max_range=10.2)
    assert w.see() is None
    h = run(w, read(TREE, {'find_advance_s': 10.0}))
    pre = ['Dive', 'FindGate', 'TurnTo', 'Cruise']
    assert_passed(h, pre + ORDER[1:])
    assert find_angles(h)[:7] == [0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0]
    fwd = h.segments()[3][1]
    assert all(c.surge > 0 and c.sway == 0 and c.target_yaw == 0 for _, c in fwd)     # 往前走時航向是歸零時的


def test_no_gate_moves_forward_each_round_then_fails():
    """一直看不到門：每輪左右各轉到 find_angle、轉回來往前走，find_rounds（3）輪之後失敗；
    只有往前走時前進，不平移；失敗後也會上鎖。"""
    h = run(World(has_gate=False))
    assert h.status == Status.FAILURE
    assert sum('都沒看到' in line for line in h.logs) == 3, h.logs
    assert h.task_order() == ['Dive'] + ['FindGate', 'TurnTo', 'Cruise'] * 3
    assert all(c.sway == 0 for _, _, c in h.trace)
    assert all(c.surge == 0 for name in ('Dive', 'FindGate', 'TurnTo') for c in h.cmds(name))
    assert h.world.x > 3.0 and abs(h.world.y) < 0.2       # 往前走完轉頭時還在滑，會橫向飄一點
    assert h.runner.mode == Mode.FINISH and not h.armed      # 失敗也一定上鎖
