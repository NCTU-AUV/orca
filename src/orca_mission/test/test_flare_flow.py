"""撞柱的行為樹（trees/flare_hit.yaml）在平面模型裡跑，加上撞柱相關節點的單元測試。

座標同 harness：x 是出發時的正前方（歸零的航向 0），y 是右邊。legs 的 180° 是往後（−x）。
flare 的偵測距離照模擬 detect_sweep：紅 4 m、黃藍 6 m、橘 8 m（FlareWorld.RANGE）。

    cd src/orca_mission && python3 -m pytest test/test_flare_flow.py
"""
import math
import os

import pytest
from py_trees.common import Status

from harness import SPEED, FlareWorld, Harness
from orca_mission.bt.behaviours import Context, MarkHit, PickFlare, parse_order, resolve
from orca_mission.bt.loader import read
from orca_mission.localizer import OdomConfig
from orca_mission.perception import Sighting
from orca_mission.snapshot import Snapshot
from orca_mission.task_runner import Mode
from orca_mission.tasks.flare import flare_distance, pole_height

TREE = os.path.join(os.path.dirname(__file__), '..', 'trees', 'flare_hit.yaml')

# 從 drum 出發：往後（−x）約 4～5 m 是 flare 帶，三支沿帶子（y）散開，彼此在偵測距離內（撞完一支、
# 原地掃就看得到下一支），所以這些測試只看決策（順序、最近的、跳過、橘色），不受 legs 怎麼走影響。
# legs 走得到遠處的 flare 另外測（test_search_legs_reach_far_flares）
LAYOUT = {'red_flare': (-4.5, -1.0), 'yellow_flare': (-5.0, 2.5), 'blue_flare': (-3.5, -3.0)}


def run(world, order='', max_s=900.0, **over):
    h = Harness(world, read(TREE, over))
    h.flare_order = order
    h.run(max_s=max_s)
    return h


def test_hits_in_given_order():
    w = FlareWorld(LAYOUT)
    h = run(w, order='R-B-Y')
    assert h.status == Status.SUCCESS, h.logs
    assert w.drops == ['red_flare', 'blue_flare', 'yellow_flare'], (w.drops, h.logs)
    assert not w.orange_hit
    assert h.runner.mode == Mode.FINISH and not h.armed


def test_default_order_when_none_received():
    """3 秒沒收到順序：用預設的 default_order（R-Y-B）。"""
    w = FlareWorld(LAYOUT)
    h = run(w, order='')
    assert w.drops == ['red_flare', 'yellow_flare', 'blue_flare'], (w.drops, h.logs)
    assert any('用預設的 R-Y-B' in line for line in h.logs), h.logs


def test_no_backing_off_between_flares():
    """盲衝完直接找下一支：整趟沒有往後的推力，每次盲衝後面接的都是找（最後一支後面是停）。"""
    w = FlareWorld(LAYOUT)
    h = run(w, order='R-B-Y')
    assert min(c.surge for _, _, c in h.trace) >= 0.0
    order = h.task_order()
    after = [order[i + 1] for i, name in enumerate(order[:-1]) if name == 'Cruise' and order[i - 1] == 'ApproachFlare']
    assert after == ['Search', 'Search', 'Hold'], order


def hit_part(tree):
    """樹裡「轉向對準 → 接近 → 盲衝 → 記成撞過」這幾步，-p 的變數都換成值。"""
    found = []

    def walk(node):
        kids = node.get('children', []) + ([node['child']] if 'child' in node else [])
        kinds = [k['type'] for k in kids]
        if 'AlignTo' in kinds:
            i = kinds.index('AlignTo')
            found.append([{k: v for k, v in n.items() if k != 'name'} for n in kids[i:i + 4]])
        for k in kids:
            walk(k)
    walk(read(os.path.join(os.path.dirname(TREE), tree))['root'])
    return found


def test_hits_the_same_way_as_flare_single():
    """完整流程的每一支都跟只撞一支的測試（flare_single）用同樣的步驟、同樣的數值撞。"""
    single, = hit_part('flare_single.yaml')
    assert [n['type'] for n in single] == ['AlignTo', 'ApproachFlare', 'Cruise', 'MarkHit']
    full = hit_part('flare_hit.yaml')
    assert len(full) == 8 and all(part == single for part in full)      # 三支＋補撞，各有「再找一次」


def test_goes_straight_at_every_flare_until_unseen():
    """三支都接近到看不見（1 m 內偵測不到）才盲衝，照順序撞完。"""
    w = FlareWorld(LAYOUT, near=1.0)
    h = run(w, order='R-B-Y')
    assert w.drops == ['red_flare', 'blue_flare', 'yellow_flare'], (w.drops, h.logs)
    assert sum('看不見了' in line for line in h.logs) == 3, h.logs


def test_late_order_overrides_default():
    """用了預設的 R-Y-B 之後才收到 B-Y-R：還沒選的那幾支照收到的。（已經在找、在撞的那支不會中途換）"""
    ctx = FakeCtx('B-Y-R')
    ctx.memory['flare_order'] = ['red_flare', 'yellow_flare', 'blue_flare']      # WaitOrder 放的預設
    assert pick(ctx, 1) == (Status.SUCCESS, ['blue_flare'])
    assert ctx.memory['flare_order'] == ['blue_flare', 'yellow_flare', 'red_flare']


def test_nearest_first_without_order():
    """沒收到順序、也沒有預設的（default_order 空字串）：每次挑看得到的裡面最近的。原點掃一圈：藍 4.6 m、黃 5.6 m 看得到，紅 4.6 m 超出紅的偵測距離
    （4 m）看不到，所以先撞藍。"""
    w = FlareWorld(LAYOUT)
    h = run(w, order='', default_order='')
    assert h.status == Status.SUCCESS, h.logs
    assert sorted(w.drops) == sorted(LAYOUT), (w.drops, h.logs)
    assert w.drops[0] == 'blue_flare', w.drops
    assert any('最近的先撞' in line for line in h.logs), h.logs


def test_garbled_order_falls_back_to_default():
    w = FlareWorld(LAYOUT)
    h = run(w, order='R-R-Y')
    assert w.drops == ['red_flare', 'yellow_flare', 'blue_flare'], (w.drops, h.logs)     # 看不懂：用預設的
    assert any('看不懂' in line for line in h.logs), h.logs


def test_orange_seen_as_yellow_is_never_rammed():
    """橘色 flare 被認成 yellow_flare、而且比真的黃 flare 近（在旁邊）：用估出來的實際高度（1.5 m）排除，
    掃描挑真的黃 flare，照順序撞完，不會碰到橘色。"""
    w = FlareWorld(LAYOUT, orange_xy=(-1.0, 4.0), orange_as='yellow_flare')
    h = run(w, order='Y-R-B')
    assert not w.orange_hit, h.logs
    assert w.drops == ['yellow_flare', 'red_flare', 'blue_flare'], (w.drops, h.logs)


def test_orange_in_the_way_is_not_rammed():
    """被認成黃的橘色 flare 擋在往黃 flare 的路上：ApproachFlare 不往前衝、失敗，黃的跳過（之後補撞），
    整趟都沒碰到橘色。（還不會繞過去）"""
    w = FlareWorld(LAYOUT, orange_xy=(-3.0, 2.0), orange_as='yellow_flare')
    h = run(w, order='Y-R-B')
    assert not w.orange_hit, h.logs
    assert any('擋在前面' in line for line in h.logs), h.logs
    assert set(w.drops) >= {'red_flare', 'blue_flare'}, (w.drops, h.logs)


def test_missing_flare_is_skipped_and_rest_still_hit():
    """順序第 1 支（紅）不在場上：找到 search_timeout 跳過，之後改成最近的先撞，照樣撞到藍和黃
    （拿不到順序的 60 分，但各 20 分還在）。最後補撞時還在找紅的，整段 600 秒逾時結束（上鎖）。"""
    layout = {k: v for k, v in LAYOUT.items() if k != 'red_flare'}
    w = FlareWorld(layout)
    h = run(w, order='R-B-Y', max_s=1500.0)
    assert sorted(w.drops) == ['blue_flare', 'yellow_flare'], (w.drops, h.logs)


def test_search_legs_reach_far_flares():
    """原地看不到任何一支（都在 6 m 外）：照 legs 往後（180°）走進 flare 帶、再沿帶子往右（+90°）走才找到，
    之後每一支都在前一支的右邊 5 m（legs_next 先往右走）。佈局像模擬的固定佈局：drum 後方 6 m 是 flare 帶，
    三支沿帶子往右散開。

    已知限制：legs 是固定的路線，沒有定位、也不記得看過的 flare 在哪。下一支在 legs 先走的反方向、
    又在偵測距離外時，要等 legs 走回來，常常超過 search_timeout 而跳過。"""
    far = {'blue_flare': (-6.5, 6.0), 'yellow_flare': (-6.0, 11.0), 'red_flare': (-6.5, 16.0)}
    w = FlareWorld(far)
    h = run(w, order='B-Y-R')
    assert w.drops == ['blue_flare', 'yellow_flare', 'red_flare'], (w.drops, h.logs)
    assert not w.orange_hit


def test_legs_do_not_knock_other_flares():
    """深度固定、船身跟 flare 一樣高：第一段（往後 180°）的路上正好有紅 flare，目標是看不到的藍 flare。
    走的時候看到紅的在前面近處就停下來，不撞它，照順序先撞藍的（不然順序亂了，60 分沒了）。"""
    layout = {'red_flare': (-3.0, 0.0), 'blue_flare': (-6.5, 6.0), 'yellow_flare': (-6.0, 11.0)}
    w = FlareWorld(layout)
    h = run(w, order='B-R-Y')
    assert w.drops and w.drops[0] == 'blue_flare', (w.drops, h.logs)
    assert not w.orange_hit


def test_map_leads_back_to_flare_seen_earlier():
    """一開始原地掃就看過黃 flare（約 5.9 m），但順序是藍先：撞完藍之後黃在約 14 m 外、看不到，
    legs_next 又是先往反方向走。地圖上記著黃的推算位置，直接往那裡走，到了再掃。"""
    layout = {'yellow_flare': (-2.0, -5.5), 'blue_flare': (-6.5, 8.0), 'red_flare': (-3.5, -9.0)}
    w = FlareWorld(layout)
    h = run(w, order='B-Y-R')
    assert w.drops == ['blue_flare', 'yellow_flare', 'red_flare'], (w.drops, h.logs)
    assert any('往地圖上的 yellow_flare' in line or '到了' in line for line in h.logs), h.logs


def test_legs_stay_inside_bounds():
    """arena_bounds 限制走的範圍：出發點在 arena (30, 20)、船頭朝 arena +y，所以往右（+90°）走是 arena +x。
    bounds 的 x 上限 34 → zero 框 y 最多 4 m：legs 走到邊上就停，不會像沒有限制時那樣走 11 m 撞牆。"""
    layout = {'blue_flare': (-6.5, 20.0)}             # 在範圍外、看不到：一直找，legs 一直往外走
    w = FlareWorld(layout)
    ys = []
    step = w.step
    w.step = lambda cmd: (step(cmd), ys.append(w.y))
    run(w, order='B-R-Y', arena_origin=[30.0, 20.0], arena_bounds=[20.0, 34.0, 10.0, 24.0], search_timeout=150)
    assert max(ys) < 4.0 + 0.6, max(ys)              # 往前看 1 m 就停，加上停下來的滑行
    assert min(ys) > -10.0 - 0.6 and min(w.x for _ in [0]) >= -10.6


def test_goes_to_mapped_flare_after_ramming_out_of_bounds():
    """藍的靠近範圍的邊，盲衝完船頭朝著界外：往地圖上的黃的走之前要先轉頭，這時不能當作「再往前會出界」取消。"""
    w = FlareWorld({'red_flare': (-5.8, -1.0), 'yellow_flare': (-5.5, 1.6), 'blue_flare': (-8.2, 6.6)})
    h = run(w, order='B-Y-R')
    assert w.drops == ['blue_flare', 'yellow_flare', 'red_flare'], (w.drops, h.logs)


def test_pool_depth_comes_from_odometry_config():
    """池深 2.4 m、樹沒改（depth 照池深改成 1.4）：只改 config/orca.yaml 的 odometry.floor，執行器和 flare 地圖
    都用它，三支都撞到。執行器自己另外有一份 2.0 時，距離、高度都估錯，只撞到兩支。"""
    w = FlareWorld(LAYOUT, floor=2.4)
    h = Harness(w, read(TREE, {'depth': 1.4}),
                odom=OdomConfig(speed_surge=SPEED, speed_sway=SPEED, deadband=0.0, tau=1.5, floor=2.4))
    h.flare_order = 'R-B-Y'
    h.run(max_s=900.0)
    assert w.drops == ['red_flare', 'blue_flare', 'yellow_flare'], (w.drops, h.logs)


# ---------- 單元 ----------

def test_hit_flare_lying_ahead_does_not_block():
    """走的時候正前方近處有藍 flare（下半截出畫面＝很近）：還沒撞過要停下來不撞它；已經撞過（ignore）就不擋。
    2026-12-03 模擬：撞倒的藍 flare 一直擋住往黃 flare 走的路。"""
    from orca_mission.tasks.flare import Search
    blue = Sighting(label='blue_flare', score=0.9, camera='front', t=10.0, frame=1, u=320, v=400, offset_x=0,
                    offset_y=0.6, bearing=2.0, elevation=-20, width=0.01, height=0.3, heading=0, abs_bearing=2.0,
                    elev_top=-5.0, elev_bottom=-21.0, clip_top=False, clip_bottom=True)
    snap = Snapshot(now=10.0, depth=1.0, heading=0.0, frames={'front': (1, 10.0, (blue,))})
    pool = dict(floor=2.0, cam_offset=0.2, pole_max=1.15)       # 平常由 TaskRunner.start() 填
    kind, s = Search(labels=['yellow_flare'], **pool).ahead(snap)
    assert kind == 'block' and s.label == 'blue_flare'
    assert Search(labels=['yellow_flare'], ignore=['blue_flare'], **pool).ahead(snap) is None


@pytest.mark.parametrize('text, expect', [
    ('R-B-Y', ['red_flare', 'blue_flare', 'yellow_flare']),
    ('rby', ['red_flare', 'blue_flare', 'yellow_flare']),
    ('Y, R, B', ['yellow_flare', 'red_flare', 'blue_flare']),
    ('blue yellow red', ['blue_flare', 'yellow_flare', 'red_flare']),
    ('', None), ('R-B', None), ('R-R-Y', None), ('R-B-Y-R', None), ('X-B-Y', None),
])
def test_parse_order(text, expect):
    assert parse_order(text) == expect


class FakeCtx(Context):
    def __init__(self, order=''):
        super().__init__(snapshot=lambda: Snapshot(now=0.0, flare_order=order), log=lambda _m: None)


def pick(ctx, slot):
    b = PickFlare('p', ctx, slot=slot)
    b.tick_once()
    return b.status, ctx.memory.get('flare_target')


def test_pick_flare_with_order():
    ctx = FakeCtx('Y-R-B')
    assert pick(ctx, 1) == (Status.SUCCESS, ['yellow_flare'])
    ctx.memory['flares_hit'] = ['yellow_flare']
    assert pick(ctx, 2) == (Status.SUCCESS, ['red_flare'])   # 到目前都照順序
    ctx.memory['flares_hit'] = ['red_flare']                 # 黃的沒撞到、先撞了紅的：順序亂了，改成最近的
    assert pick(ctx, 2) == (Status.SUCCESS, ['yellow_flare', 'blue_flare'])
    assert pick(ctx, 0) == (Status.SUCCESS, ['yellow_flare', 'blue_flare'])     # 補撞：剩下的


def test_pick_flare_keeps_order_after_a_skip_and_recovery():
    """2026-12-03 模擬：R-B-Y，第 1 支紅的跟丟（放棄）→ 第 2 支不馬上再找紅的，最近的先撞，剛好撞到紅的
    → 第 3 支：撞過的 [紅] 還是順序的開頭，接著撞藍的（bonus 還拿得到），不是最近的。"""
    ctx = FakeCtx('R-B-Y')
    assert pick(ctx, 1) == (Status.SUCCESS, ['red_flare'])
    # 紅的沒撞到（flare_target 還是 [紅]、flares_hit 沒有它）
    assert pick(ctx, 2) == (Status.SUCCESS, ['red_flare', 'blue_flare', 'yellow_flare'])
    assert ctx.memory['flares_skipped'] == ['red_flare']
    ctx.memory['flare_target'] = ['red_flare']                # 掃描挑到最近的紅、撞掉了
    ctx.memory['flares_hit'] = ['red_flare']
    assert pick(ctx, 3) == (Status.SUCCESS, ['blue_flare'])
    ctx.memory['flare_target'] = ['blue_flare']
    ctx.memory['flares_hit'] = ['red_flare', 'blue_flare']
    assert pick(ctx, 0) == (Status.SUCCESS, ['yellow_flare'])


def test_pick_flare_without_order_and_mark_hit():
    ctx = FakeCtx('')
    assert pick(ctx, 1) == (Status.SUCCESS, ['red_flare', 'yellow_flare', 'blue_flare'])
    ctx.memory['flare_target'] = ['yellow_flare']             # ScanFor 挑定的
    MarkHit('m', ctx).tick_once()
    assert ctx.memory['flares_hit'] == ['yellow_flare']
    assert pick(ctx, 2) == (Status.SUCCESS, ['red_flare', 'blue_flare'])
    ctx.memory['flares_hit'] = ['red_flare', 'yellow_flare', 'blue_flare']
    assert pick(ctx, 0)[0] == Status.FAILURE


def test_resolve_at_params():
    assert resolve({'labels': '@flare_target', 'tol': 2.0}, {'flare_target': ['red_flare']}) == \
        {'labels': ['red_flare'], 'tol': 2.0}
    with pytest.raises(RuntimeError):
        resolve({'labels': '@flare_target'}, {})


def sighting(top_deg, bottom_deg, clip_top=False, clip_bottom=False):
    return Sighting(label='yellow_flare', score=0.9, camera='front', t=0.0, frame=1, u=0, v=0, offset_x=0,
                    offset_y=0, bearing=0, elevation=0, width=0.01, height=0.3, heading=0, abs_bearing=0,
                    elev_top=top_deg, elev_bottom=bottom_deg, clip_top=clip_top, clip_bottom=clip_bottom)


@pytest.mark.parametrize('cam', [0.9, 1.25])
@pytest.mark.parametrize('dist', [1.5, 4.0])
def test_flare_distance(cam, dist):
    """下緣看得到用池底；下緣被切到、相機在頂端上方時用頂端；都不行是 NaN。"""
    floor, top = 2.0, 1.2
    e_top = math.degrees(math.atan((cam - top) / dist))
    e_bot = math.degrees(math.atan(-(floor - cam) / dist))
    assert flare_distance(sighting(e_top, e_bot), cam, floor) == pytest.approx(dist)
    cut = flare_distance(sighting(e_top, -10.0, clip_bottom=True), cam, floor)
    if cam < top - 0.1:
        assert cut == pytest.approx(dist)
    else:
        assert math.isnan(cut)                 # 相機不在頂端上方：只剩被切到的下緣，估不出來


@pytest.mark.parametrize('size', [0.8, 1.5])
@pytest.mark.parametrize('dist', [2.0, 5.0])
def test_pole_height(size, dist):
    """相機深 1.3 m、池深 2 m：從框的上下緣仰角估回實際高度；仰角同比例放大（水下折射）結果不變。"""
    cam, floor = 1.3, 2.0
    top = math.degrees(math.atan((cam - (floor - size)) / dist))
    bottom = math.degrees(math.atan(-(floor - cam) / dist))
    assert pole_height(sighting(top, bottom), cam, floor) == pytest.approx(size, abs=1e-6)
    scale = lambda a: math.degrees(math.atan(1.33 * math.tan(math.radians(a))))    # noqa: E731
    assert pole_height(sighting(scale(top), scale(bottom)), cam, floor) == pytest.approx(size, abs=1e-6)
    assert math.isnan(pole_height(sighting(top, bottom, clip_bottom=True), cam, floor))
