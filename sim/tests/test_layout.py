#!/usr/bin/env python3
"""tools/sim/layout.py（隨機佈局）的單元測試。只用 Python 標準函式庫，不需要 Gazebo、ROS：

    python3 sim/tests/test_layout.py        # CI 也跑這個
    python3 -m pytest -q sim/tests/test_layout.py

檢查：很多個 seed 抽出來的佈局都在規則的範圍內、道具不重疊；同一個 seed 每次產生的世界檔一模一樣；
世界檔只改了該改的地方，而且是合法的 XML；範本本身（固定佈局）不受影響。
另外檢查散在幾個檔案、註解寫著「要一樣」的常數（相機視角、泳池剖面、放球的 topic）真的一樣。
"""
import ast
import json
import math
import os
import re
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
import layout as L  # noqa: E402

TEMPLATE = 'sauvc_final.sdf'
SEEDS = range(500)


def template_text():
    with open(os.path.join(L.WORLDS, TEMPLATE)) as f:
        return f.read()


def test_rules_hold_for_many_seeds():
    fixed = L.extract(template_text())
    for seed in SEEDS:
        lay = L.sample(seed, fixed)
        g, o = lay['gate'], lay['orange_flare']
        assert g['y'] == L.GATE_Y and L.MAIN_X[0] + L.GATE_EDGE <= g['x'] <= L.MAIN_X[1] - L.GATE_EDGE, (seed, g)
        assert L.MAIN_X[0] + L.EDGE <= o['x'] <= L.MAIN_X[1] - L.EDGE, (seed, o)
        assert L.ORANGE_Y[0] <= o['y'] <= L.ORANGE_Y[1] < g['y'], (seed, o)       # 在門之前
        fl = lay['flares']
        assert set(fl) == {'red', 'yellow', 'blue'}
        for c, p in fl.items():
            assert L.MAIN_X[0] + L.EDGE <= p['x'] <= L.MAIN_X[1] - L.EDGE, (seed, c, p)
            assert L.FLARE_Y[0] <= p['y'] <= L.FLARE_Y[1], (seed, c, p)
        pts = list(fl.values())
        for i in range(3):
            for j in range(i + 1, 3):
                assert math.dist((pts[i]['x'], pts[i]['y']), (pts[j]['x'], pts[j]['y'])) >= L.FLARE_GAP - 1e-9, seed
        kinds = [d['kind'] for d in lay['drums']]
        assert kinds.count('drum_blue') == 1 and kinds.count('drum_red_pinger') == 1 and kinds.count('drum_red') == 2, kinds
        assert [(d['name'], d['x'], d['y']) for d in lay['drums']] == [(d['name'], d['x'], d['y']) for d in fixed['drums']]
        assert sorted(lay['flare_order']) == ['blue', 'red', 'yellow'], lay['flare_order']
        assert lay['flare_order_code'] == '-'.join(L.CODE[c] for c in lay['flare_order'])


def test_every_choice_shows_up():
    """抽很多次，每一種 drum 顏色的位置、每一種順序都會出現（不是偏到某幾種）。"""
    fixed = L.extract(template_text())
    blue, pinger, orders = set(), set(), set()
    for seed in SEEDS:
        lay = L.sample(seed, fixed)
        blue.add(next(d['name'] for d in lay['drums'] if d['kind'] == 'drum_blue'))
        pinger.add(next(d['name'] for d in lay['drums'] if d['kind'] == 'drum_red_pinger'))
        orders.add(lay['flare_order_code'])
    assert blue == set(L.DRUMS) and pinger == set(L.DRUMS), (blue, pinger)
    assert len(orders) == 6, orders


def test_same_seed_same_world_and_only_layout_changes():
    text = template_text()
    fixed = L.extract(text)
    a = L.apply(text, L.sample(7, fixed), 7, TEMPLATE)
    b = L.apply(text, L.sample(7, fixed), 7, TEMPLATE)
    c = L.apply(text, L.sample(8, fixed), 8, TEMPLATE)
    assert a == b and a != c
    ET.fromstring(a.encode())                                       # 合法的 XML
    lay = L.sample(7, fixed)
    got = L.extract(a)                                              # 從產生的世界檔讀回來，要跟抽出來的一樣
    for key in ('gate', 'orange_flare', 'flares', 'drums', 'flare_order'):
        assert got[key] == lay[key], (key, got[key], lay[key])
    # 除了開頭的說明與那幾行，其他一字不差
    changed = [l for l in a.splitlines() if l not in set(text.splitlines())]
    for line in changed:
        assert ('relative_to="arena"' in line or '<orca:referee' in line or 'layout.py' in line
                or line.strip() in ('<!--', '-->') or '佈局' in line or line.startswith('  門 x=')), line


def test_generate_writes_world_and_layout():
    with tempfile.TemporaryDirectory() as tmp:
        worlds = L.WORLDS
        os.makedirs(os.path.join(tmp, 'w'))
        with open(os.path.join(tmp, 'w', TEMPLATE), 'w') as f:
            f.write(template_text())
        L.WORLDS = os.path.join(tmp, 'w')
        try:
            rel, lay = L.generate(TEMPLATE, 42)
            assert rel == 'generated/sauvc_final_seed42.sdf'
            with open(os.path.join(L.WORLDS, rel[:-4] + '.layout.json')) as f:
                truth = json.load(f)
            assert truth['seed'] == 42 and truth['world'] == rel and truth['flare_order'] == lay['flare_order']
            with open(os.path.join(L.WORLDS, rel)) as f:
                assert re.search(r'flare_order="' + ' '.join(lay['flare_order']) + '"', f.read())
        finally:
            L.WORLDS = worlds


def test_template_layout_is_the_documented_fixed_layout():
    fixed = L.extract(template_text())
    assert fixed['gate'] == {'x': 31.4, 'y': 12.0}
    assert fixed['flare_order'] == ['red', 'blue', 'yellow']
    assert [d['kind'] for d in fixed['drums']] == ['drum_blue', 'drum_red', 'drum_red_pinger', 'drum_red']


def test_start_at_drop():
    """tools/sim/start_at.py：從藍 drum 正上方出發、拿掉球、裁判當作導航已完成；隨機佈局的藍 drum 換位置也跟著換。"""
    import start_at as S
    for text in (template_text(), L.apply(template_text(), L.sample(7, L.extract(template_text())), 7, TEMPLATE)):
        out, start = S.to_drop(text)
        root = ET.fromstring(out.encode())                  # 合法的 XML（註解裡沒有 --）
        world = root.find('world')
        blue = next(d for d in L.extract(text)['drums'] if d['kind'] == 'drum_blue')
        assert (start['x'], start['y']) == (blue['x'], blue['y'])
        pose = [float(v) for v in world.find("frame[@name='arena']/pose").text.split()]
        # 船（世界原點）在 arena 的 (x, y)：arena 原點在世界的 (-y, x)、轉 -90°
        assert pose[:2] == [-blue['y'], blue['x']] and abs(pose[5] + math.pi / 2) < 1e-9
        uris = [e.findtext('uri') for e in world.iter('include')]
        assert 'model://dropper_ball' not in uris and 'model://orca_cam' in uris
        assert 'detachable-joint' not in out and '<enable>dropper_ball</enable>' not in out
        ref = next(e for e in world if e.tag.endswith('referee'))
        assert ref.get('after_navigation') == 'true' and ref.get('mode') == 'final'
        assert L.extract(out)['flares'] == L.extract(text)['flares']     # 道具沒動


def test_start_in_front_of_the_drums():
    """START=drum：藍 drum 前方 4 m；START=before_drop：綠墊中心與藍 drum 中間、墊子前方 5.5 m。
    兩種都還沒投球：球和吸住它的接頭留著，裁判當作導航已完成。"""
    import start_at as S
    for text in (template_text(), L.apply(template_text(), L.sample(7, L.extract(template_text())), 7, TEMPLATE)):
        lay = L.extract(text)
        blue = next(d for d in lay['drums'] if d['kind'] == 'drum_blue')
        for fn, x, y in ((S.to_drum, blue['x'], blue['y'] - 4.0), (S.to_before_drop, (31.1 + blue['x']) / 2, 22.9 - 5.5)):
            out, start = fn(text)
            assert math.dist((start['x'], start['y']), (x, y)) < 1e-6, (fn.__name__, start)
            world = ET.fromstring(out.encode()).find('world')
            pose = [float(v) for v in world.find("frame[@name='arena']/pose").text.split()]
            assert math.dist(pose[:2], (-y, x)) < 1e-3 and abs(pose[5] + math.pi / 2) < 1e-9
            ref = next(e for e in world if e.tag.endswith('referee'))
            assert ref.get('after_navigation') == 'true' and ref.get('mode') == 'final'
            assert 'model://dropper_ball' in [e.findtext('uri') for e in world.iter('include')]
            assert 'detachable-joint' in out and '<enable>dropper_ball</enable>' in out
            assert L.extract(out) == lay                                # 道具、flare 順序都沒動


def test_start_beside_a_flare():
    """START=flare：離一支 flare FLARE_AWAY（1.8 m）、在船的正左或正右方，衝過去的路上不碰到其他 flare、不撞牆，道具沒動。"""
    import start_at as S
    fixed = L.extract(template_text())
    assert S.flare_start(fixed)[1] == 'yellow'
    for lay in [fixed] + [L.sample(seed, fixed) for seed in range(100)]:
        try:
            clear, colour, x, y, side = S.flare_start(lay)
        except SystemExit:
            continue                    # 會撞牆或撞到別支的佈局：明講不行
        f = lay['flares'][colour]
        assert y == f['y'] and math.isclose(f['x'] - x, S.FLARE_AWAY if side == 'right' else -S.FLARE_AWAY, abs_tol=1e-6)
        assert 22 < x < 50 and 22 < f['x'] + (3 if side == 'right' else -3) < 49
        assert clear >= 1.0, lay
    out, start = S.to_flare(template_text())
    world = ET.fromstring(out.encode()).find('world')
    pose = [float(v) for v in world.find("frame[@name='arena']/pose").text.split()]
    assert math.dist(pose[:2], (-start['y'], start['x'])) < 1e-3
    assert 'model://dropper_ball' not in [e.findtext('uri') for e in world.iter('include')]
    assert L.extract(out) == fixed


def read(*path):
    with open(os.path.join(ROOT, *path)) as f:
        return f.read()


def constants(*path):
    """Python 檔最外層寫死的常數（A = 1、A, B = 1, 2）。檔案不 import：要 gz、OpenCV。"""
    out = {}
    for node in ast.parse(read(*path)).body:
        if isinstance(node, ast.Assign):
            try:
                value = ast.literal_eval(node.value)
            except ValueError:
                continue
            for t in node.targets:
                pairs = zip(t.elts, value) if isinstance(t, ast.Tuple) else [(t, value)]
                out.update((n.id, v) for n, v in pairs if isinstance(n, ast.Name))
    return out


def test_repeated_constants_agree():
    capture = constants('tools', 'sim_detect', 'capture.py')
    # 相機視角：模型的彩色與深度相機、轉 ROS 的 bridge（算 camera_info、水下效果）、偵測驗證的相機
    model = ET.fromstring(read('sim', 'models', 'orca_cam', 'model.sdf').encode())
    cams = {s.get('name'): s.find('camera') for s in model.iter('sensor') if s.find('camera') is not None}
    hfov = {name: float(c.findtext('horizontal_fov')) for name, c in cams.items()}
    bridge = {k: float(v) for k, v in
              re.findall(r"environ\.get\('(\w*CAMERA_HFOV)', '([\d.]+)'\)", read('sim', 'gz_camera_bridge.py'))}
    assert hfov['front_camera'] == hfov['front_depth'] == bridge['CAMERA_HFOV'] == capture['HFOV'], (hfov, bridge)
    assert hfov['bottom_camera'] == hfov['bottom_depth'] == bridge['BOTTOM_CAMERA_HFOV'], (hfov, bridge)
    size = tuple(int(cams['front_camera'].findtext(f'image/{k}')) for k in ('width', 'height'))
    assert size == (capture['WIDTH'], capture['HEIGHT'])
    # 池邊相機：模型、bridge、Foxglove layout 的 topic 一樣，有相機的世界都有一台，擺在池子外面、水面上
    poolside = ET.fromstring(read('sim', 'models', 'poolside_cam', 'model.sdf').encode())
    names = constants('sim', 'gz_camera_bridge.py')
    assert poolside.find('.//sensor/topic').text == names['POOLSIDE_GZ']
    assert f'"{names["POOLSIDE_ROS"]}"' in read('tools', 'foxglove', 'orca_sim_poolside.json')
    for name in ('sauvc_final.sdf', 'sauvc_qual.sdf'):
        world = ET.fromstring(read('sim', 'worlds', name).encode()).find('world')
        pose, = [i.find('pose') for i in world.iter('include') if i.findtext('uri') == 'model://poolside_cam']
        x, y, z = [float(v) for v in pose.text.split()[:3]]
        assert pose.get('relative_to') == 'arena' and z > 0, name
        assert not (0 <= x <= capture['POOL_X'] and 0 <= y <= capture['POOL_Y']), name
    # 泳池剖面：產生模型的 gen_assets.py、擺相機的 capture.py
    assets = constants('tools', 'sim', 'gen_assets.py')
    for k in ('POOL_X', 'POOL_Y', 'SHELF_X', 'SHELF_DEPTH', 'SLOPE_X', 'DEEP_DEPTH'):
        assert assets[k] == capture[k], k
    # 放球：世界檔的 DetachableJoint、gz_dropper_bridge.py
    topic = re.search(r'<detach_topic>([^<]+)</detach_topic>', template_text()).group(1)
    assert topic == constants('sim', 'gz_dropper_bridge.py')['GZ_TOPIC']


def test_start_with_yellow_between():
    """START=flare_avoid：離藍 flare 4 m，黃的搬到中間、偏一點（擋路但沒遮住藍的），離紅的、橘色和導航門夠遠；其他道具沒動。"""
    import start_at as S
    fixed, used = L.extract(template_text()), 0
    for seed in [None, *range(40)]:
        lay = fixed if seed is None else L.sample(seed, fixed)
        text = template_text() if seed is None else L.apply(template_text(), lay, seed, TEMPLATE)
        try:
            out, start = S.to_flare_avoid(text)
        except SystemExit:
            assert seed is not None         # 固定佈局一定要能用
            continue
        used += 1
        ET.fromstring(out.encode())
        now, me = L.extract(out), (start['x'], start['y'])
        blue, yellow = now['flares']['blue'], now['flares']['yellow']
        assert start['flare'] == 'blue' and now['flares'] == start['flares']
        assert blue in (lay['flares']['blue'], lay['flares']['yellow'])
        assert math.isclose(math.dist(me, (blue['x'], blue['y'])), 4.0, abs_tol=2e-3)
        assert math.isclose(abs(yellow['x'] - me[0]), 2.2, abs_tol=2e-3) and math.isclose(yellow['y'] - me[1], 0.35, abs_tol=2e-3)
        assert (yellow['x'] - me[0]) * (blue['x'] - me[0]) > 0
        for o in (now['flares']['red'], lay['orange_flare'], lay['gate']):
            assert math.dist((o['x'], o['y']), me) >= 3.0
        assert {**now, 'flares': now['flares']['red']} == {**lay, 'flares': lay['flares']['red']}
    assert used >= 10, used


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for t in tests:
        t()
        print(f'ok  {t.__name__}')
