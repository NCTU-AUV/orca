#!/usr/bin/env python3
"""換船的出發位置：從決賽主場地的世界檔（固定或隨機佈局）產生一個「從別的地方出發」的世界檔。
只用 Python 標準函式庫，主機上直接跑。

    python3 tools/sim/start_at.py sauvc_final.sdf --at drop
    python3 tools/sim/start_at.py generated/sauvc_final_seed7.sdf --at drop

平常不用直接跑：deploy/ 的指令看到 --start 就會呼叫它（deploy/sim/env.sh 的 start_point），例如
    deploy/mission.sh sim flare_hit --start drop
    deploy/mission.sh sim flare_hit --start drop --seed 7

出發位置：
    drop         投完球的位置：藍 drum 正上方的水面，船頭朝 arena +y（跟起始區一樣，所以歸零後的航向跟正式比賽相同）。
                 模擬「過門、投球之後接著撞柱」：
                 - 球已經投掉了：拿掉船底的球（model://dropper_ball）和吸住它的 DetachableJoint；
                 - 導航已經完成：<orca:referee after_navigation="true">，sim/referee.py 一開始就把 flare 順序
                   發到 /comms/flare_order，flare 的分數照算（不用先過門）。
    drum         投球前的位置：藍 drum 前方 DRUM_AHEAD 公尺的水面，船頭朝 arena +y（正對 drum）。
                 單獨測投球（drop_ball）：球還吸在船上；導航一樣當作已經完成，投進 drum 的分數照算。
    before_drop  綠墊與藍 drum 中間前方 5.5 公尺的水面，船頭朝 arena +y，保留船底的球與電磁鐵接頭，
                 並加上 after_navigation="true"，方便同時比較傳統 CV（drop_ball_mat）與 RF-DETR（drop_ball）。

    flare        離一支紅黃藍 flare FLARE_AWAY 公尺的水面，flare 在船的正左或正右方（船頭一樣朝 arena +y，要轉 yaw 才看得到）。
                 單獨測撞一支（flare_single）：球拿掉，導航當作已經完成。挑哪一支、哪一邊：船衝過去的路上離其他 flare
                 最遠，而且前後都不會碰到池壁。
    flare_avoid  離藍 flare AVOID_AWAY 公尺的水面，一樣在正左或正右方，並把黃 flare 搬到中間：船前方 AVOID_BETWEEN
                 公尺、往旁邊偏 AVOID_OFFSET 公尺（擋路，但沒有把藍的遮住）。單獨測撞一支加避障（flare_single_avoid，
                 預設撞藍閃黃）。位置從黃、藍原本的兩個裡面挑，挑到黃的就把藍的搬過去。

（XML 註解裡不能有兩個連續的減號，產生的註解不要寫指令列的選項。）
輸出在 sim/worlds/generated/<輸入的檔名去掉 .sdf>_<出發位置>.sdf（不進 git），旁邊的 .start.json 是出發位置
（deploy/sim/env.sh 讀它，樹有 arena_origin 變數時自動帶 -p arena_origin=[x, y]）；輸入旁邊有 .layout.json
（隨機佈局的真值）的話也一起複製，加上 start 欄位。標準輸出只印世界檔相對 sim/worlds 的路徑。
"""
import argparse
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from layout import GENERATED, WORLDS, extract, find, set_xy  # noqa: E402

STARTS = ('drop', 'drum', 'before_drop', 'flare', 'flare_avoid')
DRUM_AHEAD = 4.0     # START=drum：船在藍 drum 前方幾公尺出發（前視相機 0.5 m 深時看得到）
FLARE_AWAY = 1.8     # START=flare：離 flare 幾公尺。2026-12-30 模擬 7 趟的 bag：紅的 2～3.5 m 只有 15～25% 的框
                     # 分數過 0.5（常常找不到），2 m 內 100%；黃的到 3.5 m 都是 100%
FLARE_BEYOND = 3.0   # 柱子離開畫面後還會往前約 1 m（flare_single 的 ram_s，預設 3 秒）再滑一段，留這麼長
FLARE_X = (22.5, 48.5)   # 上面這段路的 x 範圍：主場地裡，離 x = 50 的池壁 1.5 m
FLARE_CLEAR = 1.0    # 這段路離其他 flare 至少這麼遠
AVOID_AWAY = 4.0     # START=flare_avoid：離要撞的藍 flare 幾公尺（認得到約 5 m）
AVOID_BETWEEN = 2.2  # 黃 flare 在船和它中間，離船幾公尺
AVOID_OFFSET = 0.35  # 黃的往旁邊偏幾公尺，才不會把後面的藍柱子擋住
AVOID_CLEAR = 3.0    # 避障會往旁邊讓開約 2 m，所以這段路離其他 flare、導航門的中心至少這麼遠


def arena_pose(x, y):
    """船在 arena (x, y)、船頭朝 arena +y 時，arena 這個 frame 在世界座標的 pose（世界原點 = 船的出發位置）。"""
    return f'{-y:g} {x:g} 0 0 0 {-math.pi / 2:.10f}'


def move_arena(text, x, y):
    text, n = re.subn(r'(<frame name="arena">\s*<pose>)[^<]*(</pose>)',
                      lambda m: m.group(1) + arena_pose(x, y) + m.group(2), text, count=1)
    if n != 1:
        raise SystemExit('世界檔裡找不到 <frame name="arena"><pose>')
    return text


def after_navigation(text):
    text, n = re.subn(r'<orca:referee(?=\s+mode=")(?![^>]*after_navigation)', '<orca:referee after_navigation="true"',
                      text, count=1)
    if n != 1:
        raise SystemExit('世界檔裡找不到 <orca:referee>')
    return text


def blue_drum(text):
    return next(d for d in extract(text)['drums'] if d['kind'] == 'drum_blue')


def without_ball(text, at):
    """球已經投掉了：拿掉球和吸住它的接頭。"""
    m = find(text, 'dropper_ball')
    text = text[:m.start()] + '<!-- 球已經投掉了（start_at.py 出發位置 ' + at + '） -->' + text[m.end():]
    text, n = re.subn(r'\s*<plugin filename="gz-sim-detachable-joint-system".*?</plugin>', '', text, count=1,
                      flags=re.S)
    if n != 1:
        raise SystemExit('世界檔裡找不到吸住球的 DetachableJoint')
    return re.sub(r'\s*<enable>dropper_ball</enable>', '', text, count=1)


def to_drop(text):
    blue = blue_drum(text)
    x, y = blue['x'], blue['y']
    text = without_ball(move_arena(text, x, y), 'drop')
    return after_navigation(text), dict(at='drop', x=x, y=y, heading='arena +y', drum=blue['name'],
                                        where=f'{blue["name"]} 正上方')


def to_drum(text):
    blue = blue_drum(text)
    x, y = blue['x'], blue['y'] - DRUM_AHEAD
    text = move_arena(text, x, y)
    return after_navigation(text), dict(at='drum', x=x, y=y, heading='arena +y', drum=blue['name'],
                                        where=f'{blue["name"]} 前方 {DRUM_AHEAD:g} m')


def to_before_drop(text):
    lay = extract(text)
    mx = sum(d['x'] for d in lay['drums']) / len(lay['drums'])
    my = sum(d['y'] for d in lay['drums']) / len(lay['drums'])
    blue = blue_drum(text)
    x, y = (mx + blue['x']) / 2.0, my - 5.5
    text = move_arena(text, x, y)
    return after_navigation(text), dict(at='before_drop', x=x, y=y, heading='arena +y',
                                        mat_center=[mx, my], where='綠墊正前方 5.5 m')


def flare_start(lay, away=FLARE_AWAY, need=FLARE_CLEAR, colours=('red', 'yellow', 'blue'), obstacles=('orange_flare',)):
    """(離其他 flare 最近多遠, 顏色, 船的 x, 船的 y, 'left'|'right')：船沿 x 方向衝過 flare，挑離其他 flare 最遠的。
    away：離要撞的那支幾公尺；need：至少離別的東西這麼遠；obstacles：除了紅黃藍還要離什麼遠（lay 的哪幾個）。"""
    best = None
    for colour in colours:
        f = lay['flares'][colour]
        others = [o for c, o in lay['flares'].items() if c != colour] + [lay[k] for k in obstacles]
        for side, sign in (('right', 1), ('left', -1)):       # 船頭朝 +y，右舷是 +x
            x0, x1 = f['x'] - sign * away, f['x'] + sign * FLARE_BEYOND
            lo, hi = min(x0, x1), max(x0, x1)
            if lo < FLARE_X[0] or hi > FLARE_X[1]:
                continue
            clear = min(math.dist((o['x'], o['y']), (min(max(o['x'], lo), hi), f['y'])) for o in others)
            if best is None or clear > best[0]:
                best = (clear, colour, round(x0, 3), f['y'], side)
    if best is None or best[0] < need:
        raise SystemExit('這個佈局沒有適合的出發位置：衝過 flare 會撞牆或撞到別的 flare。換一個 --seed')
    return best


def to_flare(text):
    clear, colour, x, y, side = flare_start(extract(text))
    text = without_ball(move_arena(text, x, y), 'flare')
    return after_navigation(text), dict(at='flare', x=x, y=y, heading='arena +y', flare=colour, side=side,
                                        where=f'{colour} flare 在正{"右" if side == "right" else "左"}方 '
                                              f'{FLARE_AWAY:g} m，路上離其他 flare {clear:.1f} m')


def to_flare_avoid(text):
    lay = extract(text)
    _, spot, x, y, side = flare_start(lay, AVOID_AWAY, AVOID_CLEAR, ('yellow', 'blue'), ('gate', 'orange_flare'))
    sign = 1 if side == 'right' else -1
    flares = {**lay['flares'], 'blue': lay['flares'][spot],
              'yellow': dict(x=round(x + sign * AVOID_BETWEEN, 3), y=round(y + AVOID_OFFSET, 3))}
    for c in ('blue', 'yellow'):
        text = set_xy(text, find(text, f'flare_{c}'), flares[c]['x'], flares[c]['y'])
    text = without_ball(move_arena(text, x, y), 'flare_avoid')
    return after_navigation(text), dict(at='flare_avoid', x=x, y=y, heading='arena +y', flare='blue', side=side,
                                        flares=flares,
                                        where=f'藍 flare 在正{"右" if side == "right" else "左"}方 {AVOID_AWAY:g} m，'
                                              f'黃 flare 搬到中間 {AVOID_BETWEEN:g} m')


def generate(world, at):
    src = os.path.join(WORLDS, world)
    with open(src) as f:
        text = f.read()
    text, start = {'drop': to_drop, 'drum': to_drum, 'before_drop': to_before_drop,
                   'flare': to_flare, 'flare_avoid': to_flare_avoid}[at](text)
    stem = os.path.splitext(os.path.basename(world))[0]
    rel = f'{GENERATED}/{stem}_{at}.sdf'
    head = (f'<!--\n  由 tools/sim/start_at.py 從 sim/worlds/{world} 產生（出發位置 {at}），不要手改。\n'
            f'  船從 arena ({start["x"]:g}, {start["y"]:g}) 出發（{start["where"]}的水面），船頭朝 arena +y。\n-->\n')
    decl = re.match(r'<\?xml[^>]*\?>\s*', text)
    text = text[:decl.end()] + head + text[decl.end():] if decl else head + text
    os.makedirs(os.path.join(WORLDS, GENERATED), exist_ok=True)
    with open(os.path.join(WORLDS, rel), 'w') as f:
        f.write(text)
    with open(os.path.join(WORLDS, rel[:-4] + '.start.json'), 'w') as f:
        json.dump(start, f, ensure_ascii=False)     # mission.sh 讀它，把出發位置傳給行為樹（arena_origin）
    layout_src = os.path.splitext(src)[0] + '.layout.json'
    layout_dst = os.path.join(WORLDS, rel[:-4] + '.layout.json')
    if os.path.isfile(layout_src):
        with open(layout_src) as f:
            layout = json.load(f)
        layout.update(world=rel, start=start)
        if 'flares' in start:
            layout['flares'] = start['flares']      # 搬過了，真值要跟著改
        with open(layout_dst, 'w') as f:
            json.dump(layout, f, ensure_ascii=False, indent=1)
    elif os.path.exists(layout_dst):
        os.remove(layout_dst)           # 舊的（別的佈局產生的）不能留著，裁判會讀到錯的真值
    return rel, start


def main():
    ap = argparse.ArgumentParser(description='換船的出發位置（決賽主場地）')
    ap.add_argument('world', help='sim/worlds 底下的世界檔（sauvc_final.sdf，或 generated/ 裡的隨機佈局）')
    ap.add_argument('--at', required=True, choices=STARTS, help='出發位置')
    a = ap.parse_args()
    with open(os.path.join(WORLDS, a.world)) as f:
        if not re.search(r'<orca:referee[^>]*mode="final"', f.read()):
            print(f'{a.world} 不是決賽主場地，沒有 drum 可以當出發位置。用 --world final', file=sys.stderr)
            return 2
    rel, start = generate(a.world, a.at)
    print(f'出發位置 {a.at}：arena ({start["x"]:g}, {start["y"]:g})，{start["where"]}，船頭朝 arena +y',
          file=sys.stderr)
    print(f'  世界檔 sim/worlds/{rel}', file=sys.stderr)
    print(rel)
    return 0


if __name__ == '__main__':
    sys.exit(main())
