#!/usr/bin/env python3
"""換船的出發位置：從決賽主場地的世界檔（固定或隨機佈局）產生一個「從別的地方出發」的世界檔。
只用 Python 標準函式庫，主機上直接跑。

    python3 tools/sim/start_at.py sauvc_final.sdf --at drop
    python3 tools/sim/start_at.py generated/sauvc_final_seed7.sdf --at drop

平常不用直接跑：deploy/sim 的 mission.sh、run.sh 看到環境變數 START 就會呼叫它（deploy/sim/seed.sh），例如
    START=drop WORLD=sauvc_final.sdf ./mission.sh flare_hit
    START=drop SEED=7 WORLD=sauvc_final.sdf ./mission.sh flare_hit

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

（XML 註解裡不能有兩個連續的減號，產生的註解不要寫指令列的選項。）
輸出在 sim/worlds/generated/<輸入的檔名去掉 .sdf>_<出發位置>.sdf（不進 git），旁邊的 .start.json 是出發位置
（deploy/sim/mission.sh 讀它，樹有 arena_origin 變數時自動帶 -p arena_origin=[x, y]）；輸入旁邊有 .layout.json
（隨機佈局的真值）的話也一起複製，加上 start 欄位。標準輸出只印世界檔相對 sim/worlds 的路徑。
"""
import argparse
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from layout import GENERATED, WORLDS, extract, find  # noqa: E402

STARTS = ('drop', 'drum', 'before_drop')
DRUM_AHEAD = 4.0     # START=drum：船在藍 drum 前方幾公尺出發（前視相機 0.5 m 深時看得到）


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


def to_drop(text):
    blue = blue_drum(text)
    x, y = blue['x'], blue['y']
    text = move_arena(text, x, y)
    m = find(text, 'dropper_ball')
    text = text[:m.start()] + '<!-- 球已經投掉了（start_at.py 出發位置 drop） -->' + text[m.end():]
    text, n = re.subn(r'\s*<plugin filename="gz-sim-detachable-joint-system".*?</plugin>', '', text, count=1,
                      flags=re.S)
    if n != 1:
        raise SystemExit('世界檔裡找不到吸住球的 DetachableJoint')
    text = re.sub(r'\s*<enable>dropper_ball</enable>', '', text, count=1)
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


def generate(world, at):
    src = os.path.join(WORLDS, world)
    with open(src) as f:
        text = f.read()
    text, start = {'drop': to_drop, 'drum': to_drum, 'before_drop': to_before_drop}[at](text)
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
            print(f'{a.world} 不是決賽主場地，沒有 drum 可以當出發位置。用 WORLD=sauvc_final.sdf', file=sys.stderr)
            return 2
    rel, start = generate(a.world, a.at)
    print(f'出發位置 {a.at}：arena ({start["x"]:g}, {start["y"]:g})，{start["where"]}，船頭朝 arena +y',
          file=sys.stderr)
    print(f'  世界檔 sim/worlds/{rel}', file=sys.stderr)
    print(rel)
    return 0


if __name__ == '__main__':
    sys.exit(main())
