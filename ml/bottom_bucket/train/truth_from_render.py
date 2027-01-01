"""合成圖的 .json → detect.py、score.py 用的答案檔。 python truth_from_render.py <資料夾> <truth.json>"""
import glob
import json
import math
import os
import sys

out = []
for p in sorted(glob.glob(f'{sys.argv[1]}/*.json')):
    d = json.load(open(p))
    out.append(dict(file=os.path.abspath(p[:-5] + '.jpg'), set='render', w=d['width'], h=d['height'],
                    drums=[dict(cls=b['cls'], center=b['center'], radius=b['radius'], arc_deg=b['rim_deg'],
                                tilt_deg=math.degrees(math.acos(math.cos(math.radians(d['pitch'])) * math.cos(math.radians(d['roll']))))) for b in d['boxes'] if b['cls'] != 'ball']))
json.dump(dict(images=out), open(sys.argv[2], 'w'))
print(len(out), '張')
