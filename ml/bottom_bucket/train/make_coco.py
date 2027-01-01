"""把算好的圖（<種類>_<seed>.jpg + .json）整理成 RF-DETR 要的資料夾。

  python make_coco.py <輸出> train=<資料夾>[,<資料夾>...] valid=<資料夾> [skip=<種類_seed>,...]

框 = 整個桶口的外接正方形：中心是圓心、半寬是半徑，超出畫面的部分不切掉。
同一個資料夾裡的圖要是同一版產生器算的；不同版本放不同資料夾，要一起用就都寫出來。同一個場景不能同時在 train 和 valid。
"""
import glob
import json
import os
import shutil
import sys

CLASSES = ['blue_drum', 'red_drum', 'ball']

if __name__ == '__main__':
    out, arg = sys.argv[1], dict(v.split('=') for v in sys.argv[2:])
    skip, seen = set(filter(None, arg.pop('skip', '').split(','))), {}
    for split, src in arg.items():
        os.makedirs(f'{out}/{split}')
        images, boxes, outside = [], [], 0
        for folder in src.split(','):
            codes, n = set(), len(images)
            for p in sorted(glob.glob(f'{folder}/*.json')):
                d, name = json.load(open(p)), os.path.basename(p)[:-5]
                if name in skip:
                    continue
                assert name not in seen, f'{name} 在 {seen[name]} 和 {folder} 都有'
                seen[name] = folder
                codes.add(d['code'])
                shutil.copy(p[:-5] + '.jpg', f'{out}/{split}/{name}.jpg')
                images.append(dict(id=len(images) + 1, file_name=name + '.jpg', width=d['width'], height=d['height']))
                for b in d['boxes']:
                    (x, y), r = b['center'], b['radius']
                    outside += b['cls'] != 'ball' and not (0 <= x <= d['width'] and 0 <= y <= d['height'])
                    boxes.append(dict(id=len(boxes) + 1, image_id=len(images), category_id=CLASSES.index(b['cls']) + 1,
                                      bbox=[x - r, y - r, 2 * r, 2 * r], area=4 * r * r, iscrowd=0))
            assert len(codes) == 1, f'{folder} 裡有 {len(codes)} 種產生器的圖：{codes}'
            print(' ', folder, len(images) - n, '張，產生器', *codes)
        json.dump(dict(images=images, annotations=boxes, categories=[dict(id=i + 1, name=n, supercategory='') for i, n in enumerate(CLASSES)]),
                  open(f'{out}/{split}/_annotations.coco.json', 'w'))
        empty = len(images) - len({b['image_id'] for b in boxes if b['category_id'] < 3})
        print(split, len(images), '張', {n: sum(b['category_id'] == i + 1 for b in boxes) for i, n in enumerate(CLASSES)}, '圓心在畫面外的桶子', outside, '沒有桶子的圖', empty)
