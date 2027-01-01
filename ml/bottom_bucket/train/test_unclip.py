"""確認框真的沒被切、翻轉後圖和框還對得上。 python test_unclip.py <make_coco 做好的資料夾>"""
import json
import sys

import numpy as np
import torch
import unclip
from rfdetr.datasets.coco import CocoDetection, make_coco_transforms_square_div_64
from rfdetr.models.postprocess import PostProcess


def main():
    data = sys.argv[1]
    keep, unclip.jitter = unclip.jitter, lambda image: image             # 顏色的擴增不動位置；關掉才能嚴格比對圖和框
    T = {s: make_coco_transforms_square_div_64(s, 512, aug_config={}, scale_jitter=False, multi_scale=s == 'train', expanded_scales=True) for s in ('train', 'val')}
    worst, seen, wrong, same, flips = 0, 0, 0, [], set()
    for split, tf in (('train', T['train']), ('valid', T['val'])):
        f = f'{data}/{split}/_annotations.coco.json'
        truth = {}
        for b in json.load(open(f))['annotations']:
            truth.setdefault(b['image_id'], []).append(b['bbox'])
        D, raw = CocoDetection(f'{data}/{split}', f, tf, remap_category_ids=True), CocoDetection(f'{data}/{split}', f, None, remap_category_ids=True)
        raw.prepare.train = False
        for rep in range(4 if split == 'train' else 1):
            for i in range(len(D)):
                x, t = D[i]
                want = np.array(truth.get(D.ids[i], [])).reshape(-1, 4)
                want = np.c_[want[:, :2] + want[:, 2:] / 2, want[:, 2:]] / (640, 480, 640, 480)
                got = t['boxes'].numpy()
                h, v = [-1 if f else 1 for f in D.prepare.flipped]
                # 圖也真的翻了同一邊：跟照著翻的原圖比，要比其他三種翻法更像
                a = np.asarray(raw[i][0].resize((64, 64)), float) / 255
                g = torch.nn.functional.interpolate(x[None], (64, 64), mode='area')[0].permute(1, 2, 0).numpy() * (.229, .224, .225) + (.485, .456, .406)
                c = {(p, q): np.abs(g - a[::q, ::p]).mean() * 255 for p in (1, -1) for q in (1, -1)}
                same.append(c[h, v])
                wrong += min(c, key=c.get) != (h, v)
                flips.add((split, h, v))
                w = want.copy()
                w[:, 0], w[:, 1] = (1 - w[:, 0] if h < 0 else w[:, 0]), (1 - w[:, 1] if v < 0 else w[:, 1])
                assert len(got) == len(w), (len(got), len(w))
                if len(w):
                    worst, seen = max(worst, np.abs(got - w).max() * 640), seen + len(w)
    out = PostProcess._gather_and_scale_boxes(torch.tensor([[[-.3, 1.4, 1.2, 1.6]]]), torch.tensor([[0]]), torch.tensor([[480, 640]]))[0, 0].tolist()
    print('框', seen, '個，最大差', round(float(worst), 4), 'px；出現過的翻轉', sorted(flips))
    print('圖跟照著翻的原圖平均差幾階：最多', round(max(same), 2), '；其他翻法更像的', wrong, '/', len(same))
    unclip.jitter = keep
    low = {}
    for how in ('spawn', 'fork') if sys.platform != 'win32' else ('spawn',):       # 讀圖的子程序裡也要有效（Mac、Windows 是 spawn，Linux 是 fork）
        L = torch.utils.data.DataLoader(CocoDetection(f'{data}/valid', f'{data}/valid/_annotations.coco.json', T['val'], remap_category_ids=True),
                                        num_workers=1, multiprocessing_context=how, collate_fn=list)
        low[how] = round(min(float((t['boxes'][:, :2] - t['boxes'][:, 2:] / 2).min()) for [(_, t)] in L if len(t['boxes'])), 3)
    print('子程序讀到的最小座標', low, '（小於 0 才對）')
    print('輸出的框', [round(v, 1) for v in out], '應該是 [-576, 288, 192, 1056]')
    assert max(low.values()) < 0 and worst < .01 and max(same) < 3 and wrong == 0 and np.allclose(out, [-576, 288, 192, 1056], atol=.1) and sum(s == 'valid' for s, *_ in flips) == 1
    print('通過')


if __name__ == '__main__':
    main()
