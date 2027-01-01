"""對答案。 python score.py <truth.json> <detect.py 的輸出> [...] [--thr 0.5] [--best]

一個桶子算「找到」：圓心差 < 半徑的 15 %，而且半徑差 < 15 %（顏色另外算）。
--thr 可以每個檔各給一個：--thr .4 .3。--best：印出最好的門檻（只能在合成的驗證圖上選）。一次給兩個檔，會多比「兩邊都找到的桶子」。
"""
import argparse
import json

import numpy as np

LIMIT = .15


def match(truth, found, thr):
    """→ 每個真的桶子一筆 dict，以及有桶子、沒桶子的圖各多找了幾個。"""
    rows, extra, empty = [], [], []
    for im in truth:
        D = [d for d in found[im['file']] if d['score'] >= thr and 'drum' in d['cls']]
        keep = []
        for d in sorted(D, key=lambda d: -d['score']):              # 圓心離得比一個半徑還近的不可能是兩個桶子，只留分數高的
            if all(np.hypot(*np.subtract(d['center'], k['center'])) > max(k['radius'], d['radius']) for k in keep):
                keep.append(d)
        pairs, used, drums = [], {}, im['drums']
        for i, g in enumerate(drums):
            for j, d in enumerate(keep):
                pairs.append((np.hypot(*np.subtract(d['center'], g['center'])) / g['radius'], abs(d['radius'] / g['radius'] - 1), i, j))
        for c, r, i, j in sorted(pairs, key=lambda p: p[0] + p[1]):  # 從最像的開始配對，跟桶子的順序無關
            if c < LIMIT and r < LIMIT and i not in used and j not in {v[2] for v in used.values()}:
                used[i] = c, r, j
        for i, g in enumerate(drums):
            c, r, j = used.get(i, (np.nan, np.nan, None))
            rows.append(dict(set=im['set'], inside=0 <= g['center'][0] <= im['w'] and 0 <= g['center'][1] <= im['h'], arc=g.get('arc_deg'), tilt=g.get('tilt_deg'),
                             ok=j is not None, colour=j is not None and keep[j]['cls'] == g['cls'], px=c * g['radius'], c=c, r=r))
        (extra if drums else empty).append(len(keep) - len(used))
    return rows, extra, empty


def line(name, rows):
    ok = [r for r in rows if r['ok']]
    q = lambda k, p: np.percentile([r[k] for r in ok], p) if ok else np.nan                 # noqa: E731
    return (f'{name:<22}{len(rows):>5}{100 * len(ok) / max(len(rows), 1):>8.0f} %{100 * sum(r["colour"] for r in ok) / max(len(ok), 1):>8.0f} %'
            f'{q("px", 50):>9.1f}{q("px", 90):>8.1f}{100 * q("c", 50):>9.1f}{100 * q("r", 50):>9.1f}')


def best(truth, found):
    """→ (門檻, F1, 一樣好的範圍)：好幾個門檻差不多好時取中間那個。"""
    s = []
    for t in np.arange(.08, .95, .02):
        rows, x, z = match(truth, found, t)
        tp = sum(r['ok'] for r in rows)
        s.append((2 * tp / max(len(rows) + tp + sum(x) + sum(z), 1), float(t)))
    top = max(s)[0]
    i = j = [v[0] for v in s].index(top)
    while i and s[i - 1][0] >= top - .005:
        i -= 1
    while j < len(s) - 1 and s[j + 1][0] >= top - .005:
        j += 1
    return round((s[i][1] + s[j][1]) / 2, 2), round(top, 3), (round(s[i][1], 2), round(s[j][1], 2))


if __name__ == '__main__':
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('truth')
    a.add_argument('found', nargs='+')
    a.add_argument('--thr', type=float, nargs='+', default=[.5])
    a.add_argument('--best', action='store_true')
    a = a.parse_args()
    T, all_rows = json.load(open(a.truth))['images'], []
    for n, f in enumerate(a.found):
        J = json.load(open(f))
        if a.best:
            print(f, '門檻 %s F1 %s 一樣好的範圍 %s' % best(T, J['found']))
            continue
        thr = a.thr[min(n, len(a.thr) - 1)]
        rows, x, z = match(T, J['found'], thr)
        all_rows.append(rows)
        print(f"\n{f}  門檻 {thr}")
        print(f'{"":<22}{"個數":>4}{"找到":>7}{"顏色對":>6}{"圓心差px":>7}{"90%":>7}{"差/半徑%":>7}{"半徑差%":>7}')
        print(line('全部', rows))
        sets = sorted({r['set'] for r in rows})
        for s in sets if 1 < len(sets) < 8 else []:
            print(line(s, [r for r in rows if r['set'] == s]))
        cut = [('圓心在畫面內', lambda r: r['inside']), ('圓心在畫面外', lambda r: not r['inside'])]
        cut += [(f'桶口看得到 {p}~{q} 度', lambda r, p=p, q=q: r['arc'] is not None and p <= r['arc'] < q) for p, q in ((0, 14), (14, 45), (45, 120), (120, 361))]
        cut += [(f'相機歪 {p}~{q} 度', lambda r, p=p, q=q: r['tilt'] is not None and p <= r['tilt'] < q) for p, q in ((0, 5), (5, 20), (20, 35), (35, 90))]
        for name, k in cut:
            if any(map(k, rows)):
                print(line(name, list(filter(k, rows))))
        print(f'多找：有桶子的圖每張 {np.mean(x) if x else 0:.2f} 個；沒桶子的 {len(z)} 張裡有 {sum(v > 0 for v in z)} 張誤報')
    if len(all_rows) > 1:
        both = [i for i in range(len(all_rows[0])) if all(r[i]['ok'] for r in all_rows)]
        print('\n只看每個方法都找到的桶子')
        for f, rows in zip(a.found, all_rows):
            print(line(f.split('/')[-1][:21], [rows[i] for i in both]))
