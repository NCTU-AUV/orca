"""量框裡那個東西的顏色。只用 numpy，可以單獨測。

給追蹤層（orca_mission/tracker.py）分桿子的紅黃藍用：水會把整張影像染藍，模型看單一根桿子的顏色會認錯，但同一池水裡
幾根桿子互相比（誰比較紅）不會。所以這裡只量，不判斷是什麼顏色。

顏色是 [R, G, B]，線性光（去掉 gamma），0～1。大的框隔幾個像素取一個，最多看 ROWS×COLS 個點，時間不會跟著框變大。
"""
import numpy as np

LINEAR = ((np.arange(256) / 255.0) ** 2.2).astype(np.float32)
ROWS, COLS = 60, 40
EPS = 0.004                 # 比這暗的（大約是像素值 21）當作雜訊


def measure(rgb, box, thin):
    """rgb：H×W×3 uint8；box：x1, y1, x2, y2 [px]；thin：是細桿子（框裡大半是水）。→ [R, G, B]，量不出來時 None。"""
    x1, y1, x2, y2 = (float(v) for v in box)
    w, h = x2 - x1, y2 - y1
    if not thin:
        return _median(_part(rgb, (x1 + 0.25 * w, x1 + 0.75 * w), (y1 + 0.35 * h, y1 + 0.75 * h)))
    # 桿子只有框寬的一部分，位置也不一定在正中間：每一列挑跟兩旁的水差最多的四分之一
    rows, gap = (y1 + 0.15 * h, y1 + 0.85 * h), max(2.0, 0.6 * w)
    side = max(3.0, w)
    inside = _part(rgb, (x1, x2), rows)
    water = np.concatenate([_part(rgb, (x1 - gap - side, x1 - gap), rows).reshape(-1, 3),
                            _part(rgb, (x2 + gap, x2 + gap + side), rows).reshape(-1, 3)])
    if not inside.size or not water.size:
        return None
    far = np.abs(np.log((inside + EPS) / (np.median(water, axis=0) + EPS))).sum(axis=2)
    k = max(1, inside.shape[1] // 4)
    best = np.argpartition(-far, k - 1, axis=1)[:, :k]
    return _median(np.take_along_axis(inside, best[:, :, None], axis=1))


def _part(rgb, xs, ys):
    """影像的一塊（超出畫面的切掉），換成線性光。"""
    (left, right), (top, bottom) = ((max(0, int(a)), max(0, int(b) + 1)) for a, b in (xs, ys))
    return LINEAR[rgb[top:bottom:max(1, -((top - bottom) // ROWS)), left:right:max(1, -((left - right) // COLS))]]


def _median(pixels):
    if not pixels.size:
        return None
    return [round(float(v), 4) for v in np.median(pixels.reshape(-1, 3), axis=0)]
