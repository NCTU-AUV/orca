"""底部相機（USB，640×480）的模樣：把 Blender 的線性影像變成像實拍的照片。

照 2026-12-30、12-31 水下錄影量到的數字：
  視角      水下水平 39 度（合理範圍 36～43）
  清晰度    靜止時亮度的邊緣寬 1.1～1.2 px（10～90 %），相機自己銳化得很重：暗側多壓 11～13 %、亮側多抬約 10 %
  拖影      桶子占越多畫面曝光越長（20 → 70 ms，綠墊上到 110 ms）；桶子在畫面裡時中位數 3～6 px，5 % 超過 11～21 px
  雜訊      亮度 1.0～1.4，顆粒 2～3 px；顏色的雜訊只有一半的解析度（JPEG 4:2:0，品質約 85）
  暗角      幾乎沒有
藍桶拍成紫色是相機設定的問題，另外處理，這裡不模擬。
"""
import cv2
import numpy as np

HFOV = (36, 44)                 # 水下水平視角 [度]：多數的圖
HFOV_WIDE = (44, 90)            # 其餘的圖：換鏡頭、換相機也要能用


def tilt(rng):
    """船身的橫搖或俯仰 [度]。實拍 95 % 的時間在 4 度以內；比賽時可能晃得更大，多給一點。"""
    k = rng.random()
    return float(rng.normal(0, 2.2) if k < .72 else rng.uniform(-15, 15) if k < .92 else rng.uniform(-30, 30))


def srgb(x):
    x = np.clip(x, 0, 1)
    return np.where(x <= .0031308, 12.92 * x, 1.055 * x ** (1 / 2.4) - .055)


def settings(rng, place='own'):
    """place = own：我們自己的底部相機；其他場地的顏色、曝光放寬一點，因為比賽時相機設定還會改。"""
    a, own = rng.uniform, place == 'own'
    return dict(
        awb=float(a(.75, 1.) if own else a(.35, 1.)),           # 白平衡把水吃掉的紅色補回來多少（1 = 白色磁磚變回白色）
        scene=float(a(0, .3)),                      # 白平衡有多少是看畫面平均（桶子占滿畫面時顏色會跟著跑）
        warm=float(a(.88, 1.06)), cool=float(a(.9, 1.1) if own else a(.82, 1.05)),
        sat=float(a(.85, 1.15) if rng.random() < (.8 if own else .6) else a(1.15, 1.6)),            # 有的相機把顏色調得很鮮豔
        level=float(np.exp(a(np.log(.3), np.log(.62)) if (k := rng.random()) < .8 else a(np.log(.13), np.log(.3)) if k < .94 else a(np.log(.62), np.log(.85)))),    # 自動曝光後的平均亮度（線性）：多數正常，有的偏暗、有的過亮
        auto=float(a(.5, .85)),                     # 1 = 完全照畫面平均調亮度，0 = 固定曝光
        flare=float(a(0, .045)),                    # 鏡頭裡散開的光、水裡的霧：最暗的地方也不會全黑
        shoulder=float(a(.2, 1.)),                  # 亮部收得多柔
        contrast=float(a(.05, .6)),
        vignette=float(a(0, .06)),
        specks=int(np.exp(rng.uniform(0, np.log(16)))) if rng.random() < .5 else 0,
        cast=[[float(rng.normal(0, .035)) for _ in range(2)] for _ in range(3)],                     # 顏色從畫面一邊到另一邊慢慢變
        motion=float(min(np.exp(rng.normal(np.log(4.5), .8)), 26)) if rng.random() < .65 else 0., angle=float(a(0, 180)),
        blur=float(a(.55, .8)), sharpen=float(a(.8, 2.)),
        noise=float(np.exp(rng.normal(np.log(1.35), .35))),
        q=int(rng.integers(78, 93)))


def specks(L, rng, n):
    """水裡的懸浮物、纖維、小氣泡：離鏡頭有近有遠，越近越大、越糊、越淡。"""
    h, w = L.shape[:2]
    M = np.zeros((h, w), np.float32)
    for _ in range(n):
        x, y, r = rng.uniform(0, w), rng.uniform(0, h), float(np.exp(rng.normal(np.log(1.1), .7)))
        a, thin = rng.uniform(0, np.pi), rng.uniform(.35, 1)
        k = int(r * 3) + 2
        y0, y1, x0, x1 = max(int(y) - k, 0), min(int(y) + k + 1, h), max(int(x) - k, 0), min(int(x) + k + 1, w)
        v, u = np.mgrid[y0:y1, x0:x1]
        s, t = (u - x) * np.cos(a) + (v - y) * np.sin(a), (v - y) * np.cos(a) - (u - x) * np.sin(a)
        M[y0:y1, x0:x1] += float(rng.uniform(.08, .4)) / max(r, 1) ** 1.3 * np.exp(-(s ** 2 + (t / thin) ** 2) / (2 * (r * .6) ** 2))
    c = np.quantile(L.reshape(-1, 3), .9, 0)
    return L + (c - L) * np.clip(M, 0, 1)[..., None]


def smear(L, length, angle):
    """曝光時間內船在動：沿著一條直線平均。"""
    n = int(length) // 2 * 2 + 5
    K = np.zeros((n, n), np.float32)
    d = np.array((np.cos(np.radians(angle)), np.sin(np.radians(angle)))) * length / 2
    for q in np.linspace(-1, 1, 8 * n):             # 左右對稱地撒點，重心剛好在正中間，圖才不會相對標註偏掉
        x, y = n // 2 + d * q
        i, j = int(x), int(y)
        K[j:j + 2, i:i + 2] += np.outer((1 - y + j, y - j), (1 - x + i, x - i))
    return cv2.filter2D(L, -1, K / K.sum(), borderType=cv2.BORDER_REFLECT)


def grain(rng, c, s, h, w):
    """顆粒大小 s px、標準差 1 的雜訊。"""
    return cv2.GaussianBlur(rng.normal(0, 1, (h, w, c)).astype(np.float32), (0, 0), s) * (2 * s * np.sqrt(np.pi))


def shoot(L, rng, white, p=None):
    """L：線性 RGB（高 × 寬 × 3）；white：白色磁磚在池底看起來的亮度和顏色（線性 RGB）。回傳 (uint8 RGB, 用到的設定)。"""
    p = p or settings(rng)
    h, w = L.shape[:2]
    L = np.minimum(np.nan_to_num(L.astype(np.float32), posinf=20.), 20.)
    # 白平衡
    white, m = np.array(white), np.maximum(L.reshape(-1, 3).mean(0), 1e-5)
    m = (white / white[1]) ** (1 - p['scene']) * (m / m[1]) ** p['scene']
    k = np.clip((m[1] / m) ** p['awb'], .3, 6.) * (p['warm'], 1, p['cool'])
    L = L * k.astype(np.float32)
    y = L @ np.array((.3, .59, .11), np.float32)
    L = np.maximum(y[..., None] + (L - y[..., None]) * p['sat'], 0)
    # 自動曝光：多半看畫面平均，但深色桶子占滿畫面時不會一路調到跟白磁磚一樣亮
    mean, floor = max(float(np.minimum(y, np.quantile(y, .98)).mean()), 1e-5), .6 * float(white @ (.3, .59, .11))
    L *= p['level'] / (mean ** p['auto'] * floor ** (1 - p['auto']))
    # 光學：霧、暗角、懸浮物、拖影、鏡頭
    L += p['flare'] * np.minimum(L, 1.5).reshape(-1, 3).mean(0)
    v, u = np.mgrid[:h, :w]
    r2 = ((u - w / 2) ** 2 + (v - h / 2) ** 2) / (w * w / 4 + h * h / 4)
    L *= (1 - p['vignette'] * r2)[..., None].astype(np.float32)
    L *= np.dstack([1 + gx * (2 * u / w - 1) + gy * (2 * v / h - 1) for gx, gy in p['cast']]).astype(np.float32)
    if p['specks']:
        L = specks(L, rng, p['specks'])
    if p['motion'] >= 1:
        L = smear(L, p['motion'], p['angle'])
    L = cv2.GaussianBlur(L.astype(np.float32), (0, 0), p['blur'])
    L += (cv2.GaussianBlur(L, (0, 0), 1.1) - L) * np.clip(r2 * 1.1 - .1, 0, .8)[..., None].astype(np.float32)          # 越靠邊越糊
    # 相機裡的處理：亮部慢慢收（不是一刀切掉）、S 形的對比曲線、銳化、雜訊、JPEG
    L = p['shoulder'] * (1 - np.exp(-1.25 * L)) * 1.06 + (1 - p['shoulder']) * L
    I = srgb(L).astype(np.float32)
    I = (1 - p['contrast']) * I + p['contrast'] * I * I * (3 - 2 * I)
    I = I + p['sharpen'] * (I - cv2.GaussianBlur(I, (0, 0), 1.))
    # 雜訊：暗處比較多；相機自己會去雜訊，平的地方被抹成一塊一塊，細節多的地方留下來
    y = np.clip(I @ np.array((.3, .59, .11), np.float32), 0, 1)
    n = .75 * grain(rng, 1, .75, h, w).reshape(h, w, 1) + .65 * grain(rng, 1, 2.2, h, w).reshape(h, w, 1)
    n = n + cv2.resize(grain(rng, 3, 1.1, h // 2, w // 2), (w, h), interpolation=cv2.INTER_LINEAR) * (1.9, .8, .7)
    busy = cv2.GaussianBlur(np.abs(y - cv2.GaussianBlur(y, (0, 0), 2)), (0, 0), 4)
    n = n * ((1.25 - .5 * y) * (.8 + np.clip(busy * 25, 0, .6)))[..., None]
    I = np.clip(I * 255 + p['noise'] * n + .5, 0, 255).astype(np.uint8)
    if p['noise'] > 1:
        I = cv2.bilateralFilter(I, 5, 9, 1.5)
    e = cv2.imencode('.jpg', I[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, p['q']])[1]
    return cv2.imdecode(e, 1)[..., ::-1], p
