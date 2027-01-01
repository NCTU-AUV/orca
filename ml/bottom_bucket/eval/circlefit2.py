"""Classical bucket finder: colour segmentation at several levels + robust circle fit.

Improved copy of ../circle/circlefit.py (md5 2022b600...); find(img) is the same except for changes 2 and 3.
 1. optional known camera: find(img, f=focal length [px], pitch=.., roll=.. [rad]). The rim is then fitted in the picture of a
    level camera (class View), where it is a true circle, and centre and radius are turned back with the exact
    perspective. On the vehicle pitch and roll come from the IMU and f from the calibration.
 2. _plate: the hole must have the hue of the floor; before, a bucket with a stone or a ball in the middle was rejected.
 3. a good rim found inside a silhouette (_inner) may stand alone; before, it was lost when its silhouette scored low.

find(img_bgr) -> [{"cls","center":[x,y],"radius":r,"score":0..1, ...}]

Steps
 1. chroma maps log(R/G) and log(B/G) at half size (independent of brightness, so shadows and sun matter little)
 2. several adaptive threshold levels per map -> blobs -> outlines without the picture border
 3. RANSAC circles on every outline (with the outward direction of the edge), up to 3 per blob
 4. every candidate is measured again in the full picture: radial rays over the rim, the local colour
    direction that separates inside from outside best (LDA), outermost step per ray, robust geometric fit
 5. ellipse instead of circle when enough of the rim is visible and it is clearly not round
 6. a bucket standing aside shows its outer wall: look for the (larger) rim inside that silhouette
 7. score (logistic, 16 features) from arc, residual, contrast, colour, size; then overlaps, things lying in a
    bucket, flat diving weights and things of a quite different size than a sure bucket are removed

Not possible here by construction: a bucket that fills the whole picture so that no rim is visible, and the shift
between rim ellipse and projected rim centre when the camera is tilted and f, pitch and roll are not given.
"""
import cv2
import numpy as np

RMIN, RMAX = 40.0, 1100.0          # pixels of a 640 wide picture
MIN_SCORE = 0.3
LUT = np.log(np.arange(256, dtype=np.float32) + 8.0)
_rng_idx = {}
TOP = 10                            # candidates that are measured
CHILD = 0.6                         # a rim found inside a silhouette may stand alone from this score on


class View:
    """Optional known camera: f = focal length [px], pitch and roll [rad] of the camera (rotation = Rx(pitch) Ry(roll), camera
    axes x right, y up, looking along -z, as in scene.py). A horizontal rim is a true circle in the picture of a level
    camera at the same place, whatever its size, so every circle in this file lives in 'level' pixels.
    Without f, pitch and roll, level pixels are the pixels of the picture."""
    def __init__(self, w, h, f=None, pitch=0., roll=0.):
        self.w, self.h, self.on = w, h, f is not None and (pitch != 0 or roll != 0)
        if self.on:
            cp, sp, cr, sr = np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
            R = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]]) @ np.array([[cr, 0, sr], [0, 1, 0], [-sr, 0, cr]])
            F = np.diag([1., -1., -1.])
            self.R = F @ R @ F
            K = np.array([[f, 0, w / 2 - .5], [0, f, h / 2 - .5], [0, 0, 1.]]); self.f = f
            self.T = K @ self.R @ np.linalg.inv(K); self.Ti = np.linalg.inv(self.T)

    def _map(self, M, X, Y):
        q = M[2, 0] * X + M[2, 1] * Y + M[2, 2]
        q = np.maximum(q, 1e-3)                    # behind the camera: far outside the picture
        return (M[0, 0] * X + M[0, 1] * Y + M[0, 2]) / q, (M[1, 0] * X + M[1, 1] * Y + M[1, 2]) / q

    def level(self, X, Y):
        return self._map(self.T, X, Y) if self.on else (X, Y)

    def image(self, X, Y):
        return self._map(self.Ti, X, Y) if self.on else (X, Y)

    def circle(self, x, y, r):
        """Level circle -> projected rim centre and focal length * rim radius / depth in the real picture."""
        if not self.on:
            return x, y, r
        z = float(self.R[:, 2] @ np.array([(x - self.w / 2 + .5) / self.f, (y - self.h / 2 + .5) / self.f, 1.]))
        u, v = self.image(x, y)
        return float(u), float(v), r / max(z, .05)


def _triples(n, k=160):
    """Fixed pseudo random index triples (repeatable result), spread over the outline."""
    key = (n, k)
    if key not in _rng_idx:
        r = np.random.RandomState(n * 7 + 1)
        a = r.randint(0, n, k)
        s1 = r.randint(max(1, n // 12), max(2, n // 2), k)
        s2 = r.randint(max(1, n // 12), max(2, n // 2), k)
        _rng_idx[key] = (a, (a + s1) % n, (a + s1 + s2) % n)
    return _rng_idx[key]


def _circ3(A, B, C):
    """Circles through point triples. Returns cx, cy, r (r = inf when degenerate)."""
    bx, by = (B - A).T
    cx, cy = (C - A).T
    d = 2 * (bx * cy - by * cx)
    d = np.where(np.abs(d) < 1e-6, 1e-6, d)
    b2, c2 = bx * bx + by * by, cx * cx + cy * cy
    ux = (cy * b2 - by * c2) / d
    uy = (bx * c2 - cx * b2) / d
    return ux + A[:, 0], uy + A[:, 1], np.hypot(ux, uy)


def _geo(P, w, c, it=6):
    """Weighted geometric circle fit (Gauss-Newton), start c = (x, y, r)."""
    x, y, r = float(c[0]), float(c[1]), float(c[2])
    X, Y = P[:, 0].astype(np.float64), P[:, 1].astype(np.float64)
    w = np.asarray(w, np.float64)
    sw = float(w.sum())
    reg = 1e-6 * (1 + 2 * sw)
    for _ in range(it):
        dx, dy = X - x, Y - y
        d = np.sqrt(dx * dx + dy * dy) + 1e-9
        a, b, e = dx / d, dy / d, d - r
        wa, wb = w * a, w * b
        A, B, C, D, E, F = float(wa @ a) + reg, float(wa @ b), float(wa.sum()), float(wb @ b) + reg, float(wb.sum()), sw + reg
        g0, g1, g2 = float(wa @ e), float(wb @ e), float(w @ e)
        c00, c01, c02 = D * F - E * E, C * E - B * F, B * E - C * D
        det = A * c00 + B * c01 + C * c02
        if abs(det) < 1e-12:
            break
        c11, c12, c22 = A * F - C * C, B * C - A * E, A * D - B * B
        s0 = (c00 * g0 + c01 * g1 + c02 * g2) / det
        s1 = (c01 * g0 + c11 * g1 + c12 * g2) / det
        s2 = (c02 * g0 + c12 * g1 + c22 * g2) / det
        x, y, r = x + s0, y + s1, r + s2
        if max(abs(s0), abs(s1), abs(s2)) < 2e-2:
            break
    return np.array([x, y, r])


def _outlines(ch, levels, w, h, view):
    """Outline points (without picture border) and outward normals of the blobs of every level."""
    out = []
    for t in levels:
        m = cv2.compare(ch, float(t), cv2.CMP_GT)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, _K3)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, _K3)
        cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cs = [(cv2.contourArea(c), c) for c in cs if len(c) >= 30]
        cs = sorted([a for a in cs if a[0] > 150], key=lambda a: -a[0])[:5]
        for area, c in cs:
            p = c[:, 0, :].astype(np.float32)
            ok = (p[:, 0] > 2) & (p[:, 1] > 2) & (p[:, 0] < w - 3) & (p[:, 1] < h - 3)
            if view.on:
                x, y = view.level(2 * p[:, 0] + .5, 2 * p[:, 1] + .5)
                p = np.stack([(x - .5) / 2, (y - .5) / 2], 1).astype(np.float32)
            n = len(p)
            k = 5
            tg = np.roll(p, -k, 0) - np.roll(p, k, 0)
            L = np.hypot(tg[:, 0], tg[:, 1]) + 1e-6
            nr = np.stack([-tg[:, 1], tg[:, 0]], 1) / L[:, None]
            # the turning direction of the outline says on which side the blob is
            a2 = np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
            if a2 > 0:
                nr = -nr
            p, nr = p[ok], nr[ok]
            if len(p) < 25:
                continue
            if len(p) > 220:
                i = np.linspace(0, len(p) - 1, 220).astype(int)
                p, nr = p[i], nr[i]
            out.append((p, nr, float(t)))
    return out


def _ransac(p, nr, tol=1.3, most=3):
    """Up to `most` circles in one outline (half-size pixels)."""
    res = []
    for _ in range(most):
        n = len(p)
        if n < 20:
            break
        a, b, c = _triples(n)
        x, y, r = _circ3(p[a], p[b], p[c])
        ok = (r > RMIN / 2) & (r < RMAX / 2)
        if not ok.any():
            break
        x, y, r = x[ok], y[ok], r[ok]
        dx, dy = p[:, 0] - x[:, None], p[:, 1] - y[:, None]
        d = np.sqrt(dx * dx + dy * dy) + 1e-6
        tl = tol + 0.006 * r[:, None]
        inl = (np.abs(d - r[:, None]) < tl) & ((dx * nr[:, 0] + dy * nr[:, 1]) > 0.8 * d)
        cnt = inl.sum(1)
        j = int(cnt.argmax())
        if cnt[j] < max(14, 0.1 * n):
            break
        q = inl[j]
        f = _geo(p[q], np.ones(q.sum()), (x[j], y[j], r[j]), 4)
        if not (RMIN / 2 < f[2] < RMAX / 2):
            f = np.array([x[j], y[j], r[j]])
        d = np.hypot(p[:, 0] - f[0], p[:, 1] - f[1])
        q2 = (np.abs(d - f[2]) < tol + 0.006 * f[2])
        res.append((f, int(q2.sum())))
        keep = ~(np.abs(d - f[2]) < 2.5 * tol + 0.012 * f[2])
        p, nr = p[keep], nr[keep]
    return res


_K3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))


def _rays(c, w, h, view, nmax=90, margin=4):
    """Angles at which the circle lies in the picture, and the part of the full circle that does."""
    n = 720
    x, y = view.image(c[0] + c[2] * _COS, c[1] + c[2] * _SIN)
    ok = (x > margin) & (y > margin) & (x < w - 1 - margin) & (y < h - 1 - margin)
    k = int(ok.sum())
    if k == 0:
        return None, 0.0
    i = np.flatnonzero(ok)
    if k > nmax:
        i = i[np.linspace(0, k - 1, nmax).astype(int)]
    return i, k * 360.0 / n


_ANG = np.arange(720) * (2 * np.pi / 720)
_COS, _SIN = np.cos(_ANG).astype(np.float32), np.sin(_ANG).astype(np.float32)


def _measure(img, c, half, w, h, view):
    """Look across the supposed rim: returns edge points, per ray validity and features."""
    i, arc_in = _rays(c, w, h, view)
    if i is None or len(i) < 8:
        return None
    co, si = _COS[i], _SIN[i]
    t = np.arange(-half, half + 1, dtype=np.float32)
    rr = c[2] + t
    X, Y = view.image(c[0] + co[:, None] * rr, c[1] + si[:, None] * rr)
    X, Y = X.astype(np.float32), Y.astype(np.float32)
    s = cv2.remap(img, X, Y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    s = cv2.blur(s, (1, 3))
    L = LUT[s]                                   # rays x offsets x 3
    inp = (X >= 0) & (Y >= 0) & (X <= w - 1) & (Y <= h - 1)
    q = half // 2
    I, O = L[:, :half - q + 1], L[:, half + q:]
    mi, mo = inp[:, :half - q + 1], inp[:, half + q:]
    if mi.sum() < 30 or mo.sum() < 30:
        return None
    Ii, Oo = I[mi], O[mo]
    a, b = np.median(Ii, 0), np.median(Oo, 0)
    # LDA direction between inside and outside (robust: clipped deviations)
    di, do = np.clip(Ii - a, -.5, .5), np.clip(Oo - b, -.5, .5)
    S = di.T @ di / len(di) + do.T @ do / len(do) + np.eye(3) * 0.004
    # brightness alone must not carry the decision: make the common direction expensive
    S += 0.05 / 3
    v = np.linalg.solve(S, a - b)
    den = float(v @ (a - b))
    sep = np.sqrt(max(den, 0.0))
    if den < 1e-6:
        return None
    P = ((L - b) @ v) / den                      # 1 inside, 0 outside
    hi = P > 0.5
    hi &= inp
    # outermost step: last offset that is 'inside' with its 3 inner neighbours mostly inside
    sup = cv2.blur(hi.astype(np.float32), (5, 1), anchor=(4, 0), borderType=cv2.BORDER_REPLICATE)
    good = hi & (sup > 0.75)
    good[:, :4] = False
    good[:, -1] = False
    last = P.shape[1] - 1 - good[:, ::-1].argmax(1)
    has = good.any(1)
    k = np.arange(len(i))
    l2 = np.minimum(last + 1, P.shape[1] - 1)
    p0, p1 = P[k, last], P[k, l2]
    fr = np.clip((p0 - 0.5) / np.maximum(p0 - p1, 1e-3), 0, 1)
    e = t[last] + fr
    # mean level on both sides of the step
    cs = np.cumsum(np.clip(P, -0.5, 1.5), 1)
    n_in = 7
    lo = np.maximum(last - n_in, 0)
    min_ = (cs[k, last] - cs[k, lo]) / np.maximum(last - lo, 1)
    hi_ = np.minimum(last + 2 + n_in, P.shape[1] - 1)
    st = np.minimum(last + 2, P.shape[1] - 1)
    mout = np.where(hi_ > st, (cs[k, hi_] - cs[k, st]) / np.maximum(hi_ - st, 1), 0.3)
    step = min_ - mout
    has &= (step > 0.45) & inp[k, np.minimum(last + 3, P.shape[1] - 1)]
    pts = np.stack([c[0] + co * (c[2] + e), c[1] + si * (c[2] + e)], 1).astype(np.float64)
    return dict(pts=pts, e=e, has=has, step=step, arc_in=arc_in, n=len(i), a=a, b=b, sep=sep, ang=i)


def _refit(m, c):
    """Robust fit on the measured steps. Returns circle, inlier mask, rms."""
    P, ok = m['pts'], m['has']
    if ok.sum() < 8:
        return None
    f = np.array(c, float)
    # start: consensus with the candidate itself, shifted radius
    for sc in (6.0, 3.0, 1.8, 1.8):
        d = np.hypot(P[:, 0] - f[0], P[:, 1] - f[1]) - f[2]
        if sc == 6.0:
            d = d - np.median(d[ok])
        u = np.clip(np.abs(d) / (sc + 0.004 * f[2]), 0, 1)
        wt = np.where(ok, (1 - u * u) ** 2, 0)
        if (wt > 0).sum() < 8:
            return None
        g = _geo(P, wt, f, 5)
        if not (RMIN * .7 < g[2] < RMAX * 1.6) or not np.isfinite(g).all():
            return None
        f = g
    d = np.hypot(P[:, 0] - f[0], P[:, 1] - f[1]) - f[2]
    inl = ok & (np.abs(d) < 1.8 + 0.006 * f[2])
    if inl.sum() < 8:
        return None
    return f, inl, float(np.sqrt(np.mean(d[inl] ** 2)))


def _levels(ch, lo_min, step=0.13, most=6):
    s = np.sort(ch[::4, ::4].ravel())
    lo, hi = s[int(.01 * len(s))], s[int(.995 * len(s))]
    a = max(lo + 0.1, lo_min)
    b = hi - 0.06
    if b <= a:
        return []
    n = int(min(most, max(2, np.ceil((b - a) / step))))
    return np.linspace(a, b, n)


def candidates(img, view=None):
    h, w = img.shape[:2]
    view = view or View(w, h)
    small = cv2.resize(img, (w // 2, h // 2), interpolation=cv2.INTER_AREA)
    small = cv2.GaussianBlur(small, (5, 5), 1.0)
    L = LUT[small]
    B, G, R = L[..., 0], L[..., 1], L[..., 2]
    u, v = R - G, B - G
    cand = []
    u, v = np.ascontiguousarray(u), np.ascontiguousarray(v)
    for k, (ch, lo) in enumerate(((u, -0.35), (v, -0.05))):
        for p, nr, lev in _outlines(ch, _levels(ch, lo), w // 2, h // 2, view):
            for f, n in _ransac(p, nr):
                cand.append((2 * f[0] + .5, 2 * f[1] + .5, 2 * f[2], n, k, lev))
    return cand, (u, v, R, B)


def _same(a, b):
    """Two circles that describe the same rim (also nested or strongly overlapping)."""
    d = np.hypot(a[0] - b[0], a[1] - b[1])
    return d < 0.12 * min(a[2], b[2]) + 4 and abs(a[2] - b[2]) < 0.12 * min(a[2], b[2]) + 4


def features(img, c, w, h, view, half=16):
    m = _measure(img, c, half, w, h, view)
    if m is None or m['has'].mean() < .25 or m['sep'] < .25:
        return None
    r = _refit(m, c)
    if r is None:
        return None
    m = _measure(img, r[0], 10 if r[0][2] < 400 else 12, w, h, view)
    if m is None:
        return None
    r = _refit(m, r[0])
    if r is None:
        return None
    f, inl, rms = r
    if not RMIN < f[2] < RMAX:
        return None
    if not view.on and m['arc_in'] > 130 and inl.sum() < 0.85 * m['n']:
        o = _oval(m, f)
        if o is not None and o[1].sum() > 1.1 * inl.sum():
            (x, y, a, b), inl, rms = o
            f = np.array([x, y, a])
    frac = inl.sum() / m['n']
    arc = frac * m['arc_in']
    a, b = m['a'], m['b']
    sag = f[2] * (1 - np.cos(np.radians(min(arc, 180)) / 2))
    Q = m['pts'][inl]                            # how much better is the circle than a straight line
    line = float(np.sqrt(max(0.0, np.linalg.eigvalsh(np.cov(Q.T))[0])))
    return dict(c=f, m=m, inl=inl, rms=rms, line=line, frac=frac, arc=arc, arc_in=m['arc_in'], sag=sag, sep=m['sep'],
                u_in=a[2] - a[1], v_in=a[0] - a[1], w_in=a[0] - a[2],
                u_out=b[2] - b[1], v_out=b[0] - b[1],
                step=float(np.mean(m['step'][inl])))


def _mask_feat(maps, k, lev, c, view):
    """Drum colour outside (thickness / r) and inside (share) of the circle, from the half-size chroma map."""
    ch = maps[k]
    h, w = ch.shape
    i = np.arange(0, 720, 15)
    q = np.concatenate([np.linspace(.3, .97, 10), np.linspace(1.03, 1.4, 14)]).astype(np.float32) * c[2] / 2
    X, Y = view.image(c[0] + _COS[i][:, None] * 2 * q, c[1] + _SIN[i][:, None] * 2 * q)
    X, Y = np.rint((X - .5) / 2).astype(int), np.rint((Y - .5) / 2).astype(int)
    ok = (X >= 0) & (Y >= 0) & (X < w) & (Y < h)
    M = np.zeros(X.shape, bool)
    M[ok] = ch[Y[ok], X[ok]] > lev
    I, J = ok[:, :10], ok[:, 10:]
    fill = float(M[:, :10].sum() / max(1, I.sum()))
    q = ok.copy()
    q[:, :4] = q[:, 10:] = False
    if q.any():
        ui, vi = float(np.median(maps[0][Y[q], X[q]])), float(np.median(maps[1][Y[q], X[q]]))
    else:
        ui = vi = 0.0
    use = J[:, :3].all(1) & ok[:, 9]
    if use.sum() < 2:
        return fill, 0.0, 0.0, ui, vi
    run = np.cumprod(M[:, 10:] | ~J, 1).astype(bool) & J
    ex = run[use].sum(1) * (0.37 / 13)
    return fill, float(ex.mean()), float(ex.max()), ui, vi


def _inner(f, maps, w, h, view):
    """The silhouette can be the outer WALL of a bucket that stands aside; its rim is then a brighter
    edge inside the silhouette. Circles through edges that get brighter inwards."""
    u, v, R, B = maps
    ch, D = (u, R) if f['k'] == 0 else (v, B)
    gx, gy = f['grad'][f['k']]
    c = f['c']
    cx, cy, r = (c[0] - .5) / 2, (c[1] - .5) / 2, c[2] / 2
    hh, ww = ch.shape
    bx, by = view.image(c[0] + c[2] * _COS[::20], c[1] + c[2] * _SIN[::20])
    bx, by = (bx - .5) / 2, (by - .5) / 2
    x0, x1 = int(max(3, bx.min() - 1)), int(min(ww - 3, bx.max() + 2))
    y0, y1 = int(max(3, by.min() - 1)), int(min(hh - 3, by.max() + 2))
    if x1 - x0 < 8 or y1 - y0 < 8:
        return []
    X, Y = np.meshgrid(np.arange(x0, x1, dtype=np.float32), np.arange(y0, y1, dtype=np.float32))
    if view.on:
        X, Y = view.level(2 * X + .5, 2 * Y + .5)
        X, Y = (X - .5) / 2, (Y - .5) / 2
    dx, dy = X - cx, Y - cy
    d = np.sqrt(dx * dx + dy * dy) + 1e-6
    gX, gY = gx[y0:y1, x0:x1], gy[y0:y1, x0:x1]
    rad = -(gX * dx + gY * dy) / d               # brighter towards the centre: positive
    g2 = np.sqrt(gX * gX + gY * gY) + 1e-6
    q = (rad > 0.035) & (rad > 0.8 * g2) & (d < r - 0.5) & (d > 0.6 * r)
    # local maximum along the radius
    ys, xs = np.nonzero(q)
    if len(xs) < 20:
        return []
    ux, uy = dx[ys, xs] / d[ys, xs], dy[ys, xs] / d[ys, xs]
    xa, ya = np.rint(xs + 1.3 * ux).astype(int), np.rint(ys + 1.3 * uy).astype(int)
    xb, yb = np.rint(xs - 1.3 * ux).astype(int), np.rint(ys - 1.3 * uy).astype(int)
    H, W = rad.shape
    m = rad[ys, xs]
    m1 = rad[np.clip(ya, 0, H - 1), np.clip(xa, 0, W - 1)]
    m2 = rad[np.clip(yb, 0, H - 1), np.clip(xb, 0, W - 1)]
    k = (m >= m1) & (m >= m2)
    ys, xs, m = ys[k], xs[k], m[k]
    if len(xs) < 20:
        return []
    if len(xs) > 260:
        k = np.sort(np.argpartition(-m, 260)[:260])
        ys, xs = ys[k], xs[k]
    p = np.stack([X[ys, xs], Y[ys, xs]], 1).astype(np.float32)
    g = np.stack([gX[ys, xs], gY[ys, xs]], 1)
    o = np.argsort(np.arctan2(p[:, 1] - cy, p[:, 0] - cx))
    p, g = p[o], g[o]
    nr = -g / (np.hypot(g[:, 0], g[:, 1]) + 1e-6)[:, None]
    return [(2 * a[0] + .5, 2 * a[1] + .5, 2 * a[2], n) for a, n in _ransac(p, nr, 1.0, 2)]


def _ellipse(f):
    """Centre and long half axis when a large part of the rim is visible and clearly not round, else None
    (for rounder ones the circle was the more exact of the two on the training pictures)."""
    P = f['m']['pts'][f['inl']].astype(np.float32)
    if f['arc'] < 240 or len(P) < 30:
        return None
    (x, y), (d1, d2), _ = cv2.fitEllipseDirect(P)
    a, b = max(d1, d2) / 2, min(d1, d2) / 2
    if not (0.8 * a < b < 0.95 * a and abs(a - f['c'][2]) < .15 * a):
        return None
    return x, y, a


def classify(f):
    """Colour of the bucket: hue inside the circle and at the rim, and the change of hue against the floor
    (the floor carries the tint of the water and of the white balance)."""
    u, v = (f['ui'] + f['u_in']) / 2, (f['vi'] + f['v_in']) / 2
    du, dv = f['u_in'] - f['u_out'], f['v_in'] - f['v_out']
    if max(u, v, f['u_in'], f['v_in']) < 0.05:
        return None
    return 'red_drum' if (u - v) + 0.5 * (du - dv) > 0 else 'blue_drum'


# logistic score: 16 features + a few products, fitted on the synthetic training pictures (fitscore.py).
# It estimates the chance that the circle is right (centre and radius within 15 % of the radius).
PROD = [(6, 15), (3, 4), (1, 9), (3, 11), (6, 11), (0, 0)]
MU = np.array([0.8327, 0.6061, 0.5295, 0.9722, 0.4131, 1.083, 0.265, 0.3426, 0.08806, 0.008706, 0.1126, 0.6041, 0.1254, 0.08992, 1.003, 2.47])
SD = np.array([0.6059, 0.2688, 0.6242, 0.6893, 0.4538, 0.7465, 0.4336, 0.3737, 0.3659, 0.22, 0.2054, 0.3542, 0.2675, 0.1724, 1.158, 0.7499])
W = np.array([-2.508, -0.1525, 1.02, 0.3218, 0.1654, 0.939, 0.5147, 0.4062, 0.5048, 0.1422, -0.2074, -1.481, 0.3661, -0.1466, -0.1323, 0.03309, 0.837, 0.6002, -0.8797, 0.4647, -0.2992, -0.4673, 0.3169])


def _vec(f):
    a, b, k = f['m']['a'], f['m']['b'], f['k']
    ca = a[2] - a[1] if k == 0 else a[0] - a[1]
    cb = b[2] - b[1] if k == 0 else b[0] - b[1]
    return np.array([min(f['arc'], 180) / 90, f['frac'], min(f['sep'], 8) / 4, f['rms'],
                     min(np.log(f['c'][2] / 100), .7), min(f['sag'], 60) / 30, ca - cb, ca,
                     a.max() - 5, a.max() - b.max(), f['ex'] * 4, f['fill'],
                     max(0, b[2] - b[1]), max(0, b[0] - b[1] - .25), min(ca, .35) * 5,
                     min(np.log((f['line'] + .2) / (f['rms'] + .2)), 3)])


def _expand(X):
    Z = np.clip((np.atleast_2d(X) - MU) / SD, -4, 4)
    return np.column_stack([np.ones(len(Z)), Z] + [Z[:, i] * Z[:, j] for i, j in PROD])


def score(f):
    return float(1 / (1 + np.exp(-np.clip(_expand(_vec(f))[0] @ W, -30, 30))))


def _quality(f):
    return f['frac'] * np.exp(-f['rms'] / 3) * min(f['sep'], 4)


def _better_rim(s, r, w, h):
    """Is r the rim of the bucket whose silhouette (with outer wall) is s?
    The rim is nearer to the camera than the wall and the base: it is LARGER, and it lies farther from
    the middle of the picture. Inner lips and the base ring fail this test."""
    cs, cr = s['c'], r['c']
    if r['k'] != s['k'] or r['cls'] != s['cls']:
        return False
    if np.hypot(cs[0] - cr[0], cs[1] - cr[1]) + cs[2] > 1.45 * cr[2]:      # the wall hangs together with the rim
        return False
    if r['frac'] < 0.6 or r['sep'] < 1.4 or r['rms'] > 1.3 or r['arc'] < 20:
        return False
    if cr[2] < 1.02 * cs[2] or cr[2] > 3.5 * cs[2]:
        return False
    if cr[2] < 1.25 * cs[2] and _quality(r) < _quality(s):                # nearly the same circle: the clearer one
        return False
    m = np.array([w / 2, h / 2])
    if np.hypot(*(cr[:2] - m)) < np.hypot(*(cs[:2] - m)):
        return False
    k = 2 if r['k'] == 0 else 0
    return r['m']['a'][k] - r['m']['b'][k] > 0.08


def _plate(img, f, w, h, view):
    """A diving weight: flat disc with a small hole in the middle that shows the floor."""
    x0, y0, r = f['c']
    x, y = view.image(x0, y0)
    if not (0.1 * r < x < w - 1 - 0.1 * r and 0.1 * r < y < h - 1 - 0.1 * r) or r > 300:
        return False
    a, b = f['m']['a'], f['m']['b']
    q = np.array([0, .05, .2, .27, .33], np.float32)[:, None] * r
    i = np.arange(0, 720, 45)
    X, Y = view.image(x0 + q * _COS[i], y0 + q * _SIN[i])
    X, Y = np.rint(X).astype(int), np.rint(Y).astype(int)
    ok = (X >= 0) & (Y >= 0) & (X < w) & (Y < h)
    L = LUT[img[np.clip(Y, 0, h - 1), np.clip(X, 0, w - 1)]]
    d = L[:2].mean((0, 1)) - b
    if np.abs(d - d.mean()).max() > 0.2:          # the hole shows the floor, so it has the HUE of the floor; a stone or a ball has not
        return False
    t = (L - b) @ (a - b) / max(1e-3, float((a - b) @ (a - b)))         # 1 disc, 0 floor
    return bool(t[:2].mean() < 0.4 and np.abs(L[:2].mean((0, 1)) - b).max() < 0.4 and np.percentile(t[2:][ok[2:]], 20) > 0.7)


def _tinted(g, f):
    """The surroundings of g have the colour of the bucket f."""
    o, i = ('u_out', 'u_in') if f['k'] == 0 else ('v_out', 'v_in')
    return f[i] - g[o] < 0.5 * (f[i] - f[o])


def _on(f, g):
    """Most rim points of f lie in or on the bucket g."""
    P = f['m']['pts'][f['inl']]
    return np.mean(np.hypot(P[:, 0] - g['c'][0], P[:, 1] - g['c'][1]) < 1.04 * g['c'][2]) > 0.5


def _oval(m, c):
    """A tilted camera sees the rim as an ellipse: robust ellipse through the steps near the circle c."""
    P = m['pts']
    d = np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) - c[2]
    inl = m['has'] & (np.abs(d) < 5 + 0.05 * c[2])
    e = None
    for _ in range(3):
        if inl.sum() < 20:
            return None
        (x, y), (d1, d2), an = cv2.fitEllipseDirect(P[inl].astype(np.float32))
        a, b = d1 / 2, d2 / 2
        if not (min(a, b) > 0.85 * max(a, b) and abs(max(a, b) - c[2]) < .15 * c[2]):
            return None
        t = np.radians(an)
        X, Y = P[:, 0] - x, P[:, 1] - y
        q = np.hypot((X * np.cos(t) + Y * np.sin(t)) / a, (-X * np.sin(t) + Y * np.cos(t)) / b)
        d = (q - 1) * (a + b) / 2
        inl = m['has'] & (np.abs(d) < 1.8 + 0.006 * c[2])
        e = (x, y, max(a, b), min(a, b))
    return (e, inl, float(np.sqrt(np.mean(d[inl] ** 2)))) if inl.sum() >= 20 else None


def find(img, debug=False, min_score=MIN_SCORE, rim=True, f=None, pitch=0., roll=0.):
    """Buckets in a BGR picture: [{"cls", "center": [x, y], "radius": r, "score": 0..1}], pixels of the picture."""
    k = img.shape[1] / 640.0
    if abs(k - 1) > 0.02 and not debug:            # all sizes in this file are meant for 640 wide pictures
        out = find(cv2.resize(img, (640, int(round(img.shape[0] / k))), interpolation=cv2.INTER_AREA), False, min_score, rim, f / k if f else None, pitch, roll)
        for o in out:
            o['center'] = [(v + .5) * k - .5 for v in o['center']]
            o['radius'] *= k
        return out
    h, w = img.shape[:2]
    view = View(w, h, f, pitch, roll)
    cand, maps = candidates(img, view)
    cand.sort(key=lambda c: -c[3])
    uniq = []
    for c in cand:
        if not any(_same(c, d) for d in uniq):
            uniq.append(c)
        if len(uniq) >= TOP:
            break
    grad = {}

    def add(c, half, parent=None):
        f = features(img, c[:3], w, h, view, half)
        if f is None:
            return None
        f['k'], f['lev'] = c[4], c[5]
        f['fill'], f['ex'], f['exm'], f['ui'], f['vi'] = _mask_feat(maps, c[4], c[5], f['c'], view)
        cls = classify(f)
        if cls is None:
            return None
        f['cls'] = cls
        f['score'] = score(f) * (0.25 if cls == 'blue_drum' and (f['u_out'] > 0.15 or _plate(img, f, w, h, view)) else 1.0)
        f['parent'] = parent
        res.append(f)
        return f

    res = []
    for c in uniq:
        f = add(c, 16)
        # the wide look takes the outermost step; if that moved the circle, also try the near one
        if f is None or max(np.hypot(*(f['c'][:2] - c[:2])), abs(f['c'][2] - c[2])) > 5 + 0.05 * c[2]:
            add(c, 7)
    res.sort(key=lambda f: -f['score'])
    for f in [f for f in res if f['score'] > 0.15][:5] if rim else []:
        k = f['k']
        if k not in grad:
            D = cv2.GaussianBlur(maps[2 + k], (3, 3), 0)
            grad[k] = cv2.Sobel(D, cv2.CV_32F, 1, 0, scale=.125), cv2.Sobel(D, cv2.CV_32F, 0, 1, scale=.125)
        f['grad'] = grad
        for c in _inner(f, maps, w, h, view):
            if not _same2(c, f['c']):
                add((*c, k, f['lev']), 7, f)
    final = []
    for f in res:
        if f['score'] < (0.08 if f['parent'] is None else CHILD):
            continue
        rs = [r for r in res if r is not f and _better_rim(f, r, w, h)] if rim else []
        if rs:
            r = max(rs, key=lambda r: r['frac'] * min(r['sep'], 4) * min(r['arc'], 90))
            final.append(dict(r, score=max(r['score'], f['score']), wall=f))
        else:
            final.append(f)
    # a second circle as large as a sure bucket in the same picture is most likely a bucket too
    sure = [(g['c'], g['score']) for g in final if g['score'] >= 0.6]
    for f in final:
        c = f['c']
        if f['score'] < 0.6 and any(.7 < c[2] / q[2] < 1.43 and np.hypot(c[0] - q[0], c[1] - q[1]) > .85 * (c[2] + q[2]) for q, _ in sure):
            f['score'] = 1 / (1 + np.exp(-1.5) * (1 / max(f['score'], 1e-3) - 1))
    keep = []
    for f in sorted([f for f in final if f['score'] >= min_score], key=lambda f: -f['score']):
        c = f['c']
        bad, inside = False, []
        for g in keep:
            d = np.hypot(c[0] - g['c'][0], c[1] - g['c'][1])
            if d < c[2] + 0.5 * g['c'][2] and g['score'] - f['score'] < .4 and f['fill'] > .6 and (
                    c[2] > 1.4 * g['c'][2] or c[2] > 1.2 * g['c'][2] and g['score'] - f['score'] < .15 and _tinted(g, f)):
                inside.append(id(g))              # a weight, a ball or the base ring inside this bucket
            elif d < max(c[2], g['c'][2]) + 0.5 * min(c[2], g['c'][2]) or _on(f, g):
                bad = True
                break
        if not bad:
            keep = [g for g in keep if id(g) not in inside] + [f]
    # buckets on one floor look about equally large; a much smaller round thing is a weight or a ball
    drop = set()
    for i, f in enumerate(keep):
        for j, g in enumerate(keep):
            if f['c'][2] < 0.55 * g['c'][2] and not {i, j} & drop:
                drop.add(i if g['score'] > f['score'] - (0.2 if g['arc'] > 30 else 0) else j)
    keep = [f for i, f in enumerate(keep) if i not in drop]
    out = []
    for f in keep:
        x, y, r = f['c']
        e = None if view.on else _ellipse(f)
        if e is not None:
            x, y, r = e
        x, y, r = view.circle(x, y, r)
        o = dict(cls=f['cls'], center=[float(x), float(y)], radius=float(r), score=float(f['score']))
        if debug:
            o['f'] = f
        out.append(o)
    return (out, uniq, res) if debug else out


def _same2(a, b):
    return np.hypot(a[0] - b[0], a[1] - b[1]) < 3 and abs(a[2] - b[2]) < 3
