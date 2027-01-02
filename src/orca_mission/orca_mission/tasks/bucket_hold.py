"""維持在盆子正上方（HoldBucket，trees/bucket_hold_test.yaml）：測試對準的算法，不放球，hold_s 秒後結束。

跟 CenterBucket 的差別：誤差換成真實的公尺再控制，所以換水深、換盆子只改那幾個量來的數字，控制參數不用重調。
"""
import dataclasses
import math
from collections import deque

from ..vehicle import Command
from .base import Task, _labels


class HoldBucket(Task):
    """每一幀：像素 → 公尺（用盆寬）→ 扣掉船身傾斜（用高度）→ 扣掉磁鐵的位置 → 前後、左右各算一個推力。

    推力：力 = kp × 距離 − kd × 速度，再補上推不動的那一段（deadband）。速度是最近 fit_s 秒的位置變化，不需要 DVL。
    離中心 tol 以內停止平移（盆子小時是盆寬的 0.2 倍），滿 stable_s 秒記一次對準；之後超過 1.6 倍才重新修正。
    看不到盆子：往最後看到的方向慢推 seek_s 秒，再停住等。
    """

    @dataclasses.dataclass
    class Params:
        # 量來的（公尺）
        water_depth: float              # 水深
        bucket_width: float             # 盆口直徑
        bucket_height: float            # 盆高
        lens_depth: float               # 船浮在水面時，鏡頭在水面下多深
        magnet_ahead: float = 0.0       # 磁鐵在鏡頭前方多遠，後方是負的
        magnet_right: float = 0.0       # 磁鐵在鏡頭右舷多遠，左舷是負的
        hfov: float = 38.0              # 底部相機在水下的水平視角 [deg]，只用來檢查圓的大小合不合理
        hold_s: float = 180.0           # 幾秒後結束
        # 控制
        kp: float = 0.4                 # [推力 / m]
        kd: float = 0.5                 # [推力 / (m/s)]；0 = 只看距離
        deadband: float = 0.08          # 推力小於這個船不會動
        max_effort: float = 0.2
        fit_s: float = 0.5
        tol: float = 0.05               # [m]
        stable_s: float = 2.0
        seek_s: float = 3.0
        # 偵測
        labels: list = dataclasses.field(default_factory=lambda: ['blue_drum', 'red_drum'])
        camera: str = 'bottom:bucket'
        min_score: float = 0.21
        max_age: float = 0.5

    def on_start(self, snap):
        self.tol = min(self.p.tol, 0.2 * self.p.bucket_width)
        self.leave = 1.6 * self.tol
        self.track = deque()            # 最近 fit_s 秒：(拍攝時間, 往前, 往右舷) [m]
        self.pos = None                 # 盆子中心離磁鐵正下方多遠：(往前, 往右舷) [m]
        self.seen_t = snap.now
        self.inside = self.counted = False
        self.peak = None                # 這次被推開最遠的：(距離, 時間, 位置)
        self.over = 0.0                 # 回來時衝過頭多少 [m]
        self.count, self.result = 0, ''

    def locate(self, snap, s):
        """→ (盆子中心的位置, 照畫面算的鏡頭到盆口的高度, 照量來的數字算的高度) [m]"""
        p = self.p
        h = p.water_depth - snap.depth - p.lens_depth - p.bucket_height
        size = (s.width * s.aspect + s.height) / 2              # 圓的直徑、下面的偏移：單位都是畫面高
        k = p.bucket_width / size
        ahead, right = s.on_deck(s.offset_x * s.aspect / 2 * k, s.offset_y / 2 * k)
        plumb_ahead, plumb_right = snap.plumb_at(s.t)           # 船歪著時，正下方不在畫面中央
        seen_h = k * s.aspect / (2 * math.tan(math.radians(p.hfov / 2)))
        return (ahead - h * plumb_ahead - p.magnet_ahead, right - h * plumb_right - p.magnet_right), seen_h, h

    def fit(self):
        """最近這段位置擬合一條直線 → (最後一刻的位置, 速度)。不到 3 幀就當作沒有速度。"""
        t1, *last = self.track[-1]
        if len(self.track) < 3:
            return last, (0.0, 0.0)
        ts = [t - t1 for t, _, _ in self.track]
        tm = sum(ts) / len(ts)
        var = sum((t - tm) ** 2 for t in ts)
        means = [sum(r[i] for r in self.track) / len(ts) for i in (1, 2)]
        vel = [sum((t - tm) * r[i] for t, r in zip(ts, self.track)) / var for i in (1, 2)]
        return [m - v * tm for m, v in zip(means, vel)], vel

    def thrust(self, force):
        if abs(force) < 0.005:
            return 0.0
        return math.copysign(min(self.p.deadband + abs(force), self.p.max_effort), force)

    def go(self, ahead, right):
        return Command(self.thrust(ahead), self.thrust(right), self.hold.target_depth, self.hold.target_yaw)

    def step(self, snap):
        p = self.p
        if self.elapsed(snap) > p.hold_s:
            return self.succeed(f'{p.hold_s:g} 秒到，共對準 {self.count} 次{self.result}')
        s = snap.best(_labels(p.labels), p.camera, p.max_age, p.min_score)
        why = '看不到盆子'
        if s is not None:
            pos, seen_h, h = self.locate(snap, s)
            if not 0.5 * h < seen_h < 2.0 * h:
                why = f'圓的大小不對：照畫面鏡頭離盆口 {seen_h:.2f} m，照量的數字是 {h:.2f} m'
                s = None
        if s is None:
            return self.lost(snap, why)

        self.seen_t = snap.now
        if not self.track or s.t > self.track[-1][0]:
            self.track.append((s.t, *pos))
            while s.t - self.track[0][0] > p.fit_s:
                self.track.popleft()
        self.pos, vel = self.fit()
        dist = math.hypot(*self.pos)
        self.inside = dist <= (self.leave if self.inside else self.tol)
        self.score(snap.now, dist)
        self.feedback = (f'{"對準" if self.inside else "修正"} 前 {self.pos[0] * 100:+.0f} 右 {self.pos[1] * 100:+.0f} cm，'
                         f'高 {h:.2f} m（畫面 {seen_h:.2f}）{self.result}')
        if self.inside:
            return self.go(0.0, 0.0)
        return self.go(*(p.kp * x + p.kd * v for x, v in zip(self.pos, vel)))

    def lost(self, snap, why):
        self.track.clear()
        self.inside = False
        self.held(False, snap.now, 0)
        self.feedback = why + self.result
        dist = math.hypot(*self.pos) if self.pos else 0.0
        if dist <= self.leave or snap.now - self.seen_t > self.p.seek_s:
            return self.go(0.0, 0.0)
        return self.go(*(0.04 * x / dist for x in self.pos))

    def score(self, now, dist):
        """記下每次推開多遠、多久回來、衝過頭多少。"""
        if not self.inside:
            self.counted = False
        if self.peak is None or dist > self.peak[0]:
            self.peak, self.over = (dist, now, self.pos), 0.0
        far, t, at = self.peak
        if far > 0:
            self.over = max(self.over, -(self.pos[0] * at[0] + self.pos[1] * at[1]) / far)
        if self.held(self.inside, now, self.p.stable_s) and not self.counted:
            self.counted = True
            self.count += 1
            self.result = (f'｜第 {self.count} 次：離開 {far * 100:.0f} cm，{self._since - t:.1f} 秒回來，'
                           f'衝過頭 {self.over * 100:.0f} cm')
            self.peak = None
