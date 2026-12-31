"""投球用的執行器：找 drum（FindDrum）、用前視相機接近 drum（ApproachTarget）、用底部相機停在 drum 正上方（CenterOver）。

行為樹（trees/drop_ball.yaml）：
  Dive → FindDrum（轉頭找，看不到就靠綠墊帶路）→ AlignTo（前視，轉向對準 drum）
  → ApproachTarget（船頭跟著 drum，前視看不到才鎖住航向）→ CenterOver → DropBall（任務層節點）→ Hold

底部相機的影像方向（config/orca.yaml）：上方 = 船頭、右方 = 右舷。所以
  目標在畫面上方（offset_y < 0）→ 在船的前方 → surge 往前；目標在畫面右邊 → sway 往右。
"""
import dataclasses
import math
import statistics

from ..perception import BLOB_LABEL, FILL_LABEL
from ..vehicle import Command, clamp, wrap
from .base import Status, Task, _labels, finite_or, just_seen
from .basic import Cruise


class FindDrum(Task):
    """找 drum：原地左右轉頭，同時找 drum（/detections，RF-DETR）和綠墊（/detections/mat，傳統 CV）。

    - 看到 drum：目標航向設成它的方位，成功；之後的 AlignTo 細修、鎖住航向。
    - 只看到綠墊：轉向綠墊、鎖住航向開過去（ApproachTarget），到了邊上轉回開始時的航向，
      往前開到綠墊上（底部畫面裡綠墊過了中間），再用底部相機左右掃（SweepMat）。
      轉回去是因為左右掃要沿著綠墊的長邊：開始時的航向（過門的方向）跟長邊垂直，斜著開過去的航向不是。
      開過去的路上前視看到 drum 就停下來、成功，改追 drum；掃的時候底部看到 drum 也成功。
      整張綠墊掃完都沒有 drum：失敗（不會去別的地方找）。
    - 都沒看到：轉回開始時的航向往前走 advance_s 秒再掃一輪，最多掃 rounds 輪。走的路上看到 drum 就成功，
      看到綠墊就停下來從掃描開始。
    bottom_labels 有給：stop_camera 改看這些 label，而且前視優先，前視看得到 drum 時不理底部（drop_ball_color）。
    outputs：find_yaw = 開始時的航向（跟綠墊的長邊垂直），後面要沿綠墊掃時用。
    綠墊只拿來帶路：成功的條件一定是看到 drum。沒有人發綠墊時只剩「轉頭、往前走再轉頭」，照樣能找。

    掃描的順序同 FindGate：0、+step、−step、+2·step … 到 ±max_angle，只在停住時看。drum 一看到就結束；
    看到綠墊之後不用轉完：只有綠墊超出畫面左／右緣時才再往那邊多看一步（drum 可能在畫面外的那一段），
    挑看得最完整的那次（沒超出畫面的優先，再來框大的）的方位開過去。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['blue_drum'])
        mat_labels: list = dataclasses.field(default_factory=lambda: ['target_mat'])
        bottom_labels: list = dataclasses.field(default_factory=list)   # 空的 = 同 labels，兩台相機一樣看
        camera: str = 'front'
        stop_camera: str = 'bottom'
        min_score: float = 0.5
        stop_min_score: float = 0.35    # 底部相機看 drum 的門檻
        mat_min_score: float = 0.5
        max_age: float = 0.5
        step: float = 30.0              # 每次多轉幾度（前視水平視角：模擬 56°、D435i 69°，30° 有重疊）
        max_angle: float = 90.0         # 左右最多轉到幾度
        turn_tol: float = 5.0           # 航向誤差在這以內算轉到了 [deg]
        settle_s: float = 0.3
        dwell_s: float = 1.0
        min_hits: int = 3               # 一次停留中看到幾幀才算
        turn_timeout: float = 8.0       # 一步轉這麼久還沒轉到：照樣在這裡看
        surge: float = 0.25             # 開去綠墊、往前走的推力
        blind_s: float = 15.0           # 前視看不到綠墊之後最多再直走幾秒等底部相機看到
        onto_surge: float = 0.20        # 轉正之後往前開到綠墊上的推力、最多幾秒（到不了也照樣開始掃）
        onto_s: float = 10.0
        sweep_sway: float = 0.20
        see_s: float = 0.3              # 走的路上連續看到這麼久才停
        advance_s: float = 6.0          # 都沒看到時往前走幾秒
        rounds: int = 4                 # 最多掃幾輪
        sweep_leg_s: float = 40.0       # 沿綠墊掃的單程上限（SweepMat 的 leg_timeout_s）

    @classmethod
    def check(cls, params):
        for k in ('step', 'max_angle', 'rounds'):
            if k in params and params[k] <= 0:
                raise ValueError(f'{k} 要是正數')

    def on_start(self, snap):
        self.yaw0 = self.hold.target_yaw
        self.outputs = {'find_yaw': self.yaw0}
        self.below_labels = _labels(self.p.bottom_labels or self.p.labels)
        self.round = 1
        self.scan(snap)

    # ---------- 掃描 ----------

    def scan(self, snap):
        n = int(math.floor(self.p.max_angle / self.p.step + 1e-9))
        self.todo = [0] + [sign * k for k in range(1, n + 1) for sign in (1, -1)]   # 還沒看的方向 [step]
        self.looked = set()
        self.mat = None                 # 看得最完整的綠墊：(排序用的鍵, 絕對方位)
        self.next_look(snap)

    def next_look(self, snap):
        self.k = self.todo.pop(0)
        self.looked.add(self.k)
        self.turn(snap, wrap(self.yaw0 + self.k * self.p.step), 'look')

    def turn(self, snap, yaw, then):
        """轉到 yaw，停穩之後進 then：'look'（看）、'mat'（開去綠墊）、'onto'（往前開到綠墊上）、'advance'（往前走）。"""
        self.phase, self.then, self.t_phase = 'turn', then, snap.now
        self.yaw = yaw
        self.held(False, snap.now, 0)

    def enter(self, snap, phase):
        p = self.p
        self.phase, self.t_phase = phase, snap.now
        self.held(False, snap.now, 0)
        self.drums, self.below, self.mats = {}, {}, {}
        hold = Command(0.0, 0.0, self.hold.target_depth, self.yaw)
        if phase == 'mat':
            self.sub = ApproachTarget(labels=p.mat_labels, camera=p.camera, stop_camera=p.stop_camera,
                                      min_score=p.mat_min_score, stop_min_score=p.mat_min_score,
                                      max_age=p.max_age, surge=p.surge, blind_s=p.blind_s)
        elif phase == 'sweep':
            self.sub = SweepMat(labels=self.below_labels, mat_labels=p.mat_labels, camera=p.stop_camera,
                                min_score=p.stop_min_score, mat_min_score=p.mat_min_score, max_age=p.max_age,
                                sway=p.sweep_sway, initial_dir=0.0, leg_timeout_s=p.sweep_leg_s)
        elif phase == 'onto':
            self.sub = Cruise(seconds=p.onto_s, surge=p.onto_surge)
        elif phase == 'advance':
            self.sub = Cruise(seconds=p.advance_s, surge=p.surge)
        else:
            return
        self.sub.start(snap, hold)

    def bearing(self, s):
        """絕對方位；拍攝當下的航向不知道時用現在的目標航向 + 畫面上的方位。"""
        return s.abs_bearing if math.isfinite(s.abs_bearing) else wrap(self.yaw + s.bearing)

    def look(self, snap):
        p = self.p
        for labels, camera, score, hits in ((p.labels, p.camera, p.min_score, self.drums),
                                            (self.below_labels, p.stop_camera, p.stop_min_score, self.below),
                                            (p.mat_labels, p.camera, p.mat_min_score, self.mats)):
            s = snap.best(_labels(labels), camera, p.max_age, score)
            if s is not None and s.t >= self.t_phase:
                hits.setdefault(s.frame, s)
        where = f'{self.k * p.step:+.0f}°（第 {self.round}/{p.rounds} 輪）'
        cmd = Command(0.0, 0.0, self.hold.target_depth, self.yaw)
        if len(self.below) >= p.min_hits and not (p.bottom_labels and self.drums):
            return self.succeed(f'{p.stop_camera} 看到 {next(iter(self.below.values())).label}，就在下面', cmd)
        if len(self.drums) >= p.min_hits:
            ss = list(self.drums.values())
            yaw = wrap(self.yaw + statistics.median(wrap(self.bearing(s) - self.yaw) for s in ss))
            return self.succeed(f'看 {where} 時找到 {ss[0].label}：在航向 {yaw:+.1f}°',
                                Command(0.0, 0.0, self.hold.target_depth, yaw))
        self.feedback = f'看 {where}：drum {len(self.drums)} 幀、綠墊 {len(self.mats)} 幀'
        if snap.now - self.t_phase < p.dwell_s:
            return cmd
        if len(self.mats) >= p.min_hits:
            self.saw_mat(list(self.mats.values()))
        if self.todo:
            self.next_look(snap)
        elif self.mat is not None:
            self.turn(snap, self.mat[1], 'mat')
        else:
            return self.next_round(snap, cmd, '都沒看到')
        return dataclasses.replace(cmd, target_yaw=self.yaw)

    def saw_mat(self, ss):
        """記下綠墊的方位；接下來只看綠墊超出畫面的那一邊。"""
        s = ss[-1]
        left, right = bool(s.offset_x - s.width <= -0.98), bool(s.offset_x + s.width >= 0.98)     # 可能是 np.bool_
        yaw = wrap(self.yaw + statistics.median(wrap(self.bearing(x) - self.yaw) for x in ss))
        key = (-(left + right), s.width * s.height)
        first = self.mat is None
        if first or key > self.mat[0]:
            self.mat = (key, yaw)
        limit = int(math.floor(self.p.max_angle / self.p.step + 1e-9))
        more = [k for k, cut in ((self.k + 1, right), (self.k - 1, left))
                if cut and abs(k) <= limit and k not in self.looked]
        self.todo = more if first else self.todo + [k for k in more if k not in self.todo]

    # ---------- 走 ----------

    def next_round(self, snap, cmd, why):
        if self.round >= self.p.rounds:
            return self.fail(f'找了 {self.round} 輪都沒看到 {"/".join(_labels(self.p.labels))}（最後一輪{why}）', cmd)
        self.round += 1
        self.turn(snap, self.yaw0, 'advance')
        return dataclasses.replace(cmd, target_yaw=self.yaw)

    def step(self, snap):
        p = self.p
        cmd = Command(0.0, 0.0, self.hold.target_depth, self.yaw)
        if self.phase == 'turn':
            err = wrap(snap.heading - self.yaw) if math.isfinite(snap.heading) else math.nan
            self.feedback = f'轉到 {self.yaw:+.0f}°（第 {self.round}/{p.rounds} 輪）'
            below = snap.best(self.below_labels, p.stop_camera, p.max_age, p.stop_min_score)
            if self.then == 'onto' and below is not None:
                yaw = finite_or(snap.heading, self.yaw)
                return self.succeed(f'到綠墊上方時 {p.stop_camera} 看到 {below.label}', dataclasses.replace(cmd, target_yaw=yaw))
            if self.held(abs(err) <= p.turn_tol, snap.now, p.settle_s) or snap.now - self.t_phase > p.turn_timeout:
                self.enter(snap, self.then)
            return cmd
        if self.phase == 'look':
            return self.look(snap)

        cmd = self.sub.tick(snap)
        what = {'mat': '開去綠墊', 'onto': '開到綠墊上', 'sweep': '在綠墊上掃', 'advance': f'往前走（第 {self.round}/{p.rounds} 輪）'}[self.phase]
        self.feedback = f'{what}：{self.sub.feedback}'
        if self.phase != 'sweep':
            below = snap.best(self.below_labels, p.stop_camera, p.max_age, p.stop_min_score)
            front = snap.best(_labels(p.labels), p.camera, p.max_age, p.min_score)
            drum = front or below if p.bottom_labels else below or front
            mat = self.phase == 'advance' and snap.best(_labels(p.mat_labels), p.camera, p.max_age, p.mat_min_score)
            if self.held(bool(drum or mat), snap.now, p.see_s):
                if drum:
                    return self.succeed(f'{what}時 {drum.camera} 看到 {drum.label}', cmd)
                self.scan(snap)         # 看到綠墊：從現在的航向（= 開始時的航向）重新掃，不算一輪
                return cmd.stopped()
        if self.phase == 'onto':
            mat = snap.best(_labels(p.mat_labels), p.stop_camera, p.max_age, p.mat_min_score)
            if mat is not None and mat.offset_y > -0.5 or self.sub.status != Status.RUNNING:
                self.enter(snap, 'sweep')
                return cmd.stopped()
        if self.sub.status == Status.RUNNING:
            return cmd
        if self.phase == 'advance':
            self.scan(snap)
        elif self.phase == 'mat' and self.sub.status == Status.SUCCEEDED:
            self.turn(snap, self.yaw0, 'onto')
            return dataclasses.replace(cmd.stopped(), target_yaw=self.yaw)
        elif self.phase == 'mat':
            return self.next_round(snap, cmd, f'開去綠墊：{self.sub.message}')
        elif self.sub.status == Status.SUCCEEDED:
            return self.succeed(self.sub.message, cmd)
        else:
            return self.fail(self.sub.message, cmd)
        return cmd.stopped()


class ApproachTarget(Task):
    """鎖住目前的目標航向往前走，前視相機裡目標的左右偏移用 sway 修，直到底部相機看到目標。

    靠近時目標會從前視畫面的下緣出去、還沒進底部相機的視野（中間有一段兩台都看不到），
    所以前視看不到之後照樣直走，最多 blind_s 秒；這段時間底部相機看到就成功，沒看到就失敗。
    一開始前視就沒看到：停住等，find_timeout 秒都沒看到就失敗。

    左右修正看目標的「絕對方位相對鎖住的航向」（abs_bearing − 目標航向），不看畫面上的 offset_x：
    船頭被推歪時目標在畫面上會跑掉，但絕對方位不變，sway 不會跟著亂修。2026-11-26 模擬：
    surge 從 0 跳到 0.15 的瞬間船頭被推偏約 3.4°（飛控拉回來很慢，小誤差落在推進器死區），
    用 offset_x 時 sway 把這當成左右偏移、往反方向修，看起來就是往前的瞬間左右晃一下。
    surge 也改成 surge_ramp_s 秒內慢慢加上去，減少這一下的偏航。從真的開始往前的那一刻算起：等目標出現、
    方位差太大只平移的時候推力是 0，不能算進去，不然一往前就是全速。
    sway 至少 sway_min（約 2 N），小於這個 T200 不出力。
    不估距離，快慢和鎖航向都只看前視還看不看得到目標（約 3 m 時 drum 從畫面下緣出去）：
    - surge_far > 0：前視看得到時用這個推力，看不到就降到 surge。
    - track_yaw：前視看得到時目標航向一直跟著目標的絕對方位轉（每一幀修 yaw_gain 倍，不用 sway），
      看不到就停在當下的目標航向直走。
    看不到 lock_s 秒以內又看到（掉幀）就恢復；超過就鎖死：不再加速、船頭不再跟，之後再看到只用 sway 修。
    目標已經從畫面下緣出去之後，再看到的多半是遠處的別的東西，不能讓船頭轉過去。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['blue_drum'])
        camera: str = 'front'           # 接近時看的相機
        stop_camera: str = 'bottom'     # 這台看到目標就成功
        min_score: float = 0.5
        stop_min_score: float = 0.35    # stop_camera（俯視）的門檻，分數比前視低。RF-DETR 只發分數超過 threshold
                                        # （orca_perception 的 detector.py，預設 0.4）的框，用它時這裡低於 0.4 沒有
                                        # 作用；tools/cv/drum_cv.py 會發到 0.35
        max_age: float = 0.5
        surge: float = 0.15
        surge_ramp_s: float = 2.0       # surge 從 0 加到 surge 花幾秒
        sway_gain: float = 0.06         # sway = sway_gain × 方位差 [deg]（5° → 0.3）
        sway_min: float = 0.1
        sway_max: float = 0.3
        sway_deadband: float = 1.0      # 方位差 [deg] 小於這個不修
        sway_hold_s: float = 0.5        # 方位差超過 deadband 持續這麼久才修（遙測的航向比影像晚到，船頭剛被推歪時
                                        # 絕對方位會短暫算錯）
        forward_bearing_max: float = 10.0   # 方位差超過這個 [deg] 先停下來平移，不往前
        blind_s: float = 10.0
        find_timeout: float = 10.0
        surge_far: float = 0.0          # 前視看得到目標時的前進推力；0 = 一律用 surge
        track_yaw: bool = False         # true：前視看得到時航向跟著目標，看不到才鎖住；false：一開始就鎖住
        yaw_gain: float = 0.2           # 每一幀把目標航向往目標的方位修幾倍（濾掉單幀的誤差）
        lock_s: float = 1.0             # 前視看不到這麼久：鎖死，不再加速、不再跟

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        self.locked = False             # 前視看不到超過 lock_s 了：航向鎖死、用 surge
        self.frame = None               # 上一次拿來修航向的是哪一幀
        self.seen_t = None              # 前視最後一次看到
        self.go_t = None                # 這次開始往前的時間，surge 從這裡 ramp；停下來不往前就重來

    def ramped_surge(self, snap, top):
        if self.go_t is None:
            self.go_t = snap.now
        if self.p.surge_ramp_s <= 0:
            return top
        return top * min(1.0, (snap.now - self.go_t) / self.p.surge_ramp_s)

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        labels = _labels(p.labels)
        below = snap.best(labels, p.stop_camera, p.max_age, p.stop_min_score)
        if below is None and self.go_t is None and self.seen_t is None:
            below = just_seen(snap, labels, p.stop_camera, p.stop_min_score)    # 前一步剛在底部看到，滑出畫面了
        if below is not None:
            return self.succeed(f'{p.stop_camera} 看到 {below.label}（offset {below.offset_x:+.2f}, '
                                f'{below.offset_y:+.2f}）' + (f'，航向鎖在 {self.yaw:+.1f}°' if p.track_yaw else ''), stop)
        s = snap.best(labels, p.camera, p.max_age, p.min_score)
        if s is None:
            if self.seen_t is None:
                self.feedback = f'找 {"/".join(labels)}（{self.elapsed(snap):.1f} s 沒看到）'
                if self.elapsed(snap) > p.find_timeout:
                    return self.fail('前視沒看到目標')
                return stop
            blind = snap.now - self.seen_t
            self.locked = self.locked or blind > p.lock_s
            self.feedback = f'前視看不到 {blind:.1f} s，直走等 {p.stop_camera} 看到'
            if blind > p.blind_s:
                return self.fail(f'前視看不到之後走了 {p.blind_s:g} 秒，{p.stop_camera} 還是沒看到', stop)
            return Command(self.ramped_surge(snap, p.surge), 0.0, depth, self.yaw)
        self.seen_t = snap.now
        # 目標相對鎖住航向的方位：右邊為正。拍攝當下的航向不知道時退回只用畫面上的方位角
        rel = wrap(s.abs_bearing - self.yaw) if math.isfinite(s.abs_bearing) else s.bearing
        self.feedback = f'{s.label} 方位差 {rel:+.1f}°（{s.score:.2f}）'
        sway = 0.0
        if p.track_yaw and not self.locked:
            if s.frame != self.frame:
                self.frame = s.frame
                self.yaw = wrap(self.yaw + p.yaw_gain * rel)
        elif self.held(abs(rel) >= p.sway_deadband, snap.now, p.sway_hold_s):
            sway = math.copysign(min(max(p.sway_gain * abs(rel), p.sway_min), p.sway_max), rel)
        if abs(rel) > p.forward_bearing_max:
            self.go_t = None
            surge = 0.0
        else:
            surge = self.ramped_surge(snap, p.surge_far if p.surge_far > 0 and not self.locked else p.surge)
        return Command(surge, sway, depth, self.yaw)


def fill_label(label):
    """這種 drum 的顏色比例在 /detections/mat 叫什麼；沒有就是空字串（目前只有藍色）。"""
    return FILL_LABEL if label in ('blue_drum', BLOB_LABEL) else ''


class CenterOver(Task):
    """航向、深度鎖住，用 surge、sway 平移，讓目標停在底部相機畫面的 (aim_x, aim_y)。

    aim_x、aim_y：電磁鐵正下方在底部相機畫面裡的位置（offset 的單位：畫面中央 0、右緣／下緣 +1）。
    電磁鐵跟相機不在同一點時，用它補偏移；裝好之後在岸上量（球垂下去的位置在畫面哪裡）。
    誤差 = drum 中心到 aim 的距離，用「幾個 drum 直徑」算（bbox 的寬、高就是一個直徑），
    跟相機視角、深度都無關（底部相機 120° 時，畫面比例 0.1 在 1.2 m 高約 21 cm，不能直接當門檻）。
    誤差 ≤ tol 持續 stable_s 秒算對準，成功。例：tol 0.08、drum 直徑 60 cm → 中心偏 5 cm 以內。
    推力照畫面上的偏移算（gain × offset），但不小於 min_effort：小推力落在 T200 的死區裡，
    船推不動（docs/sim/notes.md「CAD 船體、推力死區」；2026-11-26 模擬：surge 0.03 時停在 7 cm 不動）。
    哪一軸的誤差已經 ≤ tol / 2 就不推那一軸。
    看不到目標時往最後看到的方向慢慢移（seek_effort）：畫面邊緣的偵測分數比較低、常常掉，停在原地
    會一直卡在邊緣（2026-11-26 模擬實測：邊緣 0.4～0.7，正下方 0.9 以上）。
    lost_timeout 秒都沒看到失敗。give_up_s 秒還沒對準也失敗（不在沒對準時放球）。

    fill_min > 0：放球前再用顏色確認一次。底部畫面中央的圓圈裡，藍色要佔 fill_min 以上（/detections/mat 的
    blue_fill，tools/cv/drum_cv.py），跟「誤差 ≤ tol」同時成立滿 stable_s 秒才算對準；收不到比例就不算。
    圓圈挑直徑不超過框寬 fill_size 倍的最大那個，所以跟鏡頭視角、深度無關。只有藍 drum 有這個比例，
    投別的 drum 時不看。圓圈在畫面正中央：aim_x、aim_y 偏很多（超過半徑的一成多）時比例會變低，要調低 fill_min。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['blue_drum'])
        camera: str = 'bottom'
        min_score: float = 0.35         # 俯視的 drum 分數比前視低（RF-DETR 時低於 0.4 沒有作用，見 stop_min_score）
        max_age: float = 0.5
        aim_x: float = 0.0
        aim_y: float = 0.0
        gain: float = 0.5               # surge／sway = gain × 誤差
        max_effort: float = 0.15
        min_effort: float = 0.1         # 要推就至少這麼多（約 2 N），低於這個 T200 不出力
        deadband: float = 0.02          # 看不到時的移動：最後位置離畫面中央這麼近就不移
        tol: float = 0.08               # 對準門檻 [drum 直徑]
        target_size: float = 0.6        # drum 直徑 [m]，只用來把誤差換成公分給人看
        stable_s: float = 2.0
        seek_effort: float = 0.08       # 看不到時往最後看到的方向移的推力
        lost_timeout: float = 8.0
        give_up_s: float = 60.0
        fill_min: float = 0.0           # 中央圓圈裡藍色至少佔多少（0～1）；0 = 不看顏色
        fill_size: float = 0.75         # 圓圈直徑最多是 drum 框寬的幾倍

    def on_start(self, snap):
        self.yaw = self.hold.target_yaw
        self.seen_t = snap.now
        # 最後看到時的 (offset_x, offset_y)。開始時用前一步（ApproachTarget）剛看到的那筆：
        # 往往只有邊緣的一兩幀，CenterOver 自己不一定看得到
        recent = [s for s in (snap.last_seen.get(lbl) for lbl in _labels(self.p.labels))
                  if s is not None and s.camera == self.p.camera and snap.now - s.t < 2.0]
        s = max(recent, key=lambda s: s.t, default=None)
        self.last_err = (s.offset_x, s.offset_y) if s else None

    def fill(self, snap, s):
        """中央圓圈裡藍色的比例（0～1）；不用看：None，收不到：NaN。"""
        p = self.p
        if p.fill_min <= 0 or not fill_label(s.label):
            return None
        rings = snap.sightings([fill_label(s.label)], p.camera, p.max_age, 0.0)
        if not rings:
            return math.nan
        small = [r for r in rings if r.width <= p.fill_size * s.width]
        return max(small, key=lambda r: r.width).score if small else min(rings, key=lambda r: r.width).score

    def effort(self, offset, err_d):
        """一軸的推力：offset 是畫面上的偏移（決定方向、大小），err_d 是這軸的誤差 [drum 直徑]。"""
        p = self.p
        if abs(err_d) <= p.tol / 2:
            return 0.0
        return math.copysign(min(max(p.gain * abs(offset), p.min_effort), p.max_effort), offset)

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        s = snap.best(_labels(p.labels), p.camera, p.max_age, p.min_score)
        if s is None:
            self.held(False, snap.now, 0)
            lost = snap.now - self.seen_t
            self.feedback = f'{p.camera} 看不到 {"/".join(_labels(p.labels))}（{lost:.1f} s）'
            if lost > p.lost_timeout:
                return self.fail(f'{p.camera} 跟丟目標')
            if self.last_err is None:
                return stop
            # 往最後看到的方向（不是 aim 的方向：目標在畫面邊緣掉的，往它那邊移才會回到畫面裡）
            lx, ly = self.last_err
            n = math.hypot(lx, ly)
            if n < p.deadband:
                return stop
            self.feedback += '，往最後看到的方向移'
            return Command(-p.seek_effort * ly / n, p.seek_effort * lx / n, depth, self.yaw)
        self.seen_t = snap.now
        ex, ey = s.offset_x - p.aim_x, s.offset_y - p.aim_y
        self.last_err = (s.offset_x, s.offset_y)
        # 畫面上一個 drum 直徑 = offset 單位裡的 2 × width（x）、2 × height（y）
        dx = ex / (2.0 * s.width) if s.width > 0 else math.inf
        dy = ey / (2.0 * s.height) if s.height > 0 else math.inf
        err = math.hypot(dx, dy)
        cm = err * p.target_size * 100
        fill = self.fill(snap, s)
        blue = '' if fill is None else '，收不到藍色比例' if math.isnan(fill) else f'，中央藍色 {fill * 100:.0f}%'
        self.feedback = f'{s.label} 誤差 {err:.3f} 直徑（約 {cm:.0f} cm；x {dx:+.3f}、y {dy:+.3f}）{blue}'
        if self.held(err <= p.tol and (fill is None or fill >= p.fill_min), snap.now, p.stable_s):
            return self.succeed(f'對準 {s.label}，誤差 {err:.3f} 直徑（約 {cm:.0f} cm）{blue}', stop)
        if self.elapsed(snap) > p.give_up_s:
            return self.fail(f'{p.give_up_s:g} 秒內沒對準（誤差約 {cm:.0f} cm{blue}）', stop)
        if err <= p.tol:
            return stop
        return Command(-self.effort(ey, dy), self.effort(ex, dx), depth, self.yaw)


class SweepMat(Task):
    """鎖住深度與航向，沿著底部相機看到的綠色地毯左右平移（sway）掃描目標 drum。

    前視在遠處對準整個 target_mat 接近後，船會停在地毯上方某處；
    此時用底部相機左右掃描 8×2 m 的地毯找 blue_drum，同時依 target_mat 的 offset_y
    微調 surge 讓船維持在 2 m 寬的地毯帶上。
    一旦看到目標持續 confirm_s 秒即停船成功，交棒給 CenterOver 精準對位。
    走到地毯邊緣（target_mat 消失 edge_lost_s 秒）或單程超時就反向，最多折返 max_reversals 次。
    離開地毯 off_mat_s 秒都沒再看到它就失敗。
    yaw 有給：先停住轉到這個航向再掃（左右掃要沿著綠墊的長邊）。
    lost_y 有給：綠墊是從畫面前緣或後緣不見的（最後看到時 |offset_y| > lost_y）→ 是前後偏掉，不是走到地毯的端點，
    不折返、不橫移，往它那邊前進或後退，看到了再繼續掃；底部從來沒看過綠墊就直接失敗，不亂掃。
    """

    @dataclasses.dataclass
    class Params:
        labels: list = dataclasses.field(default_factory=lambda: ['blue_drum'])
        mat_labels: list = dataclasses.field(default_factory=lambda: ['target_mat'])
        camera: str = 'bottom'
        min_score: float = 0.35
        mat_min_score: float = 0.35
        max_age: float = 0.5
        confirm_s: float = 0.25         # 看到目標連續這麼久才算確認
        sway: float = 0.20              # 左右掃描推力
        initial_dir: float = -1.0       # -1 先往左、+1 先往右、0 依初始 mat.offset_x 決定
        surge_gain: float = 0.35        # 依 mat.offset_y 修正前後位置，維持在地毯帶內
        surge_min: float = 0.10
        surge_max: float = 0.15
        surge_deadband: float = 0.15
        edge_lost_s: float = 1.0        # target_mat 消失這麼久視為走到地毯邊緣
        reenter_s: float = 1.5          # 折返後至少過這麼久才允許再觸發邊緣折返
        leg_timeout_s: float = 40.0     # 單程掃描上限。sway 0.2 約 0.15 m/s：40 秒橫移不完 8 m，掃整張要 70 秒以上
        max_reversals: int = 2
        off_mat_s: float = 12.0         # 離開綠墊這麼久都沒再看到：失敗，不要一直橫移（旁邊可能是池壁）
        yaw: float = math.nan           # 掃之前先轉到這個航向 [deg]；NaN = 不轉
        turn_tol: float = 5.0
        turn_timeout: float = 8.0
        lost_y: float = math.inf        # 最後看到綠墊時 |offset_y| 超過這個：從前後緣不見的；inf = 不分

    def on_start(self, snap):
        p = self.p
        self.turning = math.isfinite(p.yaw)
        self.yaw = p.yaw if self.turning else self.hold.target_yaw
        last = [s for s in (snap.last_seen.get(lbl) for lbl in _labels(p.mat_labels))
                if s is not None and s.camera == p.camera]
        self.mat_y = max(last, key=lambda s: s.t).offset_y if last else None    # 最後看到綠墊時它在前（負）還是後（正）
        self.begin(snap)

    def begin(self, snap):
        p = self.p
        if p.initial_dir == 0.0:
            mat = snap.best(_labels(p.mat_labels), p.camera, p.max_age, p.mat_min_score)
            self.dir = math.copysign(1.0, mat.offset_x) if (mat is not None and mat.offset_x != 0.0) else -1.0
        else:
            self.dir = math.copysign(1.0, p.initial_dir)
        self.reversals = 0
        self.leg_t = snap.now
        self.mat_lost_t = None
        self.last_rev_t = snap.now
        self.seen_mat_since_rev = True

    def step(self, snap):
        p = self.p
        depth = self.hold.target_depth
        stop = Command(0.0, 0.0, depth, self.yaw)
        labels = _labels(p.labels)
        target = snap.best(labels, p.camera, p.max_age, p.min_score)
        if self.held(target is not None, snap.now, p.confirm_s):
            return self.succeed(
                f'{p.camera} 掃到 {target.label}（offset {target.offset_x:+.2f}, {target.offset_y:+.2f}）',
                stop,
            )
        if target is not None:
            self.feedback = f'確認 {target.label} 中（{target.score:.2f}）'
            return stop

        mat = snap.best(_labels(p.mat_labels), p.camera, p.max_age, p.mat_min_score)
        if mat is not None:
            self.mat_y = mat.offset_y
        elif self.mat_y is None and math.isfinite(p.lost_y):
            return self.fail(f'{p.camera} 還沒看過綠墊，不知道往哪裡掃', stop)
        if self.turning:
            err = wrap(snap.heading - self.yaw) if math.isfinite(snap.heading) else math.inf
            self.feedback = f'掃之前先轉到 {self.yaw:+.0f}°'
            if abs(err) > p.turn_tol and self.elapsed(snap) < p.turn_timeout:
                return stop
            self.turning = False
            self.begin(snap)
        surge = 0.0
        if mat is not None:
            self.mat_lost_t = None
            self.seen_mat_since_rev = True
            if abs(mat.offset_y) > p.surge_deadband:
                surge = -math.copysign(
                    min(max(p.surge_gain * abs(mat.offset_y), p.surge_min), p.surge_max),
                    mat.offset_y,
                )
        elif self.mat_lost_t is None:
            self.mat_lost_t = snap.now

        if self.mat_lost_t is not None and snap.now - self.mat_lost_t > p.off_mat_s:
            return self.fail(f'離開綠墊 {p.off_mat_s:g} 秒都沒再看到它', stop)
        if mat is None and self.mat_y is not None and abs(self.mat_y) > p.lost_y:
            self.feedback = f'{"前進" if self.mat_y < 0 else "後退"}回綠墊上（{snap.now - self.mat_lost_t:.1f} s）'
            return Command(-math.copysign(p.surge_max, self.mat_y), 0.0, depth, self.yaw)

        hit_edge = (
            self.seen_mat_since_rev
            and self.mat_lost_t is not None
            and (snap.now - self.mat_lost_t) >= p.edge_lost_s
            and (snap.now - self.last_rev_t) >= p.reenter_s
        )
        leg_done = (snap.now - self.leg_t) >= p.leg_timeout_s
        if hit_edge or leg_done:
            self.reversals += 1
            if self.reversals > p.max_reversals:
                return self.fail(f'沿綠墊掃描 {self.reversals - 1} 次折返仍找不到 {"/".join(labels)}', stop)
            self.dir = -self.dir
            self.leg_t = snap.now
            self.last_rev_t = snap.now
            self.mat_lost_t = None
            self.seen_mat_since_rev = False

        side = '右' if self.dir > 0 else '左'
        mat_state = f'mat y={mat.offset_y:+.2f}' if mat is not None else f'離墊 {snap.now - (self.mat_lost_t or snap.now):.1f}s'
        self.feedback = f'往{side}掃綠墊（折返 {self.reversals}/{p.max_reversals}，{mat_state}）'
        return Command(surge, self.dir * p.sway, depth, self.yaw)
