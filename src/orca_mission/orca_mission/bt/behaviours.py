"""行為樹的葉節點。

兩種：
- TaskAction：包一個執行器（tasks/），透過 TaskRunner 的 start／status／cancel 操作。
  被中斷（逾時、上層改走別條路）時 py_trees 會呼叫 terminate(INVALID)，這裡就取消執行器。
- 任務層節點：WaitReady、Confirm、Zero、Arm、Finish、Seen、DropBall，撞柱的 WaitOrder、PickFlare、MarkHit。
  歸零、解鎖、切模式、放球只有這些能做。
另外有裝飾節點 Timeout（用 Snapshot 的時間）、AvoidObstacle（看到橘色 flare 擋路就讓開、直走過去，tasks/avoid.py）。

節點透過 Context 拿資料、下指令；Context 由 node.py 提供（測試時用假的）。

執行時才決定的參數：YAML 裡寫 `labels: '@flare_target'`，節點開始時才從 Context.memory 取值。
memory 由任務層節點（PickFlare、MarkHit）和執行器成功時的 outputs（例如 ScanFor 挑到的 flare）寫入。
撞柱用到的鍵：flare_target（這一支要撞的 label 列表）、flares_hit（撞過的 label 列表）。
"""
import math
import re
import threading
import time

import py_trees
from py_trees.common import Status as BtStatus

from ..perception import BUCKET_SOURCE
from ..tasks.avoid import Dodge, FlareTrack, gate_lane, in_the_way
from ..tasks.base import Status as TaskStatus
from ..tasks.base import _labels
from ..tasks.drum import fill_label
from ..vehicle import Command


class Context:
    """節點共用的環境。

    runner      TaskRunner
    snapshot    () → 這一次 tick 的 Snapshot
    zero        () → 物件，有 done()、result() → (成功與否, 訊息)；呼叫 /auv_adapter/zero
    zero_here   () → None；歸零成功後馬上呼叫，跟 adapter 同時記零點
    dropper     (hold: bool) → 物件，介面同 zero；呼叫 /ball_dropper/set_hold
    dropper_cmd (hold: bool) → None；在 /ball_dropper/command 發一次（DropBall confirm: false 用）
    interactive 是否要人確認檢查清單（模擬時 false）
    start_delay 不要人確認時，檢查清單改成倒數幾秒（Jetson：拔掉網路線、放船下水的時間）；0 是不等
    kill_switch 有 kill switch（Jetson）：WaitReady 要等到磁鐵在，Arm 在 kill 中不解鎖
    log         (str) → None
    control_publishers  () → 有幾個節點在發 /auv_control（含自己）：超過 1 個不開始、不解鎖
    memory      {名稱: 值}：節點之間傳遞執行時才知道的東西，參數寫 '@名稱' 引用（見檔頭）
    """

    def __init__(self, runner=None, snapshot=None, zero=None, zero_here=None, dropper=None,
                 interactive=False, start_delay=0.0, kill_switch=False, log=print, dropper_cmd=None,
                 control_publishers=lambda: 1):
        self.runner, self.snapshot, self.zero, self.zero_here = runner, snapshot, zero, zero_here
        self.dropper, self.dropper_cmd = dropper, dropper_cmd
        self.interactive, self.start_delay, self.log = interactive, start_delay, log
        self.kill_switch = kill_switch
        self.control_publishers = control_publishers
        self.memory = {}


def resolve(params, memory):
    """參數裡的 '@名稱' 換成 memory 的值；memory 沒有這個名稱時丟 RuntimeError。"""
    out = {}
    for k, v in params.items():
        if isinstance(v, str) and v.startswith('@'):
            if v[1:] not in memory:
                raise RuntimeError(f'參數 {k}={v}：還沒有 {v[1:]}（前面的節點沒有決定它）')
            v = memory[v[1:]]
        out[k] = v
    return out


class Leaf(py_trees.behaviour.Behaviour):
    """參數表 PARAMS：{名稱: 預設值}，REQUIRED 列出必填的。loader 用來檢查 YAML。"""
    PARAMS = {}
    REQUIRED = ()

    def __init__(self, name, ctx, **params):
        super().__init__(name)
        self.ctx = ctx
        self.params = {**self.PARAMS, **params}

    def fail(self, message):
        self.feedback_message = message
        if self.ctx:
            self.ctx.log(f'--- {self.name} 失敗：{message}')
        return BtStatus.FAILURE


class TaskAction(Leaf):
    def __init__(self, name, ctx, task_cls, **params):
        super().__init__(name, ctx, **params)
        self.task_cls = task_cls
        self.handle = None
        self.task = None

    def initialise(self):
        self.error = None
        prev, self.task = self.task, None
        try:
            self.task = self.task_cls(**resolve(self.params, self.ctx.memory))
            if prev is not None and prev.status == TaskStatus.CANCELED:
                self.task.resume_from(prev)
            self.handle = self.ctx.runner.start(self.task, self.ctx.snapshot())
        except RuntimeError as e:       # 例如還沒解鎖就要開始動作、@參數還沒有值
            self.error = str(e)

    def update(self):
        if self.error:
            return self.fail(self.error)
        status, text = self.ctx.runner.status(self.handle)
        self.feedback_message = text
        if status == TaskStatus.RUNNING:
            return BtStatus.RUNNING
        if status == TaskStatus.SUCCEEDED:
            self.ctx.memory.update(self.task.outputs)
            return BtStatus.SUCCESS
        return BtStatus.FAILURE

    def terminate(self, new_status):
        if new_status == BtStatus.INVALID and self.handle is not None:
            self.ctx.runner.cancel(self.handle)
        self.handle = None


# adapter 照最後收到的那一筆做：兩邊同時送，模式會在 MANUAL、ALT_HOLD 之間一直跳
OTHER_CONTROL = '還有別的程式在送 /auv_control（遙控、測試程式沒關？）'


class WaitReady(Leaf):
    """等到開始條件都成立。逾時用 YAML 的 timeout 設（中斷時會印出還缺什麼）。
    fill_min、labels：同 CenterOver；會用顏色確認時（fill_min > 0、要投藍 drum），也要收得到底部的藍色比例。
    bucket：要收得到底部相機的桶子模型（/detections/bucket，看不到桶子時也會一直發空的）。"""
    PARAMS = {'cameras': [], 'detections': False, 'disarmed': True, 'dropper': False, 'fill_min': 0.0, 'labels': [],
              'bucket': False}

    def missing(self, snap):
        p = self.params
        out = []
        if not snap.connected:
            out.append('飛控沒連線（/mavros/state）')
        if not snap.adapter_alive:
            out.append('adapter 沒在送 MANUAL_CONTROL')
        if not snap.telemetry_ok:
            out.append('收不到深度或航向')
        if self.ctx.control_publishers() > 1:
            out.append(OTHER_CONTROL)
        if p['disarmed'] and snap.armed:
            out.append('飛控是解鎖狀態，先上鎖')
        if self.ctx.kill_switch:
            if snap.killed is None:
                out.append('收不到 /kill_switch（kill_switch 有在跑嗎？）')
            elif snap.killed:
                out.append('kill switch：磁鐵沒放上')
        for cam in p['cameras']:
            if cam in snap.cameras_uncalibrated:
                out.append(f'相機 {cam} 的 camera_info 沒有內參（沒校正）')
            elif cam not in snap.cameras_ready:
                out.append(f'收不到相機 {cam} 的 camera_info')
        if p['detections'] and snap.now - snap.detections_t > 2.0:
            out.append('收不到 /detections（object_detector 在跑嗎？）')
        if p['bucket'] and snap.now - snap.frames.get(f'bottom:{BUCKET_SOURCE}', (0, -math.inf, ()))[1] > 2.0:
            out.append('收不到底部的桶子模型（/detections/bucket；bucket_detector 在跑嗎？第一次跑要幾分鐘轉檔）')
        fills = [fill_label(x) for x in _labels(p['labels']) if fill_label(x)] if p['fill_min'] > 0 else []
        if fills and not snap.sightings(fills, 'bottom', 2.0):
            out.append('收不到底部的藍色比例（/detections/mat；tools/cv/drum_cv.py --headless --mat-only 在跑嗎？'
                       '不用顏色確認就加 -p fill_min=0）')
        if p['dropper'] and snap.dropper_holding is not True:
            out.append('放球機構沒回報吸住（/ball_dropper/holding；ball_dropper 在跑嗎？球裝好了嗎？）'
                       if snap.dropper_holding is None else '放球機構是放開的（球裝好、吸住了嗎？）')
        return out

    def update(self):
        missing = self.missing(self.ctx.snapshot())
        self.feedback_message = '、'.join(missing) if missing else '就緒'
        return BtStatus.RUNNING if missing else BtStatus.SUCCESS

    def terminate(self, new_status):
        # self.status 還是被中斷前的狀態；已經成功的節點在樹結束時也會收到 INVALID
        if new_status == BtStatus.INVALID and self.status == BtStatus.RUNNING and self.ctx:
            self.ctx.log(f'--- {self.name} 沒等到：{self.feedback_message}')


class Confirm(Leaf):
    """列出檢查清單，等人按 Enter。interactive 為 false 時不問：有 start_delay 就倒數那麼多秒，沒有就直接成功。

    倒數給 AUV 獨自跑用（真船的 deploy/mission.sh）：檢查清單在岸上、啟動任務前就確認過了，
    任務在背景跑，倒數期間拔掉網路線、放船下水，倒數完才歸零、解鎖。
    """
    PARAMS = {'checklist': []}
    SAY_EVERY = 10      # 倒數時每幾秒說一次；最後 5 秒每秒說

    def initialise(self):
        self.answer = None
        self.deadline = None
        if not self.ctx.interactive:
            if self.ctx.start_delay > 0:
                self.deadline = self.ctx.snapshot().now + self.ctx.start_delay
                self.said = None
                self.ctx.log(f'{self.ctx.start_delay:.0f} 秒後開始（歸零、解鎖、下潛）')
            return
        lines = ['開始前確認：'] + [f'  - {item}' for item in self.params['checklist']]
        print('\n'.join(lines), flush=True)

        def ask():
            try:
                input('  >>> 都確認了按 Enter（Ctrl-C 取消）')
                self.answer = True
            except EOFError:
                self.answer = False
        threading.Thread(target=ask, daemon=True).start()

    def update(self):
        if self.deadline is not None:
            left = math.ceil(self.deadline - self.ctx.snapshot().now)
            if left > 0:
                self.feedback_message = f'倒數 {left} 秒'
                if left != self.said and (left % self.SAY_EVERY == 0 or left <= 5):
                    self.said = left
                    self.ctx.log(f'倒數 {left} 秒')
                return BtStatus.RUNNING
            self.ctx.log('倒數結束，開始')
            return BtStatus.SUCCESS
        if not self.ctx.interactive or self.answer:
            return BtStatus.SUCCESS
        if self.answer is False:
            return self.fail('沒有終端機可以確認（docker compose run 要加 -it，或用 --no-checklist）')
        self.feedback_message = '等使用者確認'
        return BtStatus.RUNNING


class Zero(Leaf):
    """呼叫 /auv_adapter/zero，成功後同時在這裡記零點。要在浮在水面、靜止時做。"""

    def initialise(self):
        self.future = self.ctx.zero()

    def update(self):
        if not self.future.done():
            self.feedback_message = '等 /auv_adapter/zero'
            return BtStatus.RUNNING
        ok, message = self.future.result()
        if not ok:
            return self.fail(f'歸零失敗：{message}')
        self.ctx.zero_here()
        self.ctx.log(f'--- 歸零：{message}')
        return BtStatus.SUCCESS


class Arm(Leaf):
    """切 DEPTH_HOLD、設好目標深度與航向，再解鎖（adapter 解鎖後才把目標送給飛控）。

    深度、航向不明就不解鎖：等到 mode_timeout 才失敗，因為第一次 tick 的 Snapshot 是歸零（Zero）之前拍的，
    這時一定還沒有深度、航向。

    floating: true：改用 STABILIZE，不定深、船浮在水面，航向鎖在解鎖時的方向（depth、yaw 沒有作用）。要留在水面時用它：
    ArduSub 定深時，目標比 SURFACE_DEPTH（10 cm）淺的話會自己改成 10 cm。"""
    PARAMS = {'depth': 0.0, 'yaw': 0.0, 'floating': False, 'mode_timeout': 5.0, 'arm_timeout': 5.0}

    def initialise(self):
        p = self.params
        self.fc_mode = 'STABILIZE' if p['floating'] else 'ALT_HOLD'
        self.ctx.runner.activate(Command(0.0, 0.0, p['depth'], p['yaw']), 'STABILIZE' if p['floating'] else 'DEPTH_HOLD')
        self.t0 = self.ctx.snapshot().now
        self.armed_sent = None

    def update(self):
        snap, p = self.ctx.snapshot(), self.params
        if self.armed_sent is None:
            if self.ctx.kill_switch and snap.killed is not False:
                return self.fail('kill switch：磁鐵沒放上（或收不到 /kill_switch），不解鎖')
            if self.ctx.control_publishers() > 1:       # WaitReady 之後還有 Confirm，那時可能等很久
                return self.fail(f'{OTHER_CONTROL}，不解鎖')
            if snap.mode == self.fc_mode and snap.state_ok:
                self.ctx.runner.arm()
                self.armed_sent = snap.now
            elif snap.now - self.t0 > p['mode_timeout']:
                return self.fail(f'沒有切進 {self.fc_mode}（目前 {snap.mode}）或收不到深度、航向'
                                 f'（{snap.depth:.2f} m、{snap.heading:+.1f}°），深度計正常嗎？')
            self.feedback_message = f'切 {self.fc_mode}'
            return BtStatus.RUNNING
        if snap.armed:
            self.ctx.log('--- 已解鎖')
            return BtStatus.SUCCESS
        if snap.now - self.armed_sent > p['arm_timeout']:
            return self.fail('解鎖失敗')
        self.feedback_message = '解鎖中'
        return BtStatus.RUNNING


class Finish(Leaf):
    """MANUAL、全 0、DISARM，等飛控上鎖（船浮上來）。樹結束時 node.py 也一定會做一次。"""
    PARAMS = {'timeout_s': 5.0}

    def initialise(self):
        self.ctx.runner.finish()
        self.t0 = self.ctx.snapshot().now

    def update(self):
        snap = self.ctx.snapshot()
        if not snap.armed:
            return BtStatus.SUCCESS
        if snap.now - self.t0 > self.params['timeout_s']:
            return self.fail('飛控沒有上鎖')
        self.feedback_message = '上鎖中'
        return BtStatus.RUNNING


class Seen(Leaf):
    """條件：現在看得到 labels 其中之一（max_age 秒內拍的、分數 ≥ min_score）。"""
    PARAMS = {'labels': [], 'camera': None, 'min_score': 0.5, 'max_age': 0.5}
    REQUIRED = ('labels',)

    def update(self):
        p = self.params
        s = self.ctx.snapshot().best(p['labels'], p['camera'], p['max_age'], p['min_score'])
        self.feedback_message = f'{s.label} {s.score:.2f}' if s else '沒看到'
        return BtStatus.SUCCESS if s else BtStatus.FAILURE


class DropBall(Leaf):
    """放球，之後原地停 wait_s 秒（讓球掉下去）。這段時間 TaskRunner 維持最後的目標深度、航向，推力 0。

    confirm: true：呼叫 /ball_dropper/set_hold false，確認回報放開才算放了。
      服務沒回覆、回覆失敗、/ball_dropper/holding 在 confirm_s 秒內沒變成放開：失敗。
    confirm: false：在 /ball_dropper/command 發 false（放開），停 wait_s 秒的期間每次 tick 都再發一次，
      發完就當成放了，不等任何回報（實機 ball_dropper、模擬 sim_dropper 都聽這個 topic）。
      /ball_dropper/set_hold 也順便呼叫，結果只記在 log：服務不在、沒回覆都不影響任務。
    """
    PARAMS = {'wait_s': 2.0, 'confirm_s': 2.0, 'confirm': True}

    def initialise(self):
        self.call = self.ctx.dropper(False) if self.ctx.dropper else None
        self.t_ok = None
        if not self.params['confirm']:
            self.reported = False
            self.release()
            self.t_ok = self.ctx.snapshot().now
            self.ctx.log('--- 放球：已發 /ball_dropper/command false（不等回報，當成放了）')

    def release(self):
        if self.ctx.dropper_cmd:
            self.ctx.dropper_cmd(False)

    def update(self):
        snap, p = self.ctx.snapshot(), self.params
        if not p['confirm']:
            self.release()
            if self.call is not None and not self.reported and self.call.done():
                self.reported = True
                ok, message = self.call.result()
                self.ctx.log(f'--- /ball_dropper/set_hold：{message}' if ok else
                             f'--- /ball_dropper/set_hold 沒做到（不影響任務）：{message}')
            waited = snap.now - self.t_ok
            if waited < p['wait_s']:
                self.feedback_message = f'已送出放球，停 {p["wait_s"] - waited:.1f} s'
                return BtStatus.RUNNING
            return BtStatus.SUCCESS
        if self.t_ok is None:
            if not self.call.done():
                self.feedback_message = '等 /ball_dropper/set_hold'
                return BtStatus.RUNNING
            ok, message = self.call.result()
            if not ok:
                return self.fail(f'放球失敗：{message}')
            self.t_ok = snap.now
            self.ctx.log(f'--- 放球：{message}')
        waited = snap.now - self.t_ok
        if snap.dropper_holding is not False:
            if waited > p['confirm_s']:
                return self.fail('/ball_dropper/holding 沒有變成放開')
            self.feedback_message = '等放球機構回報放開'
            return BtStatus.RUNNING
        if waited < p['wait_s']:
            self.feedback_message = f'放開了，停 {p["wait_s"] - waited:.1f} s'
            return BtStatus.RUNNING
        return BtStatus.SUCCESS


# ---------- 撞柱（Communication & Localization）----------

FLARES = {'R': 'red_flare', 'Y': 'yellow_flare', 'B': 'blue_flare'}


def parse_order(text):
    """水下通訊收到的順序 → label 列表。接受 R-B-Y、RBY、red blue yellow（大小寫不拘）；
    不是紅黃藍各一次的排列就回傳 None。"""
    words = [w for w in re.split(r'[^A-Za-z]+', text or '') if w]
    if len(words) == 1 and len(words[0]) == 3:
        words = list(words[0])
    letters = [w[0].upper() for w in words]
    if sorted(letters) != sorted(FLARES):
        return None
    return [FLARES[c] for c in letters]


class WaitOrder(Leaf):
    """等水下通訊的 flare 順序（Snapshot.flare_order），最多 wait_s 秒。

    一定成功。收到就照它；沒收到（或格式不對）就用預設的順序 default（例如 R-Y-B）；
    default 是空字串（或看不懂）時，之後的 PickFlare 改成「最近的先撞」。
    用的順序記在 memory['flare_order']（label 列表）。之後才收到的會蓋過預設的（PickFlare 每次都先看收到的）。
    """
    PARAMS = {'wait_s': 3.0, 'default': ''}

    def initialise(self):
        self.t0 = self.ctx.snapshot().now

    def update(self):
        snap = self.ctx.snapshot()
        order = parse_order(snap.flare_order)
        if order:
            self.ctx.memory['flare_order'] = order
            self.ctx.log(f'--- flare 順序 {snap.flare_order}')
            return BtStatus.SUCCESS
        if snap.now - self.t0 >= self.params['wait_s']:
            why = f'收到的「{snap.flare_order}」看不懂' if snap.flare_order else '沒收到'
            default = parse_order(self.params['default'])
            if default:
                self.ctx.memory['flare_order'] = default
                self.ctx.log(f'--- flare 順序{why}，用預設的 {self.params["default"]}')
            else:
                self.ctx.log(f'--- flare 順序{why}，沒有預設的，改成最近的先撞')
            self.feedback_message = f'順序{why}'
            return BtStatus.SUCCESS
        self.feedback_message = '等 flare 順序'
        return BtStatus.RUNNING


class PickFlare(Leaf):
    """決定這一支要撞哪個顏色，寫進 memory['flare_target']（label 列表，給 ScanFor 等節點用 @flare_target）。

    slot：第幾支（1～3，0 = 補撞），只用來顯示；怎麼選看撞過哪些：
    - 有順序、撞過的剛好是順序的開頭（例如 R-B-Y 撞過 [紅]）、而且順序的下一支沒有放棄過：
      就是順序的下一支（藍），60 分的 bonus 還拿得到。
    - 否則（順序已經亂了、下一支剛放棄過、或沒有順序）：還沒撞過的全部顏色，由 ScanFor 掃一圈挑最近的。
    「放棄過」：上一次選的那一支（memory['flare_target'] 只有一個）結果沒撞到（例如找不到、對準時跟丟），
    記在 memory['flares_skipped']，不馬上再找它（最近的先撞時它還是候選）。
    2026-12-03 模擬：第 1 支紅色對準時跟丟、跳過；第 2 支最近的剛好是紅色、撞掉了；舊的規則看「第幾支」，
    第 3 支要求撞過兩支，就以為順序亂了，差點丟掉 bonus。
    全部撞過了：失敗。
    """
    PARAMS = {'slot': 0}

    def update(self):
        snap = self.ctx.snapshot()
        hit = self.ctx.memory.setdefault('flares_hit', [])
        skipped = self.ctx.memory.setdefault('flares_skipped', [])
        prev = self.ctx.memory.get('flare_target') or []
        if len(prev) == 1 and prev[0] not in hit and prev[0] not in skipped:
            skipped.append(prev[0])
        order = parse_order(snap.flare_order) or self.ctx.memory.get('flare_order')
        if order:
            self.ctx.memory['flare_order'] = order
        n = len(hit)
        if order and n < len(order) and hit == order[:n] and order[n] not in skipped:
            target = [order[n]]
        else:
            target = [lbl for lbl in (order or FLARES.values()) if lbl not in hit]
            if not target:
                return self.fail('三支都撞過了')
        self.ctx.memory['flare_target'] = target
        how = '照順序' if len(target) == 1 else '最近的'
        self.feedback_message = f'{how}：{"/".join(target)}'
        self.ctx.log(f'--- {self.name}：{self.feedback_message}')
        return BtStatus.SUCCESS


class MarkHit(Leaf):
    """把 memory['flare_target']（ScanFor 挑定之後只剩一個）記成撞過了。不驗證球有沒有掉。"""

    def update(self):
        target = self.ctx.memory.get('flare_target') or []
        if len(target) != 1:
            return self.fail(f'flare_target 應該只有一個，現在是 {target}')
        hit = self.ctx.memory.setdefault('flares_hit', [])
        if target[0] not in hit:
            hit.append(target[0])
        self.feedback_message = f'撞過：{"、".join(hit)}'
        self.ctx.log(f'--- {self.feedback_message}')
        return BtStatus.SUCCESS


class Timeout(py_trees.decorators.Decorator):
    """跟 py_trees.decorators.Timeout 一樣，但時間取自 Snapshot.now（離線測試可以快轉）。"""

    def __init__(self, name, child, duration, ctx):
        super().__init__(name=name, child=child)
        self.duration, self.ctx = duration, ctx

    def now(self):
        return self.ctx.snapshot().now if self.ctx else time.monotonic()

    def initialise(self):
        self.finish_time = self.now() + self.duration

    def update(self):
        left = self.finish_time - self.now()
        if self.decorated.status == BtStatus.RUNNING and left < 0:
            self.decorated.stop(BtStatus.INVALID)
            self.feedback_message = f'逾時（{self.duration:g} s）'
            if self.ctx:
                self.ctx.log(f'--- {self.decorated.name} 逾時（{self.duration:g} s）')
            return BtStatus.FAILURE
        self.feedback_message = f'剩 {max(left, 0):.0f} s'
        return self.decorated.status


class AvoidObstacle(py_trees.decorators.Decorator):
    """包住過門的動作：船在往前時，前視看到橘色 flare 擋在路上（in_the_way），就停掉裡面的動作，
    跑 tasks/avoid.py 的 Dodge（往旁邊讓開、直走過去，航向不動；只看畫面比例，不估距離），
    繞完從頭重跑裡面的動作。不會擋路的（例如在門中線旁邊夠遠）不閃。

    只在裡面的動作 RUNNING、已經在送 DEPTH_HOLD、而且船正在往前（surge > 0）時檢查：平移對準（CenterGate）時
    船不往前，先平移到門前、開始往前時才看要不要繞（平移到一半就繞，會繞過根本不擋路的障礙物，還可能把門繞出畫面）。
    繞了 max_dodges 次還擋路，或 Dodge 失敗（收不到飛控的資料）：這個節點失敗。繞完、或繞超過 dodge_timeout 秒，
    一律從頭重跑裡面的動作，回到門中線靠視覺（CenterGate）；
    memory['gate_bearing'] 換成 Dodge 給的「繞完之後門在哪邊」，CenterGate 看不到門時往那邊找。
    memory['dodge_side']：最近一次往哪邊繞（+1 右、−1 左，還沒繞過是 0），繞完重新找柱子時從反方向找（ScanFor 的 away_from）。

    裡面的動作可以說現在不用閃（Task.ignores）：撞柱的 ChaseFlare 還在轉頭、障礙物在目標後面、已經到目標前面時不閃。
    """
    PARAMS = {'labels': ['orange_flare'], 'gate_labels': ['gate', 'qualification_gate'], 'camera': 'front',
              'min_score': 0.5, 'max_age': 0.5, 'see_width': 0.018, 'min_hits': 3, 'lane_min': 8.0, 'near_width': 0.045,
              'sway_s': 7.0, 'pass_s': 15.0, 'prefer': 'right', 'surge': 0.3, 'sway': 0.3, 'gate_ratio': 10.0,
              'max_dodges': 2, 'dodge_timeout': 90.0}

    def __init__(self, name, child, ctx, **params):
        super().__init__(name=name, child=child)
        self.ctx = ctx
        self.p = {**self.PARAMS, **params}
        self.handle = None
        self.task = None
        self.count = 0
        self.track = FlareTrack()

    def initialise(self):
        self.handle = None
        self.count = 0
        self.track = FlareTrack()
        self.ctx.memory['dodge_side'] = 0.0

    def blocking(self):
        """擋路的橘色 flare → (Sighting, lane, 框寬, 門中線的 lane 或 NaN)；沒有就 None。
        船沒在往前時也先累積觀測，但只在往前時才判斷。"""
        runner, p, snap = self.ctx.runner, self.p, self.ctx.snapshot()
        task = runner.running()
        if task is not None and task.ignores(
                snap, snap.sightings(_labels(p['labels']), p['camera'], p['max_age'], p['min_score'])):
            self.track = FlareTrack()
            return None
        s = self.track.update(snap, p['labels'], p['camera'], p['min_score'], p['max_age'], p['see_width'])
        if runner.mode.value != 'ACTIVE' or runner.target.surge <= 0:
            return None
        if s is None or self.track.n < p['min_hits']:
            return None
        g = gate_lane(snap, p['gate_labels'], p['camera'], p['min_score'], p['max_age'], p['gate_ratio'])
        if not in_the_way(self.track.lane, 0.0 if g is None else g, p['lane_min']):
            return None
        return s, self.track.lane, self.track.width, (math.nan if g is None else g)

    def start_dodge(self, hit):
        s, lane, width, gate = hit
        p = self.p
        self.decorated.stop(BtStatus.INVALID)       # 取消裡面正在跑的執行器
        numbers = ('lane_min', 'near_width', 'surge', 'sway', 'sway_s', 'pass_s', 'gate_ratio',
                   'min_score', 'max_age', 'see_width')
        task = Dodge(lane=lane, width=width, offset=s.offset_x, gate=gate,
                     prefer=1.0 if p['prefer'] == 'right' else -1.0, labels=list(_labels(p['labels'])),
                     gate_labels=list(_labels(p['gate_labels'])), camera=p['camera'],
                     timeout=float(p['dodge_timeout']), **{k: float(p[k]) for k in numbers})
        self.handle = self.ctx.runner.start(task, self.ctx.snapshot())
        self.task = task
        self.track = FlareTrack()
        self.count += 1
        self.ctx.log(f'--- {self.name}：{s.label} 擋路（偏 {lane:+.1f} 個寬、框寬 {width:.3f}），'
                     f'往{"右" if task.side > 0 else "左"}繞（第 {self.count} 次）')

    def tick(self):
        if self.status != BtStatus.RUNNING:
            self.initialise()
        new = None
        if self.handle is None and self.decorated.status == BtStatus.RUNNING:
            hit = self.blocking()
            if hit is not None:
                if self.count >= self.p['max_dodges']:
                    self.decorated.stop(BtStatus.INVALID)
                    new = self.fail(f'繞了 {self.count} 次，{hit[0].label} 還擋在前面（框寬 {hit[2]:.3f}）')
                else:
                    self.start_dodge(hit)
        if new is None and self.handle is None:
            yield from self.decorated.tick()
            new = self.decorated.status
            self.feedback_message = self.decorated.feedback_message
        elif new is None:
            new = self.poll()
        if new != BtStatus.RUNNING:
            self.stop(new)
        self.status = new
        yield self

    def poll(self):
        status, text = self.ctx.runner.status(self.handle)
        self.feedback_message = f'閃避：{text}'
        if status == TaskStatus.RUNNING:
            return BtStatus.RUNNING
        self.handle = None
        if status == TaskStatus.SUCCEEDED:
            if self.task is not None:
                self.ctx.memory.update(self.task.outputs)     # gate_bearing：繞完的位置看門在哪邊
            return BtStatus.RUNNING     # 下一次 tick 從頭重跑裡面的動作
        return self.fail(f'閃避沒成功：{text or status.value}')

    def fail(self, message):
        self.feedback_message = message
        self.ctx.log(f'--- {self.name} 失敗：{message}')
        return BtStatus.FAILURE

    def update(self):
        return self.status

    def terminate(self, new_status):
        if new_status == BtStatus.INVALID and self.handle is not None:
            self.ctx.runner.cancel(self.handle)
        self.handle = None


BEHAVIOURS = {cls.__name__: cls for cls in (WaitReady, Confirm, Zero, Arm, Finish, Seen, DropBall,
                                            WaitOrder, PickFlare, MarkHit)}
