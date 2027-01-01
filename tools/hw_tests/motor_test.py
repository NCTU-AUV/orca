#!/usr/bin/env python3
"""逐顆測推進器（岸上，螺旋槳附近不要有手和線）：經飛控 USB 的 if02 送 MAV_CMD_DO_MOTOR_TEST。
平常用 tools/hw_tests/motor_test.sh 包著跑（自動找 if02、挑有 pymavlink 的 Python），參數照傳：

    motor_test.sh                              # 唯讀：列出 馬達→輸出 對應、解鎖狀態、電壓，不解鎖
    motor_test.sh --motors 1                   # 解鎖，M1 以 1550 µs 轉 2 秒，回 1500，上鎖
    motor_test.sh --motors 1-8                 # M1→M8 依序，每顆 2 秒、中間停 1.5 秒
    motor_test.sh --motors 1,3,5 --pwm 1450 --secs 3

ArduSub 的馬達測試規則（ArduSub/motors.cpp），這支照著做：
- 要先解鎖。所以一開始飛控已經解鎖就不跑（有別人在控制），跑完一定上鎖。
- 指令至少每 0.5 秒要送一次，斷了飛控就停轉、自己上鎖，而且之後 10 秒內不准再開始測試。
  所以這裡以 10 Hz 連續送，兩顆之間的停頓也一直送 1500，整串測完才停。
  Ctrl+C、ssh 斷線時先送 1500 再上鎖，收尾時再按不理；這支直接掛掉的話，飛控 0.5 秒後自己停。
- param1 是馬達編號（0 起算，0 = Motor1 = SERVOn_FUNCTION 33 的那個輸出）；送的是原始 PWM，
  不管 MOT_n_DIRECTION。轉的時候讀 SERVO_OUTPUT_RAW，核對實際動的是不是預期的輸出，對不上就停。

- --pwm 限 1400～1600（1500 停止）。
- if02 同一時間只能一個程式開：別跟 fc_logs（拉 .BIN）同時跑。
- 跑之前先停掉會解鎖或送控制的東西（任務、鍵盤操控，QGC 別按解鎖）。
"""
import argparse
import os
import signal
import sys
import time

from pymavlink import mavutil

mav = mavutil.mavlink
BAUD = 115200            # USB CDC 不看鮑率
FC_SYS, FC_COMP = 1, 1
SRC_SYS, SRC_COMP = 255, 192   # mavros 用 240、fc_logs.py 用 191
RATE_HZ = 10             # 飛控要求至少 2 Hz
PWM_MIN, PWM_MAX, PWM_STOP = 1400, 1600, 1500
N_OUTPUTS = 16


class Abort(Exception):
    pass


def parse_motors(spec):
    out = []
    for part in spec.split(','):
        a, _, b = part.partition('-')
        lo, hi = int(a), int(b or a)
        if not 1 <= lo <= hi <= 8:
            raise argparse.ArgumentTypeError(f'馬達編號要在 1～8：{part}')
        out += range(lo, hi + 1)
    return out


class FC:
    def __init__(self, device):
        self.m = mavutil.mavlink_connection(device, baud=BAUD, source_system=SRC_SYS,
                                            source_component=SRC_COMP)
        self.armed = None
        self.armed_t = 0.0       # 收到上面那個狀態的時間
        self.servo = None        # 最新的 SERVO_OUTPUT_RAW，[輸出1, 輸出2, …]
        self.volt = None
        self.texts = []
        end = time.time() + 10
        while self.armed is None:
            if time.time() > end:
                sys.exit(f'10 秒內沒收到飛控的心跳（{device}）：飛控有接上嗎？if02 是不是被別的程式（fc_logs）佔著？')
            self.poll(1)
        self.m.target_system, self.m.target_component = FC_SYS, FC_COMP

    def handle(self, msg):
        if msg.get_srcSystem() != FC_SYS or msg.get_srcComponent() != FC_COMP:
            return
        t = msg.get_type()
        if t == 'HEARTBEAT':
            self.armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            self.armed_t = time.time()
            self.mode = mavutil.mode_string_v10(msg)
        elif t == 'SERVO_OUTPUT_RAW' and msg.port == 0:
            self.servo = [getattr(msg, f'servo{i}_raw', 0) for i in range(1, N_OUTPUTS + 1)]
        elif t == 'SYS_STATUS':
            self.volt = msg.voltage_battery / 1000 if msg.voltage_battery != 65535 else None
        elif t == 'STATUSTEXT':
            print(f'  飛控：{msg.text}', file=sys.stderr)
            self.texts.append(msg.text)

    def poll(self, timeout=0.0):
        """處理收到的訊息，最多等 timeout 秒；回傳收到的 COMMAND_ACK 清單。"""
        acks = []
        end = time.time() + timeout
        while True:
            msg = self.m.recv_match(blocking=timeout > 0, timeout=max(0.0, end - time.time()))
            if msg is None:
                if time.time() >= end:
                    return acks
                continue
            self.handle(msg)
            if msg.get_type() == 'COMMAND_ACK':
                acks.append(msg)

    def command_long(self, cmd, *params):
        p = list(params) + [0] * (7 - len(params))
        self.m.mav.command_long_send(FC_SYS, FC_COMP, cmd, 0, *p)

    def wait_ack(self, cmd, timeout=3):
        end = time.time() + timeout
        while time.time() < end:
            for a in self.poll(0.2):
                if a.command == cmd:
                    return a.result
        return None

    def set_interval(self, msg_id, hz):
        # hz=0：回到預設頻率
        self.command_long(mav.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz if hz else 0)

    def param(self, name):
        for _ in range(3):
            self.m.mav.param_request_read_send(FC_SYS, FC_COMP, name.encode(), -1)
            end = time.time() + 1
            while time.time() < end:
                msg = self.m.recv_match(type=['PARAM_VALUE', 'STATUSTEXT', 'HEARTBEAT'],
                                        blocking=True, timeout=0.3)
                if msg is None:
                    continue
                self.handle(msg)
                if msg.get_type() == 'PARAM_VALUE' and msg.param_id == name:
                    return msg.param_value
        return None

    def arm(self, on):
        # 只信送出去之後才收到的心跳（1 Hz）：手上那筆可能是之前的
        sent = time.time()
        self.command_long(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1 if on else 0)
        while time.time() < sent + 3:
            self.poll(0.2)
            if self.armed == on and self.armed_t > sent:
                return True
        return False

    def motor_test(self, motor, pwm):
        """motor 1 起算；ArduSub 的 param1 是 0 起算。test_type 在 y（param6）。"""
        self.m.mav.command_int_send(FC_SYS, FC_COMP, 0, mav.MAV_CMD_DO_MOTOR_TEST, 0, 0,
                                    motor - 1, mav.MOTOR_TEST_THROTTLE_PWM, pwm, 0,
                                    0, mav.MOTOR_TEST_ORDER_BOARD, 0)


def motor_outputs(fc):
    """馬達 n → 輸出編號（SERVOk_FUNCTION = 32+n）。"""
    out = {}
    for k in range(1, N_OUTPUTS + 1):
        f = fc.param(f'SERVO{k}_FUNCTION')
        if f is None:
            sys.exit(f'讀不到 SERVO{k}_FUNCTION')
        if 33 <= f <= 40:
            out[int(f) - 32] = k
    return out


def check(fc, outputs):
    fc.poll(1.2)   # 等 SYS_STATUS
    print(f'解鎖：{"是" if fc.armed else "否"}　模式：{fc.mode}　'
          f'電池：{f"{fc.volt:.2f} V" if fc.volt else "讀不到"}')
    for n in range(1, 9):
        k = outputs.get(n)
        now = f'，目前 {fc.servo[k - 1]} µs' if k and fc.servo else ''
        print(f'  M{n} → {f"SERVO{k}{now}" if k else "沒有設定（不會轉）"}')
    if fc.servo is None:
        print('（沒收到 SERVO_OUTPUT_RAW，轉的時候無法核對實際輸出）')


def run(fc, outputs, motors, pwm, secs, gap):
    missing = [n for n in motors if n not in outputs]
    if missing:
        raise Abort(f'這些馬達沒有對應的輸出：{missing}')
    if fc.armed:
        raise Abort('飛控已經解鎖（有別人在控制？），不跑。先上鎖再來')
    print('解鎖…')
    fc.texts.clear()
    if not fc.arm(True):
        raise Abort('解鎖失敗（看上面飛控的訊息）')
    period = 1 / RATE_HZ

    def stream(motor, value, duration, expect_out=None):
        seen = set()
        end = time.time() + duration
        while time.time() < end:
            fc.motor_test(motor, value)
            for a in fc.poll(period):
                if a.command == mav.MAV_CMD_DO_MOTOR_TEST and a.result != mav.MAV_RESULT_ACCEPTED:
                    raise Abort(f'飛控拒絕馬達測試（result={a.result}，看上面飛控的訊息；'
                                '剛停過的話要等 10 秒）')
            if not fc.armed:
                raise Abort('飛控自己上鎖了（看上面飛控的訊息）')
            if expect_out and fc.servo:
                moving = {k + 1 for k, v in enumerate(fc.servo) if abs(v - value) <= 3}
                seen |= moving
        return seen

    for i, n in enumerate(motors):
        k = outputs[n]
        print(f'M{n}（SERVO{k}）{pwm} µs {secs:g} 秒…', flush=True)
        seen = stream(n, pwm, secs, expect_out=k)
        if fc.servo is not None:
            if k not in seen:
                raise Abort(f'SERVO{k} 沒出現 {pwm} µs（實際：{sorted(seen) or "沒有"}），'
                            '馬達編號跟輸出對不上，停止')
            extra = seen - {k}
            if extra:
                print(f'  注意：SERVO{sorted(extra)} 也是 {pwm} µs')
        stream(n, PWM_STOP, gap if i < len(motors) - 1 else 0.5)


def main():
    # 不接受縮寫：motor_test.sh 看到 --motors 這個字才檢查有沒有任務在跑、暫停 kill_switch，寫成 --motor 會全部跳過
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0], allow_abbrev=False)
    ap.add_argument('--device', required=True, help='pymavlink 連線字串，例如飛控 USB 的 …-if02')
    ap.add_argument('--check', action='store_true', help='只列出狀態，不解鎖（不給 --motors 時的預設）')
    ap.add_argument('--motors', type=parse_motors, help='例如 1、1-8、1,3,5')
    ap.add_argument('--pwm', type=int, default=1550, help='預設 1550（1400～1600）')
    ap.add_argument('--secs', type=float, default=2, help='每顆轉幾秒，預設 2')
    ap.add_argument('--gap', type=float, default=1.5, help='兩顆之間停幾秒，預設 1.5')
    a = ap.parse_args()
    if not PWM_MIN <= a.pwm <= PWM_MAX:
        ap.error(f'--pwm 要在 {PWM_MIN}～{PWM_MAX}')
    if not 0 < a.secs <= 10:
        ap.error('--secs 要在 0～10')

    # ssh 斷線（SIGHUP）、kill（SIGTERM）也走 Ctrl+C 的收尾
    signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)

    def on_signal(signum, frame):
        for s in signals:                       # 收尾時再來的不理，不然還沒上鎖就結束了
            signal.signal(s, signal.SIG_IGN)
        if signum == signal.SIGHUP:             # 終端機不在了，再印東西會出錯、中斷收尾
            null = os.open(os.devnull, os.O_WRONLY)
            os.dup2(null, 1)
            os.dup2(null, 2)
        raise KeyboardInterrupt
    for s in signals:
        signal.signal(s, on_signal)

    fc = FC(a.device)
    fc.set_interval(mav.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 10)
    fc.set_interval(mav.MAVLINK_MSG_ID_SYS_STATUS, 2)
    print(f'飛控埠：{a.device}')
    outputs = motor_outputs(fc)
    check(fc, outputs)
    if a.check or not a.motors:
        return 0

    status = 0
    started = False
    try:
        started = not fc.armed
        run(fc, outputs, a.motors, a.pwm, a.secs, a.gap)
        print('完成')
    except Abort as e:
        print(f'停止：{e}', file=sys.stderr)
        status = 1
    except KeyboardInterrupt:
        print('\n中斷', file=sys.stderr)
        status = 130
    finally:
        if started:             # 不看 fc.armed：剛送出解鎖就中斷的話，手上的狀態還是上鎖的
            for s in signals:
                signal.signal(s, signal.SIG_IGN)
            for _ in range(3):
                for n in a.motors:
                    fc.motor_test(n, PWM_STOP)
                fc.poll(0.05)
            if fc.arm(False) or fc.arm(False):
                print('已上鎖')
            else:
                print('！！沒有確認到上鎖：立刻用 QGC 上鎖或拔電！！', file=sys.stderr)
                status = 1
        fc.set_interval(mav.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 0)
        fc.set_interval(mav.MAVLINK_MSG_ID_SYS_STATUS, 0)
    return status


if __name__ == '__main__':
    sys.exit(main())
