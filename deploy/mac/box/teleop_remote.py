#!/usr/bin/env python3
"""Mac 的鍵盤操控：程式就是 tools/teleop/keyboard.py，只把 pygame 的畫面和按鍵換成 macOS 上的視窗。

操控、收尾、上鎖都是原本的程式；keyboard.py 改了，這裡直接跟著變。用到這裡沒接的 pygame 畫圖函式時會直接出錯
（照樣走收尾、上鎖），把那個函式補進 install()。視窗是 host/teleop_window.m，
deploy/teleop.sh 會一起開（模擬在 ../env.sh，真船在 ../../lib/remote.sh）。

協定（TCP，位址在 ORCA_WINDOW，一行一個 JSON）：
  視窗 → 這裡  {"t": 視窗的時鐘 [s], "focus": 有沒有焦點, "keys": [按著的鍵], "shown": 收到幾張畫面}
               每 50 ms 一次，有變化時馬上送。鍵是 macOS 的按鍵碼（按鍵的位置），所以不受輸入法影響。
               剛按下一個鍵時多了 "down": 那個鍵, "ctrl": 有沒有按 Ctrl, "late": 按下之後過了幾秒視窗才收到
  這裡 → 視窗  {"size": [寬, 高], "caption": 標題, "ops": [畫圖指令]}

安全（失去焦點、放開才出力等等是 keyboard.py 做的，這裡只處理連線）：
- 按鍵狀態舊了 STALE 秒（視窗卡住、網路斷了或塞住）：當成失去焦點，所有軸歸零。
- 舊了 LOST 秒，或連線斷了（視窗關掉、當掉）：當成關視窗，keyboard.py 會上鎖。
- 遲到超過 STALE 秒的按鍵不算數，不然斷線時按的 Enter 會在接回來之後才解鎖。上鎖（空白鍵）和 Ctrl+Q 例外。
- 一開始連線就超過 STALE 秒的話不開始：兩邊的時鐘沒對過，一直都在的延遲之後看不出來。
- 送畫面不等：上一張還沒送完就跳過這張，因為 /auv_control 也在同一個迴圈發。
- 視窗還有 BEHIND 張沒收到也跳過：經 ssh 通道時 sshd 會先收下來排隊，這裡看不出塞住，畫面會慢好幾秒
  （船已經解鎖、在動，畫面還是 DISARMED）。
"""
import json
import os
import socket
import sys
import time

os.environ['SDL_VIDEODRIVER'] = 'dummy'     # 真的 pygame 只用來算字寬、查鍵名、計時
os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT', '1')
import pygame  # noqa: E402

STALE, LOST = 0.5, 5.0      # 同 auv_adapter 的看門狗：0.5 秒停止出力、5 秒上鎖
BEHIND = 3                  # 20 Hz 時，來回 100 ms 以內的網路不會因此少畫
DRIFT = 0.001               # 兩邊時鐘的快慢差，每秒最多算 1 ms

# macOS 的按鍵碼（HIToolbox/Events.h 的 kVK_*）→ pygame
KEYS = {code: getattr(pygame, 'K_' + name) for code, name in {
    0: 'a', 11: 'b', 8: 'c', 2: 'd', 14: 'e', 3: 'f', 5: 'g', 4: 'h', 34: 'i', 38: 'j', 40: 'k', 37: 'l', 46: 'm',
    45: 'n', 31: 'o', 35: 'p', 12: 'q', 15: 'r', 1: 's', 17: 't', 32: 'u', 9: 'v', 13: 'w', 7: 'x', 16: 'y', 6: 'z',
    29: '0', 18: '1', 19: '2', 20: '3', 21: '4', 23: '5', 22: '6', 26: '7', 28: '8', 25: '9',
    27: 'MINUS', 24: 'EQUALS', 36: 'RETURN', 49: 'SPACE', 48: 'TAB', 53: 'ESCAPE', 51: 'BACKSPACE',
    76: 'KP_ENTER', 78: 'KP_MINUS', 69: 'KP_PLUS',
    123: 'LEFT', 124: 'RIGHT', 125: 'DOWN', 126: 'UP',
}.items()}


class Window:
    """跟 macOS 視窗的連線。都在主迴圈裡做，不會等。"""

    def __init__(self, addr):
        start = time.monotonic()
        self.sock = socket.create_connection(addr, 5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32768)     # 網路慢的時候不要排一堆舊畫面
        self.rx, self.tx = b'', b''
        self.sent = 0               # 送了幾張畫面
        self.closed = False
        self.skew = self.skew_t = None
        # 視窗一接上就會送第一筆
        while b'\n' not in self.rx:
            data = self.sock.recv(4096)
            if not data:
                raise ConnectionError('視窗關掉了')
            self.rx += data
        if time.monotonic() - start > STALE:
            raise ConnectionError(f'連線太慢，超過 {STALE} 秒')
        self.sock.setblocking(False)
        self.receive()

    def age(self):
        """手上的按鍵狀態是幾秒前的，含路上的延遲。"""
        return time.monotonic() - self.state['t'] - self.skew

    def receive(self):
        """讀進收到的全部訊息，回傳 [(按鍵碼, 有沒有按 Ctrl)]，遲到的不算。"""
        try:
            while True:
                data = self.sock.recv(65536)
                if not data:
                    self.closed = True
                    break
                self.rx += data
        except BlockingIOError:
            pass
        except OSError:
            self.closed = True
        *lines, self.rx = self.rx.split(b'\n')
        if not lines:
            return []
        messages = [json.loads(line) for line in lines]
        self.state = messages[-1]
        # 兩邊時鐘的差 = 延遲最小的那次量到的差
        now = time.monotonic()
        offset = now - self.state['t']
        self.skew = offset if self.skew is None else min(offset, self.skew + DRIFT * (now - self.skew_t))
        self.skew_t = now
        downs = []
        for m in messages:
            key = KEYS.get(m.get('down'))
            if key is not None:
                stops = key == pygame.K_SPACE or key == pygame.K_q and m['ctrl']
                if stops or now - m['t'] - self.skew + m['late'] <= STALE:
                    downs.append((key, m['ctrl']))
        return downs

    def flush(self):
        """能送多少送多少，回傳送完了沒。"""
        try:
            while self.tx:
                self.tx = self.tx[self.sock.send(self.tx):]
        except BlockingIOError:
            pass
        except OSError:
            self.closed = True
        return not self.tx

    def send(self, data):
        if self.flush() and self.sent - self.state.get('shown', self.sent) < BEHIND:
            self.tx = data + b'\n'
            self.sent += 1
            self.flush()

    # ---------- 代替 pygame.event、pygame.key ----------

    def events(self):
        events = [pygame.event.Event(pygame.KEYDOWN, key=key, mod=pygame.KMOD_CTRL if ctrl else 0)
                  for key, ctrl in self.receive()]
        if self.closed:
            events.append(pygame.event.Event(pygame.QUIT))
        elif self.age() > LOST:
            print(f'{LOST:.0f} 秒沒收到視窗的按鍵狀態，結束', flush=True)
            events.append(pygame.event.Event(pygame.QUIT))
        return events

    def focused(self):
        return self.state['focus'] and self.age() <= STALE

    def pressed(self):
        return Pressed(KEYS.get(k) for k in self.state['keys']) if self.focused() else Pressed()


class Pressed(frozenset):
    """pygame.key.get_pressed() 的結果：keys[K_w] 是有沒有按著。"""

    def __getitem__(self, key):
        return key in self


class Canvas:
    """代替視窗的 Surface：不畫，只記下要畫什麼。"""

    def __init__(self, size):
        self.size = size
        self.ops = []

    def fill(self, color):
        self.ops = [['rect', color, 0, 0, *self.size, 0]]     # 整面塗滿，之前畫的都看不到了

    def blit(self, text, dest):
        self.ops.append(['text', text.color, dest[0], dest[1], *text.size, text.string])


class Text:
    """代替 Font.render() 的圖：留著文字，讓視窗自己畫。大小照 pygame 的算，排版才會跟 Linux 一樣。"""

    def __init__(self, string, color, size):
        self.string, self.color, self.size = string, color, size

    def get_width(self):
        return self.size[0]

    def get_height(self):
        return self.size[1]

    def get_rect(self, **kwargs):
        rect = pygame.Rect((0, 0), self.size)
        for name, value in kwargs.items():
            setattr(rect, name, value)
        return rect


class Font:
    real = pygame.font.Font

    def __init__(self, path, size):
        self.font = Font.real(path, size)

    def render(self, string, antialias, color):
        return Text(string, color, self.font.size(string))


def install(window):
    """把 keyboard.py 用到的 pygame 換成轉給 window 的。"""
    frame = {'caption': ''}

    def set_mode(size):
        frame['canvas'] = Canvas(size)
        return frame['canvas']

    def flip():
        canvas = frame['canvas']
        window.send(json.dumps({'size': canvas.size, 'caption': frame['caption'], 'ops': canvas.ops}).encode())

    def rect(canvas, color, r, width=0):
        canvas.ops.append(['rect', color, *pygame.Rect(r), width])

    def line(canvas, color, start, end, width=1):
        canvas.ops.append(['line', color, *start, *end, width])

    pygame.display.set_mode = set_mode
    pygame.display.set_caption = lambda text: frame.update(caption=text)
    pygame.display.flip = flip
    pygame.display.quit = window.sock.close
    pygame.draw.rect, pygame.draw.line = rect, line
    pygame.font.Font = Font
    pygame.event.get = window.events
    pygame.key.get_pressed, pygame.key.get_focused = window.pressed, window.focused


def main():
    host, port = os.environ['ORCA_WINDOW'].rsplit(':', 1)
    try:
        window = Window((host, int(port)))
    except OSError as e:
        sys.exit(f'連不上 Mac 的遙控視窗（{host}:{port}）：{e}')
    install(window)
    sys.path.insert(0, '/orca/tools/teleop')
    import keyboard
    keyboard.main()


if __name__ == '__main__':
    main()
