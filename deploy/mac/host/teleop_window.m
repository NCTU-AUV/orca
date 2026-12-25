// 遙控視窗：畫出 keyboard.py 的畫面，把按鍵狀態送回去。操控的程式都在 keyboard.py，這裡只有畫面和鍵盤。
//
// 由 ../window.sh 編譯、啟動（../teleop.sh、../jetson_teleop.sh 都用它）。聽 127.0.0.1 的一個空埠，在 stdout 印「埠 PID」，等 ../box/teleop_remote.py 連進來
// （協定見它的檔頭）。只接一條連線；連線斷了就結束，視窗關掉連線也跟著斷，那一頭會走收尾、上鎖。
//
// 放開的鍵不能當成還按著（船會一直出力），macOS 有幾種情況收不到放開的事件：
// - 按著 Cmd 時放開別的鍵 → 按下 Cmd 就全部放開。
// - 切到別的 app、別的視窗 → 失去焦點就全部放開。
// - Mission Control、選單打開時放開 → 每 50 ms 直接問鍵盤那個鍵還在不在。
// 放開之後要重新按下才算；按住不放時系統自動重複的按鍵不算。
#import <AppKit/AppKit.h>
#import <arpa/inet.h>
#import <fcntl.h>
#import <netinet/tcp.h>
#import <sys/socket.h>

static const NSTimeInterval kBeat = 0.05;     // 每隔多久送一次按鍵狀態
static const NSTimeInterval kNoData = 1.0;    // 這麼久沒收到東西就在畫面上警告

static NSTimeInterval now(void) { return NSProcessInfo.processInfo.systemUptime; }

static NSColor *color(NSArray<NSNumber *> *rgb) {
  return [NSColor colorWithSRGBRed:rgb[0].doubleValue / 255 green:rgb[1].doubleValue / 255
                              blue:rgb[2].doubleValue / 255 alpha:1];
}

static NSFont *plainFont(CGFloat size) { return [NSFont monospacedSystemFontOfSize:size weight:NSFontWeightRegular]; }

// 橫幅（失去焦點之類蓋在畫面上的警告）用 OCR-A：OCRA.ttf 由 window.sh 放進 app，沒有就用一般的字
static NSFont *bannerFont(CGFloat size) { return [NSFont fontWithName:@"OCRA" size:size] ?: plainFont(size); }

// 把文字畫進指定的框：字的大小調到寬度剛好，排版就跟 pygame 算的一樣
static void drawText(NSString *text, NSColor *color, NSRect box, NSFont *(*fontOfSize)(CGFloat)) {
  if (!text.length) return;
  CGFloat width = [text sizeWithAttributes:@{NSFontAttributeName : fontOfSize(100)}].width;
  NSFont *font = fontOfSize(100 * box.size.width / width);
  NSDictionary *attributes = @{NSFontAttributeName : font, NSForegroundColorAttributeName : color};
  CGFloat height = [text sizeWithAttributes:attributes].height;
  [text drawAtPoint:NSMakePoint(box.origin.x, NSMidY(box) - height / 2) withAttributes:attributes];
}

@interface TeleopView : NSView <NSApplicationDelegate, NSWindowDelegate>
@end

@implementation TeleopView {
  NSDictionary *_picture;           // 最後收到的畫面
  NSString *_notice;                // 蓋在畫面上的警告
  NSMutableIndexSet *_keys;         // 按著的鍵
  NSMutableIndexSet *_seen;         // 其中，問鍵盤時確定按著的
  int _listener, _peer;             // _peer：0 = 還沒連進來
  dispatch_source_t _reader;
  NSMutableData *_received;
  NSTimeInterval _receivedAt;
  NSInteger _shown;                 // 收到幾張畫面。回報給對方，網路慢的時候它才知道要少送
  id _activity, _monitor;
}

- (BOOL)isFlipped { return YES; }
- (BOOL)isOpaque { return YES; }
- (BOOL)acceptsFirstResponder { return YES; }

// ---------- 畫面 ----------

- (void)drawRect:(NSRect)dirty {
  [[NSColor colorWithSRGBRed:0.11 green:0.11 blue:0.125 alpha:1] setFill];
  NSRectFill(self.bounds);
  NSSize size = self.canvasSize;
  NSAffineTransform *scale = [NSAffineTransform transform];
  [scale scaleBy:MIN(self.bounds.size.width / size.width, self.bounds.size.height / size.height)];
  [scale concat];

  BOOL banner = NO;                                   // 上一個畫的是橫幅的底：跟畫面一樣寬、但不是整面的色塊
  for (NSArray *op in _picture[@"ops"]) {
    NSString *kind = op[0];
    CGFloat a = [op[2] doubleValue], b = [op[3] doubleValue], c = [op[4] doubleValue], d = [op[5] doubleValue];
    if ([kind isEqualToString:@"text"]) {
      drawText(op[6], color(op[1]), NSMakeRect(a, b, c, d), banner ? bannerFont : plainFont);
      banner = NO;
      continue;
    }
    [color(op[1]) set];
    CGFloat width = [op[6] doubleValue];
    banner = [kind isEqualToString:@"rect"] && width == 0 && c >= size.width && d < size.height;
    if ([kind isEqualToString:@"line"]) {             // 兩端的像素都算在內
      NSBezierPath *path = [NSBezierPath bezierPath];
      path.lineWidth = width;
      path.lineCapStyle = NSLineCapStyleSquare;
      [path moveToPoint:NSMakePoint(a + 0.5, b + 0.5)];
      [path lineToPoint:NSMakePoint(c + 0.5, d + 0.5)];
      [path stroke];
    } else if (width > 0) {
      NSFrameRectWithWidth(NSMakeRect(a, b, c, d), width);
    } else {
      NSRectFill(NSMakeRect(a, b, c, d));
    }
  }
  if (_notice) {
    NSRect band = NSMakeRect(0, size.height / 2 - 30, size.width, 60);
    [[NSColor colorWithSRGBRed:0.84 green:0.24 blue:0.24 alpha:1] setFill];
    NSRectFill(band);
    CGFloat width = 12.0 * _notice.length;
    drawText(_notice, NSColor.whiteColor, NSMakeRect((size.width - width) / 2, band.origin.y, width, 60), bannerFont);
  }
}

- (NSSize)canvasSize {
  NSArray<NSNumber *> *size = _picture[@"size"];
  return size ? NSMakeSize(size[0].doubleValue, size[1].doubleValue) : NSMakeSize(640, 430);
}

- (void)show:(NSDictionary *)picture {
  NSSize before = self.canvasSize;
  _picture = picture;
  self.window.title = picture[@"caption"];
  NSSize size = self.canvasSize;
  if (!NSEqualSizes(size, before)) {
    CGFloat width = self.bounds.size.width;
    self.window.contentAspectRatio = size;
    [self.window setContentSize:NSMakeSize(width, width * size.height / size.width)];
  }
  self.needsDisplay = YES;
}

- (void)notice:(NSString *)text {
  if (text == _notice) return;
  _notice = text;
  self.needsDisplay = YES;
}

// ---------- 鍵盤 ----------

- (void)keyDown:(NSEvent *)event {
  if (event.modifierFlags & NSEventModifierFlagCommand) return;
  [_keys addIndex:event.keyCode];
  BOOL ctrl = (event.modifierFlags & NSEventModifierFlagControl) != 0;
  // 拖視窗邊框時，按鍵要等滑鼠放開才會送到這裡
  NSTimeInterval late = event.timestamp > 0 ? now() - event.timestamp : 0;
  [self send:[NSString stringWithFormat:@", \"down\": %d, \"ctrl\": %s, \"late\": %.4f", event.keyCode,
                                        ctrl ? "true" : "false", late]];
}

- (void)keyUp:(NSEvent *)event {
  [_keys removeIndex:event.keyCode];
  [_seen removeIndex:event.keyCode];
  [self send:@""];
}

- (void)flagsChanged:(NSEvent *)event {
  if (event.modifierFlags & NSEventModifierFlagCommand) [self releaseAll];
}

- (void)releaseAll {
  [_keys removeAllIndexes];
  [_seen removeAllIndexes];
  [self send:@""];
}

// 曾經確定按著、現在鍵盤說沒有的，就是放開的事件漏掉了。沒確定過的不管：程式送出的按鍵、
// 或系統不給查的時候，鍵盤狀態一直是「沒按」，不能因此讓按鍵失效
- (void)checkKeyboard {
  [_keys.copy enumerateIndexesUsingBlock:^(NSUInteger key, BOOL *stop) {
    if (CGEventSourceKeyState(kCGEventSourceStateCombinedSessionState, (CGKeyCode)key)) {
      [self->_seen addIndex:key];
    } else if ([self->_seen containsIndex:key]) {
      [self->_seen removeIndex:key];
      [self->_keys removeIndex:key];
    }
  }];
}

- (BOOL)focused { return NSApp.active && self.window.keyWindow; }
- (void)focusChanged {
  if (self.focused) [self send:@""];
  else [self releaseAll];
}
- (void)windowDidBecomeKey:(NSNotification *)n { [self focusChanged]; }
- (void)windowDidResignKey:(NSNotification *)n { [self focusChanged]; }
- (void)applicationDidBecomeActive:(NSNotification *)n { [self focusChanged]; }
- (void)applicationDidResignActive:(NSNotification *)n { [self focusChanged]; }

// ---------- 連線 ----------

- (int)listen {
  _listener = socket(AF_INET, SOCK_STREAM, 0);
  struct sockaddr_in addr = {.sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK)};
  socklen_t length = sizeof addr;
  if (bind(_listener, (struct sockaddr *)&addr, length) || listen(_listener, 1)
      || getsockname(_listener, (struct sockaddr *)&addr, &length)) {
    perror("listen");
    exit(1);
  }
  _reader = [self onReadable:_listener call:^{ [self accept]; }];
  return ntohs(addr.sin_port);
}

- (dispatch_source_t)onReadable:(int)fd call:(dispatch_block_t)block {
  fcntl(fd, F_SETFL, O_NONBLOCK);
  dispatch_source_t source = dispatch_source_create(DISPATCH_SOURCE_TYPE_READ, fd, 0, dispatch_get_main_queue());
  dispatch_source_set_event_handler(source, block);
  dispatch_source_set_cancel_handler(source, ^{ close(fd); });
  dispatch_resume(source);
  return source;
}

- (void)accept {
  int fd = accept(_listener, NULL, NULL);
  if (fd < 0) return;
  dispatch_source_cancel(_reader);      // 只接一條，順便關掉 _listener
  int on = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);
  setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof on);
  _peer = fd;
  _received = [NSMutableData data];
  _receivedAt = now();
  _reader = [self onReadable:fd call:^{ [self receive]; }];
  [self send:@""];
}

- (void)receive {
  char buffer[65536];
  ssize_t n = read(_peer, buffer, sizeof buffer);
  if (n < 0 && (errno == EAGAIN || errno == EINTR)) return;
  if (n <= 0) exit(0);                                  // keyboard.py 結束了
  [_received appendBytes:buffer length:n];
  _receivedAt = now();
  NSData *newline = [NSData dataWithBytes:"\n" length:1];
  NSDictionary *latest = nil;
  NSRange end;
  while ((end = [_received rangeOfData:newline options:0 range:NSMakeRange(0, _received.length)]).length) {
    NSData *line = [_received subdataWithRange:NSMakeRange(0, end.location)];
    [_received replaceBytesInRange:NSMakeRange(0, NSMaxRange(end)) withBytes:NULL length:0];
    _shown++;
    latest = [NSJSONSerialization JSONObjectWithData:line options:0 error:NULL] ?: latest;
  }
  if (latest) [self show:latest];
}

- (void)send:(NSString *)extra {
  if (!_peer) return;
  NSMutableArray *keys = [NSMutableArray array];
  [_keys enumerateIndexesUsingBlock:^(NSUInteger key, BOOL *stop) { [keys addObject:@(key)]; }];
  NSString *line = [NSString stringWithFormat:@"{\"t\": %.4f, \"focus\": %s, \"keys\": [%@], \"shown\": %ld%@}\n", now(),
                    self.focused ? "true" : "false", [keys componentsJoinedByString:@", "], _shown, extra];
  // 送不完表示對方很久沒在讀（緩衝區滿了），當成斷線
  if (write(_peer, line.UTF8String, strlen(line.UTF8String)) != (ssize_t)strlen(line.UTF8String)) exit(0);
}

- (void)beat {
  [self checkKeyboard];
  [self send:@""];
  [self notice:!_peer ? @"STARTING ..." : now() - _receivedAt > kNoData ? @"NO DATA FROM TELEOP" : nil];
}

// ---------- 啟動 ----------

- (void)applicationDidFinishLaunching:(NSNotification *)n {
  NSMenu *menu = [[NSMenu alloc] init];
  [menu addItemWithTitle:@"Close" action:@selector(performClose:) keyEquivalent:@"w"];
  [menu addItemWithTitle:@"Quit" action:@selector(terminate:) keyEquivalent:@"q"];
  NSApp.mainMenu = [[NSMenu alloc] init];
  [NSApp.mainMenu addItemWithTitle:@"" action:NULL keyEquivalent:@""].submenu = menu;

  // 按住不放時系統自動重複的按鍵全部丟掉。選單也不能收到：按著 W 再按 Cmd（切 app、截圖）會變成一直重複的
  // Cmd+W，視窗就關了
  _monitor = [NSEvent addLocalMonitorForEventsMatchingMask:NSEventMaskKeyDown handler:^NSEvent *(NSEvent *event) {
    return event.isARepeat ? nil : event;
  }];
  _keys = [NSMutableIndexSet indexSet];
  _seen = [NSMutableIndexSet indexSet];
  // 視窗被蓋住時 macOS 會讓 app 變慢，按鍵狀態就會斷斷續續；操控中也不要讓 Mac 睡著
  _activity = [NSProcessInfo.processInfo beginActivityWithOptions:NSActivityUserInitiated | NSActivityLatencyCritical
                                                           reason:@"teleop"];
  NSTimer *timer = [NSTimer timerWithTimeInterval:kBeat target:self selector:@selector(beat) userInfo:nil repeats:YES];
  [NSRunLoop.mainRunLoop addTimer:timer forMode:NSRunLoopCommonModes];      // 選單打開、拖視窗時照樣跑

  NSWindow *window = self.window;
  window.title = @"Orca Teleop";
  window.delegate = self;
  window.restorable = NO;
  window.appearance = [NSAppearance appearanceNamed:NSAppearanceNameDarkAqua];
  window.contentAspectRatio = self.canvasSize;
  window.contentMinSize = NSMakeSize(480, 322);
  [window center];
  window.frameAutosaveName = @"teleop";
  [window makeFirstResponder:self];
  [window makeKeyAndOrderFront:nil];
  [NSApp activateIgnoringOtherApps:YES];

  printf("%d %d\n", [self listen], getpid());
  fflush(stdout);
}

- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication *)app { return YES; }

@end

int main(void) {
  @autoreleasepool {
    NSApplication *app = NSApplication.sharedApplication;
    app.activationPolicy = NSApplicationActivationPolicyRegular;
    NSWindow *window = [[NSWindow alloc]
        initWithContentRect:NSMakeRect(0, 0, 640, 430)
                  styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskClosable | NSWindowStyleMaskMiniaturizable
                            | NSWindowStyleMaskResizable
                    backing:NSBackingStoreBuffered
                      defer:NO];
    window.releasedWhenClosed = NO;
    TeleopView *view = [[TeleopView alloc] init];
    window.contentView = view;
    app.delegate = view;
    [app run];
  }
}
