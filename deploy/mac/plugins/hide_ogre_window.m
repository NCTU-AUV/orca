// 藏掉 Gazebo GUI 多出來的空白視窗「OgreWindow(0)_0」。
//
// Ogre 初始化時一定要建一個視窗，gz-rendering 的畫面不畫在上面（畫進主視窗的貼圖）。Linux 上它是隱藏的；
// macOS 版的 gz-rendering 沒有把 hidden 傳給 Ogre，就會跳出來。沒有設定可以關，所以攔下「顯示視窗」這個動作。
// 由 ../install.sh 編譯，host/supervisor.py 開 GUI 時用 DYLD_INSERT_LIBRARIES 載入，只影響那一個行程。
#import <AppKit/AppKit.h>
#import <objc/runtime.h>

static void intercept(SEL sel) {
  Method method = class_getInstanceMethod([NSWindow class], sel);
  void (*original)(id, SEL, id) = (void (*)(id, SEL, id))method_getImplementation(method);
  method_setImplementation(method, imp_implementationWithBlock(^(NSWindow *window, id sender) {
    if (![window.title hasPrefix:@"OgreWindow"]) original(window, sel, sender);
  }));
}

__attribute__((constructor)) static void install(void) {
  intercept(@selector(makeKeyAndOrderFront:));
  intercept(@selector(orderFront:));
}
