// Gazebo 跑幾分鐘之後開始每秒印幾百行「Exception sending a unicast message … Permission denied」的修正。
//
// gz-transport 有兩條執行緒都用 inet_ntoa() 把位址轉成字串，但 macOS 的 inet_ntoa() 所有執行緒共用一塊記憶體
//（Linux 每條執行緒一塊）。兩邊剛好撞在一起時會拿到壞掉的位址，gz-transport 把它記下來，之後每次都往那裡送、每次都失敗。
// 這裡換成每條執行緒一塊的版本。由 ../install.sh 編譯，host/supervisor.py 開 Gazebo 時用 DYLD_INSERT_LIBRARIES 載入。
#include <arpa/inet.h>

static char *per_thread_inet_ntoa(struct in_addr address) {
  static _Thread_local char text[INET_ADDRSTRLEN];
  return (char *)inet_ntop(AF_INET, &address, text, sizeof text);
}

__attribute__((used, section("__DATA,__interpose"))) static const struct {
  const void *replacement, *original;
} interpose = {(const void *)per_thread_inet_ntoa, (const void *)inet_ntoa};
