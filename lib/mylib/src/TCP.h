#ifndef TCP_H
#define TCP_H

#include <Arduino.h>
#include <WiFi.h>
#include <Client.h>
#include <network_queue.h>

// ========== 设备配置选择 ==========
// Prefer selecting a profile from platformio.ini build_flags:
//   -DDEVICE_PROFILE_LEFT / -DDEVICE_PROFILE_RIGHT / -DDEVICE_PROFILE_TEXT
// The legacy LEFT/RIGHT/text macros are still accepted for compatibility.
#if defined(LEFT) && !defined(DEVICE_PROFILE_LEFT)
#define DEVICE_PROFILE_LEFT
#endif

#if defined(RIGHT) && !defined(DEVICE_PROFILE_RIGHT)
#define DEVICE_PROFILE_RIGHT
#endif

#if defined(text) && !defined(DEVICE_PROFILE_TEXT)
#define DEVICE_PROFILE_TEXT
#endif

#if !defined(DEVICE_PROFILE_LEFT) && !defined(DEVICE_PROFILE_RIGHT) && !defined(DEVICE_PROFILE_TEXT)
#define DEVICE_PROFILE_LEFT
#endif

#if (defined(DEVICE_PROFILE_LEFT) && defined(DEVICE_PROFILE_RIGHT)) || \
    (defined(DEVICE_PROFILE_LEFT) && defined(DEVICE_PROFILE_TEXT)) || \
    (defined(DEVICE_PROFILE_RIGHT) && defined(DEVICE_PROFILE_TEXT))
#error "Select exactly one device profile"
#endif

// ========== 下行帧切分 ==========
// 上位机按 "JSON + \n" 发送，但 TCP 是字节流：一次 recv 可能拿到半条、
// 也可能拿到好几条，甚至漏掉换行符。按 '\n' 切行时，一旦两条 JSON 粘在
// 同一行，整行解析失败会把这一批指令（包括 stop）一起丢掉。
// 这里改成按大括号配平切帧：只认 '{' ... '}'，字符串里的括号不计数，
// 换行/回车/空格/残渣全部忽略，因此粘包、半包、缺换行都能正确处理。
constexpr size_t NETWORK_FRAME_CAPACITY = 256;

// 每条连接必须独占一个 reader，不能共用（WiFi + 两路 W5500 各自一份）。
struct NetworkFrameReader {
  int depth = 0;
  bool inString = false;
  bool escaped = false;
  size_t index = 0;
  char buffer[NETWORK_FRAME_CAPACITY] = {};

  void reset() {
    depth = 0;
    inString = false;
    escaped = false;
    index = 0;
    buffer[0] = '\0';
  }
};

// TCP 服务器配置


extern WiFiServer server;
extern WiFiClient currentClient;
extern const int serverPort;

extern const unsigned long HEARTBEAT_INTERVAL;
extern unsigned long lastHeartbeat ;
// 服务器与客户端对象


 void TCP_setup();
 void sendHeartbeat();
 void sendPCBClimberRegistration(Client& networkClient);
 void readNetworkCommands(Client& networkClient, NetworkSource source, NetworkFrameReader& reader);
 void sendPCBClimberStatus(Client& networkClient, unsigned long& lastHeartbeat);
 void loop_TCP();   
 void sendPCBClimberStatus() ;
#endif 
