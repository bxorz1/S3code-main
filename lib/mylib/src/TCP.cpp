#include <device_config.h>
#include <TCP.h>
#include <relay.h>
#include <encoder.h>
#include <serial_ports.h>
#include <ctype.h>
#include <string.h>
// 移除对 w5500.h 的包含，避免冲突
// #include <w5500.h>

#ifndef ENABLE_NETWORK_DEBUG
#define ENABLE_NETWORK_DEBUG 0
#endif

#if ENABLE_NETWORK_DEBUG
#define NET_PRINT(...) DEBUG_SERIAL.print(__VA_ARGS__)
#define NET_PRINTLN(...) DEBUG_SERIAL.println(__VA_ARGS__)
#define NET_PRINTF(...) DEBUG_SERIAL.printf(__VA_ARGS__)
#else
#define NET_PRINT(...)
#define NET_PRINTLN(...)
#define NET_PRINTF(...)
#endif

// 1. 先定义常量 (Constants)
const int serverPort = 8888;
const unsigned long HEARTBEAT_INTERVAL = 1000;

// 2. 定义服务器 IP 地址 (Server IP Address)


// 3. 声明 WiFi 客户端对象 (WiFi Client object)
WiFiClient currentClient;

// 4. 其他全局变量
unsigned long lastHeartbeat_wifi = 0; // 建议初始化为 0
unsigned long lastConnectTime_wifi = 0;
const unsigned long RECONNECT_INTERVAL = 5000; // 5秒重连间隔
//const unsigned long RECONNECT_INTERVAL = 10000; // 5秒重连间隔
const int WIFI_TCP_CONNECT_TIMEOUT_MS = 300;
// 每条连接独占的帧切分状态（WiFi 这一路）。
NetworkFrameReader wifiFrames;
bool wifiWasConnected = false;
bool tcpWasConnected = false;


// 5. 固定的 SSID/Password (STA模式)


// 根据编译宏选择不同的设备身份与服务器配置
// LEFT / RIGHT 用于区分左右两侧设备，text 用于本地调试
static const char* wifiStatusName(wl_status_t status) {
  switch (status) {
    case WL_CONNECTED:
      return "WL_CONNECTED";
    case WL_NO_SSID_AVAIL:
      return "WL_NO_SSID_AVAIL";
    case WL_CONNECT_FAILED:
      return "WL_CONNECT_FAILED";
    case WL_CONNECTION_LOST:
      return "WL_CONNECTION_LOST";
    case WL_DISCONNECTED:
      return "WL_DISCONNECTED";
    case WL_IDLE_STATUS:
      return "WL_IDLE_STATUS";
    default:
      return "WL_UNKNOWN";
  }
}

static void logWifiConnected() {
  NET_PRINT("[WiFi] connected ssid=");
  NET_PRINT(deviceWifiSsid().c_str());
  NET_PRINT(" ip=");
  NET_PRINT(WiFi.localIP());
  NET_PRINT(" rssi=");
  NET_PRINT(WiFi.RSSI());
  NET_PRINTLN("dBm");
}

static void logWifiDisconnected(wl_status_t status) {
  NET_PRINT("[WiFi] disconnected status=");
  NET_PRINTLN(wifiStatusName(status));
}

// 统一出口：保证设备发出的每条报文都以 \r\n 结尾。
// 上位机按行切分，缺换行会让两条 JSON 粘成一条，解析就失败了。
static void sendLine(Client& networkClient, const char* payload) {
  if (payload == nullptr || *payload == '\0') {
    return;
  }
  const size_t length = strlen(payload);
  const bool alreadyTerminated = length >= 1 && payload[length - 1] == '\n';
  networkClient.print(payload);
  if (!alreadyTerminated) {
    networkClient.print("\r\n");
  }
}

static void sendLine(Client& networkClient, const String& payload) {
  sendLine(networkClient, payload.c_str());
}

// 上位机只在 UP/DOWN/Stop 这类离散动作后期望收到
//   {"cmd":{"action":"status","value":"ok"}}
// 连续调速（setspeed/setpower）每条都回只会把上位机日志刷满
// "[Climber] unknown action 'status'"。
// 这里用字符串匹配而不是再解析一次 JSON，避免把刚去掉的那次解析加回来。
static bool expectsCommandAck(const char* frame) {
  if (frame == nullptr) {
    return false;
  }
  static const char* const kDiscreteKeys[] = {
      "\"Climber\"", "\"relay\"", "relay_up", "relay_down", "relay_stop"};
  for (const char* key : kDiscreteKeys) {
    if (strstr(frame, key) != nullptr) {
      return true;
    }
  }
  return false;
}

// 错误回包仍然限流，避免异常情况下刷屏。
static constexpr uint32_t ACK_MIN_INTERVAL_MS = 100;

static void sendThrottledReply(Client& networkClient, const char* payload) {
  static uint32_t lastReplyMs = 0;
  const uint32_t now = millis();
  if (now - lastReplyMs < ACK_MIN_INTERVAL_MS) {
    return;
  }
  lastReplyMs = now;
  sendLine(networkClient, payload);
}

// 一条完整帧落地后的分发：先看是不是配置命令，再进入控制指令队列。
static void dispatchNetworkFrame(
    Client& networkClient,
    NetworkSource source,
    char* frame) {
  String configResponse;
  if (handleDeviceConfigCommand(
          frame,
          source == NetworkSource::W5500_MANAGEMENT,
          configResponse)) {
    sendLine(networkClient, configResponse);
    return;
  }

  const bool wantsAck = expectsCommandAck(frame);

  if (deviceRestartPending()) {
    sendThrottledReply(
        networkClient, "{\"status\":\"error\",\"reason\":\"restart_pending\"}");
  } else if (!deviceIsConfigured()) {
    sendThrottledReply(
        networkClient, "{\"status\":\"error\",\"reason\":\"provisioning_only\"}");
  } else if (enqueueNetworkCommand(source, frame)) {
    // 只有 UP/DOWN/Stop 才回 ack，连续调速指令一律静默。
    if (wantsAck) {
      sendThrottledReply(
          networkClient, "{\"cmd\":{\"action\":\"status\",\"value\":\"ok\"}}");
    }
  } else {
    sendThrottledReply(
        networkClient, "{\"status\":\"error\",\"reason\":\"queue_full\"}");
  }
}

/**
 * @brief 从字节流里切出完整的 JSON 帧（大括号配平，字符串内不计数）
 *
 * 相比按 '\n' 切行，这里不依赖上位机补换行符：
 * - 粘包（一次收到多条）→ 逐帧分发；
 * - 半包（一条拆两次）  → 累积到 '}' 再分发；
 * - 漏换行/多余回车      → 帧外字节直接忽略，不会污染下一条指令。
 */
void readNetworkCommands(
    Client& networkClient,
    NetworkSource source,
    NetworkFrameReader& reader) {
  while (networkClient.available()) {
    const char c = static_cast<char>(networkClient.read());

    // 帧外：只认 '{'，换行、空格、半截残渣全部丢掉。
    if (reader.depth == 0) {
      if (c != '{') {
        continue;
      }
      reader.depth = 1;
      reader.inString = false;
      reader.escaped = false;
      reader.index = 0;
      reader.buffer[reader.index++] = c;
      continue;
    }

    // 超长帧：整帧丢弃并重新找帧头，避免把尾巴当成新指令。
    if (reader.index >= NETWORK_FRAME_CAPACITY - 1) {
      reader.reset();
      continue;
    }
    reader.buffer[reader.index++] = c;

    if (reader.inString) {
      if (reader.escaped) {
        reader.escaped = false;
      } else if (c == '\\') {
        reader.escaped = true;
      } else if (c == '"') {
        reader.inString = false;
      }
    } else if (c == '"') {
      reader.inString = true;
    } else if (c == '{') {
      ++reader.depth;
    } else if (c == '}') {
      if (--reader.depth == 0) {
        reader.buffer[reader.index] = '\0';
        dispatchNetworkFrame(networkClient, source, reader.buffer);
        reader.reset();
      }
    }
  }
}

void sendPCBClimberRegistration(Client& networkClient) {
  String connectMsg = "{\"type\":\"pcb_climber\", \"cmd\":{\"action\":\"setType\",\"id\":";
  connectMsg += deviceId();
  connectMsg += "}}";
  // 不 flush：TCP 保证顺序，这条注册包会排在本连接后续所有数据之前。
  sendLine(networkClient, connectMsg);
}

/**
 * @brief 初始化 TCP 客户端；AP/STA 生命周期由 web_portal 管理。
 */
void TCP_setup()
{
#if ENABLE_NETWORK_DEBUG
  DEBUG_SERIAL.begin(DEBUG_BAUD_RATE);
#endif
  NET_PRINTLN("\n[BOOT] ESP32 STA + TCP client");
  NET_PRINT("[WiFi] begin ssid=");
  NET_PRINTLN(deviceWifiSsid().c_str());
  NET_PRINT("[TCP] server=");
  NET_PRINT(deviceWifiServerIP());
  NET_PRINT(":");
  NET_PRINTLN(serverPort);
  // AP/STA lifecycle is owned by web_portal.
  lastConnectTime_wifi = millis() - RECONNECT_INTERVAL;
}

/**
 * @brief TCP 客户端主循环逻辑
 * 
 * 非阻塞式状态机处理：
 * 1. 若 WiFi 断开，等待 web_portal 重连；
 * 2. 若 TCP 未连接，按 RECONNECT_INTERVAL 间隔尝试连接服务器，成功后发送设备注册信息；
 * 3. 若 TCP 已连接，将服务器下发的完整 JSON 指令放入主任务消息队列；
 * 4. 周期性调用 sendPCBClimberStatus() 上报设备综合状态。
 * 
 * 注意：此函数必须在主循环中高频调用，不可阻塞。
 */
void loop_TCP()
{
  unsigned long now = millis();
  wl_status_t wifiStatus = WiFi.status();
  updateWifiLink(wifiStatus == WL_CONNECTED && currentClient.connected());

    // 步骤1：WiFi 断线检测与自动重连
    if (wifiStatus != WL_CONNECTED) {
    if (wifiWasConnected) {
      logWifiDisconnected(wifiStatus);
      wifiWasConnected = false;
      tcpWasConnected = false;
    }
    return; // 如果WiFi未连接，不处理TCP连接
  }

  if (!wifiWasConnected) {
    logWifiConnected();
    wifiWasConnected = true;
  }

  // 步骤2：TCP 未连接时，定时尝试连接服务器
  if (!currentClient.connected()) {
    if (tcpWasConnected) {
      NET_PRINTLN("[TCP] disconnected");
      tcpWasConnected = false;
    }
    wifiFrames.reset();
    currentClient.stop(); 
    if (now - lastConnectTime_wifi >= RECONNECT_INTERVAL) {
      NET_PRINT("[TCP] connecting server=");
      NET_PRINT(deviceWifiServerIP());
      NET_PRINT(":");
      NET_PRINTLN(serverPort);
      if (currentClient.connect(deviceWifiServerIP(), serverPort, WIFI_TCP_CONNECT_TIMEOUT_MS)) {
        NET_PRINT("[TCP] connected server=");
        NET_PRINT(deviceWifiServerIP());
        NET_PRINT(":");
        NET_PRINTLN(serverPort);
        tcpWasConnected = true;
        currentClient.setTimeout(20);
        lastHeartbeat_wifi = now;
        lastConnectTime_wifi = now;
        
        // 发送初始注册消息，告知服务器本设备类型与 ID
        sendPCBClimberRegistration(currentClient);
      } else {
        NET_PRINTLN("[TCP] connect failed");
        lastConnectTime_wifi = now;
      }
    }
  } else {
    // 步骤3：TCP 已连接，处理下行指令与上行状态上报
    
    // 按字节累积，凑齐一个完整 JSON 对象才分发，避免 readStringUntil() 阻塞。
    readNetworkCommands(
        currentClient,
        NetworkSource::WIFI,
        wifiFrames);
    
    // 步骤4：周期性发送心跳/状态包（当前使用 pcb_status 代替简单心跳）
    //sendHeartbeat();
    sendPCBClimberStatus();
  }
}

/**
 * @brief 发送简单心跳包（当前已弃用，被 sendPCBClimberStatus 取代）
 */
void sendHeartbeat() {
  if (currentClient && currentClient.connected() && (millis() - lastHeartbeat_wifi >= HEARTBEAT_INTERVAL)) {
    String heartbeatMsg = "{\"action\":\"heartbeat\",\"sensor_id\":";
    heartbeatMsg += deviceId();
    heartbeatMsg += "}";
    sendLine(currentClient, heartbeatMsg);
    lastHeartbeat_wifi = millis();
    //Serial.println("→ 心跳包已发送");
  }
}

/**
 * @brief 发送 PCB 爬绳机综合状态包
 * 
 * 组装包含以下信息的 JSON 并上报服务器：
 * - 爬绳机状态（速度 pwm_now、电压 voltage）
 * - 串口推杆连接状态、当前位置和错误信息
 * - 编码器累计脉冲数（pulsecount）与脉冲速度（pulsespeed）
 * 
 * 上报周期由 HEARTBEAT_INTERVAL（1000ms）控制。
 */
void sendPCBClimberStatus(Client& networkClient, unsigned long& lastHeartbeat) {
  if (networkClient && networkClient.connected() && (millis() - lastHeartbeat >= HEARTBEAT_INTERVAL)) {
    const NetworkStatusSnapshot status = getNetworkStatusSnapshot();

    // 获取当前设备状态字符串
    String climberDir = "stop";
    
    // 根据 currentClimberState 枚举值转换为可读字符串
    switch(static_cast<DeviceState>(status.climberState)) {
      case STATE_CLIMBER_UP:
        climberDir = "up";
        break;
      case STATE_CLIMBER_DOWN:
        climberDir = "down";
        break;
      default:
        climberDir = "stop";
        break;
    }
    
    // 组装 JSON 状态包
    String statusMsg = "{\"type\":\"pcb_climber\", \"cmd\":{\"action\":\"pcb_status\", \"id\":";
    statusMsg += deviceId();
    statusMsg += ",\"ip\":\"";
    statusMsg += deviceIP().toString();
    statusMsg += "\",\"server_ip\":\"";
    statusMsg += deviceServerIP().toString();
    statusMsg += "\"";
    statusMsg += ", \"climber_status\":{\"connected\":";
    statusMsg += status.climberConnected ? "true" : "false";
    statusMsg += ",\"speed\":\"";
    statusMsg += status.commandSpeed;
    statusMsg += "%\"";
    statusMsg += ",\"pwm\":";
    statusMsg += status.pwm;
    statusMsg += ",\"pwm_max\":";
    statusMsg += status.pwmMax;
    statusMsg += ",\"voltage\":";
    statusMsg += status.voltage;
    statusMsg += ",\"current\":";
    statusMsg += status.current;
    statusMsg += ",\"target_power\":\"";
    statusMsg += status.commandPower;
    statusMsg += "%\"";
    statusMsg += ",\"actual_power\":";
    statusMsg += status.actualPower;
    statusMsg += ",\"fault\":\"";
    statusMsg += status.climberFault;
    statusMsg += "\",\"status_now\":\"";
    statusMsg += climberDir;
    statusMsg += "\"";
    statusMsg += "}";
    const char* ganziKeys[] = {"ganzi1_status", "ganzi2_status", "ganzi_status"};
    for (size_t field = 0; field < 3; ++field) {
      const auto& ganzi = status.ganzi[field == 0 ? 0 : 1];
      statusMsg += ", \"";
      statusMsg += ganziKeys[field];
      statusMsg += "\":{\"connected\":";
      statusMsg += ganzi.connected ? "true" : "false";
      statusMsg += ",\"distance\":";
      if (ganzi.connected && ganzi.distanceValid) {
        statusMsg += String(ganzi.distance, 1);
      } else {
        statusMsg += "null";
      }
      statusMsg += ",\"error\":";
      if (!ganzi.connected || !ganzi.errorCodeValid ||
          ganzi.errorCode == 0) {
        statusMsg += "null";
      } else if (ganzi.errorCode == 1) {
        statusMsg += "\"out_of_sync\"";
      } else if (ganzi.errorCode == 2) {
        statusMsg += "\"overcurrent\"";
      } else {
        statusMsg += "null";
      }
      statusMsg += "}";
    }
    statusMsg += ", \"pulsecount\":";
    statusMsg += status.pulseCount;
    statusMsg += ", \"pulsespeed\":";
    statusMsg += status.pulseSpeed;
    statusMsg += "}}";  // 修改：将大括号移到正确的位置，使pulsecount和pulsespeed在cmd对象内

    // 不 flush：网络任务在 60 Hz 指令流下不能为了等发送完成而停住，
    // 否则接收会停摆，stop 指令只能排在发送方缓冲里等着。
    // sendLine 统一补 \r\n，保证上位机按行能切得开。
    sendLine(networkClient, statusMsg);
    lastHeartbeat = millis();
    //Serial.println("→ PCB爬虫状态已发送: " + statusMsg);
  }
}

void sendPCBClimberStatus() {
  sendPCBClimberStatus(currentClient, lastHeartbeat_wifi);
}
