#ifndef RELAY_H
#define RELAY_H

#include <Arduino.h>
#include <ArduinoJson.h>

enum DeviceState {
  STATE_STOPPED,
  STATE_CLIMBER_UP,
  STATE_CLIMBER_DOWN
};

extern DeviceState currentClimberState;

void relay_setup();
void LED_on();
void LED_off();
void Climber_up();
void Climber_down();
void Climber_off();
bool relayIsActive();
void checkTimeouts();
// 已经解析好的文档：主循环只解析一次 JSON，避免每条指令重复解析。
void processJsonCommand(JsonDocument& doc);
// 兼容接口：内部自己解析一次。
void processJsonCommand(const char* jsonStr);

#endif
