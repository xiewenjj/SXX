// ============================================================================
//  acp.h — 上位机文本协议（docs/02）命令分发；TCP:5000 / WebSocket / UDP 共用
// ============================================================================
#pragma once
#include <Arduino.h>

void acpInit();
void acpLine(int chan, const char *line, int len);   // 收到一行（由 net.cpp 调用）
void acpTick();                                      // 监视推送 / 事件推送（10 Hz 调用）
void acpEvent(uint8_t code, const char *text);       // 供 teach/arm 注册为事件出口
void acpKickMonitor(bool force = false);
int  acpMonChannels();
const char* snStr();
void acpResetWdog();                                 // 任何主站活动都会喂看门狗
bool wdogTripped();
uint32_t wdogLeftMs();
