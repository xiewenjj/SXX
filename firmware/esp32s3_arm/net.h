// ============================================================================
//  net.h — W5500 之上的 socket 池 / HTTP / WebSocket / UDP
//
//  角色分配（对应 w5500.h 里的 SOCK_*）：
//    ROLE_MBS  sn0,sn1  TCP:502  Modbus 从站（两个 = 允许 2 个主站同时轮询）
//    ROLE_WS   sn2,sn3  TCP:80   网页 + WebSocket（内嵌上位机）
//    ROLE_ACP  sn4      TCP:5000 上位机文本协议
//    ROLE_MBM  sn5      出站 TCP → PLC:502（MB_MODE=ARM 的搬运）
//    ROLE_UDP  sn6      UDP:48898 发现/心跳
//    ROLE_REV  sn7      出站 TCP → 上位机:5000（反向 ACP，可选）
//
//  ★ 整个 net + w5500 只在 netTask 一个任务里运行 → SPI 无需加锁。
//  ★ 所有"发数据"都是**非阻塞状态机**：每拍每个 socket 最多发一个 1 KB 块，
//    发不完的下一拍继续，因此传 90 KB 网页期间 Modbus 轮询与急停照常响应。
// ============================================================================
#pragma once
#include <Arduino.h>
#include "w5500.h"

enum Role : uint8_t { R_NONE = 0, R_MBS, R_WS, R_ACP, R_MBM, R_UDP, R_REV };
enum Chan : uint8_t { CH_ACP = 0, CH_WS0, CH_WS1, CH_REV, CH_MAX };   // ACP 逻辑通道

void netInit();
void netService();                        // netTask 主循环里反复调用
bool netLinkUp();
void netSetAcpHandler(void (*fn)(int chan, const char *line, int len));
bool netAcpSend(int chan, const char *line);            // 一行（自动补 \r\n）
bool netAcpSendBuf(int chan, const uint8_t *d, int len);
bool netChanOpen(int chan);
int  netActiveChannels();
void netStats(char *buf, int cap);         // "link=UP spi=20.0MHz sn=..." 一行
void netUdpBroadcast(const char *line);    // 心跳/发现响应
uint32_t netWsConnCount();
void netForceCloseAll();                   // 重启前用

// 供 modbus.cpp 使用的主站原语（在 netTask 上下文里调用）
bool netMbOpen();
int  netMbSendFrame(const uint8_t *adu, int len);
int  netMbRecvFrame(uint8_t *buf, int cap, uint32_t timeoutMs);
void netMbDrop();

// 小工具（Web/MQTT 都会用到）
void sha1(const uint8_t *msg, size_t len, uint8_t out[20]);
size_t b64enc(const uint8_t *in, size_t n, char *out, size_t cap);
