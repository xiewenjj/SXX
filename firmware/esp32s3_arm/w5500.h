// ============================================================================
//  w5500.h — W5500 SPI 裸驱动（4 线，无 INT 引脚，无 RST 引脚）
//
//  ★ 线程约定：所有 W5500 访问必须在 **同一个任务（netTask）** 里发生。
//    CS 是手工 GPIO 翻转，Arduino ESP32 的 SPI 不保证跨任务原子性，多任务并发
//    访问会把一帧 SPI 打断 → 芯片内部状态机错乱、极难排查。因此本驱动**不加锁**，
//    靠"单任务独占"保证安全；其它任务要收发数据一律走 net.cpp 的邮箱/缓冲。
//
//  ★ 无 RST 引脚：用 MR.RST(0x80) 软复位（该位 auto-clear），复位后必须重写
//    GAR/SUBR/SHAR/SIPR/RTR/RCR/INTLEVEL/SIMR 和全部 Sn_*BUF_SIZE —— 本驱动
//    的 softReset() 会保存并恢复网络参数，调用者无感。
//  ★ 无 INT 引脚：service() 轮询 Sn_IR / Sn_SR / Sn_RX_RSR，20 MHz SPI 下
//    8 socket 全扫一遍约 0.3 ms，足够 100 Hz 的 Modbus 轮询。
//  ★ 寄存器地址/位值来源见 w5500_defs.h（由 WIZnet ioLibrary + 3 份 Arduino 移植
//    + 1 份 Rust 驱动交叉比对得出），本文件不重复硬编码任何地址。
// ============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"
#include "w5500_defs.h"

#define W5500_MAX_SOCK   W5500_SOCK_NUM

// socket 分配（固定，避免运行期漂移；net.cpp 用这些常量）
#define SOCK_MB_SLAVE0   0     // TCP 502  从站主用
#define SOCK_MB_SLAVE1   1     // TCP 502  从站第 2 个主站
#define SOCK_HTTP0       2     // TCP 80   Web/WS 主
#define SOCK_HTTP1       3     // TCP 80   Web/WS 备
#define SOCK_ACP         4     // TCP 5000 上位机文本协议
#define SOCK_MB_MASTER   5     // 出站 TCP → PLC:502（MB_MODE=ARM）
#define SOCK_UDP         6     // UDP 48898 发现/心跳
#define SOCK_ACP_REV     7     // 出站 TCP → 上位机:5000（反向 ACP）

struct Ip4 { uint8_t b[4]; };

class W5500Drv {
public:
  // ---------- 初始化 ----------
  bool     begin();                       // SPI + 软复位 + 链路等待 + 缓冲区分配
  void     setNetwork(const Ip4 &ip, const Ip4 &gw, const Ip4 &mask,
                      const uint8_t mac[6], const Ip4 &dns, bool dhcp);
  bool     softReset();                   // MR.RST，保存/恢复网络参数
  bool     present()  const { return _present; }
  bool     linkUp();                      // PHYCFGR bit0
  uint8_t  version();                     // 期望 0x04
  uint32_t spiRetries() const { return _spiRetry; }

  // ---------- 通用寄存器 ----------
  uint8_t  read8 (uint16_t reg, uint8_t bsb);
  void     write8(uint16_t reg, uint8_t bsb, uint8_t val);
  uint16_t read16(uint16_t reg, uint8_t bsb);
  void     write16(uint16_t reg, uint8_t bsb, uint16_t val);
  void     readBurst (uint16_t reg, uint8_t bsb, uint8_t *buf, uint16_t len);
  void     writeBurst(uint16_t reg, uint8_t bsb, const uint8_t *buf, uint16_t len);
  // PROGMEM 版本（发送内嵌网页用，省 RAM）
  void     writeBurstP(uint16_t reg, uint8_t bsb, const uint8_t *progh, uint16_t len);

  // ---------- socket 级寄存器 ----------
  uint8_t  snSr(uint8_t s)     { return read8(W5500_S_SR, W5500_BSB_SOCKET(s)); }
  uint8_t  snMr(uint8_t s)     { return read8(W5500_S_MR, W5500_BSB_SOCKET(s)); }
  void     snMr(uint8_t s, uint8_t v) { write8(W5500_S_MR, W5500_BSB_SOCKET(s), v); }
  uint8_t  snIr(uint8_t s)     { return read8(W5500_S_IR, W5500_BSB_SOCKET(s)); }
  void     snIrClear(uint8_t s, uint8_t bits) { write8(W5500_S_IR, W5500_BSB_SOCKET(s), bits); }
  uint16_t snRxBufKb(uint8_t s){ return read8(W5500_S_RXBUF_SIZE, W5500_BSB_SOCKET(s)); }
  uint16_t snTxBufKb(uint8_t s){ return read8(W5500_S_TXBUF_SIZE, W5500_BSB_SOCKET(s)); }
  uint16_t snRxRsr(uint8_t s);                    // 双读稳定
  uint16_t snTxFsr(uint8_t s);                    // 双读稳定
  void     cmd(uint8_t s, uint8_t cr);            // 写 Sn_CR 并等自清
  uint16_t snPort(uint8_t s)  { return read16(W5500_S_PORT,  W5500_BSB_SOCKET(s)); }
  void     snPort(uint8_t s, uint16_t p) { write16(W5500_S_PORT, W5500_BSB_SOCKET(s), p); }
  void     snDipr(uint8_t s, const Ip4 &ip);
  void     snDport(uint8_t s, uint16_t p) { write16(W5500_S_DPORT, W5500_BSB_SOCKET(s), p); }
  Ip4      snSrcIp(uint8_t s);                    // 连接的对端 IP（server 用）
  uint16_t snSrcPort(uint8_t s);

  // ---------- 面向连接的操作 ----------
  bool tcpServerStart(uint8_t s, uint16_t port);          // OPEN + LISTEN（含重入保护）
  bool tcpClientStart(uint8_t s, uint16_t localPort, const Ip4 &dst, uint16_t dstPort);
  void tcpClose(uint8_t s);
  void tcpDisconnect(uint8_t s);                          // 温和断开（发 FIN），失败 100ms 后 CLOSE
  bool tcpConnected(uint8_t s);                           // Sn_SR==ESTABLISHED
  bool isListening(uint8_t s) { return snSr(s) == W5500_SR_LISTEN; }
  bool isClosed(uint8_t s)    { return snSr(s) == W5500_SR_CLOSED; }
  uint8_t state(uint8_t s)    { return snSr(s); }

  // 数据：返回实际写入/读出的字节数；send() 内部自动分块并等 SENDOK
  uint16_t send (uint8_t s, const uint8_t *data, uint16_t len, uint32_t timeoutMs = 300);
  uint16_t sendP(uint8_t s, const uint8_t *progh, uint16_t len, uint32_t timeoutMs = 300);
  uint16_t recv (uint8_t s, uint8_t *data, uint16_t maxlen);
  void     rxAdvance(uint8_t s, uint16_t len);            // RECV 命令 + 移 RX_RD

  // UDP
  bool     udpStart(uint8_t s, uint16_t port);
  bool     udpSend (uint8_t s, const Ip4 &dst, uint16_t dport, const uint8_t *d, uint16_t len);
  uint16_t udpRecv (uint8_t s, uint8_t *d, uint16_t cap, Ip4 *src, uint16_t *sport);

  // 诊断
  void     dumpState(Stream &sp);
  const char* srName(uint8_t sr);

private:
  bool     _present  = false;
  bool     _dhcp     = false;
  uint32_t _spiRetry = 0;
  uint32_t _hz       = CFG_W5500_SPI_HZ;   // begin() 里会自动降速试探，见 w5500.cpp
  void     configBuffers();
public:
  uint32_t spiHz() const { return _hz; }
  uint16_t sockFail(uint8_t s) const;      // 该 socket 打开/连接失败次数（NET 命令显示）
};

extern W5500Drv w55;

// 小工具
static inline uint32_t ipU32(const Ip4 &a) {
  return ((uint32_t)a.b[0] << 24) | ((uint32_t)a.b[1] << 16) | ((uint32_t)a.b[2] << 8) | a.b[3];
}
static inline Ip4 ipFromU32(uint32_t v) {
  Ip4 r; r.b[0] = v >> 24; r.b[1] = v >> 16; r.b[2] = v >> 8; r.b[3] = v; return r;
}
