// ============================================================================
//  w5500.cpp — 实现见 w5500.h 顶部约定（单任务独占 SPI、软复位、轮询）
// ============================================================================
#include "w5500.h"
#include <SPI.h>

W5500Drv w55;

static const uint8_t SM_VDM = W5500_SM_VDM;   // 全部用可变长模式（参考实现即如此）

// ---------------------------------------------------------------- 低层 SPI ----
static void csLow()  { digitalWrite(CFG_W5500_CS, LOW); }
static void csHigh() { digitalWrite(CFG_W5500_CS, HIGH); }

static inline void spiByte(uint8_t b) { SPI.transfer(b); }
static inline uint8_t spiRead()       { return SPI.transfer(0xFF); }

static uint16_t s_fail[W5500_SOCK_NUM] = {0};      // socket 打开/连接失败计数
uint16_t W5500Drv::sockFail(uint8_t s) const { return s < W5500_SOCK_NUM ? s_fail[s] : 0; }
#define SOCK_FAIL(s)  do { if ((s) < W5500_SOCK_NUM) s_fail[s]++; } while (0)

void W5500Drv::readBurst(uint16_t reg, uint8_t bsb, uint8_t *buf, uint16_t len) {
  SPISettings st(_hz, MSBFIRST, SPI_MODE0);
  SPI.beginTransaction(st);
  csLow();
  spiByte((uint8_t)(reg >> 8));
  spiByte((uint8_t)reg);
  spiByte(W5500_CTL_BSB(bsb) | W5500_CTL_READ | SM_VDM);
  for (uint16_t i = 0; i < len; i++) buf[i] = spiRead();
  csHigh();
  SPI.endTransaction();
}

void W5500Drv::writeBurst(uint16_t reg, uint8_t bsb, const uint8_t *buf, uint16_t len) {
  SPISettings st(_hz, MSBFIRST, SPI_MODE0);
  SPI.beginTransaction(st);
  csLow();
  spiByte((uint8_t)(reg >> 8));
  spiByte((uint8_t)reg);
  spiByte(W5500_CTL_BSB(bsb) | W5500_CTL_WRITE | SM_VDM);
  for (uint16_t i = 0; i < len; i++) spiByte(buf[i]);
  csHigh();
  SPI.endTransaction();
}

void W5500Drv::writeBurstP(uint16_t reg, uint8_t bsb, const uint8_t *progh, uint16_t len) {
  SPISettings st(_hz, MSBFIRST, SPI_MODE0);
  SPI.beginTransaction(st);
  csLow();
  spiByte((uint8_t)(reg >> 8));
  spiByte((uint8_t)reg);
  spiByte(W5500_CTL_BSB(bsb) | W5500_CTL_WRITE | SM_VDM);
  for (uint16_t i = 0; i < len; i++) spiByte(pgm_read_byte(progh + i));
  csHigh();
  SPI.endTransaction();
}

uint8_t W5500Drv::read8(uint16_t reg, uint8_t bsb)  { uint8_t v; readBurst(reg, bsb, &v, 1); return v; }
uint16_t W5500Drv::read16(uint16_t reg, uint8_t bsb){ uint8_t v[2]; readBurst(reg, bsb, v, 2); return ((uint16_t)v[0] << 8) | v[1]; }
void W5500Drv::write8(uint16_t reg, uint8_t bsb, uint8_t val) { writeBurst(reg, bsb, &val, 1); }
void W5500Drv::write16(uint16_t reg, uint8_t bsb, uint16_t val) {
  uint8_t v[2] = { (uint8_t)(val >> 8), (uint8_t)val };
  writeBurst(reg, bsb, v, 2);
}

// ------------------------------------------------------------ 双读稳定值 -----
// Sn_TX_FSR / Sn_RX_RSR 是 2 字节寄存器，且由芯片内部并行更新；官方库要求
// "重复读到两次一致"才算有效，否则会拿到撕裂值 → 写越界 / 读丢字节。
uint16_t W5500Drv::snTxFsr(uint8_t s) {
  uint8_t b = W5500_BSB_SOCKET(s);
  uint16_t a = read16(W5500_S_TX_FSR, b);
  for (uint8_t i = 0; i < 6; i++) { uint16_t c = read16(W5500_S_TX_FSR, b); if (c == a) return a; a = c; }
  return a;
}
uint16_t W5500Drv::snRxRsr(uint8_t s) {
  uint8_t b = W5500_BSB_SOCKET(s);
  uint16_t a = read16(W5500_S_RX_RSR, b);
  for (uint8_t i = 0; i < 6; i++) { uint16_t c = read16(W5500_S_RX_RSR, b); if (c == a) return a; a = c; }
  return a;
}

void W5500Drv::cmd(uint8_t s, uint8_t cr) {
  write8(W5500_S_CR, W5500_BSB_SOCKET(s), cr);
  uint32_t t0 = millis();
  while (read8(W5500_S_CR, W5500_BSB_SOCKET(s)) != 0) {         // 等自清，最多 20 ms
    if (millis() - t0 > 20) { _spiRetry++; break; }
    yield();
  }
}

// ------------------------------------------------------------------ 初始化 ---
bool W5500Drv::begin() {
  pinMode(CFG_W5500_CS, OUTPUT);
  digitalWrite(CFG_W5500_CS, HIGH);
  if (CFG_W5500_RST >= 0) { pinMode(CFG_W5500_RST, OUTPUT); digitalWrite(CFG_W5500_RST, HIGH); }

  SPI.begin(CFG_W5500_SCLK, CFG_W5500_MISO, CFG_W5500_MOSI, -1);   // CS 手工控制

  if (CFG_W5500_RST >= 0) {                  // 有 RST 脚：硬件复位（最可靠路径）
    digitalWrite(CFG_W5500_RST, LOW);  delay(10);
    digitalWrite(CFG_W5500_RST, HIGH); delay(2);
  }

  // 先按配置频率握手；认不到芯片就逐级降频重试（杜邦线长/接线一般时非常常见），
  // 成功后把实际频率记住，后面所有 transaction 都用它。
  static const uint32_t tryHz[] = { CFG_W5500_SPI_HZ, 8000000UL, 4000000UL, 1000000UL };
  for (uint8_t i = 0; i < 4; i++) {
    _hz = tryHz[i];
    if (version() == W5500_VERSION_VALUE) { _present = true; break; }
    delay(5);
  }
  if (!_present) {                            // 仍认不到：软复位再试一次
    write8(W5500_R_MR, W5500_BSB_COMMON, W5500_MR_RST);
    uint32_t t0 = millis();
    while (read8(W5500_R_MR, W5500_BSB_COMMON) & W5500_MR_RST)
      if (millis() - t0 > 200) break;
    delay(5);
    _hz = 1000000UL;
    _present = (version() == W5500_VERSION_VALUE);
  }
  if (!_present) return false;

  softReset();
  configBuffers();
  return true;
}

uint8_t W5500Drv::version() { return read8(W5500_R_VERSIONR, W5500_BSB_COMMON); }

bool W5500Drv::softReset() {
  // 保存网络参数（复位后全部回默认值）
  uint8_t shar[6], gar[4], sub[4], sip[4], rtr[2]; uint8_t rcr;
  readBurst(W5500_R_SHAR, W5500_BSB_COMMON, shar, 6);
  readBurst(W5500_R_GAR,  W5500_BSB_COMMON, gar,  4);
  readBurst(W5500_R_SUBR, W5500_BSB_COMMON, sub,  4);
  readBurst(W5500_R_SIPR, W5500_BSB_COMMON, sip,  4);
  readBurst(W5500_R_RTR,  W5500_BSB_COMMON, rtr,  2);
  rcr = read8(W5500_R_RCR, W5500_BSB_COMMON);

  if (CFG_W5500_RST >= 0) {                   // 有 RST 脚就物理复位一次
    digitalWrite(CFG_W5500_RST, LOW); delay(10); digitalWrite(CFG_W5500_RST, HIGH); delay(2);
  }
  write8(W5500_R_MR, W5500_BSB_COMMON, W5500_MR_RST);   // MR.RST: auto-clear
  uint32_t t0 = millis();
  while ((read8(W5500_R_MR, W5500_BSB_COMMON) & W5500_MR_RST) && (millis() - t0 < 200)) delay(1);
  delay(5);

  writeBurst(W5500_R_SHAR, W5500_BSB_COMMON, shar, 6);
  writeBurst(W5500_R_GAR,  W5500_BSB_COMMON, gar,  4);
  writeBurst(W5500_R_SUBR, W5500_BSB_COMMON, sub,  4);
  writeBurst(W5500_R_SIPR, W5500_BSB_COMMON, sip,  4);
  writeBurst(W5500_R_RTR,  W5500_BSB_COMMON, rtr,  2);
  write8(W5500_R_RCR, W5500_BSB_COMMON, rcr ? rcr : 0x08);
  write16(W5500_R_INTLEVEL, W5500_BSB_COMMON, CFG_W5500_INT >= 0 ? 1000 : 0);
  write8(W5500_R_SIMR, W5500_BSB_COMMON, CFG_W5500_INT >= 0 ? 0xFF : 0x00);
  write8(W5500_R_IMR,  W5500_BSB_COMMON, CFG_W5500_INT >= 0 ? (W5500_IM_IR7 | W5500_IM_IR6) : 0x00);
  configBuffers();
  return version() == W5500_VERSION_VALUE;
}

void W5500Drv::configBuffers() {
  // 8 socket × 2 KB = 16 KB（TX/RAM 各自上限 16 KB，见 w5500_defs.h 注释）
  for (uint8_t s = 0; s < W5500_SOCK_NUM; s++) {
    uint8_t b = W5500_BSB_SOCKET(s);
    if (snSr(s) != W5500_SR_CLOSED) cmd(s, W5500_CR_CLOSE);
    write8(W5500_S_TXBUF_SIZE, b, 2);
    write8(W5500_S_RXBUF_SIZE, b, 2);
    write8(W5500_S_IMR, b, CFG_W5500_INT >= 0 ? 0xFF : 0x00);
    write8(W5500_S_MR, b, W5500_MR_SOCK_CLOSE);
  }
  write8(W5500_R_SIMR, W5500_BSB_COMMON, CFG_W5500_INT >= 0 ? 0xFF : 0x00);
}

void W5500Drv::setNetwork(const Ip4 &ip, const Ip4 &gw, const Ip4 &mask,
                          const uint8_t mac[6], const Ip4 &dns, bool dhcp) {
  _dhcp = dhcp;
  writeBurst(W5500_R_SIPR, W5500_BSB_COMMON, ip.b, 4);
  writeBurst(W5500_R_GAR,  W5500_BSB_COMMON, gw.b, 4);
  writeBurst(W5500_R_SUBR, W5500_BSB_COMMON, mask.b, 4);
  writeBurst(W5500_R_SHAR, W5500_BSB_COMMON, mac, 6);
  (void)dns;   // W5500 硬件不需要 DNS（本工程只用 IP 直连；DNS 需自行实现协议层）
  write16(W5500_R_RTR, W5500_BSB_COMMON, W5500_RTR_DEFAULT);   // 200 ms 重试
  write8(W5500_R_RCR,  W5500_BSB_COMMON, W5500_RCR_DEFAULT);   // 8 次
}

bool W5500Drv::linkUp() {
  return (read8(W5500_R_PHYCFGR, W5500_BSB_COMMON) & W5500_PHYCFGR_LINK_BIT) != 0;
}

// ---------------------------------------------------------------- socket ----
void W5500Drv::snDipr(uint8_t s, const Ip4 &ip) {
  writeBurst(W5500_S_DIPR, W5500_BSB_SOCKET(s), ip.b, 4);
}
Ip4 W5500Drv::snSrcIp(uint8_t s) {
  Ip4 r; readBurst(W5500_S_DIPR, W5500_BSB_SOCKET(s), r.b, 4); return r;
}
uint16_t W5500Drv::snSrcPort(uint8_t s) { return read16(W5500_S_DPORT, W5500_BSB_SOCKET(s)); }

bool W5500Drv::tcpServerStart(uint8_t s, uint16_t port) {
  uint8_t sr = snSr(s);
  if (sr == W5500_SR_LISTEN || sr == W5500_SR_ESTABLISHED || sr == W5500_SR_SYNRECV ||
      sr == W5500_SR_SYNSENT || sr == W5500_SR_INIT) return true;
  if (sr != W5500_SR_CLOSED) { cmd(s, W5500_CR_CLOSE); sr = W5500_SR_CLOSED; }
  snMr(s, W5500_MR_SOCK_TCP);
  snPort(s, port);
  cmd(s, W5500_CR_OPEN);
  uint32_t t0 = millis();
  while (snSr(s) != W5500_SR_INIT && millis() - t0 < 100) delay(1);
  if (snSr(s) != W5500_SR_INIT) { SOCK_FAIL(s); return false; }
  cmd(s, W5500_CR_LISTEN);
  t0 = millis();
  while (snSr(s) != W5500_SR_LISTEN && millis() - t0 < 100) delay(1);
  return snSr(s) == W5500_SR_LISTEN;
}

bool W5500Drv::tcpClientStart(uint8_t s, uint16_t localPort, const Ip4 &dst, uint16_t dstPort) {
  if (snSr(s) == W5500_SR_ESTABLISHED) return true;
  if (snSr(s) != W5500_SR_CLOSED) { cmd(s, W5500_CR_CLOSE); delay(2); }
  snMr(s, W5500_MR_SOCK_TCP);
  snPort(s, localPort);
  snDipr(s, dst);
  snDport(s, dstPort);
  cmd(s, W5500_CR_OPEN);
  if (snSr(s) != W5500_SR_INIT) { SOCK_FAIL(s); return false; }
  cmd(s, W5500_CR_CONNECT);
  uint32_t t0 = millis();
  while (true) {
    uint8_t sr = snSr(s);
    if (sr == W5500_SR_ESTABLISHED) return true;
    if (snIr(s) & W5500_IR_TIMEOUT) { snIrClear(s, W5500_IR_TIMEOUT); SOCK_FAIL(s); return false; }
    if (sr == W5500_SR_CLOSED) { SOCK_FAIL(s); return false; }
    if (millis() - t0 > 1500) { cmd(s, W5500_CR_CLOSE); SOCK_FAIL(s); return false; }
    delay(2);
  }
}

bool W5500Drv::tcpConnected(uint8_t s) {
  uint8_t sr = snSr(s);
  return sr == W5500_SR_ESTABLISHED || sr == W5500_SR_CLOSE_WAIT;
}

void W5500Drv::tcpDisconnect(uint8_t s) {
  if (snSr(s) == W5500_SR_CLOSED) return;
  cmd(s, W5500_CR_DISCON);
  uint32_t t0 = millis();
  while (snSr(s) != W5500_SR_CLOSED && snSr(s) != W5500_SR_INIT && millis() - t0 < 200) delay(1);
  if (snSr(s) != W5500_SR_CLOSED) tcpClose(s);
  snIrClear(s, W5500_IR_ALL);
}

void W5500Drv::tcpClose(uint8_t s) {
  cmd(s, W5500_CR_CLOSE);
  snIrClear(s, W5500_IR_ALL);
}

// -------------------------------------------------------------------- 收发 ---
uint16_t W5500Drv::send(uint8_t s, const uint8_t *data, uint16_t len, uint32_t timeoutMs) {
  uint16_t done = 0;
  const uint16_t bufMax = snTxBufKb(s) * 1024u;
  uint32_t t0 = millis();
  while (done < len) {
    if (!tcpConnected(s) && snSr(s) != W5500_SR_UDP) return done;
    uint16_t chunk = len - done;
    if (chunk > bufMax) chunk = bufMax;
    // 等发送缓冲空出 chunk 字节
    while (snTxFsr(s) < chunk) {
      if (!tcpConnected(s)) return done;
      if (millis() - t0 > timeoutMs) return done;
      yield();
    }
    uint16_t wr = read16(W5500_S_TX_WR, W5500_BSB_SOCKET(s));
    writeBurst(wr, W5500_BSB_TXBUF(s), data + done, chunk);
    write16(W5500_S_TX_WR, W5500_BSB_SOCKET(s), (uint16_t)(wr + chunk));  // 16bit 自然回绕
    cmd(s, W5500_CR_SEND);
    // 等 SENDOK（流水线保护：不等就会覆盖还没发出去的数据）
    uint32_t t1 = millis();
    while (!(snIr(s) & W5500_IR_SENDOK)) {
      if (millis() - t1 > timeoutMs) { snIrClear(s, W5500_IR_ALL); return done + chunk; }
      if (!tcpConnected(s)) break;
      yield();
    }
    snIrClear(s, W5500_IR_SENDOK);
    done += chunk;
    t0 = millis();
  }
  return done;
}

uint16_t W5500Drv::sendP(uint8_t s, const uint8_t *progh, uint16_t len, uint32_t timeoutMs) {
  uint8_t tmp[256];
  uint16_t done = 0;
  while (done < len) {
    uint16_t n = len - done; if (n > sizeof(tmp)) n = sizeof(tmp);
    for (uint16_t i = 0; i < n; i++) tmp[i] = pgm_read_byte(progh + done + i);
    uint16_t w = send(s, tmp, n, timeoutMs);
    done += w;
    if (w < n) break;
  }
  return done;
}

uint16_t W5500Drv::recv(uint8_t s, uint8_t *data, uint16_t maxlen) {
  uint16_t rsr = snRxRsr(s);
  if (!rsr) return 0;
  uint16_t n = rsr < maxlen ? rsr : maxlen;
  uint16_t rd = read16(W5500_S_RX_RD, W5500_BSB_SOCKET(s));
  readBurst(rd, W5500_BSB_RXBUF(s), data, n);
  write16(W5500_S_RX_RD, W5500_BSB_SOCKET(s), (uint16_t)(rd + n));
  cmd(s, W5500_CR_RECV);
  snIrClear(s, W5500_IR_RECV);
  return n;
}

void W5500Drv::rxAdvance(uint8_t s, uint16_t len) {
  uint16_t rd = read16(W5500_S_RX_RD, W5500_BSB_SOCKET(s));
  write16(W5500_S_RX_RD, W5500_BSB_SOCKET(s), (uint16_t)(rd + len));
  cmd(s, W5500_CR_RECV);
}

bool W5500Drv::udpStart(uint8_t s, uint16_t port) {
  if (snSr(s) == W5500_SR_UDP) return true;
  if (snSr(s) != W5500_SR_CLOSED) { cmd(s, W5500_CR_CLOSE); delay(2); }
  snMr(s, W5500_MR_SOCK_UDP);
  snPort(s, port);
  cmd(s, W5500_CR_OPEN);
  uint32_t t0 = millis();
  while (snSr(s) != W5500_SR_UDP && millis() - t0 < 200) delay(1);
  return snSr(s) == W5500_SR_UDP;
}

bool W5500Drv::udpSend(uint8_t s, const Ip4 &dst, uint16_t dport, const uint8_t *d, uint16_t len) {
  if (snSr(s) != W5500_SR_UDP) return false;
  snDipr(s, dst);
  snDport(s, dport);
  return send(s, d, len, 200) == len;
}

uint16_t W5500Drv::udpRecv(uint8_t s, uint8_t *d, uint16_t cap, Ip4 *src, uint16_t *sport) {
  if (snRxRsr(s) == 0) return 0;
  uint16_t n = recv(s, d, cap);
  if (src)   *src = snSrcIp(s);
  if (sport) *sport = snSrcPort(s);
  return n;
}

// ------------------------------------------------------------------- 诊断 ---
const char *W5500Drv::srName(uint8_t sr) {
  switch (sr) {
    case W5500_SR_CLOSED: return "CLOSED";
    case W5500_SR_INIT: return "INIT";
    case W5500_SR_LISTEN: return "LISTEN";
    case W5500_SR_SYNSENT: return "SYNSENT";
    case W5500_SR_SYNRECV: return "SYNRECV";
    case W5500_SR_ESTABLISHED: return "ESTAB";
    case W5500_SR_FIN_WAIT: return "FINWAIT";
    case W5500_SR_CLOSING: return "CLOSING";
    case W5500_SR_TIME_WAIT: return "TIMEWAIT";
    case W5500_SR_CLOSE_WAIT: return "CLOSEWAIT";
    case W5500_SR_LAST_ACK: return "LASTACK";
    case W5500_SR_UDP: return "UDP";
    case W5500_SR_IPRAW: return "IPRAW";
    case W5500_SR_MACRAW: return "MACRAW";
    case W5500_SR_PPPOE: return "PPPOE";
    default: return "?";
  }
}

void W5500Drv::dumpState(Stream &sp) {
  sp.print(F("W5500 ver=0x")); sp.print(version(), HEX);
  sp.print(F(" link=")); sp.print(linkUp() ? 1 : 0);
  sp.print(F(" phy=0x")); sp.println(read8(W5500_R_PHYCFGR, W5500_BSB_COMMON), HEX);
  for (uint8_t s = 0; s < W5500_SOCK_NUM; s++) {
    sp.print(F(" sn")); if (s < 10) sp.print('0'); sp.print(s);
    sp.print(F(" sr=")); sp.print(srName(snSr(s)));
    sp.print(F(" port=")); sp.print(snPort(s));
    sp.print(F(" ir=0x")); sp.print(snIr(s), HEX);
    sp.print(F(" rsr=")); sp.print(snRxRsr(s));
    sp.print(F(" fsr=")); sp.println(snTxFsr(s));
  }
}
