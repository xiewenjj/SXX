// ============================================================================
//  net.cpp — socket 池 + HTTP + WebSocket + UDP + Modbus 主站原语
//  见 net.h 的角色/线程约定
// ============================================================================
#include "net.h"
#include "config.h"
#include "storage.h"
#include "modbus.h"
#include "arm.h"
#include "teach.h"
#if CFG_WEBUI_EMBED
#include "webui.h"          // 由 tools/mkwebui.py 从 webui/ 生成
#endif
#include <string.h>
#include <strings.h>
#include <stdlib.h>

// --------------------------------------------------------------- SHA1 --------
static const uint32_t K1[] = {0x5A827999, 0x6ED9EBA1, 0x8F1BBCDC, 0xCA62C1D6};
#define ROL(v,b) (((v) << (b)) | ((v) >> (32 - (b))))
void sha1(const uint8_t *msg, size_t len, uint8_t out[20]) {
  uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
  uint64_t bits = (uint64_t)len * 8;
  size_t off = 0;
  uint8_t blk[64];
  while (off + 64 <= len) { memcpy(blk, msg + off, 64); off += 64; }   // 下面统一处理
  off = 0;
  auto compress = [&](const uint8_t *b) {
    uint32_t w[80];
    for (int i = 0; i < 16; i++) w[i] = ((uint32_t)b[4*i] << 24) | ((uint32_t)b[4*i+1] << 16) | ((uint32_t)b[4*i+2] << 8) | b[4*i+3];
    for (int i = 16; i < 80; i++) w[i] = ROL(w[i-3] ^ w[i-8] ^ w[i-14] ^ w[i-16], 1);
    uint32_t a=h[0],bb=h[1],c=h[2],d=h[3],e=h[4];
    for (int i = 0; i < 80; i++) {
      uint32_t f, k;
      if (i < 20) { f = (bb & c) | (~bb & d); k = K1[0]; }
      else if (i < 40) { f = bb ^ c ^ d; k = K1[1]; }
      else if (i < 60) { f = (bb & c) | (bb & d) | (c & d); k = K1[2]; }
      else { f = bb ^ c ^ d; k = K1[3]; }
      uint32_t t = ROL(a, 5) + f + e + k + w[i];
      e = d; d = c; c = ROL(bb, 30); bb = a; a = t;
    }
    h[0]+=a; h[1]+=bb; h[2]+=c; h[3]+=d; h[4]+=e;
  };
  while (off + 64 <= len) { compress(msg + off); off += 64; }
  // 尾部填充
  size_t rem = len - off;
  memcpy(blk, msg + off, rem);
  blk[rem++] = 0x80;
  if (rem > 56) { while (rem < 64) blk[rem++] = 0; compress(blk); rem = 0; }
  while (rem < 56) blk[rem++] = 0;
  for (int i = 0; i < 8; i++) blk[56 + i] = (uint8_t)(bits >> (56 - 8 * i));
  compress(blk);
  for (int i = 0; i < 5; i++) { out[4*i] = h[i]>>24; out[4*i+1] = h[i]>>16; out[4*i+2] = h[i]>>8; out[4*i+3] = h[i]; }
}
static const char B64C[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
size_t b64enc(const uint8_t *in, size_t n, char *out, size_t cap) {
  size_t o = 0;
  for (size_t i = 0; i + 2 < n; i += 3) {
    uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i+1] << 8) | in[i+2];
    if (o + 4 >= cap) return o;
    out[o++] = B64C[(v >> 18) & 63]; out[o++] = B64C[(v >> 12) & 63]; out[o++] = B64C[(v >> 6) & 63]; out[o++] = B64C[v & 63];
  }
  size_t r = n - (n / 3) * 3;
  if (r) {
    uint32_t v = (uint32_t)in[n - r] << 16;
    if (r == 2) v |= (uint32_t)in[n - 1] << 8;
    if (o + 4 >= cap) return o;
    out[o++] = B64C[(v >> 18) & 63]; out[o++] = B64C[(v >> 12) & 63];
    out[o++] = r == 2 ? B64C[(v >> 6) & 63] : '=';
    out[o++] = '=';
  }
  out[o] = 0;
  return o;
}

// ------------------------------------------------------------------ socket ---
#define RXCAP 320
#define TXCAP 260
struct SockCtx {
  uint8_t sn; Role role;
  uint8_t rx[RXCAP + 1]; uint16_t rxN;   // +1：解析时要在校验末尾补 '\0'
  uint8_t tx[TXCAP];             // RAM 待发（Modbus 应答 / WS 控制帧）
  uint16_t txN;
  bool     ws;                   // 已升级为 WebSocket
  // PROGMEM 流式发送（网页）
  const char *pgSrc; uint32_t pgOff, pgLen; char pgHdr[192]; uint8_t pgHdrSent;
  uint8_t  httpPhase;            // 0 空闲 1 收请求 2 发数据 3 完成
  uint32_t lastAct;
  int      chan;                 // ACP 逻辑通道号，-1 表示不是 ACP 通道
};
static SockCtx SC[W5500_MAX_SOCK];

// 由 acp.cpp / modbus.cpp 提供
const char* mbModeName();
const char* snStr();
static void urlDecode(const char *in, char *out, int cap);
static uint8_t s_u;              // UDP 专用
static void (*s_acpFn)(int, const char*, int) = nullptr;
static uint32_t s_lastDiscover = 0;

static void ctxReset(SockCtx &c) { c.rxN = 0; c.txN = 0; c.ws = false; c.pgSrc = nullptr; c.pgOff = c.pgLen = 0; c.pgHdrSent = 0; c.httpPhase = 0; }

void netSetAcpHandler(void (*fn)(int, const char*, int)) { s_acpFn = fn; }

// ---------------------------------------------------------------- 初始化 -----
static uint8_t s_mac[6] = { CFG_MAC_BYTES };
static Ip4 s_ip, s_gw, s_mask, s_dns;

void netInit() {
  memset(SC, 0, sizeof(SC));
  s_ip = ipFromU32((uint32_t)S.ip[0]<<24 | (uint32_t)S.ip[1]<<16 | (uint32_t)S.ip[2]<<8 | S.ip[3]);
  s_gw = ipFromU32((uint32_t)S.gw[0]<<24 | (uint32_t)S.gw[1]<<16 | (uint32_t)S.gw[2]<<8 | S.gw[3]);
  s_mask = ipFromU32((uint32_t)S.mask[0]<<24 | (uint32_t)S.mask[1]<<16 | (uint32_t)S.mask[2]<<8 | S.mask[3]);
  s_dns = ipFromU32((uint32_t)S.dns[0]<<24 | (uint32_t)S.dns[1]<<16 | (uint32_t)S.dns[2]<<8 | S.dns[3]);
  if (!w55.begin()) { Serial.println(F("!! W5500 认不到：查 SCLK/MISO/MOSI/SCS 与 3V3")); return; }
  w55.setNetwork(s_ip, s_gw, s_mask, s_mac, s_dns, S.useDhcp != 0);
  Serial.printf("W5500 ok ver=0x%02X spi=%uHz ip=%d.%d.%d.%d\n", w55.version(), w55.spiHz(), s_ip.b[0], s_ip.b[1], s_ip.b[2], s_ip.b[3]);

  SC[0] = { SOCK_MB_SLAVE0, R_MBS }; SC[0].chan = -1;
  SC[1] = { SOCK_MB_SLAVE1, R_MBS }; SC[1].chan = -1;
  SC[2] = { SOCK_HTTP0, R_WS };  SC[2].chan = CH_WS0;
  SC[3] = { SOCK_HTTP1, R_WS };  SC[3].chan = CH_WS1;
  SC[4] = { SOCK_ACP, R_ACP };  SC[4].chan = CH_ACP;
  SC[5] = { SOCK_MB_MASTER, R_MBM }; SC[5].chan = -1;
  SC[6] = { SOCK_UDP, R_UDP };  SC[6].chan = -1;
  SC[7] = { SOCK_ACP_REV, R_REV }; SC[7].chan = CH_REV;
  s_u = SOCK_UDP;

  for (auto &c : SC) ctxReset(c);
}

bool netLinkUp() { return w55.present() && w55.linkUp(); }

// -------------------------------------------------------- 发送（非阻塞）-----
static bool flushTx(SockCtx &c) {
  if (!c.txN) return true;
  if (!w55.tcpConnected(c.sn)) { c.txN = 0; return true; }
  uint16_t n = w55.send(c.sn, c.tx, c.txN, 60);
  if (n >= c.txN) { c.txN = 0; return true; }
  memmove(c.tx, c.tx + n, c.txN - n);
  c.txN -= n;
  return false;
}
static bool queueTx(SockCtx &c, const uint8_t *d, uint16_t n) {
  if (n > TXCAP) n = TXCAP;
  if (c.txN + n > TXCAP) { if (!flushTx(c)) return false; }
  memcpy(c.tx + c.txN, d, n); c.txN += n;
  return true;
}

// WS 文本帧发送（payload ≤ 1400 用两次 send，避免大缓冲）
static bool wsSend(SockCtx &c, const uint8_t *payload, uint16_t n) {
  if (!w55.tcpConnected(c.sn)) return false;
  uint8_t h[4]; int hl = 0;
  h[hl++] = 0x81;                                   // FIN + text
  if (n < 126) h[hl++] = (uint8_t)n;
  else { h[hl++] = 126; h[hl++] = n >> 8; h[hl++] = n & 0xFF; }
  if (!queueTx(c, h, hl)) return false;
  return queueTx(c, payload, n);
}

bool netAcpSendBuf(int chan, const uint8_t *d, int len) {
  if (chan < 0 || chan >= CH_MAX) return false;
  for (auto &c : SC) {
    if (c.chan != chan) continue;
    if (c.ws) return wsSend(c, d, (uint16_t)len);
    return queueTx(c, d, (uint16_t)len);
  }
  return false;
}
bool netAcpSend(int chan, const char *line) {
  static char tmp[260];
  int n = strlen(line);
  if (n > 250) n = 250;
  memcpy(tmp, line, n); tmp[n++] = '\r'; tmp[n++] = '\n';
  return netAcpSendBuf(chan, (uint8_t*)tmp, n);
}
bool netChanOpen(int chan) {
  for (auto &c : SC) if (c.chan == chan && w55.tcpConnected(c.sn)) return true;
  return false;
}
int netActiveChannels() { int n = 0; for (int i = 0; i < CH_MAX; i++) if (netChanOpen(i)) n++; return n; }
uint32_t netWsConnCount() { uint32_t n = 0; for (auto &c : SC) if (c.role == R_WS && c.ws && w55.tcpConnected(c.sn)) n++; return n; }

// ------------------------------------------------------------ HTTP/WS 服务 ---
static const char* mimeFor(const char *path) {
  if (!strcmp(path, "/") || !strcmp(path, "/index.html")) return "text/html; charset=utf-8";
  const char *d = strrchr(path, '.');
  if (!d) return "text/plain";
  if (!strcmp(d, ".html")) return "text/html; charset=utf-8";
  if (!strcmp(d, ".js"))  return "application/javascript";
  if (!strcmp(d, ".css")) return "text/css";
  if (!strcmp(d, ".json")) return "application/json";
  if (!strcmp(d, ".svg")) return "image/svg+xml";
  if (!strcmp(d, ".png")) return "image/png";
  if (!strcmp(d, ".ico")) return "image/x-icon";
  return "text/plain";
}
static bool hdrHas(const char *buf, const char *name) {
  return strcasestr(buf, name) != nullptr;
}
static bool hdrValue(const char *buf, const char *name, char *out, int cap) {
  const char *p = strcasestr(buf, name);
  if (!p) return false;
  p += strlen(name);
  while (*p == ':' || *p == ' ') p++;
  int i = 0;
  while (*p && *p != '\r' && *p != '\n' && i < cap - 1) out[i++] = *p++;
  out[i] = 0;
  while (i > 0 && (out[i-1] == ' ' || out[i-1] == '\t')) out[--i] = 0;
  return true;
}

// 查找内嵌资源（webui.h 提供）
#if CFG_WEBUI_EMBED
static const WebRes* findRes(const char *path) {
  char p[64];
  if (!strcmp(path, "/") || !path[0]) strcpy(p, "/index.html");
  else { strncpy(p, path, 62); p[62] = 0; }
  char *q = strchr(p, '?'); if (q) *q = 0;
  return webui_find(p);
}
#endif

static void httpStart(SockCtx &c, const char *req) {
  char path[64];
  const char *sp1 = strchr(req, ' ');
  if (!sp1) return;
  sp1++;
  const char *sp2 = strchr(sp1, ' ');
  if (!sp2) return;
  int L = sp2 - sp1; if (L > 62) L = 62;
  memcpy(path, sp1, L); path[L] = 0;

  // WebSocket 升级
#if CFG_WS_ENABLE
  if (!strcmp(path, "/ws") && hdrHas(req, "upgrade") && hdrHas(req, "websocket")) {
    char key[80] = {0};
    if (hdrValue(req, "sec-websocket-key", key, sizeof(key))) {
      char cat[128]; snprintf(cat, sizeof(cat), "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", key);
      uint8_t dg[20]; sha1((const uint8_t*)cat, strlen(cat), dg);
      char acc[40]; b64enc(dg, 20, acc, sizeof(acc));
      char rsp[200];
      int n = snprintf(rsp, sizeof(rsp),
        "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
        "Sec-WebSocket-Accept: %s\r\nSec-WebSocket-Protocol: acp\r\n\r\n", acc);
      queueTx(c, (uint8_t*)rsp, n);
      c.ws = true; c.rxN = 0; c.httpPhase = 0;
      teachEmitEvent(250, "WebSocket 已连接");
      return;
    }
  }
#endif
  if (strstr(req, "POST") == req && !strncmp(path, "/api", 4)) {   // 允许 POST /api?cmd=... 简化集成
    // 直接把 ? 后面的命令当一行 ACP 执行（body 不解析）
    char *q = strchr(path, '?');
    if (q) { const char *v = q + 1; if (!strncmp(v, "cmd=", 4) && s_acpFn && c.chan >= 0) { char dec[120]; urlDecode(v + 4, dec, sizeof(dec)); s_acpFn(c.chan, dec, strlen(dec)); } }
    const char *r = "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOK\r\n";
    queueTx(c, (const uint8_t*)r, strlen(r));
    c.httpPhase = 3;
    return;
  }
#if CFG_WEBUI_EMBED
  const WebRes *r = findRes(path);
  if (r) {
    snprintf(c.pgHdr, sizeof(c.pgHdr),
             "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %lu\r\n"
             "Connection: keep-alive\r\nCache-Control: no-cache\r\nX-Frame-Options: SAMEORIGIN\r\n\r\n",
             r->type ? r->type : mimeFor(r->path), (unsigned long)r->len);
    c.pgSrc = r->data; c.pgOff = 0; c.pgLen = r->len; c.pgHdrSent = 0; c.httpPhase = 2;
    return;
  }
#endif
  if (!strcmp(path, "/favicon.ico") || !strcmp(path, "/robots.txt")) {   // 省 flash
    const char *r = "HTTP/1.1 204 No Content\r\nConnection: keep-alive\r\n\r\n";
    queueTx(c, (const uint8_t*)r, strlen(r));
    c.httpPhase = 3;
    return;
  }
  const char *nf = "HTTP/1.1 404 Not Found\r\nContent-Type: text/plain; charset=utf-8\r\nConnection: keep-alive\r\n\r\n404: 没有这个文件（用 tools/mkwebui.py 重新生成内嵌网页）\r\n";
  queueTx(c, (const uint8_t*)nf, strlen(nf));
  c.httpPhase = 3;
}
static void httpPump(SockCtx &c) {                    // 每拍最多推 1 KB，保证不饿死别的 socket
  if (c.httpPhase != 2 || !c.pgSrc) return;
  if (!c.pgHdrSent) {
    if (!queueTx(c, (uint8_t*)c.pgHdr, strlen(c.pgHdr))) return;
    c.pgHdrSent = 1;
  }
  if (c.pgOff >= c.pgLen) { c.httpPhase = 0; c.pgSrc = nullptr; return; }
  uint32_t n = c.pgLen - c.pgOff; if (n > 1024) n = 1024;
  // 直接把 PROGMEM 数据写进 W5500 TX 缓冲（不经过 c.tx）
  if (w55.snTxFsr(c.sn) < n) { flushTx(c); return; }
  w55.sendP(c.sn, (const uint8_t*)(c.pgSrc + c.pgOff), (uint16_t)n, 200);
  c.pgOff += n;
  flushTx(c);
}

// WS 帧解析（只处理单帧文本；掩码必解）
static void wsFeed(SockCtx &c, const uint8_t *d, uint16_t n) {
  if (n < 2) return;
  uint8_t op = d[0] & 0x0F;
  bool masked = (d[1] & 0x80) != 0;
  uint16_t len = d[1] & 0x7F;
  uint16_t p = 2;
  if (len == 126) { if (n < 4) return; len = ((uint16_t)d[2] << 8) | d[3]; p = 4; }
  else if (len == 127) { return; }                   // 上位机不会发这么大的单帧
  uint8_t mk[4] = {0};
  if (masked) { if (n < p + 4) return; memcpy(mk, d + p, 4); p += 4; }
  if (n < p + len) return;                            // 不完整（rx 已累积，这里不丢：等下一拍）
  if (op == 0x8) { w55.tcpDisconnect(c.sn); return; } // close
  if (op == 0x9) {                                     // ping → pong
    uint8_t po[2 + 64]; po[0] = 0x8A; po[1] = len > 64 ? 64 : (uint8_t)len;
    for (int i = 0; i < po[1]; i++) po[2 + i] = masked ? (uint8_t)(d[p+i] ^ mk[i & 3]) : d[p+i];
    queueTx(c, po, 2 + po[1]);
    return;
  }
  if (op != 0x1 && op != 0x2) return;
  static char line[260];
  uint16_t L = len; if (L > sizeof(line) - 1) L = sizeof(line) - 1;
  for (uint16_t i = 0; i < L; i++) line[i] = (char)(masked ? (d[p+i] ^ mk[i & 3]) : d[p+i]);
  line[L] = 0;
  if (s_acpFn && c.chan >= 0) {                       // 一条帧里可能有多行
    char *st = line;
    while (*st) {
      char *nl = strpbrk(st, "\r\n");
      int n2 = nl ? (int)(nl - st) : (int)strlen(st);
      if (n2 > 0) { line[n2] = 0; s_acpFn(c.chan, st, n2); if (n2 == 0) break; }
      if (!nl) break;
      st = nl + 1;
      while (*st == '\r' || *st == '\n') st++;
    }
  }
}

// ---------------------------------------------------------------- ACP/TCP ----
static void acpFeed(SockCtx &c, const uint8_t *d, uint16_t n) {
  if (c.rxN + n > RXCAP) c.rxN = 0;
  memcpy(c.rx + c.rxN, d, n); c.rxN += n;
  uint16_t i = 0;
  while (i < c.rxN) {
    uint8_t ch = c.rx[i];
    if (ch == '\n') {
      c.rx[i] = 0;
      if (s_acpFn && c.chan >= 0 && i > 0) {
        // 去掉行尾 \r
        int L = i; while (L > 0 && c.rx[L-1] == '\r') { c.rx[L-1] = 0; L--; }
        if (L > 0) s_acpFn(c.chan, (char*)c.rx, L);
      }
      i++;
      memmove(c.rx, c.rx + i, c.rxN - i);
      c.rxN -= i; i = 0;
      continue;
    }
    if (ch == '\r') { i++; continue; }
    i++;
  }
  if (c.rxN >= RXCAP - 1) c.rxN = 0;
}

// ------------------------------------------------------------ Modbus 从站 ----
static void mbsFeed(SockCtx &c, const uint8_t *d, uint16_t n) {
  if (c.rxN + n > RXCAP) c.rxN = 0;                   // 超长（异常流量）→ 丢弃重来
  memcpy(c.rx + c.rxN, d, n); c.rxN += n;
  while (c.rxN >= 8) {
    uint16_t alen = ((uint16_t)c.rx[4] << 8) | c.rx[5];
    uint16_t need = 6 + alen;
    if (alen < 2 || need > RXCAP) { c.rxN = 0; break; }
    if (c.rxN < need) break;
    uint8_t rsp[TXCAP];
    int rn = mbServerHandle(c.rx, need, rsp, sizeof(rsp));
    if (rn > 0) queueTx(c, rsp, (uint16_t)rn);
    memmove(c.rx, c.rx + need, c.rxN - need);
    c.rxN -= need;
  }
}

// ------------------------------------------------------------------- UDP -----
static void udpFeed() {
  uint8_t buf[200]; Ip4 src; uint16_t sport;
  int n = w55.udpRecv(s_u, buf, sizeof(buf) - 1, &src, &sport);
  if (n <= 0) return;
  buf[n] = 0;
  if (strstr((char*)buf, "ARP Discover") || strstr((char*)buf, "DISCOVER")) {
    char line[160];
    snprintf(line, sizeof(line), "ARP %s ip=%d.%d.%d.%d sn=%s port=%d ver=%s mode=%s\r\n",
             FW_NAME, s_ip.b[0], s_ip.b[1], s_ip.b[2], s_ip.b[3], snStr(), PORT_ACP, FW_VERSION, mbModeName());
    w55.udpSend(s_u, src, sport, (const uint8_t*)line, strlen(line));
    s_lastDiscover = millis();
  } else if (s_acpFn && !strncmp((char*)buf, "ACP ", 4)) {
    s_acpFn(CH_ACP, (char*)buf + 4, n - 4);            // UDP 只发不改（广播安全）
  }
}

// -------------------------------------------------------- 主站原语（PLC）----
bool netMbOpen() {
  if (!netLinkUp()) return false;
  Ip4 plc = ipFromU32((uint32_t)S.plcIp[0]<<24 | (uint32_t)S.plcIp[1]<<16 | (uint32_t)S.plcIp[2]<<8 | S.plcIp[3]);
  if (plc.b[0] == 0) return false;
  uint8_t sr = w55.state(SOCK_MB_MASTER);
  if (sr == W5500_SR_ESTABLISHED) return true;
  if (sr != W5500_SR_CLOSED) { w55.tcpClose(SOCK_MB_MASTER); return false; }
  static uint32_t nxt = 0;
  if (millis() < nxt) return false;
  nxt = millis() + 1000;                               // 1 秒内最多尝试一次连接
  return w55.tcpClientStart(SOCK_MB_MASTER, 1024 + (uint16_t)(millis() & 0x3FF), plc, S.plcPort);
}
int netMbSendFrame(const uint8_t *adu, int len) {
  if (!w55.tcpConnected(SOCK_MB_MASTER)) return 0;
  return (int)w55.send(SOCK_MB_MASTER, adu, (uint16_t)len, S.mbTimeoutMs);
}
int netMbRecvFrame(uint8_t *buf, int cap, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (w55.snRxRsr(SOCK_MB_MASTER) >= 8) {
      uint8_t h[8];
      w55.recv(SOCK_MB_MASTER, h, 8);
      uint16_t alen = ((uint16_t)h[4] << 8) | h[5];
      uint16_t total = 6 + alen;
      if (total > cap) total = cap;
      memcpy(buf, h, 8);
      uint16_t got = 8;
      while (got < total) {
        uint32_t t1 = millis();
        while (w55.snRxRsr(SOCK_MB_MASTER) == 0 && millis() - t1 < 200) { if (!w55.tcpConnected(SOCK_MB_MASTER)) return 0; yield(); }
        int n = w55.recv(SOCK_MB_MASTER, buf + got, total - got);
        if (n <= 0) break;
        got += n;
      }
      return got;
    }
    if (!w55.tcpConnected(SOCK_MB_MASTER)) return 0;
    yield();
  }
  return 0;
}
void netMbDrop() { if (w55.state(SOCK_MB_MASTER) != W5500_SR_CLOSED) w55.tcpClose(SOCK_MB_MASTER); }

// ------------------------------------------------------------- 服务循环 ------
static void ensureListener(SockCtx &c) {
  uint8_t sr = w55.state(c.sn);
  if (sr == W5500_SR_LISTEN || sr == W5500_SR_ESTABLISHED || sr == W5500_SR_SYNSENT ||
      sr == W5500_SR_SYNRECV || sr == W5500_SR_INIT) return;
  uint16_t port = (c.role == R_MBS) ? S.portModbus : (c.role == R_WS) ? S.portHttp : S.portAcp;
  if (sr != W5500_SR_CLOSED) w55.tcpClose(c.sn);
  w55.tcpServerStart(c.sn, port);
  ctxReset(c);
}

void netService() {
  if (!w55.present()) return;
  for (auto &c : SC) {
    if (c.role == R_UDP || c.role == R_NONE) continue;
    if (c.role == R_MBM) continue;                     // 主站由 mbMasterTick 驱动
    if (c.role == R_REV) {                             // 反向 ACP：主动连上位机
      if (!S.portAcpRev) continue;
      if (w55.state(c.sn) == W5500_SR_CLOSED) {
        static uint32_t nx = 0;
        if (millis() > nx) {
          nx = millis() + 3000;
          Ip4 host = ipFromU32((uint32_t)S.gw[0]<<24 | (uint32_t)S.gw[1]<<16 | (uint32_t)S.gw[2]<<8 | S.gw[3]);
          w55.tcpClientStart(c.sn, 5000, host, S.portAcpRev);
        }
      }
    } else ensureListener(c);

    if (!w55.tcpConnected(c.sn)) {
      // 对端关闭或半开：清一次状态，等下一轮重新 LISTEN
      if (w55.state(c.sn) == W5500_SR_CLOSE_WAIT || w55.state(c.sn) == W5500_SR_LAST_ACK) {
        flushTx(c);
        w55.tcpDisconnect(c.sn);
      }
      continue;
    }
    c.lastAct = millis();
    // 收
    uint16_t rsr = w55.snRxRsr(c.sn);
    if (rsr) {
      uint8_t tmp[128];
      uint16_t n = w55.recv(c.sn, tmp, rsr > sizeof(tmp) ? sizeof(tmp) : rsr);
      if (n) {
        if (c.ws) {
          // WS 帧可能跨两次 recv → 先攒进 rx
          if (c.rxN + n > RXCAP) c.rxN = 0;
          memcpy(c.rx + c.rxN, tmp, n); c.rxN += n;
          uint16_t used = 0;
          while (used + 2 <= c.rxN) {
            uint16_t hl = 2;
            uint16_t ln = c.rx[used + 1] & 0x7F;
            if (ln == 126) { if (used + 4 > c.rxN) break; hl = 4; ln = ((uint16_t)c.rx[used+2] << 8) | c.rx[used+3]; }
            bool msk = (c.rx[used + 1] & 0x80) != 0;
            if (msk) hl += 4;
            if (used + hl + ln > c.rxN) break;                    // 还没收全
            wsFeed(c, c.rx + used, hl + ln);
            used += hl + ln;
          }
          if (used) { memmove(c.rx, c.rx + used, c.rxN - used); c.rxN -= used; }
        } else if (c.role == R_WS) {
          // HTTP：攒到 \r\n\r\n 再处理
          if (c.rxN + n > RXCAP) c.rxN = 0;
          memcpy(c.rx + c.rxN, tmp, n); c.rxN += n;
          if (!hdrHas((char*)c.rx, "\r\n\r\n") ) { /* 头没收到就继续攒 */ }
          else { c.rx[c.rxN] = 0; httpStart(c, (char*)c.rx); c.rxN = 0; c.httpPhase = c.httpPhase ? c.httpPhase : 0; }
        } else if (c.role == R_MBS) mbsFeed(c, tmp, n);
        else acpFeed(c, tmp, n);
      }
    }
    if (c.role == R_WS && !c.ws) { /* HTTP 请求可能带 body（上传程序走 ACP/WS，不用 POST body）*/ }
    httpPump(c);
    flushTx(c);
  }
  udpFeed();
  if (w55.state(s_u) != W5500_SR_UDP) w55.udpStart(s_u, PORT_UDP_DISCOVERY);
}

void netStats(char *buf, int cap) {
  uint32_t spi = w55.spiHz();
  snprintf(buf, cap, "NET ip=%d.%d.%d.%d gw=%d.%d.%d.%d mask=%d.%d.%d.%d dhcp=%s link=%s spi=%u.%uMHz ws=%u",
           s_ip.b[0], s_ip.b[1], s_ip.b[2], s_ip.b[3], s_gw.b[0], s_gw.b[1], s_gw.b[2], s_gw.b[3],
           s_mask.b[0], s_mask.b[1], s_mask.b[2], s_mask.b[3],
           S.useDhcp ? "ON" : "OFF", netLinkUp() ? "UP" : "DOWN", (unsigned)(spi/1000000), (unsigned)((spi/100000)%10),
           netWsConnCount());
  for (uint8_t i = 0; i < W5500_MAX_SOCK; i++) {
    char t[24];
    snprintf(t, sizeof(t), " sn%d=%s", i, w55.srName(w55.state(i)));
    if ((int)(strlen(buf) + strlen(t)) < cap - 1) strcat(buf, t);
  }
}
void netForceCloseAll() { for (auto &c : SC) if (c.role != R_NONE) w55.tcpClose(c.sn); }

void netUdpBroadcast(const char *line) {              // 向子网广播口发一次心跳
  if (w55.state(s_u) != W5500_SR_UDP) return;
  int n = strlen(line);
  if (n > 150) n = 150;
  Ip4 bc{ s_ip.b[0], s_ip.b[1], s_ip.b[2], 255 };      // 子网定向广播
  w55.udpSend(s_u, bc, PORT_UDP_DISCOVERY, (const uint8_t*)line, (uint16_t)n);
}

// URL 解码（POST /api?cmd= 用）
static void urlDecode(const char *in, char *out, int cap) {
  int o = 0;
  for (int i = 0; in[i] && o < cap - 1; i++) {
    if (in[i] == '+') out[o++] = ' ';
    else if (in[i] == '%' && in[i+1] && in[i+2]) {
      auto hv = [](char c) -> int { return (c >= '0' && c <= '9') ? c - '0' : (tolower(c) >= 'a' && tolower(c) <= 'f') ? tolower(c) - 'a' + 10 : 0; };
      out[o++] = (char)(hv(in[i+1]) * 16 + hv(in[i+2])); i += 2;
    } else out[o++] = in[i];
  }
  out[o] = 0;
}
