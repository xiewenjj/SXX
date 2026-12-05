// ============================================================================
//  acp.cpp — ACP 命令分发 + 监视推送 + 事件环形队列 + 通讯看门狗
//  命令表见 docs/02_ACP文本协议.md（改名/加参数必须两边同步）
// ============================================================================
#include "acp.h"
#include "net.h"
#include "arm.h"
#include "teach.h"
#include "modbus.h"
#include "pca9685.h"
#include "kinematics.h"
#include "storage.h"
#include <string.h>
#include <strings.h>
#include <stdarg.h>

static const char* g_piNameForAcp();
uint32_t mbAgeMs();

// ------------------------------------------------------------------ 输出 -----
static char s_out[512];
static void outf(int chan, const char *fmt, ...) {
  va_list ap; va_start(ap, fmt);
  vsnprintf(s_out, sizeof(s_out), fmt, ap);
  va_end(ap);
  netAcpSend(chan, s_out);
}
static void ok(int chan) { netAcpSend(chan, "OK"); }
static void err(int chan, int code, const char *t) { outf(chan, "ERR %d %s", code, t ? t : ""); }

// ---------------------------------------------------------------- 事件队列 ---
struct Ev { uint32_t seq, ms; uint8_t code; char text[100]; };
static Ev  EV[CFG_LOG_RING];
static int evW = 0;
static uint32_t evSeq = 0;
static uint8_t evOn[CH_MAX] = {0};
static uint8_t monOn[CH_MAX] = {0};
static uint32_t monPeriod = 1000 / CFG_MONITOR_HZ;
static uint32_t monT = 0;
static char    s_sn[16];

const char* snStr() {
  if (!s_sn[0]) {
    uint8_t mac[6] = { CFG_MAC_BYTES };
    snprintf(s_sn, sizeof(s_sn), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  }
  return s_sn;
}
const char* mbModeName() {
  switch (mbMode()) { case MBM_SLAVE: return "SLAVE"; case MBM_ARM: return "ARM"; case MBM_HOST: return "HOST"; default: return "OFF"; }
}

void acpEvent(uint8_t code, const char *text) {
  Ev &e = EV[evW];
  e.seq = ++evSeq; e.ms = millis(); e.code = code;
  strncpy(e.text, text ? text : "", sizeof(e.text) - 1);
  e.text[sizeof(e.text) - 1] = 0;
  evW = (evW + 1) % CFG_LOG_RING;
  for (int ch = 0; ch < CH_MAX; ch++)
    if (evOn[ch] && netChanOpen(ch)) outf(ch, "EVT %lu %d %s", (unsigned long)e.seq, e.code, e.text);
}

// ---------------------------------------------------------------- 看门狗 -----
static uint32_t s_lastAct = 0;
static bool     s_wdogTrip = false;
void acpResetWdog() { s_lastAct = millis(); s_wdogTrip = false; }
bool wdogTripped() { return s_wdogTrip; }
uint32_t wdogLeftMs() {
  if (!S.comTimeoutMs) return 0xFFFFFFFFu;
  uint32_t used = millis() - s_lastAct;
  return used >= S.comTimeoutMs ? 0 : S.comTimeoutMs - used;
}
static void wdogCheck() {
  if (!S.comTimeoutMs) return;
  if (netActiveChannels() == 0 && mbMode() != MBM_ARM) return;     // 没人连着 → 不动作（现场常拔网线调试）
  if (millis() - s_lastAct > S.comTimeoutMs && !s_wdogTrip) {
    s_wdogTrip = true;
    if (arm.busy()) arm.stopMotion();
    acpEvent(260, "通讯看门狗超时：已冻结运动（重连即恢复）");
  }
}

// --------------------------------------------------------------- 参数工具 ----
struct AcpArgs { char tk[12][32]; int n; };
static void split(const char *line, int len, AcpArgs &A) {
  A.n = 0;
  int i = 0;
  while (i < len && A.n < 12) {
    while (i < len && (line[i] == ' ' || line[i] == '\t')) i++;
    if (i >= len) break;
    int st = i;
    while (i < len && line[i] != ' ' && line[i] != '\t') i++;
    int L = i - st; if (L > 31) L = 31;
    memcpy(A.tk[A.n], line + st, L); A.tk[A.n][L] = 0;
    A.n++;
  }
}
static const char* P(AcpArgs &A, int k) { return k < A.n ? A.tk[k] : ""; }
static long  N(AcpArgs &A, int k, long dflt = 0) { const char *s = P(A, k); return (s && *s) ? strtol(s, nullptr, 0) : dflt; }
static bool  hasComma(const char *s) { return strchr(s, ',') != nullptr; }
// "1,2,3" 或 "5" → 数组
static int parseList(const char *s, int32_t *v, int max) {
  char tmp[128]; strncpy(tmp, s, 127); tmp[127] = 0;
  int n = 0; char *q = strtok(tmp, ",");
  while (q && n < max) { v[n++] = atoi(q); q = strtok(nullptr, ","); }
  return n;
}
// 5 个角度（度）→ int16 0.1°，"-" 表示不动该轴
static bool parseAngles(const char *s, int16_t *out10, uint8_t *mask) {
  char tmp[128]; strncpy(tmp, s, 127); tmp[127] = 0;
  int n = 0; char *q = strtok(tmp, ",");
  arm.getAng(out10);
  while (q && n < N_AXIS) {
    if (strcmp(q, "-") && strcmp(q, "*")) out10[n] = (int16_t)lroundf(atof(q) * 10.0f);
    *mask |= (uint8_t)(1 << n);
    n++; q = strtok(nullptr, ",");
  }
  return n > 0;
}
// 区名 + 习惯/0 基地址（ACP 专用：返回 fc + 0 基地址 + 区字符）
static bool acpArea(const char *s, uint8_t &fc, char &kind) {
  if (!s || !*s) return false;
  if (!strcasecmp(s, "COIL") || !strcasecmp(s, "0X") || !strcasecmp(s, "C"))  { fc = FC_RD_COIL;  kind = 'C'; return true; }
  if (!strcasecmp(s, "DISC") || !strcasecmp(s, "1X") || !strcasecmp(s, "D"))  { fc = FC_RD_DISC;  kind = 'D'; return true; }
  if (!strcasecmp(s, "HR")   || !strcasecmp(s, "4X") || !strcasecmp(s, "H"))  { fc = FC_RD_HOLD;  kind = 'H'; return true; }
  if (!strcasecmp(s, "IR")   || !strcasecmp(s, "INPUT") || !strcasecmp(s, "3X") || !strcasecmp(s, "I")) { fc = FC_RD_INPUT; kind = 'I'; return true; }
  return false;
}
static uint16_t acpAddr(const char *s, char kind) {
  if (!s || !*s) return 0;
  if (*s == 'Z' || *s == 'z') return (uint16_t)atoi(s + 1);
  long v = atol(s);
  if (kind == 'H') return v >= 40001 ? (uint16_t)(v - 40001) : (uint16_t)v;
  if (kind == 'I') return v >= 30001 ? (uint16_t)(v - 30001) : (uint16_t)v;
  if (kind == 'D') return v >= 10001 ? (uint16_t)(v - 10001) : (uint16_t)v;
  return v >= 1 ? (uint16_t)(v - 1) : (uint16_t)v;                       // COIL: 00001 → 0
}

// ---------------------------------------------------------------- 程序上传 ---
static char     s_ing[PRG_MAX_BYTES + 2];
static int      s_ingLines = 0;
static uint32_t s_ingN = 0;
static int      s_ingOwner = -1;
static char     s_ingName[16] = {0};

static void statusLine(int chan, const char *tag) {
  int16_t a[N_AXIS], us[N_AXIS];
  arm.getAng(a); arm.getUs(us);
  int16_t t[N_AXIS]; arm.getAng(t);
  Pose p; kin.forward(t, p);
  uint32_t im = mbInMask(), om = mbOutMask();
  char di[34], dout[34];
  for (int i = 0; i < 32; i++) { di[i] = (im & (1u << (31 - i))) ? '1' : '0'; dout[i] = (om & (1u << (31 - i))) ? '1' : '0'; }
  di[32] = 0; dout[32] = 0;
  outf(chan, "%s run=%s servo=%d mode=%s alarm=%d line=%u/%u prg=%s pct=%u "
             "j=%.1f,%.1f,%.1f,%.1f,%.1f cart=%.1f,%.1f,%.1f,%.1f us=%d,%d,%d,%d,%d "
             "t=%lu wdog=%d plcAge=%d di=%s do=%s",
       tag, teachRunField(), arm.servoOn() ? 1 : 0,
       S.ctrlMode ? "AUTO" : "MANUAL", arm.alarmCode(),
       teachCurLine(), teachCurTotal(), g_piNameForAcp(),
       arm.movePct(),
       a[0] / 10.0, a[1] / 10.0, a[2] / 10.0, a[3] / 10.0, a[4] / 10.0,
       p.x, p.y, p.z, p.a,
       us[0], us[1], us[2], us[3], us[4],
       (unsigned long)millis(),
       S.comTimeoutMs ? (int)wdogLeftMs() : -1,
       (mbMode() == MBM_SLAVE || mbMode() == MBM_OFF) ? -1 : (int)mbAgeMs(),
       di, dout);
}

// PrgInfo 里没有对外可见的名字，这里给一个安全取值
static const char* g_piNameForAcp() { static char n[16]; PrgInfo pi; prgInfoGet(pi); strncpy(n, pi.name, 15); n[15] = 0; return n[0] ? n : (char*)"-"; }

// ---------------------------------------------------------------- CFG 表 -----
struct CfgKey { const char *key; const char *help; };
static void cfgEmitOne(int chan, const char *k) {
  #define EM(fmt, key, help, ...) outf(chan, "CFGK %s " fmt " |%s", key, help);
  if (!strcmp(k, "net.ip"))       outf(chan, "CFGK net.ip %d.%d.%d.%d |静态 IP");
  else if (!strcmp(k, "net.gw"))  outf(chan, "CFGK net.gw %d.%d.%d.%d |网关");
  else if (!strcmp(k, "net.mask")) outf(chan, "CFGK net.mask %d.%d.%d.%d |子网掩码");
  else if (!strcmp(k, "net.dhcp")) outf(chan, "CFGK net.dhcp %d |1=DHCP(本工程默认静态, 见 docs/01)");
  else if (!strcmp(k, "net.host")) outf(chan, "CFGK net.host %s |主机名", S.hostname);
  else if (!strcmp(k, "net.portAcpRev")) outf(chan, "CFGK net.portAcpRev %d |0=不反向连上位机");
  else if (!strcmp(k, "mb.mode"))  outf(chan, "CFGK mb.mode %s |SLAVE/ARM/HOST/OFF");
  else if (!strcmp(k, "mb.plcIp")) outf(chan, "CFGK mb.plcIp %d.%d.%d.%d |PLC 地址");
  else if (!strcmp(k, "mb.plcPort")) outf(chan, "CFGK mb.plcPort %d |PLC 端口");
  else if (!strcmp(k, "mb.unit"))  outf(chan, "CFGK mb.unit %d |单元号");
  else if (!strcmp(k, "mb.period")) outf(chan, "CFGK mb.period %d |主站轮询 ms");
  else if (!strcmp(k, "mb.timeout")) outf(chan, "CFGK mb.timeout %d |应答超时 ms");
  else if (!strcmp(k, "mb.retry")) outf(chan, "CFGK mb.retry %d |重试次数");
  else if (!strcmp(k, "mb.comTimeout")) outf(chan, "CFGK mb.comTimeout %d |通讯看门狗 ms(0=关)");
  else if (!strcmp(k, "mb.mapInCoil"))  outf(chan, "CFGK mb.mapInCoil %d |-1 禁用");
  else if (!strcmp(k, "mb.mapOutCoil")) outf(chan, "CFGK mb.mapOutCoil %d |-1 禁用");
  else if (!strcmp(k, "mb.mapExtIr"))   outf(chan, "CFGK mb.mapExtIr %d |-1 禁用");
  else if (!strcmp(k, "mb.mapWHr"))     outf(chan, "CFGK mb.mapWHr %d |-1 禁用");
  else if (!strcmp(k, "mb.mapRHr"))     outf(chan, "CFGK mb.mapRHr %d |-1 禁用");
  else if (!strcmp(k, "mb.mapDi"))      outf(chan, "CFGK mb.mapDi %d |-1 禁用");
  else if (!strcmp(k, "mov.speed"))     outf(chan, "CFGK mov.speed %d |全局速度 %%");
  else if (!strcmp(k, "mov.accel"))     outf(chan, "CFGK mov.accel %d |加减速档 1..10");
  else if (!strcmp(k, "mov.settle"))    outf(chan, "CFGK mov.settle %d |到位判定附加延时 ms");
  else if (!strcmp(k, "mov.arrivalBit"))outf(chan, "CFGK mov.arrivalBit %d |舵机驱动器 ARR 接的 IN 位, 255=不用");
  else if (!strcmp(k, "mov.interlockBit"))outf(chan, "CFGK mov.interlockBit %d |允许运行的 IN 位, 255=不启用");
  else if (!strcmp(k, "mov.ctrlMode"))  outf(chan, "CFGK mov.ctrlMode %d |0=ACP 1=角度 2=µs 3=count 4=笛卡尔");
  else if (!strcmp(k, "mov.servoOnBoot")) outf(chan, "CFGK mov.servoOnBoot %d |上电自动使能(建议 0)");
  else if (!strcmp(k, "kin.L1"))        outf(chan, "CFGK kin.L1 %.1f |大臂 mm");
  else if (!strcmp(k, "kin.L2"))        outf(chan, "CFGK kin.L2 %.1f |小臂 mm");
  else if (!strcmp(k, "kin.L3"))        outf(chan, "CFGK kin.L3 %.1f |腕→法兰 mm");
  else if (!strcmp(k, "kin.H"))         outf(chan, "CFGK kin.H %.1f |肩高 mm");
  else if (!strcmp(k, "kin.R"))         outf(chan, "CFGK kin.R %.1f |底座偏心 mm");
  else if (!strcmp(k, "kin.safeZ"))     outf(chan, "CFGK kin.safeZ %.1f |MOVL 最低高度 mm");
  else if (!strcmp(k, "kin.elbow"))     outf(chan, "CFGK kin.elbow %d |逆解肘上/肘下");
  else if (!strcmp(k, "grip.closeUs"))  outf(chan, "CFGK grip.closeUs %d |夹爪闭合脉宽");
  else if (!strcmp(k, "grip.openUs"))   outf(chan, "CFGK grip.openUs %d |夹爪张开脉宽");
  else if (!strcmp(k, "grip.isAxis5"))  outf(chan, "CFGK grip.isAxis5 %d |1=J5 当夹爪 0=法兰回转");
  else if (!strcmp(k, "tch.waitbAction")) outf(chan, "CFGK tch.waitbAction %d |0=报警 1=忽略 2=跳E 3=重试");
  else if (!strcmp(k, "tch.hsoAutoClr"))  outf(chan, "CFGK tch.hsoAutoClr %d |HSO 完成后自动复位输出");
  else if (!strcmp(k, "tch.allowMbRaw"))  outf(chan, "CFGK tch.allowMbRaw %d |允许 MBRAW");
  else if (!strcmp(k, "tch.prgId"))       outf(chan, "CFGK tch.prgId %d |当前程序号");
  else if (!strcmp(k, "ext.base"))  outf(chan, "CFGK ext.base %d |EXTFOLLOW 中位 µs");
  else if (!strcmp(k, "ext.scale")) outf(chan, "CFGK ext.scale %d |EXTFOLLOW 增益(千分)");
  else if (!strncmp(k, "ax", 2) && strlen(k) > 3 && k[2] >= '1' && k[2] <= '5') {
    int a = k[2] - '1'; const char *f = strchr(k, '.') + 1;
    if (!strcmp(f, "usMin"))   outf(chan, "CFGK %s %d |标定下限 µs", k, S.ax[a].usMin);
    else if (!strcmp(f, "usMax")) outf(chan, "CFGK %s %d |标定上限 µs", k, S.ax[a].usMax);
    else if (!strcmp(f, "angMin")) outf(chan, "CFGK %s %.1f |下限角度", k, S.ax[a].angAtMin / 10.0);
    else if (!strcmp(f, "angMax")) outf(chan, "CFGK %s %.1f |上限角度", k, S.ax[a].angAtMax / 10.0);
    else if (!strcmp(f, "softLo")) outf(chan, "CFGK %s %.1f |软限位低", k, S.ax[a].softLo / 10.0);
    else if (!strcmp(f, "softHi")) outf(chan, "CFGK %s %.1f |软限位高", k, S.ax[a].softHi / 10.0);
    else if (!strcmp(f, "dir"))    outf(chan, "CFGK %s %d |方向", k, S.ax[a].dir);
    else if (!strcmp(f, "speed"))  outf(chan, "CFGK %s %.1f |最大速度 °/s", k, S.ax[a].speedMax / 10.0);
    else if (!strcmp(f, "jog"))    outf(chan, "CFGK %s %.1f |点动速度 °/s", k, S.ax[a].jogSpeed / 10.0);
    else if (!strcmp(f, "home"))   outf(chan, "CFGK %s %.1f |回零角度", k, S.ax[a].homeAng / 10.0);
    else if (!strcmp(f, "ch"))     outf(chan, "CFGK %s %d |PCA9685 通道", k, CFG_CH_OF_AXIS[a]);
    else outf(chan, "ERR 90 未知配置项 %s", k);
  } else outf(chan, "ERR 90 未知配置项 %s", k);
}
static bool cfgSetOne(const char *k, const char *v) {
  long lv = strtol(v, nullptr, 0); float fv = atof(v);
  #define IS(x) (!strcmp(k, x))
  if (IS("mov.speed") && lv >= 1 && lv <= 100) S.globalSpeedPct = (int16_t)lv;
  else if (IS("mov.accel") && lv >= 1 && lv <= 10) S.accelLevel = (uint8_t)lv;
  else if (IS("mov.settle") && lv >= 0 && lv < 5000) S.settleMs = (uint16_t)lv;
  else if (IS("mov.arrivalBit") && lv < 256) S.arrivalBit = (uint8_t)lv;
  else if (IS("mov.interlockBit") && lv < 256) S.interlockBit = (uint8_t)lv;
  else if (IS("mov.ctrlMode") && lv <= 4) S.ctrlMode = (uint8_t)lv;
  else if (IS("mov.servoOnBoot") && lv <= 1) S.servoOnBoot = (uint8_t)lv;
  else if (IS("mb.period") && lv >= 10 && lv < 5000) S.mbPeriodMs = (uint16_t)lv;
  else if (IS("mb.timeout") && lv >= 50 && lv < 10000) S.mbTimeoutMs = (uint16_t)lv;
  else if (IS("mb.retry") && lv <= 10) S.mbRetry = (uint16_t)lv;
  else if (IS("mb.unit") && lv >= 0 && lv < 248) S.mbUnit = (uint8_t)lv;
  else if (IS("mb.comTimeout") && lv < 60000) S.comTimeoutMs = (uint16_t)lv;
  else if (IS("mb.plcPort") && lv > 0 && lv < 65536) S.plcPort = (uint16_t)lv;
  else if (IS("net.portAcpRev") && lv < 65536) S.portAcpRev = (uint16_t)lv;
  else if (IS("kin.L1") && fv > 1) S.L1 = fv;
  else if (IS("kin.L2") && fv > 1) S.L2 = fv;
  else if (IS("kin.L3") && fv >= 0) S.L3 = fv;
  else if (IS("kin.H")) S.shoulderH = fv;
  else if (IS("kin.R")) S.baseR = fv;
  else if (IS("kin.safeZ")) S.safeZ = fv;
  else if (IS("kin.elbow") && lv <= 1) S.ikElbow = (uint8_t)lv;
  else if (IS("grip.closeUs") && lv > 200 && lv < 3000) S.gripCloseUs = (int16_t)lv;
  else if (IS("grip.openUs") && lv > 200 && lv < 3000) S.gripOpenUs = (int16_t)lv;
  else if (IS("grip.isAxis5") && lv <= 1) S.gripIsAxis5 = (uint8_t)lv;
  else if (IS("tch.waitbAction") && lv <= 3) S.waitbAction = (uint8_t)lv;
  else if (IS("tch.hsoAutoClr") && lv <= 1) S.hsoAutoClr = (uint8_t)lv;
  else if (IS("tch.allowMbRaw") && lv <= 1) S.allowMbRaw = (uint8_t)lv;
  else if (IS("tch.prgId") && lv < N_PRG) S.prgId = (uint8_t)lv;
  else if (IS("ext.base") && lv > 200 && lv < 3000) S.extFollowUsBase = (int16_t)lv;
  else if (IS("ext.scale") && lv > 0 && lv < 20000) S.extFollowUsScale = (int16_t)lv;
  else if (IS("mb.mapInCoil"))  S.mapInCoil = (int16_t)lv;
  else if (IS("mb.mapOutCoil")) S.mapOutCoil = (int16_t)lv;
  else if (IS("mb.mapExtIr"))   S.mapExtIr = (int16_t)lv;
  else if (IS("mb.mapWHr"))     S.mapWHr = (int16_t)lv;
  else if (IS("mb.mapRHr"))     S.mapRHr = (int16_t)lv;
  else if (IS("mb.mapDi"))      S.mapDi = (int16_t)lv;
  else if (!strncmp(k, "ax", 2) && k[2] >= '1' && k[2] <= '5' && strchr(k, '.')) {
    int a = k[2] - '1'; const char *f = strchr(k, '.') + 1;
    if      (!strcmp(f, "usMin"))  { if (lv < 300 || lv > 3000) return false; S.ax[a].usMin = (int16_t)lv; }
    else if (!strcmp(f, "usMax"))  { if (lv < 300 || lv > 3000) return false; S.ax[a].usMax = (int16_t)lv; }
    else if (!strcmp(f, "angMin")) S.ax[a].angAtMin = (int16_t)lroundf(fv * 10);
    else if (!strcmp(f, "angMax")) S.ax[a].angAtMax = (int16_t)lroundf(fv * 10);
    else if (!strcmp(f, "softLo")) S.ax[a].softLo = (int16_t)lroundf(fv * 10);
    else if (!strcmp(f, "softHi")) S.ax[a].softHi = (int16_t)lroundf(fv * 10);
    else if (!strcmp(f, "dir"))    S.ax[a].dir = (lv < 0) ? -1 : 1;
    else if (!strcmp(f, "speed"))  S.ax[a].speedMax = (int16_t)lroundf(fv * 10);
    else if (!strcmp(f, "jog"))    S.ax[a].jogSpeed = (int16_t)lroundf(fv * 10);
    else if (!strcmp(f, "home"))   S.ax[a].homeAng = (int16_t)lroundf(fv * 10);
    else return false;
    arm.applyCalibToAng();
  }
  else if (IS("net.ip"))  { sscanf(v, "%hhd.%hhd.%hhd.%hhd", &S.ip[0], &S.ip[1], &S.ip[2], &S.ip[3]); return true; }
  else if (IS("net.gw"))  { sscanf(v, "%hhd.%hhd.%hhd.%hhd", &S.gw[0], &S.gw[1], &S.gw[2], &S.gw[3]); return true; }
  else if (IS("net.mask")){ sscanf(v, "%hhd.%hhd.%hhd.%hhd", &S.mask[0], &S.mask[1], &S.mask[2], &S.mask[3]); return true; }
  else if (IS("net.dhcp")) { S.useDhcp = (uint8_t)lv; return true; }
  else if (IS("net.host")) { strncpy(S.hostname, v, sizeof(S.hostname) - 1); return true; }
  else if (IS("mb.plcIp")) { sscanf(v, "%hhd.%hhd.%hhd.%hhd", &S.plcIp[0], &S.plcIp[1], &S.plcIp[2], &S.plcIp[3]); return true; }
  else if (IS("mb.mode"))  { uint8_t m = MBM_SLAVE;
                             if (!strcasecmp(v, "ARM")) m = MBM_ARM; else if (!strcasecmp(v, "HOST")) m = MBM_HOST;
                             else if (!strcasecmp(v, "OFF")) m = MBM_OFF; else if (!strcasecmp(v, "SLAVE")) m = MBM_SLAVE;
                             else return false;
                             mbSetMode(m); return true; }
  else return false;
  #undef IS
  return true;
}
static const char* CFG_KEYS[] = {
  "net.ip","net.gw","net.mask","net.dhcp","net.host","net.portAcpRev",
  "mb.mode","mb.plcIp","mb.plcPort","mb.unit","mb.period","mb.timeout","mb.retry","mb.comTimeout",
  "mb.mapInCoil","mb.mapOutCoil","mb.mapExtIr","mb.mapWHr","mb.mapRHr","mb.mapDi",
  "mov.speed","mov.accel","mov.settle","mov.arrivalBit","mov.interlockBit","mov.ctrlMode","mov.servoOnBoot",
  "kin.L1","kin.L2","kin.L3","kin.H","kin.R","kin.safeZ","kin.elbow",
  "grip.closeUs","grip.openUs","grip.isAxis5",
  "tch.waitbAction","tch.hsoAutoClr","tch.allowMbRaw","tch.prgId",
  "ext.base","ext.scale",
  "ax1.ch","ax1.usMin","ax1.usMax","ax1.angMin","ax1.angMax","ax1.softLo","ax1.softHi","ax1.dir","ax1.speed","ax1.jog","ax1.home",
  "ax2.ch","ax2.usMin","ax2.usMax","ax2.angMin","ax2.angMax","ax2.softLo","ax2.softHi","ax2.dir","ax2.speed","ax2.jog","ax2.home",
  "ax3.ch","ax3.usMin","ax3.usMax","ax3.angMin","ax3.angMax","ax3.softLo","ax3.softHi","ax3.dir","ax3.speed","ax3.jog","ax3.home",
  "ax4.ch","ax4.usMin","ax4.usMax","ax4.angMin","ax4.angMax","ax4.softLo","ax4.softHi","ax4.dir","ax4.speed","ax4.jog","ax4.home",
  "ax5.ch","ax5.usMin","ax5.usMax","ax5.angMin","ax5.angMax","ax5.softLo","ax5.softHi","ax5.dir","ax5.speed","ax5.jog","ax5.home",
  nullptr
};

static int ptAllocOrFind(const char *name) {
  int i = ptFind(name);
  if (i >= 0) return i;
  for (int k = 0; k < N_PT; k++) if (!S.ptUsed[k]) return k;      // 用空位
  for (int k = 0; k < N_PT; k++) if (!strcasecmp(PTS[k].name, name)) return k;  // 默认名 P1..P32
  return -1;
}

// ---------------------------------------------------------------- 分发 -------
void acpLine(int chan, const char *line, int len) {
  while (len && (line[len-1] == '\r' || line[len-1] == '\n')) len--;
  AcpArgs A; split(line, len, A);
  if (!A.n) return;
  acpResetWdog();
  const char *c0 = A.tk[0];

  // =============== 程序上传模式：所有行都当源码收下 ===============
  if (s_ingOwner == chan) {
    if (!strcasecmp(c0, "END.")) { outf(chan, "OK bytes=%lu lines=%d", (unsigned long)s_ingN, s_ingLines); s_ingOwner = -1; return; }
    if (!strcasecmp(c0, "PRG") && !strcasecmp(P(A,1), "ABORT")) { s_ingOwner = -1; s_ingN = 0; ok(chan); return; }
    if (s_ingN + len + 2 < PRG_MAX_BYTES) {
      memcpy(s_ing + s_ingN, line, len); s_ingN += len; s_ing[s_ingN++] = '\n';
      if (len < 200) s_ingLines++;
    } else outf(chan, "ERR 30 程序太长(>%u)", (unsigned)PRG_MAX_BYTES);
    return;
  }

  // ================== 身份 / 状态 ==================
  if (!strcasecmp(c0, "HELLO") || !strcasecmp(c0, "VER") || !strcasecmp(c0, "INFO")) {
    outf(chan, "INFO arm=%s ver=%s sn=%s build=%s mode=%s link=%s fw=%s",
         FW_NAME, FW_VERSION, snStr(), FW_BUILD, mbModeName(), netLinkUp() ? "UP" : "DOWN", FW_VERSION_STRING);
    ok(chan);
  } else if (!strcasecmp(c0, "NET")) {
    char b[220]; netStats(b, sizeof(b));
    netAcpSend(chan, b); ok(chan);
  } else if (!strcasecmp(c0, "STA") || !strcasecmp(c0, "STATUS")) {
    statusLine(chan, "STA"); ok(chan);
  } else if (!strcasecmp(c0, "MON")) {
    if (!strcasecmp(P(A,1), "STOP")) { monOn[chan % CH_MAX] = 0; ok(chan); }
    else { monOn[chan % CH_MAX] = 1; long hz = N(A, 1, CFG_MONITOR_HZ);
           if (strcasecmp(P(A,1), "START") == 0) hz = N(A, 2, CFG_MONITOR_HZ);
           if (hz < 1) hz = 1; if (hz > 20) hz = 20;
           monPeriod = 1000 / (uint32_t)hz; ok(chan); }
  } else if (!strcasecmp(c0, "EVT")) {
    evOn[chan % CH_MAX] = strcasecmp(P(A,1), "OFF") ? 1 : 0; ok(chan);
  } else if (!strcasecmp(c0, "REBOOT")) {
    ok(chan); delay(60); ESP.restart();
  } else if (!strcasecmp(c0, "WDT")) {
    long ms = N(A, 1, 3000); if (ms < 0 || ms > 60000) { err(chan, 90, "范围 0..60000"); return; }
    S.comTimeoutMs = (uint16_t)ms; acpResetWdog(); ok(chan);
  } else if (!strcasecmp(c0, "PING")) {
    ok(chan);

  // ================== 运动 ==================
  } else if (!strcasecmp(c0, "SERVO")) {
    bool on = strcmp(P(A,1), "0") != 0;
    uint8_t why = 0;
    if (arm.setServo(on, &why)) ok(chan);
    else err(chan, why ? (int)why : 60, on ? "使能被拒绝" : "断使能失败");
  } else if (!strcasecmp(c0, "ESTOP")) {
    if (!strcasecmp(P(A,1), "CLR")) { arm.clearEstop(); ok(chan); }
    else { arm.tripEstop(ALM_ESTOP); ok(chan); }
  } else if (!strcasecmp(c0, "MODE")) {
    const char *m = P(A,1);
    if (!strcasecmp(m, "AUTO")) S.ctrlMode = 1;
    else if (!strcasecmp(m, "MANUAL")) S.ctrlMode = 0;
    else if (!strcasecmp(m, "TEACH")) S.ctrlMode = 0;
    else { err(chan, 90, "MODE AUTO|MANUAL|TEACH"); return; }
    ok(chan);
  } else if (!strcasecmp(c0, "SPEED")) {
    long v = N(A,1,50); if (v < 1 || v > 100) { err(chan, 90, "1..100"); return; }
    arm.setGlobalSpeed((uint8_t)v); ok(chan);
  } else if (!strcasecmp(c0, "ACCEL")) {
    long v = N(A,1,5); if (v < 1 || v > 10) { err(chan, 90, "1..10"); return; }
    S.accelLevel = (uint8_t)v; ok(chan);
  } else if (!strcasecmp(c0, "JOG")) {
    long ax = N(A,1,0); long dir = N(A,2,0); long sp = N(A,3,0);
    if (ax < 1 || ax > N_AXIS) { err(chan, 90, "轴号 1..5"); return; }
    if (dir > 1) dir = 1; if (dir < -1) dir = -1;
    if (!arm.jog((uint8_t)ax, (int8_t)dir, (uint8_t)sp)) { err(chan, 60, "点动被拒绝(未使能/报警/超限)"); return; }
    ok(chan);
  } else if (!strcasecmp(c0, "JNT") || !strcasecmp(c0, "MOVEJ")) {
    int16_t a10[N_AXIS]; uint8_t mask = 0;
    if (!parseAngles(P(A,1), a10, &mask)) { err(chan, 90, "要给 5 个角度(逗号分隔, - 表示不动)"); return; }
    long v = N(A,2,-1);
    if (!arm.moveAng(a10, mask, v < 0 ? 40 : (uint16_t)v, 0)) err(chan, arm.alarmCode() == ALM_LIMIT ? 22 : 60, arm.alarmText());
    else ok(chan);
  } else if (!strcasecmp(c0, "POS") || !strcasecmp(c0, "MOVEL")) {
    float x = (float)atof(P(A,1)), y = (float)atof(P(A,2)), z = (float)atof(P(A,3)), a = (float)atof(P(A,4));
    Pose p{ x, y, z, a };
    if (!arm.moveLinePose(p, (uint16_t)N(A,5,30), 0)) err(chan, arm.alarmCode() == ALM_IK_FAIL ? 21 : 22, arm.alarmText());
    else ok(chan);
  } else if (!strcasecmp(c0, "GRIP")) {
    if (!strcasecmp(P(A,1), "CLR")) { outf(chan, "GRIP state=%s pct=%d", mbGetBit(ZN_OUT, 3) ? "OPEN" : "CLOSE", 0); ok(chan); return; }
    long pct = N(A,1,0); if (pct < 0 || pct > 100) { err(chan, 90, "0..100"); return; }
    int us = S.gripCloseUs + (S.gripOpenUs - S.gripCloseUs) * (int)pct / 100;
    int16_t cur[N_AXIS], t[N_AXIS]; arm.getUs(cur);
    for (int i = 0; i < N_AXIS; i++) t[i] = cur[i];
    t[N_AXIS-1] = (int16_t)us;
    if (!arm.moveUs(t, (uint8_t)(1 << (N_AXIS-1)), (uint16_t)N(A,2,60), 0)) err(chan, 60, arm.alarmText());
    else ok(chan);
  } else if (!strcasecmp(c0, "HOME")) {
    if (!arm.home((uint16_t)N(A,1,30))) err(chan, 60, "回零被拒绝(未使能/报警/联锁)");
    else ok(chan);
  } else if (!strcasecmp(c0, "ALARM")) {
    if (!strcasecmp(P(A,1), "CLR")) { arm.clearAlarm(); ok(chan); return; }
    if (arm.alarmCode()) outf(chan, "ALARM code=%d text=%s", arm.alarmCode(), arm.alarmText());
    else netAcpSend(chan, "ALARM none");
    ok(chan);
  } else if (!strcasecmp(c0, "LOG")) {
    long n = N(A,1,10); if (n > CFG_LOG_RING) n = CFG_LOG_RING;
    for (long i = 0; i < n; i++) {
      int idx = (evW - 1 - i + CFG_LOG_RING * 2) % CFG_LOG_RING;
      outf(chan, "LOGT %lu %lu %d %s", (unsigned long)EV[idx].seq, (unsigned long)EV[idx].ms, EV[idx].code, EV[idx].text);
    }
    ok(chan);

  // ================== 点位 ==================
  } else if (!strcasecmp(c0, "PT")) {
    const char *sub = P(A,1);
    if (!strcasecmp(sub, "LIST")) {
      char names[N_PT * 14]; names[0] = 0; int cnt = 0;
      for (int i = 0; i < N_PT; i++) if (S.ptUsed[i]) { if (cnt) strncat(names, ",", sizeof(names)-strlen(names)-1);
        strncat(names, PTS[i].name, sizeof(names)-strlen(names)-1); cnt++; }
      outf(chan, "PTN n=%d names=%s", cnt, names); ok(chan);
    } else if (!strcasecmp(sub, "GET")) {
      int i = ptFind(P(A,2));
      if (i < 0) { err(chan, 32, "点位不存在"); return; }
      int16_t a[N_AXIS]; for (int k = 0; k < N_AXIS; k++) a[k] = arm.angFromUs((uint8_t)k, PTS[i].us[k]);
      outf(chan, "PT %s=%.1f,%.1f,%.1f,%.1f,%.1f us=%d,%d,%d,%d,%d v=%d note=%s",
           PTS[i].name, a[0]/10.0, a[1]/10.0, a[2]/10.0, a[3]/10.0, a[4]/10.0,
           PTS[i].us[0], PTS[i].us[1], PTS[i].us[2], PTS[i].us[3], PTS[i].us[4], PTS[i].v, PTS[i].note);
      ok(chan);
    } else if (!strcasecmp(sub, "SAVE")) {
      int i = ptAllocOrFind(P(A,2));
      if (i < 0) { err(chan, 32, "点位区已满(32)"); return; }
      int16_t us[N_AXIS]; arm.getUs(us);
      if (!ptSaveUs(i, P(A,2), us)) { err(chan, 32, "保存失败(重名或区满)"); return; }
      ptSaveAll();
      outf(chan, "OK name=%s idx=%d", PTS[i].name, i + 1);
    } else if (!strcasecmp(sub, "DEL")) {
      int i = ptFind(P(A,2)); if (i < 0) { err(chan, 32, "点位不存在"); return; }
      ptDelete(i); ptSaveAll(); ok(chan);
    } else if (!strcasecmp(sub, "CLR")) { for (int i = 0; i < N_PT; i++) ptDelete(i); ptSaveAll(); ok(chan); }
    else if (!strcasecmp(sub, "NOTE")) {
      int i = ptFind(P(A,2)); if (i < 0) { err(chan, 32, "点位不存在"); return; }
      strncpy(PTS[i].note, line + (P(A,2) - line) + strlen(P(A,2)) + 7, sizeof(PTS[i].note) - 1);
      ptSaveAll(); ok(chan);
    } else if (!strcasecmp(sub, "SET")) {                 // PT SET 名 J1,J2,...,J5 [v]
      int i = ptFind(P(A,2));
      int16_t a[N_AXIS]; uint8_t mk = 0;
      if (i < 0) i = ptAllocOrFind(P(A,2));
      if (i < 0) { err(chan, 32, "无法建点位(区满)"); return; }
      if (P(A,3)[0]) {
        parseAngles(P(A,3), a, &mk);
        int16_t us[N_AXIS];
        for (int k = 0; k < N_AXIS; k++) us[k] = mk & (1 << k) ? arm.usFromAng((uint8_t)k, a[k]) : PTS[i].us[k];
        ptSet(i, us, P(A,2)[0] ? P(A,2) : PTS[i].name, (uint16_t)N(A,4, PTS[i].v ? PTS[i].v : 30));
        ptSaveAll();
      }
      outf(chan, "OK idx=%d name=%s", i + 1, PTS[i].name);
    } else err(chan, 90, "PT LIST|GET|SAVE|SET|DEL|CLR|NOTE");

  // ================== 程序 ==================
  } else if (!strcasecmp(c0, "PRG")) {
    const char *sub = P(A,1);
    if (!strcasecmp(sub, "LIST")) {
      char b[128]; int n = prgList(b, sizeof(b));
      outf(chan, "PRGS n=%d names=%s", n, b); ok(chan);
    } else if (!strcasecmp(sub, "GET")) {
      char buf[PRG_MAX_BYTES + 2];
      int n = prgRead(P(A,2), buf, sizeof(buf));
      if (n < 0) { err(chan, 31, "程序不存在"); return; }
      int lines = 0; uint32_t i = 0;
      while (i < (uint32_t)n && lines < 400) {
        uint32_t st = i; while (i < (uint32_t)n && buf[i] != '\n') i++;
        buf[i] = 0; outf(chan, "L%d %s", ++lines, buf + st); if (i < (uint32_t)n) i++;
      }
      outf(chan, "OK lines=%d", lines);
    } else if (!strcasecmp(sub, "BEGIN")) {
      s_ingN = 0; s_ingLines = 0; s_ingOwner = chan;
      strncpy(s_ingName, P(A,2), 15); s_ingName[15] = 0;
      if (!s_ingName[0]) { s_ingOwner = -1; err(chan, 30, "要给程序名"); return; }
      netAcpSend(chan, "OK");                             // 之后进入收源码模式
    } else if (!strcasecmp(sub, "COMMIT")) {
      int el = 0; char e[64] = {0};
      if (!s_ingN) { err(chan, 30, "缓冲为空"); return; }
      if (!prgValidate(s_ing, s_ingN, &el, e, sizeof(e))) { outf(chan, "ERR 30 line=%d %s", el, e); return; }
      if (!prgWrite(s_ingName, s_ing, (uint16_t)s_ingN)) { err(chan, 30, "写入失败(文件系统?)"); return; }
      S.prgId = 0;
      for (int i = 0; i < N_PRG; i++) if (!strcasecmp(S.prgName[i], s_ingName)) S.prgId = i;
      if (S.prgId == 0 && strcasecmp(S.prgName[0], s_ingName)) {
        for (int i = 0; i < N_PRG; i++) if (!S.prgName[i][0]) { strncpy(S.prgName[i], s_ingName, 11); S.prgId = i; break; }
      }
      cfgSave();
      outf(chan, "OK name=%s bytes=%lu", s_ingName, (unsigned long)s_ingN);
    } else if (!strcasecmp(sub, "ABORT")) { s_ingOwner = -1; s_ingN = 0; ok(chan); }
    else if (!strcasecmp(sub, "LOAD")) {
      char e[64] = {0}; int el = 0;
      if (!prgLoadName(P(A,2), e, sizeof(e))) { outf(chan, "ERR 30 %s", e); return; }
      ok(chan);
    } else if (!strcasecmp(sub, "RUN")) {
      char e[64] = {0};
      const char *arg = P(A,2);
      if (!prgRun(arg[0] ? arg : nullptr, e, sizeof(e))) { outf(chan, "ERR 31 %s", e); return; }
      ok(chan);
    } else if (!strcasecmp(sub, "PAUSE"))  { ok(chan); prgPause(); }
    else if (!strcasecmp(sub, "RESUME"))   { if (!prgResume()) err(chan, 31, "当前不在暂停"); else ok(chan); }
    else if (!strcasecmp(sub, "STOP"))     { prgStop(); ok(chan); }
    else if (!strcasecmp(sub, "STEP"))     { char e[64]; if (!prgStep((uint8_t)N(A,2,1), e, sizeof(e))) outf(chan, "ERR 31 %s", e); else ok(chan); }
    else if (!strcasecmp(sub, "STATE")) {
      char b[220]; teachStateLine(b, sizeof(b)); netAcpSend(chan, b); ok(chan);
    } else if (!strcasecmp(sub, "DEL"))    { if (!prgDelete(P(A,2))) { err(chan, 31, "删除失败"); return; } ok(chan); }
    else if (!strcasecmp(sub, "NEW")) {
      const char *nm = P(A,2); if (!nm[0]) nm = "new1";
      const char *tpl =
        "!NAME=%s\n"
        "10 SERVO ON\n"
        "20 MOVEJ P1 V30\n"
        "30 WAITB IN1=1 T5000 E=TMO\n"
        "40 GRIP 0 T500\n"
        "50 MBPULSE COIL 21 T200\n"
        "60 OUT OUT2=1\n"
        "70 DLY 300\n"
        "80 JMP 20\n"
        "90 LBL TIMEOUT\n"
        "100 OUT OUT3=1\n"
        "110 END\n";
      char buf[PRG_MAX_BYTES];
      int n = snprintf(buf, sizeof(buf), tpl, nm);
      if (!prgWrite(nm, buf, n)) { err(chan, 30, "创建失败"); return; }
      outf(chan, "OK name=%s bytes=%d", nm, n);
    } else err(chan, 90, "PRG LIST|GET|BEGIN|COMMIT|ABORT|LOAD|RUN|PAUSE|RESUME|STOP|STEP|STATE|NEW|DEL");

  // ================== Modbus / PLC ==================
  } else if (!strcasecmp(c0, "MBCFG")) {
    if (!A.tk[1][0]) {
      MbStats st; mbGetStats(st);
      outf(chan, "MBCFG mode=%s plc=%d.%d.%d.%d port=%d period=%d timeout=%d unit=%d com=%d",
           mbModeName(), S.plcIp[0], S.plcIp[1], S.plcIp[2], S.plcIp[3], S.plcPort, S.mbPeriodMs, S.mbTimeoutMs, S.mbUnit, S.comTimeoutMs);
      outf(chan, "MBCFG conn=%s err=%d age=%d pend=%d mapVer=%d",
           st.connUp ? "UP" : "DOWN", st.werr + st.rerr, (int)st.ageMs, (int)st.pend, (int)st.mapVer);
      outf(chan, "MBCFG map=IN:COIL%hd|OUT:COIL%hd|EXT:IR%hd|W:HR%hd|R:HR%hd|DI:DISC%hd",
           S.mapInCoil, S.mapOutCoil, S.mapExtIr, S.mapWHr, S.mapRHr, S.mapDi);
      ok(chan); return;
    }
    if (!strcasecmp(P(A,1), "MODE")) { uint8_t m = MBM_SLAVE;
      const char *v = P(A,2);
      if (!strcasecmp(v,"ARM")) m = MBM_ARM; else if (!strcasecmp(v,"HOST")) m = MBM_HOST;
      else if (!strcasecmp(v,"OFF")) m = MBM_OFF; else if (!strcasecmp(v,"SLAVE")) m = MBM_SLAVE;
      else { err(chan,90,"MODE ARM|HOST|SLAVE|OFF"); return; }
      mbSetMode(m); ok(chan);
    } else if (!strcasecmp(P(A,1), "PLC")) {
      sscanf(P(A,2), "%hhd.%hhd.%hhd.%hhd", &S.plcIp[0], &S.plcIp[1], &S.plcIp[2], &S.plcIp[3]);
      if (P(A,3)[0]) S.plcPort = (uint16_t)N(A,3);
      netMbDrop(); ok(chan);
    } else if (!strcasecmp(P(A,1), "PERIOD"))  { S.mbPeriodMs = (uint16_t)N(A,2,50); ok(chan); }
    else if (!strcasecmp(P(A,1), "TIMEOUT"))   { S.mbTimeoutMs = (uint16_t)N(A,2,300); ok(chan); }
    else if (!strcasecmp(P(A,1), "RETRY"))     { S.mbRetry = (uint16_t)N(A,2,2); ok(chan); }
    else if (!strcasecmp(P(A,1), "UNIT"))      { S.mbUnit = (uint8_t)N(A,2,1); ok(chan); }
    else if (!strcasecmp(P(A,1), "MAP")) {
      if (!strcasecmp(P(A,2), "CLEAR")) { S.mapInCoil = S.mapOutCoil = S.mapExtIr = S.mapWHr = S.mapRHr = S.mapDi = -1; ok(chan); return; }
      if (!strcasecmp(P(A,2), "SHOW")) {
        outf(chan, "MAP IN COIL Z%d %d | OUT COIL Z%d %d | EXT IR Z%d %d",
             S.mapInCoil, MB_IMG_BITS, S.mapOutCoil, MB_IMG_BITS, S.mapExtIr, MB_IMG_WORDS);
        outf(chan, "MAP W HR Z%d %d | R HR Z%d %d | DI DISC Z%d 8",
             S.mapWHr, MB_IMG_WORDS, S.mapRHr, MB_IMG_WORDS, S.mapDi);
        ok(chan); return;
      }
      // MBCFG MAP COIL Z0..15>IN
      char b[64]; strncpy(b, P(A,2), 63); b[63] = 0;
      char *gt = strchr(b, '>'); int16_t *slot = nullptr; int width = 16;
      MbZone z;
      if (!gt) { err(chan, 90, "MAP 写法: MBCFG MAP COIL Z0..15>IN"); return; }
      *gt = 0;
      char zn[12]; strncpy(zn, gt + 1, 11); zn[11] = 0;
      if (!mbZoneByName(zn, z)) { err(chan, 90, "未知目标区"); return; }
      slot = (z == ZN_IN) ? &S.mapInCoil : (z == ZN_OUT) ? &S.mapOutCoil :
             (z == ZN_EXT) ? &S.mapExtIr : (z == ZN_W) ? &S.mapWHr : (z == ZN_R) ? &S.mapRHr : nullptr;
      if (!slot) { err(chan, 90, "U 区不参与映射"); return; }
      width = (z == ZN_IN || z == ZN_OUT) ? MB_IMG_BITS : MB_IMG_WORDS;
      char *dot = strstr(b, "..");
      uint16_t a0, a1;
      if (dot) { *dot = 0; a0 = acpAddr(b, b[0]); a1 = acpAddr(dot + 2, b[0]); }
      else { a0 = acpAddr(b, b[0]); a1 = a0 + width - 1; }
      if (a1 - a0 + 1 > (unsigned)width) { outf(chan, "ERR 90 段太宽(最大 %d)", width); return; }
      *slot = (int16_t)a0;
      ok(chan);
    } else err(chan, 90, "MBCFG MODE|PLC|PERIOD|TIMEOUT|RETRY|UNIT|MAP");
  } else if (!strcasecmp(c0, "MBRD") || !strcasecmp(c0, "MBREAD")) {
    uint8_t fc; char kind;
    if (!acpArea(P(A,1), fc, kind)) { err(chan, 90, "区名 COIL|DISC|HR|IR"); return; }
    uint16_t addr = acpAddr(P(A,2), kind);
    uint16_t qty = (uint16_t)N(A,3,1); if (!qty || qty > 16) qty = 16;
    int16_t v[16]; char e[48] = {0};
    if (!mbReadOp(fc, addr, qty, v, e, sizeof(e))) { outf(chan, "ERR 40 %s", e); return; }
    char vs[16 * 8] = {0}; int p = 0;
    for (uint16_t i = 0; i < qty; i++) p += snprintf(vs + p, sizeof(vs) - p, i ? ",%d" : "%d", v[i]);
    outf(chan, "MBRD area=%s addr=%s qty=%d vals=%s", P(A,1), P(A,2), qty, vs);
    ok(chan);
  } else if (!strcasecmp(c0, "MBWR") || !strcasecmp(c0, "MBWRITE")) {
    uint8_t fcR; char kind;
    if (!acpArea(P(A,1), fcR, kind)) { err(chan, 90, "区名 COIL|HR"); return; }
    uint16_t addr = acpAddr(P(A,2), kind);
    int32_t v[16]; int n = parseList(P(A,3), v, 16);
    if (n < 1) { err(chan, 90, "要给值(逗号分隔)"); return; }
    uint8_t fc = (fcR == FC_RD_COIL) ? (n == 1 ? FC_WR_COIL : FC_WR_COILS) : (n == 1 ? FC_WR_HOLD : FC_WR_REGS);
    char e[48] = {0};
    int16_t vv[16]; for (int i = 0; i < n; i++) vv[i] = (int16_t)v[i];
    if (!mbWriteOp(fc, addr, vv, (uint16_t)n, e, sizeof(e))) { outf(chan, "ERR 40 %s", e); return; }
    ok(chan);
  } else if (!strcasecmp(c0, "PLC")) {
    const char *sub = P(A,1);
    if (!strcasecmp(sub, "NEED")) { char b[256]; int n = mbNeedList(b, sizeof(b)); outf(chan, "NEED n=%d %s", n, b); ok(chan); }
    else if (!strcasecmp(sub, "PUSH")) {
      MbZone z; if (!mbZoneByName(P(A,2), z)) { err(chan, 90, "zone IN|OUT|W|R|U|EXT"); return; }
      int st = (int)N(A,3,0); int32_t v[16]; int n = parseList(P(A,4), v, 16);
      if (!n) { err(chan, 90, "没给值"); return; }
      int16_t vv[16]; for (int i = 0; i < n; i++) vv[i] = (int16_t)v[i];
      outf(chan, "OK n=%d", mbHostPush(z, st, vv, n));
    } else if (!strcasecmp(sub, "PULL")) {
      MbZone z; if (!mbZoneByName(P(A,2), z)) { err(chan, 90, "zone IN|OUT|W|R|U|EXT"); return; }
      int st = (int)N(A,3,0), qty = (int)N(A,4,16);
      int16_t vv[32]; if (qty > 32) qty = 32;
      int n = mbHostPull(z, st, vv, qty);
      char vs[32 * 8] = {0}; int p = 0;
      for (int i = 0; i < n; i++) p += snprintf(vs + p, sizeof(vs) - p, i ? ",%d" : "%d", vv[i]);
      outf(chan, "PULL zone=%s start=%d vals=%s", mbZoneName(z), st, vs); ok(chan);
    } else if (!strcasecmp(sub, "WQ") || !strcasecmp(c0, "PLCWQ")) {
      if (!strcasecmp(P(A,2), "CLR")) { mbWqClear(); ok(chan); return; }
      MbWantWrite arr[8]; int n = mbWqPeek(arr, 8);
      char b[240] = {0};
      for (int i = 0; i < n; i++) {
        char one[64]; char vs[40] = {0}; int p = 0;
        for (uint16_t k = 0; k < arr[i].qty; k++) p += snprintf(vs + p, sizeof(vs) - p, k ? ",%d" : "%d", arr[i].v[k]);
        snprintf(one, sizeof(one), "|%s Z%u %s", arr[i].fc == FC_WR_COIL || arr[i].fc == FC_WR_COILS ? "COIL" : "HR", arr[i].addr, vs);
        if ((int)(strlen(b) + strlen(one)) < 235) strcat(b, one);
      }
      outf(chan, "PLCWQ n=%d %s", n, b); ok(chan);
    } else if (!strcasecmp(sub, "STAT")) {
      MbStats st; mbGetStats(st);
      outf(chan, "PLCSTAT age=%d werr=%d rerr=%d pend=%d mode=%s mapVer=%d",
           (int)st.ageMs, st.werr, st.rerr, st.pend, mbModeName(), st.mapVer);
      ok(chan);
    } else if (!strcasecmp(sub, "RESET")) { mbResetStats(); mbWqClear(); ok(chan); }
    else err(chan, 90, "PLC NEED|PUSH|PULL|WQ|STAT|RESET");
  } else if (!strcasecmp(c0, "PLCWQ")) {
    if (!strcasecmp(P(A,1), "CLR")) { mbWqClear(); ok(chan); return; }
    MbWantWrite arr[8]; int n = mbWqPeek(arr, 8);
    char b[240] = {0};
    for (int i = 0; i < n; i++) {
      char one[64]; char vs[40] = {0}; int p = 0;
      for (uint16_t k = 0; k < arr[i].qty; k++) p += snprintf(vs + p, sizeof(vs) - p, k ? ",%d" : "%d", arr[i].v[k]);
      snprintf(one, sizeof(one), "|%s Z%u %s", (arr[i].fc == FC_WR_COIL || arr[i].fc == FC_WR_COILS) ? "COIL" : "HR", arr[i].addr, vs);
      if ((int)(strlen(b) + strlen(one)) < 235) strcat(b, one);
    }
    outf(chan, "PLCWQ n=%d %s", n, b); ok(chan);
  } else if (!strcasecmp(c0, "SIG")) {
    if (!strcasecmp(P(A,1), "GET")) {
      char vs[8*16] = {0}; int p = 0;
      for (int i = 0; i < MB_IMG_WORDS; i++) p += snprintf(vs + p, sizeof(vs) - p, i ? ",%d" : "%d", mbGetWord(ZN_W, i));
      char rs[8*16] = {0}; p = 0;
      for (int i = 0; i < MB_IMG_WORDS; i++) p += snprintf(rs + p, sizeof(rs) - p, i ? ",%d" : "%d", mbGetWord(ZN_R, i));
      char es[8*16] = {0}; p = 0;
      for (int i = 0; i < MB_IMG_WORDS; i++) p += snprintf(es + p, sizeof(es) - p, i ? ",%d" : "%d", mbGetWord(ZN_EXT, i));
      outf(chan, "SIGS di=0x%08X do=0x%08X w=%s r=%s ext=%s", mbInMask(), mbOutMask(), vs, rs, es);
      ok(chan); return;
    }
    char b[32]; strncpy(b, P(A,1), 31); b[31] = 0;
    char *eq = strchr(b, '=');
    if (!eq) { err(chan, 90, "SIG IN3=1"); return; }
    *eq = 0;
    MbZone z; int idx; bool bit;
    if (!sigRef(b, strlen(b), z, idx, bit)) { err(chan, 90, "未知信号"); return; }
    bool val = atoi(eq + 1) != 0;
    if (bit) mbSetBit(z, idx, val); else mbSetWord(z, idx, val ? 1 : 0);
    ok(chan);

  // ================== 配置 / 标定 ==================
  } else if (!strcasecmp(c0, "CFG")) {
    if (!A.tk[1][0]) { for (int i = 0; CFG_KEYS[i]; i++) cfgEmitOne(chan, CFG_KEYS[i]); ok(chan); }
    else if (!A.tk[2][0]) { cfgEmitOne(chan, P(A,1)); ok(chan); }
    else { if (!cfgSetOne(P(A,1), P(A,2))) err(chan, 90, "配置项非法或值超范围"); else ok(chan); }
  } else if (!strcasecmp(c0, "SAVE")) {
    const char *w = P(A,1);
    bool a = !w[0] || !strcasecmp(w, "ALL");
    bool okk = (a || !strcasecmp(w, "CFG")) ? cfgSave() : true;
    if (!strcasecmp(w, "PT")) okk = ptSaveAll();
    outf(chan, "%s%s", okk ? "OK" : "ERR 32 存储失败", okk ? "" : " (NVS/Flash?)");
  } else if (!strcasecmp(c0, "FACTORY")) {
    ok(chan); delay(50); cfgResetFactory(); ESP.restart();
  } else if (!strcasecmp(c0, "CALIB")) {
    long ax = N(A,1,0); if (ax < 1 || ax > N_AXIS) { err(chan, 90, "轴号 1..5"); return; }
    int16_t us[5]; arm.getUs(us);
    if (!arm.calibApply((uint8_t)(ax - 1), P(A,2), (int)N(A,3,0))) { err(chan, 90, "标定失败(范围/名字)"); return; }
    cfgSave();
    outf(chan, "OK ax=%ld us=%d", ax, us[ax-1]);
  } else if (!strcasecmp(c0, "AXIS")) {
    long ax = N(A,1,0); if (ax < 1 || ax > N_AXIS) { err(chan, 90, "轴号 1..5"); return; }
    const char *f = P(A,2);
    bool o = false;
    if (!strcasecmp(f, "DIR"))  o = arm.axisSetDir((uint8_t)(ax-1), (int8_t)N(A,3,1));
    else if (!strcasecmp(f, "RANGE")) o = arm.axisSetRange((uint8_t)(ax-1), (int16_t)lroundf((float)atof(P(A,3)) * 10));
    else if (!strcasecmp(f, "SPEED")) o = arm.axisSetSpeed((uint8_t)(ax-1), (int16_t)lroundf((float)atof(P(A,3)) * 10));
    else { err(chan, 90, "AXIS n DIR|RANGE|SPEED v"); return; }
    if (o) { cfgSave(); ok(chan); } else err(chan, 90, "参数非法");
  } else if (!strcasecmp(c0, "DH")) {
    S.L1 = (float)atof(P(A,1)); S.L2 = (float)atof(P(A,2)); S.L3 = (float)atof(P(A,3));
    S.shoulderH = (float)atof(P(A,4)); S.baseR = (float)atof(P(A,5));
    KinGeom g{ S.L1, S.L2, S.L3, S.shoulderH, S.baseR }; kin.setGeom(g);
    cfgSave(); ok(chan);
  } else if (!strcasecmp(c0, "HELP")) {
    static const char *H[] = {
      "HELLO NET STA MON EVT PING REBOOT WDT",
      "SERVO ESTOP MODE SPEED ACCEL JOG JNT POS GRIP HOME ALARM LOG",
      "PT LIST|GET|SAVE|SET|DEL|CLR|NOTE",
      "PRG LIST|GET|BEGIN|COMMIT|ABORT|LOAD|RUN|PAUSE|RESUME|STOP|STEP|STATE|NEW|DEL",
      "MBCFG [MODE|PLC|PERIOD|TIMEOUT|RETRY|UNIT|MAP]  MBRD MBWR",
      "PLC NEED|PUSH|PULL|WQ|STAT|RESET   SIG [GET|名=值]",
      "CFG [key [value]] SAVE FACTORY CALIB AXIS DH", nullptr };
    for (int i = 0; H[i]; i++) netAcpSend(chan, H[i]);
    ok(chan);
  } else err(chan, 90, "未知命令（发 HELP 看列表）");
}

// ---------------------------------------------------------------- 周期推送 ---
void acpTick() {
  wdogCheck();
  uint32_t now = millis();
  if (monPeriod && now - monT >= monPeriod) {
    monT = now;
    for (int i = 0; i < CH_MAX; i++)
      if (monOn[i] && netChanOpen(i)) statusLine(i, "TST");
  }
}
int acpMonChannels() { int n = 0; for (int i = 0; i < CH_MAX; i++) if (monOn[i]) n++; return n; }
void acpInit() {
  memset(EV, 0, sizeof(EV));
  s_lastAct = millis();
  acpEvent(200, "控制器上电");
}
