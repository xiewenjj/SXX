// ============================================================================
//  storage.cpp
// ============================================================================
#include "storage.h"
#include <Preferences.h>
#include <strings.h>
#if CFG_USE_LITTLEFS
#include <LittleFS.h>
#endif

Settings S;
TeachPoint PTS[N_PT];
static Preferences prefs;
static bool s_fsReady = false;

bool storageReady() { return s_fsReady; }

// ---------------------------------------------------------------- defaults ---
void cfgDefaults() {
  memset(&S, 0, sizeof(S));
  S.magic = CFG_MAGIC; S.version = CFG_VERSION; S.size = sizeof(Settings);

  uint8_t ip[4]  = {CFG_IP_ADDR}, gw[4] = {CFG_IP_GW}, mk[4] = {CFG_IP_MASK}, dn[4] = {CFG_IP_DNS};
  memcpy(S.ip, ip, 4); memcpy(S.gw, gw, 4); memcpy(S.mask, mk, 4); memcpy(S.dns, dn, 4);
  S.useDhcp = CFG_IP_STATIC ? 0 : 1;
  strncpy(S.hostname, CFG_HOSTNAME, sizeof(S.hostname) - 1);
  S.portModbus = PORT_MODBUS_SLAVE; S.portHttp = PORT_HTTP;
  S.portAcp    = PORT_ACP;          S.portAcpRev = 0;   // 0=不主动外连

  S.mbMode     = CFG_MB_MODE_DEFAULT; S.mbUnit = CFG_MB_UNIT;
  S.plcIp[0]   = 192; S.plcIp[1] = 168; S.plcIp[2] = 1; S.plcIp[3] = 10;
  S.plcPort    = CFG_MB_SLAVE_PORT;
  S.mbPeriodMs = CFG_MB_PERIOD_MS; S.mbTimeoutMs = CFG_MB_TIMEOUT_MS; S.mbRetry = CFG_MB_RETRY;
  S.mapInCoil  = CFG_MAP_IN_COIL_BASE; S.mapOutCoil = CFG_MAP_OUT_COIL_BASE;
  S.mapExtIr   = CFG_MAP_EXT_IR_BASE;  S.mapWHr     = CFG_MAP_W_HR_BASE;
  S.mapRHr     = CFG_MAP_R_HR_BASE;    S.mapDi      = CFG_MAP_DI_BASE;
  S.comTimeoutMs = CFG_COM_TIMEOUT_MS;

  for (int a = 0; a < N_AXIS; a++) {
    S.ax[a].usMin    = CFG_US_MIN_DEFAULT[a];
    S.ax[a].usMax    = CFG_US_MAX_DEFAULT[a];
    S.ax[a].angAtMin = CFG_ANG_AT_MIN[a];
    S.ax[a].angAtMax = CFG_ANG_AT_MAX[a];
    S.ax[a].dir      = CFG_DIR_DEFAULT[a];
    S.ax[a].speedMax = CFG_SPEED_MAX[a];
    S.ax[a].jogSpeed = CFG_JOG_SPEED[a];
    S.ax[a].softLo   = S.ax[a].angAtMin;
    S.ax[a].softHi   = S.ax[a].angAtMax;
    S.ax[a].homeAng  = CFG_HOME_ANG_DEFAULT[a];
  }
  S.L1 = CFG_LINK_L1; S.L2 = CFG_LINK_L2; S.L3 = CFG_LINK_L3;
  S.shoulderH = CFG_SHOULDER_H; S.baseR = CFG_BASE_R; S.safeZ = CFG_SAFE_Z;
  S.globalSpeedPct = CFG_MBLVL_DEFAULT; S.accelLevel = 5; S.ikElbow = CFG_IK_ELBOW;
  S.ctrlMode = 0; S.ctrlMoveMs = 500;
  S.extFollowCh = 0; S.extFollowQty = 4;
  S.extFollowUsBase = 1500; S.extFollowUsScale = 1000;   // EXT=±1000 → 中位 ±整个标定行程

  S.waitbAction = CFG_WAITB_ACTION; S.hsoAutoClr = CFG_HSO_AUTOCLR;
  S.allowMbRaw  = CFG_ALLOW_MBRAW;  S.prgId = 0;
  strncpy(S.prgName[0], "demo", 11);
  for (int i = 1; i < N_PRG; i++) S.prgName[i][0] = 0;
  for (int i = 0; i < N_PT; i++) { snprintf(PTS[i].name, PT_NAME_LEN, "P%d", i + 1); PTS[i].v = 30; }

  S.gripCloseUs = 900; S.gripOpenUs = 2100; S.gripIsAxis5 = 1;
  S.estopPin = 255; S.estopActiveLow = 1; S.interlockBit = 255; S.servoOnBoot = CFG_SERVO_ON_BOOT;
  S.arrivalBit = 255; S.settleMs = 200;   // 255=不用舵机驱动器到位反馈；到位判定 = 轨迹结束 + 200 ms
  S.saveCounter = 0;
}

// -------------------------------------------------------------------- NVS ----
static bool prefsOpen(bool ro) { return prefs.begin("armcfg", ro); }

bool cfgLoad() {
  cfgDefaults();
  if (!prefsOpen(true)) return false;
  size_t n = prefs.getBytesLength("cfg");
  Settings tmp;
  if (n == sizeof(Settings) && prefs.getBytes("cfg", &tmp, n) == n) {
    if (tmp.magic == CFG_MAGIC && tmp.version == CFG_VERSION) { S = tmp; prefs.close(); return true; }
  }
  prefs.close();
  // 点位单独存（大小可变，向后兼容）
  if (prefsOpen(true)) {
    size_t pn = prefs.getBytesLength("pts");
    if (pn == sizeof(PTS)) prefs.getBytes("pts", PTS, pn);
    prefs.close();
  }
  return false;
}

bool cfgSave() {
  S.magic = CFG_MAGIC; S.version = CFG_VERSION; S.size = sizeof(Settings);
  S.saveCounter++;
  if (!prefsOpen(false)) return false;
  size_t a = prefs.putBytes("cfg", &S, sizeof(S));
  size_t b = prefs.putBytes("pts", PTS, sizeof(PTS));
  prefs.close();
  return a == sizeof(S) && b == sizeof(PTS);
}

void cfgResetFactory() {
  if (prefsOpen(false)) { prefs.remove("cfg"); prefs.remove("pts"); prefs.clear(); prefs.close(); }
#if CFG_USE_LITTLEFS
  if (s_fsReady) {
    File d = LittleFS.open("/prg");
    if (d && d.isDirectory()) {
      File f;
      while ((f = d.openNextFile())) { char nm[64]; strncpy(nm, f.name(), 63); nm[63] = 0; f.close(); LittleFS.remove(nm); }
    }
    if (d) d.close();
    LittleFS.format();
  }
#endif
  cfgDefaults();
  cfgSave();
}

// -------------------------------------------------------------------- 点位 ----
int ptFind(const char *nameOrIdx) {
  if (!nameOrIdx || !*nameOrIdx) return -1;
  if (nameOrIdx[0] >= '0' && nameOrIdx[0] <= '9') {
    int i = atoi(nameOrIdx) - 1;                 // "5" → P5 → 下标 4
    return (i >= 0 && i < N_PT) ? i : -1;
  }
  const char *p = nameOrIdx;
  if (*p == 'P' || *p == 'p') p++;
  if (*p >= '0' && *p <= '9') {                   // "P12"
    int i = atoi(p) - 1;
    if (i >= 0 && i < N_PT) return i;
  }
  for (int i = 0; i < N_PT; i++)
    if (S.ptUsed[i] && strcasecmp(PTS[i].name, nameOrIdx) == 0) return i;
  for (int i = 0; i < N_PT; i++)                  // 默认名 P1..P32 也可用
    if (strcasecmp(PTS[i].name, nameOrIdx) == 0) return i;
  return -1;
}

bool ptSet(int idx, const int16_t *us, const char *name, uint16_t v) {
  if (idx < 0 || idx >= N_PT) return false;
  for (int a = 0; a < N_AXIS; a++) PTS[idx].us[a] = us[a];
  if (name && *name) { strncpy(PTS[idx].name, name, PT_NAME_LEN - 1); PTS[idx].name[PT_NAME_LEN - 1] = 0; }
  PTS[idx].v = v; S.ptUsed[idx] = 1;
  return true;
}

bool ptDelete(int idx) {
  if (idx < 0 || idx >= N_PT) return false;
  S.ptUsed[idx] = 0; memset(PTS[idx].us, 0, sizeof(PTS[idx].us));
  snprintf(PTS[idx].name, PT_NAME_LEN, "P%d", idx + 1);
  return true;
}

bool ptSaveUs(int idx, const char *name, const int16_t *us) {
  if (idx < 0 || idx >= N_PT || !us) return false;
  for (int a = 0; a < N_AXIS; a++) PTS[idx].us[a] = us[a];
  if (name && *name) {
    bool clash = false;
    for (int k = 0; k < N_PT; k++) if (k != idx && S.ptUsed[k] && !strcasecmp(PTS[k].name, name)) clash = true;
    if (clash) return false;                      // 同名会互相覆盖 → 拒绝
    strncpy(PTS[idx].name, name, PT_NAME_LEN - 1);
    PTS[idx].name[PT_NAME_LEN - 1] = 0;
  }
  S.ptUsed[idx] = 1;
  return true;
}

bool ptSaveAll() { return cfgSave(); }

// ------------------------------------------------------------------ 文件系统 --
void fsInit() {
#if CFG_USE_LITTLEFS
  if (LittleFS.begin(true)) {           // formatOnFail=true：首次自动格式化
    s_fsReady = true;
    if (!LittleFS.exists("/prg")) LittleFS.mkdir("/prg");
  }
#endif
}

static void prgPath(const char *name, char *out, int cap) {
  char clean[16]; int j = 0;
  for (int i = 0; name[i] && j < 15; i++) {
    char c = name[i];
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')
      clean[j++] = c;
  }
  clean[j] = 0;
  snprintf(out, cap, "/prg/%s.txt", clean);
}

bool prgExists(const char *name) {
  char p[48]; prgPath(name, p, sizeof(p));
#if CFG_USE_LITTLEFS
  if (s_fsReady) return LittleFS.exists(p);
#endif
  return prefsOpen(true) ? (prefs.getBytesLength(p) != 0) : false;
}

int prgList(char buf[128]) {
  buf[0] = 0;
#if CFG_USE_LITTLEFS
  if (s_fsReady) {
    File d = LittleFS.open("/prg");
    int n = 0;
    if (d && d.isDirectory()) {
      File f;
      while ((f = d.openNextFile())) {
        const char *nm = f.name();          // "/prg/demo.txt"
        const char *b = strrchr(nm, '/'); const char *dot = strrchr(nm, '.');
        if (b && dot && dot > b && n < 16) {
          if (n) strncat(buf, ",", 127);
          int L = min((int)(dot - b - 1), 20);
          strncat(buf, b + 1, L);
          n++;
        }
        f.close();
      }
      d.close();
    }
    return n;
  }
#endif
  int n = 0;
  for (int i = 0; i < N_PRG; i++) if (S.prgName[i][0]) { if (n) strncat(buf, ",", 127); strncat(buf, S.prgName[i], 127); n++; }
  return n;
}

bool prgWrite(const char *name, const char *text, uint16_t len) {
  char p[48]; prgPath(name, p, sizeof(p));
#if CFG_USE_LITTLEFS
  if (s_fsReady) {
    File f = LittleFS.open(p, "w");
    if (!f) return false;
    size_t w = f.write((const uint8_t *)text, len);
    f.close();
    return w == len;
  }
#endif
  if (len > 1800) return false;              // NVS 兜底容量小
  if (!prefsOpen(false)) return false;
  size_t w = prefs.putBytes(p, text, len);
  prefs.close();
  return w == len;
}

int prgRead(const char *name, char *out, int cap) {
  char p[48]; prgPath(name, p, sizeof(p));
#if CFG_USE_LITTLEFS
  if (s_fsReady) {
    File f = LittleFS.open(p, "r");
    if (!f) return -1;
    int n = f.readBytes(out, min(cap - 1, (int)f.size()));
    out[n < 0 ? 0 : n] = 0;
    f.close();
    return n;
  }
#endif
  if (!prefsOpen(true)) return -1;
  size_t sz = prefs.getBytesLength(p);
  if (!sz) { prefs.close(); return -1; }
  int n = prefs.getBytes(p, out, min((size_t)cap - 1, sz));
  out[n] = 0; prefs.close();
  return n;
}

bool prgDelete(const char *name) {
  char p[48]; prgPath(name, p, sizeof(p));
#if CFG_USE_LITTLEFS
  if (s_fsReady) return LittleFS.remove(p);
#endif
  if (!prefsOpen(false)) return false;
  prefs.remove(p); prefs.close(); return true;
}
