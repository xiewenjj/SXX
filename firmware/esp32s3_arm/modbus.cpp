// ============================================================================
//  modbus.cpp
// ============================================================================
#include "modbus.h"
#include "arm.h"
#include <string.h>
#include <strings.h>

// ------------------------------------------------------------ 数据结构 -------
static struct {
  uint32_t inBits, outBits;
  int16_t  w[MB_IMG_WORDS], r[MB_IMG_WORDS], u[MB_IMG_WORDS], ext[MB_IMG_WORDS];
  uint8_t  coils[COIL_BITS / 8];
  uint8_t  di[DI_BITS / 8];
  uint16_t hr[HR_SIZE];
  uint16_t ir[IR_SIZE];
  uint32_t dirtyOut, dirtyIn;         // PULL 用：哪一位段变过（仅作显示，不阻塞搬运）
} M;

static MbStats ST;
static uint32_t tLastSync = 0;
static uint8_t  s_mode = MBM_SLAVE;

#define WQ_MAX 8
static MbWantWrite WQ[WQ_MAX];
static int wqN = 0;
static bool wqAckPending = false;

static MbJob  s_job;                       // 执行器 → netTask 的单作业槽
static uint32_t s_jobSeq = 0;
static bool   s_tgtDirty = false;          // 直控目标区被写过 → mbTick 合并成一次运动

// 命令/控制区的回调（main 里注册）
void (*mbOnCommand)(uint16_t, uint16_t)        = nullptr;
void (*mbOnCoilCmd)(uint16_t)                  = nullptr;
void (*mbOnTargetUpdate)()                     = nullptr;
void (*mbOnImageChanged)(MbZone, int, int)     = nullptr;

// ---------------------------------------------------------------- 小工具 -----
static bool  bitGet(const uint8_t *a, uint16_t i) { return (a[i >> 3] >> (i & 7)) & 1u; }
static void  bitSet(uint8_t *a, uint16_t i, bool v) { if (v) a[i >> 3] |= (1 << (i & 7)); else a[i >> 3] &= ~(1 << (i & 7)); }
static void  bitsToWords(const uint8_t *a, uint16_t start, uint16_t qty, int16_t *out) {
  for (uint16_t i = 0; i < qty; i++) out[i] = bitGet(a, start + i) ? 1 : 0;
}
static void  wordsToBits(uint8_t *a, uint16_t start, uint16_t qty, const int16_t *v) {
  for (uint16_t i = 0; i < qty; i++) bitSet(a, start + i, v[i] != 0);
}

const char* mbZoneName(MbZone z) {
  static const char *n[ZN_COUNT] = { "IN", "OUT", "W", "R", "U", "EXT" };
  return (z < ZN_COUNT) ? n[z] : "?";
}
bool mbZoneByName(const char *s, MbZone &z) {
  if (!s) return false;
  if      (!strcasecmp(s, "IN"))    z = ZN_IN;
  else if (!strcasecmp(s, "OUT"))   z = ZN_OUT;
  else if (!strcasecmp(s, "W"))     z = ZN_W;
  else if (!strcasecmp(s, "R"))     z = ZN_R;
  else if (!strcasecmp(s, "U"))     z = ZN_U;
  else if (!strcasecmp(s, "EXT") || !strcasecmp(s, "PULSE")) z = ZN_EXT;
  else return false;
  return true;
}
int mbZoneWords(MbZone z) {
  return (z == ZN_IN || z == ZN_OUT) ? 4 : MB_IMG_WORDS;   // 位区用 4 个 16bit 字表示
}
// 功能码 → 习惯区名字（COIL/DISC/HR/IR）
static const char* fcArea(uint8_t fc) {
  switch (fc) { case FC_RD_COIL: case FC_WR_COIL: case FC_WR_COILS: return "COIL";
                case FC_RD_DISC: return "DISC";
                case FC_RD_INPUT: return "IR";
                default: return "HR"; }
}

// ------------------------------------------------------------------ 映像 -----
bool mbGetBit(MbZone z, int i) {
  if (i < 0 || i >= MB_IMG_BITS) return false;
  uint32_t m = 1u << i;
  if (z == ZN_IN)  return (M.inBits  & m) != 0;
  if (z == ZN_OUT) return (M.outBits & m) != 0;
  return false;
}
void mbSetBit(MbZone z, int i, bool v) {
  if (i < 0 || i >= MB_IMG_BITS) return;
  uint32_t m = 1u << i;
  if (z == ZN_IN)  { v ? M.inBits |= m : M.inBits &= ~m;  M.dirtyIn |= m; }
  if (z == ZN_OUT) { v ? M.outBits |= m : M.outBits &= ~m; M.dirtyOut |= m; }
  if (z == ZN_IN || z == ZN_OUT) { if (mbOnImageChanged) mbOnImageChanged(z, i, 1); }
}
int16_t mbGetWord(MbZone z, int i) {
  if (i < 0 || i >= MB_IMG_WORDS) return 0;
  switch (z) {
    case ZN_W:   return M.w[i];
    case ZN_R:   return M.r[i];
    case ZN_U:   return M.u[i];
    case ZN_EXT: return M.ext[i];
    case ZN_IN:  return (int16_t)((M.inBits  >> (i * 8)) & 0xFF);   // 位区当 4 字读
    case ZN_OUT: return (int16_t)((M.outBits >> (i * 8)) & 0xFF);
    default: return 0;
  }
}
void mbSetWord(MbZone z, int i, int16_t v) {
  if (i < 0 || i >= MB_IMG_WORDS) return;
  switch (z) {
    case ZN_W:   M.w[i] = v;   break;
    case ZN_R:   M.r[i] = v;   break;
    case ZN_U:   M.u[i] = v;   break;
    case ZN_EXT: M.ext[i] = v; break;
    default: return;
  }
  if (mbOnImageChanged) mbOnImageChanged(z, i, 1);
}
uint32_t mbInMask()  { return M.inBits; }
uint32_t mbOutMask() { return M.outBits; }
uint8_t  mbMode()    { return s_mode; }
void     mbSetMode(uint8_t m) {
  if (m > MBM_OFF) return;
  s_mode = m; S.mbMode = m;
  mbResetStats();
  netMbDrop();                                   // 换模式时把到 PLC 的连接拆掉
}
void mbResetStats() { memset(&ST, 0, sizeof(ST)); ST.ageMs = 0xFFFFFFFFu; tLastSync = millis(); }
uint32_t mbAgeMs() { return (s_mode == MBM_SLAVE || s_mode == MBM_OFF) ? 0xFFFFFFFFu : (millis() - tLastSync); }
void mbGetStats(MbStats &st) {
  st = ST;
  st.ageMs = (s_mode == MBM_SLAVE || s_mode == MBM_OFF) ? 0xFFFFFFFFu : (millis() - tLastSync);
  st.pend = (uint16_t)wqN;
}

// ----------------------------------------------------- 地址 ↔ 映像 路由 ------
// 命中映射：返回 true 并给出 zone/起始下标（qty 可能超出一段，由调用者截断）
bool mbMapAddr(MbZone z, int idx, uint8_t &fc, uint16_t &plcAddr, char &areaC) {
  switch (z) {
    case ZN_IN:  if (S.mapInCoil < 0) return false;  fc = FC_RD_COIL;  plcAddr = (uint16_t)(S.mapInCoil + idx);  areaC = 'C'; return true;
    case ZN_OUT: if (S.mapOutCoil < 0) return false; fc = FC_WR_COILS; plcAddr = (uint16_t)(S.mapOutCoil + idx); areaC = 'C'; return true;
    case ZN_W:   if (S.mapWHr < 0) return false;     fc = FC_RD_HOLD;  plcAddr = (uint16_t)(S.mapWHr + idx);     areaC = 'H'; return true;
    case ZN_R:   if (S.mapRHr < 0) return false;     fc = FC_WR_REGS;  plcAddr = (uint16_t)(S.mapRHr + idx);     areaC = 'H'; return true;
    case ZN_EXT: if (S.mapExtIr < 0) return false;   fc = FC_RD_INPUT; plcAddr = (uint16_t)(S.mapExtIr + idx);   areaC = 'I'; return true;
    default: return false;
  }
}
// 反向：PLC(fc,addr) → 映像区（把搬运结果写进正确的区）。
// rfc=读用的功能码，wfc=写用的功能码；FC05/FC06 这种"单个写"也归到同一段。
static bool resolveMapped(uint8_t fc, uint16_t addr, uint16_t qty, MbZone &z, int &start, uint16_t &avail) {
  struct Entry { uint8_t rfc, wfc, wfc1; int16_t base; MbZone z; int n; };
  Entry tab[] = {
    { FC_RD_COIL,  FC_WR_COILS, FC_WR_COIL, S.mapInCoil,  ZN_IN,  MB_IMG_BITS  },
    { FC_RD_COIL,  FC_WR_COILS, FC_WR_COIL, S.mapOutCoil, ZN_OUT, MB_IMG_BITS  },
    { FC_RD_HOLD,  FC_WR_REGS,  FC_WR_HOLD, S.mapWHr,     ZN_W,   MB_IMG_WORDS },
    { FC_RD_HOLD,  FC_WR_REGS,  FC_WR_HOLD, S.mapRHr,     ZN_R,   MB_IMG_WORDS },
    { FC_RD_INPUT, 0,           0,          S.mapExtIr,   ZN_EXT, MB_IMG_WORDS },
  };
  for (auto &t : tab) {
    if (t.base < 0) continue;
    if (fc != t.rfc && fc != t.wfc && fc != t.wfc1) continue;
    if (addr >= (uint16_t)t.base && addr < (uint16_t)(t.base + t.n)) {
      z = t.z; start = addr - t.base; avail = (uint16_t)(t.n - start);
      if (avail > qty) avail = qty;
      return true;
    }
  }
  return false;
}

// ------------------------------------------------------------ 从站存储 -------
bool mbCoilGet(uint16_t bit, bool *val) {
  if (bit >= COIL_BITS) return false;
  if (bit >= CL_IN_BASE  && bit < CL_IN_BASE  + MB_IMG_BITS) { *val = mbGetBit(ZN_IN, bit - CL_IN_BASE); return true; }
  if (bit >= CL_OUT_BASE && bit < CL_OUT_BASE + MB_IMG_BITS) { *val = mbGetBit(ZN_OUT, bit - CL_OUT_BASE); return true; }
  *val = bitGet(M.coils, bit);
  return true;
}

bool mbCoilSet(uint16_t bit, bool val) {
  if (bit >= COIL_BITS) return false;
  if (bit >= CL_IN_BASE  && bit < CL_IN_BASE  + MB_IMG_BITS) { mbSetBit(ZN_IN,  bit - CL_IN_BASE, val);  return true; }
  if (bit >= CL_OUT_BASE && bit < CL_OUT_BASE + MB_IMG_BITS) { mbSetBit(ZN_OUT, bit - CL_OUT_BASE, val); return true; }
  bitSet(M.coils, bit, val);
  if (val) {                                       // 命令线圈只在上升沿起作用
    switch (bit) {
      case 0: arm.setServo(true);  break;
      case 1: if (mbOnCommand) mbOnCommand(1, S.prgId); break;      // PRG_START
      case 2: if (mbOnCommand) mbOnCommand(2, 0); break;            // PAUSE
      case 3: arm.tripEstop(ALM_ESTOP); break;
      case 4: arm.clearEstop(); break;
      case 5: if (mbOnCommand) mbOnCommand(5, 0); break;            // HOME
      case 6: if (mbOnCommand) mbOnCommand(6, 0); break;            // STEP
      case 8: if (mbOnCommand) mbOnCommand(8, 0); break;            // CYCLE_STOP
      case 9: arm.clearAlarm(); break;
      default:
        if (bit >= CL_JOGP_BASE && bit < CL_JOGP_BASE + N_AXIS) { arm.jog((uint8_t)(bit - CL_JOGP_BASE + 1), val ? 1 : 0, M.hr[H_JOG_SPEED] ? M.hr[H_JOG_SPEED] : 30); }
        else if (bit >= CL_JOGM_BASE && bit < CL_JOGM_BASE + N_AXIS) { arm.jog((uint8_t)(bit - CL_JOGM_BASE + 1), val ? -1 : 0, M.hr[H_JOG_SPEED] ? M.hr[H_JOG_SPEED] : 30); }
        else if (bit >= CL_PRC_BASE && bit < CL_PRC_BASE + 8) {
          bitSet(M.coils, bit, val);
          uint8_t id = 0; for (int i = 0; i < 8; i++) if (bitGet(M.coils, CL_PRC_BASE + i)) id |= (1 << i);
          S.prgId = id % N_PRG;
        } else if (mbOnCoilCmd) mbOnCoilCmd(bit);
    }
  } else if (bit >= CL_JOGP_BASE && bit < CL_JOGM_BASE + N_AXIS) {   // 松开 → 停该轴
    if (bit >= CL_JOGP_BASE && bit < CL_JOGP_BASE + N_AXIS) arm.jog((uint8_t)(bit - CL_JOGP_BASE + 1), 0);
    else if (bit >= CL_JOGM_BASE && bit < CL_JOGM_BASE + N_AXIS) arm.jog((uint8_t)(bit - CL_JOGM_BASE + 1), 0);
  }
  return true;
}

bool mbDiGet(uint16_t bit) {
  if (bit >= DI_BITS) return false;
  return bitGet(M.di, bit);
}

bool mbHrGet(uint16_t idx, uint16_t *v) {
  if (idx >= HR_SIZE) return false;
  if (idx >= H_W_BASE && idx < H_W_BASE + MB_IMG_WORDS) { *v = (uint16_t)M.w[idx - H_W_BASE]; return true; }
  if (idx >= H_R_BASE && idx < H_R_BASE + MB_IMG_WORDS) { *v = (uint16_t)M.r[idx - H_R_BASE]; return true; }
  if (idx >= H_U_BASE && idx < H_U_BASE + MB_IMG_WORDS) { *v = (uint16_t)M.u[idx - H_U_BASE]; return true; }
  if (idx >= H_ST_BASE) { *v = M.ir[idx - H_ST_BASE]; return true; }   // 状态镜像
  *v = M.hr[idx];
  return true;
}

bool mbHrSet(uint16_t idx, uint16_t v) {
  if (idx >= HR_SIZE) return false;
  if (idx >= H_W_BASE && idx < H_W_BASE + MB_IMG_WORDS) { mbSetWord(ZN_W, idx - H_W_BASE, (int16_t)v); return true; }
  if (idx >= H_R_BASE && idx < H_R_BASE + MB_IMG_WORDS) { mbSetWord(ZN_R, idx - H_R_BASE, (int16_t)v); return true; }
  if (idx >= H_U_BASE && idx < H_U_BASE + MB_IMG_WORDS) { mbSetWord(ZN_U, idx - H_U_BASE, (int16_t)v); return true; }
  if (idx >= H_ST_BASE) return false;                    // 状态区只读 → 异常 02
  M.hr[idx] = v;
  switch (idx) {
    case H_CTRL_CMD:  if (mbOnCommand) mbOnCommand(v, M.hr[H_CTRL_ARG]); break;
    case H_CTRL_MODE: if (v <= 4) { S.ctrlMode = v; if (mbOnTargetUpdate) mbOnTargetUpdate(); } break;
    case H_SPEED_OVR: if (v >= 1 && v <= 100) arm.setGlobalSpeed((uint8_t)v); break;
    case H_ACCEL:     if (v >= 1 && v <= 10) S.accelLevel = v; break;
    case H_PRG_ID:    S.prgId = v % N_PRG; break;
    case H_MAP_CTRL:  ST.mapVer++; break;
    case H_CTRL_ARG:  break;
    case H_JOG_SPEED: break;
    default:
      // 目标区（角度/µs/count/笛卡尔）→ 打脏标记，由 mbTick() 合并成**一次**运动请求。
      // FC16 一次写 5 个寄存器时，如果每写一个就发一次运动会抖出 5 段台阶。
      if ((S.ctrlMode == 1 && idx >= H_TGT_ANG  && idx < H_TGT_ANG  + N_AXIS) ||
          (S.ctrlMode == 2 && idx >= H_TGT_US   && idx < H_TGT_US   + N_AXIS) ||
          (S.ctrlMode == 3 && idx >= H_TGT_CNT  && idx < H_TGT_CNT  + N_AXIS) ||
          (S.ctrlMode == 4 && idx >= H_TGT_CART && idx < H_TGT_CART + 4)) s_tgtDirty = true;
      break;
  }
  return true;
}

bool mbIrGet(uint16_t idx, uint16_t *v) {
  if (idx >= IR_SIZE) return false;
  if (idx >= I_EXT_BASE && idx < I_EXT_BASE + MB_IMG_WORDS) { *v = (uint16_t)M.ext[idx - I_EXT_BASE]; return true; }
  if (idx >= I_W_MIRROR && idx < I_W_MIRROR + MB_IMG_WORDS) { *v = (uint16_t)M.w[idx - I_W_MIRROR]; return true; }
  if (idx >= I_R_MIRROR && idx < I_R_MIRROR + MB_IMG_WORDS) { *v = (uint16_t)M.r[idx - I_R_MIRROR]; return true; }
  *v = M.ir[idx];
  return true;
}

bool mbInterlockOk() {
  if (S.interlockBit >= MB_IMG_BITS) return true;      // 未启用
  return mbGetBit(ZN_IN, S.interlockBit);
}

// ------------------------------------------------------------------ tick -----
void mbInit() {
  memset(&M, 0, sizeof(M));
  s_mode = S.mbMode;
  mbResetStats();
  // 上电默认状态位
  bitSet(M.di, 0, true);            // 10001 POWER_ON
}

void mbTick() {
  if (s_tgtDirty) { s_tgtDirty = false; if (mbOnTargetUpdate) mbOnTargetUpdate(); }
  int16_t a[N_AXIS], us[N_AXIS];
  arm.getAng(a); arm.getUs(us);
  Pose p; { int16_t t[N_AXIS]; arm.getAng(t); kin.forward(t, p); }

  M.ir[0] = (uint16_t)arm.state();                                 // 30001
  uint16_t bm = 0;
  if (arm.servoOn())        bm |= 1;
  if (S.ctrlMode == 0)      bm |= 0;                               // mode 位留给 ctrlMode
  if (mbInterlockOk())      bm |= 0x04;
  if (arm.inPos())          bm |= 0x10;
  if (ST.ageMs < 4 * S.mbPeriodMs) bm |= 0x08;                     // plc fresh
  M.ir[1] = bm;                                                    // 30002 状态位图
  M.ir[2] = arm.alarmCode();                                       // 30003
  M.ir[3] = teachCurLine();                                        // 30004 当前行（teach.cpp 提供）
  M.ir[4] = teachCurTotal();
  M.ir[5] = arm.movePct();
  int16_t tg[N_AXIS]; arm.getTgt(tg);
  for (int i = 0; i < N_AXIS; i++) { M.ir[6 + i] = (uint16_t)a[i]; M.ir[11 + i] = (uint16_t)tg[i]; }
  for (int i = 0; i < N_AXIS; i++) M.ir[16 + i] = (uint16_t)us[i];
  M.ir[21] = (uint16_t)(int16_t)lroundf(p.x * 10); M.ir[22] = (uint16_t)(int16_t)lroundf(p.y * 10);
  M.ir[23] = (uint16_t)(int16_t)lroundf(p.z * 10); M.ir[24] = (uint16_t)(int16_t)lroundf(p.a * 10);
  M.ir[25] = (uint16_t)(M.inBits & 0xFFFF);  M.ir[26] = (uint16_t)(M.inBits >> 16);
  M.ir[27] = (uint16_t)(M.outBits & 0xFFFF); M.ir[28] = (uint16_t)(M.outBits >> 16);
  M.ir[29] = (uint16_t)(millis() / 1000);    M.ir[30] = (uint16_t)((millis() / 1000) >> 16);
  M.ir[31] = 0;
  M.ir[32] = (uint16_t)(s_mode == MBM_SLAVE || s_mode == MBM_OFF ? 0xFFFF : ST.ageMs);
  M.ir[33] = ST.rerr + ST.werr;
  M.ir[34] = (uint16_t)ST.reads; M.ir[35] = (uint16_t)ST.writes;
  M.ir[36] = S.globalSpeedPct; M.ir[37] = 100;
  M.ir[38] = (uint16_t)((FW_VERSION_MAJOR) * 100 + (FW_VERSION_MINOR));
  M.ir[39] = (uint16_t)(ESP.getFreeHeap() / 100);
  for (int i = 0; i < MB_IMG_WORDS; i++) { M.ir[I_EXT_BASE + i] = (uint16_t)M.ext[i];
                                           M.ir[I_W_MIRROR + i] = (uint16_t)M.w[i];
                                           M.ir[I_R_MIRROR + i] = (uint16_t)M.r[i]; }
  // 离散输入
  bitSet(M.di, 1, arm.servoOn());
  bitSet(M.di, 2, arm.busy());
  bitSet(M.di, 3, arm.inPos());
  bitSet(M.di, 4, teachWaitingPlc());
  bitSet(M.di, 5, arm.alarmCode() != ALM_NONE);
  bitSet(M.di, 6, arm.estopLatched());
  bitSet(M.di, 7, s_mode == MBM_ARM && ST.connUp);
  bitSet(M.di, 8, s_mode == MBM_ARM);
  bitSet(M.di, 9, ST.ageMs < 4 * S.mbPeriodMs);
  bitSet(M.di, 12, teachCycleStop());
  for (int i = 0; i < N_AXIS; i++) bitSet(M.di, 18 + i, arm.axisLimitHit((uint8_t)i));   // 10019.. LIMIT_J1..J5
  bitSet(M.di, 24, wdogTripped());
  bitSet(M.di, 25, true);
  // 状态镜像到 40100..（只读，供只有 FC03 的 PLC）
  for (int i = 0; i < 40; i++) M.hr[H_ST_BASE + i] = M.ir[i];
}

// ------------------------------------------------------------------ 从站帧 ---
static int mbEx(uint8_t *rsp, uint8_t fc, uint8_t code) {
  rsp[0] = fc | 0x80; rsp[1] = code; return 2;
}

int mbServerHandle(const uint8_t *req, int reqlen, uint8_t *rsp, int cap) {
  if (reqlen < 8) return 0;
  uint16_t tid = (req[0] << 8) | req[1];
  uint16_t pid = (req[2] << 8) | req[3];
  uint16_t alen = (req[4] << 8) | req[5];
  uint8_t unit = req[6];
  uint8_t fc = req[7];
  if (pid != 0) return 0;                                  // 非 Modbus 协议标识 → 丢弃
  if (alen < 2 || 6 + alen > reqlen) return 0;             // MBAP 长度与实际不符
  const uint8_t *p = req + 7;                              // PDU 起点（含 fc）
  int pduLen = alen - 1;                                   // fc + data
  uint8_t *d = rsp + 7;                                    // 响应 PDU 起点
  if (cap < 12) return 0;
  int n = 0;
  bool unitOk = (unit == S.mbUnit || unit == 0 || S.mbUnit == 0);

  if (!unitOk) {                                           // 单元号不符 → 静默（部分 PLC 需要）
    return 0;
  }

  uint16_t addr, qty;
  switch (fc) {
    case FC_RD_COIL: case FC_RD_DISC: {
      if (pduLen != 5) return mbEx(d, fc, MB_EX_LEN);
      addr = (p[1] << 8) | p[2]; qty = (p[3] << 8) | p[4];
      if (!qty || qty > 2000) return mbEx(d, fc, MB_EX_VALUE);
      int nb = (qty + 7) / 8;
      memset(d + 2, 0, nb);
      for (uint16_t i = 0; i < qty; i++) {
        bool v = false;
        if (fc == FC_RD_COIL) { if (!mbCoilGet(addr + i, &v)) return mbEx(d, fc, MB_EX_ADDR); }
        else { if (addr + i >= DI_BITS) return mbEx(d, fc, MB_EX_ADDR); v = mbDiGet(addr + i); }
        if (v) d[2 + (i >> 3)] |= (1 << (i & 7));
      }
      d[0] = fc; d[1] = (uint8_t)nb; n = 2 + nb;
      break;
    }
    case FC_RD_HOLD: case FC_RD_INPUT: {
      if (pduLen != 5) return mbEx(d, fc, MB_EX_LEN);
      addr = (p[1] << 8) | p[2]; qty = (p[3] << 8) | p[4];
      if (!qty || qty > 125) return mbEx(d, fc, MB_EX_VALUE);
      d[1] = (uint8_t)(qty * 2);
      for (uint16_t i = 0; i < qty; i++) {
        uint16_t v = 0;
        bool ok = (fc == FC_RD_HOLD) ? mbHrGet(addr + i, &v) : mbIrGet(addr + i, &v);
        if (!ok) return mbEx(d, fc, MB_EX_ADDR);
        d[2 + 2 * i] = v >> 8; d[3 + 2 * i] = v & 0xFF;
      }
      d[0] = fc; n = 2 + qty * 2;
      break;
    }
    case FC_WR_COIL: {
      if (pduLen != 5) return mbEx(d, fc, MB_EX_LEN);
      addr = (p[1] << 8) | p[2]; uint16_t val = (p[3] << 8) | p[4];
      if (val != 0x0000 && val != 0xFF00) return mbEx(d, fc, MB_EX_VALUE);
      if (!mbCoilSet(addr, val != 0)) return mbEx(d, fc, MB_EX_ADDR);
      memcpy(d, p, 5); n = 5;
      ST.writes++;
      break;
    }
    case FC_WR_HOLD: {
      if (pduLen != 5) return mbEx(d, fc, MB_EX_LEN);
      addr = (p[1] << 8) | p[2]; uint16_t val = (p[3] << 8) | p[4];
      if (!mbHrSet(addr, val)) return mbEx(d, fc, MB_EX_ADDR);
      memcpy(d, p, 5); n = 5;
      ST.writes++;
      break;
    }
    case FC_WR_COILS: {
      if (pduLen < 6) return mbEx(d, fc, MB_EX_LEN);
      addr = (p[1] << 8) | p[2]; qty = (p[3] << 8) | p[4];
      uint8_t nb = p[5];
      if (!qty || qty > 1968 || nb != (qty + 7) / 8 || pduLen < 6 + nb) return mbEx(d, fc, MB_EX_LEN);
      for (uint16_t i = 0; i < qty; i++) {
        bool v = (p[6 + (i >> 3)] >> (i & 7)) & 1;
        if (!mbCoilSet(addr + i, v)) return mbEx(d, fc, MB_EX_ADDR);
      }
      d[0] = fc; d[1] = p[1]; d[2] = p[2]; d[3] = p[3]; d[4] = p[4]; n = 5;
      ST.writes++;
      break;
    }
    case FC_WR_REGS: {
      if (pduLen < 6) return mbEx(d, fc, MB_EX_LEN);
      addr = (p[1] << 8) | p[2]; qty = (p[3] << 8) | p[4];
      uint8_t nb = p[5];
      if (!qty || qty > 123 || nb != qty * 2 || pduLen < 6 + nb) return mbEx(d, fc, MB_EX_LEN);
      for (uint16_t i = 0; i < qty; i++) {
        uint16_t v = (p[6 + 2 * i] << 8) | p[7 + 2 * i];
        if (!mbHrSet(addr + i, v)) return mbEx(d, fc, MB_EX_ADDR);
      }
      d[0] = fc; d[1] = p[1]; d[2] = p[2]; d[3] = p[3]; d[4] = p[4]; n = 5;
      ST.writes++;
      break;
    }
    default:
      return mbEx(d, fc, MB_EX_SLAVE_EX);                  // 其它功能码一律 0x01（非法功能码）
  }
  // 组 MBAP
  rsp[0] = tid >> 8; rsp[1] = tid & 0xFF;
  rsp[2] = 0; rsp[3] = 0;
  rsp[4] = (uint8_t)((n + 1) >> 8); rsp[5] = (uint8_t)(n + 1);
  rsp[6] = unit;
  ST.reads++;
  return 7 + n;                                            // 含 MBAP 的总长度
}

// ------------------------------------------------------------------ 主站 -----
static uint16_t s_tid = 1;
static uint8_t  s_aduBuf[260];

// 直接发一帧并等应答（只在 netTask 里调用！）
static bool masterTxRx(uint8_t fc, uint16_t addr, uint16_t qty, const uint16_t *wv, uint16_t wcnt,
                       int16_t *out, uint8_t *exOut) {
  if (!netMbOpen()) return false;
  uint8_t *a = s_aduBuf;
  memset(a, 0, sizeof(s_aduBuf));            // 整块清零：FC15 的位数据区若留下上一帧的 1，
                                             // 会把不该动的线圈一起写下去（qty 变小尤其危险）
  a[0] = s_tid >> 8; a[1] = s_tid & 0xFF; s_tid++;
  a[2] = 0; a[3] = 0;
  int pdu = 5;
  if (fc == FC_WR_COILS || fc == FC_WR_REGS) pdu = 6 + (fc == FC_WR_COILS ? (qty + 7) / 8 : qty * 2);
  a[4] = (uint8_t)((pdu + 1) >> 8); a[5] = (uint8_t)(pdu + 1);
  a[6] = S.mbUnit; a[7] = fc;
  a[8] = addr >> 8; a[9] = addr & 0xFF;
  a[10] = qty >> 8; a[11] = qty & 0xFF;
  if (fc == FC_WR_COILS || fc == FC_WR_REGS) {
    a[12] = (uint8_t)(fc == FC_WR_COILS ? (qty + 7) / 8 : qty * 2);
    for (uint16_t i = 0; i < qty; i++) {
      if (fc == FC_WR_COILS) { if (wv[i]) a[13 + (i >> 3)] |= (1 << (i & 7)); }
      else { a[13 + 2 * i] = wv[i] >> 8; a[14 + 2 * i] = wv[i] & 0xFF; }
    }
  } else if (fc == FC_WR_HOLD) {
    a[10] = wv[0] >> 8; a[11] = wv[0] & 0xFF;
  } else if (fc == FC_WR_COIL) {
    a[10] = (wv[0] ? 0xFF : 0x00); a[11] = (wv[0] ? 0x00 : 0x00);
  }
  // PDU 长度：读=1+2+2=5；单个写=5；批量写=1+2+2+1+nb
  int pduOut = 5;
  if (fc == FC_WR_COILS || fc == FC_WR_REGS) pduOut = 6 + a[12];
  int total = 7 + pduOut;
  if (netMbSendFrame(a, total) != total) return false;
  int r = netMbRecvFrame(a, sizeof(a), S.mbTimeoutMs);
  if (r < 8) return false;
  if (((a[0] << 8) | a[1]) != (uint16_t)(s_tid - 1)) return false;    // 事务号不匹配 → 丢弃
  if (a[7] == (fc | 0x80)) { if (exOut) *exOut = a[8]; return false; }
  if (a[7] != fc) return false;
  if (fc == FC_RD_COIL || fc == FC_RD_DISC) {
    uint8_t nb = a[8];
    for (uint16_t i = 0; i < qty && i < 192; i++) if (out) out[i] = (a[9 + (i >> 3)] >> (i & 7)) & 1;
    (void)nb;
  } else if (fc == FC_RD_HOLD || fc == FC_RD_INPUT) {
    for (uint16_t i = 0; i < qty; i++) if (out) out[i] = (int16_t)((a[9 + 2 * i] << 8) | a[10 + 2 * i]);
  }
  if (exOut) *exOut = 0;
  return true;
}

bool mbPostJob(MbJob *j, uint8_t fc, uint16_t addr, uint16_t qty, const uint16_t *v) {
  if (!j) return false;
  j->fc = fc; j->addr = addr; j->qty = qty > 16 ? 16 : qty;
  if (v) for (uint16_t i = 0; i < j->qty; i++) j->v[i] = v[i];
  j->ex = 0; j->state = 1; j->postedAt = millis();
  return true;
}
bool mbWaitJob(MbJob *j, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (j->state == 1) {
    if (timeoutMs && millis() - t0 > timeoutMs) { j->state = 3; j->ex = 0xFF; return false; }
    delay(1);                                  // 让出 CPU，等 netTask 处理
  }
  return j->state == 2;
}
void mbServeJobs() {                          // netTask 每个循环调用
  if (s_job.state != 1) return;
  if (s_mode != MBM_ARM) { s_job.state = 3; s_job.ex = MB_EX_FAIL; return; }
  uint8_t ex = 0;
  bool isRead = (s_job.fc == FC_RD_COIL || s_job.fc == FC_RD_DISC ||
                 s_job.fc == FC_RD_HOLD || s_job.fc == FC_RD_INPUT);
  bool ok = masterTxRx(s_job.fc, s_job.addr, s_job.qty, s_job.v, s_job.qty,
                       (int16_t *)s_job.v, &ex);
  s_job.ex = ok ? 0 : (ex ? ex : 0xFF);
  s_job.state = ok ? 2 : 3;
  if (ok) { if (isRead) ST.reads++; else ST.writes++; tLastSync = millis(); }
  else ST.werr++;
}

void mbMasterTick() {
  if (s_mode != MBM_ARM) return;
  mbServeJobs();                              // 先把执行器的作业做掉（优先于周期搬运）
  static uint32_t nxt = 0;
  uint32_t now = millis();
  if (now - nxt < S.mbPeriodMs) return;
  nxt = now + S.mbPeriodMs;

  int16_t buf[16]; uint8_t ex;
  struct { uint8_t fc; int16_t base; MbZone z; int n; } rd[] = {
    { FC_RD_COIL,  S.mapInCoil, ZN_IN,  MB_IMG_BITS  },
    { FC_RD_INPUT, S.mapExtIr,  ZN_EXT, MB_IMG_WORDS },
    { FC_RD_HOLD,  S.mapWHr,    ZN_W,   MB_IMG_WORDS },
  };
  for (auto &t : rd) {
    if (t.base < 0) continue;
    if (!masterTxRx(t.fc, (uint16_t)t.base, t.n, nullptr, 0, buf, &ex)) { ST.rerr++; ST.connUp = 0; continue; }
    for (int i = 0; i < t.n; i++) {
      if (t.z == ZN_IN) mbSetBit(ZN_IN, i, buf[i] != 0);
      else mbSetWord(t.z, i, buf[i]);
    }
    ST.connUp = 1; tLastSync = millis();
  }
  // 离散输入 → IN16..23
  if (S.mapDi >= 0) {
    if (masterTxRx(FC_RD_DISC, (uint16_t)S.mapDi, 8, nullptr, 0, buf, &ex))
      for (int i = 0; i < 8; i++) mbSetBit(ZN_IN, 16 + i, buf[i] != 0);
    else ST.rerr++;
  }
  // 写回：OUT 位段 + R 字
  if (S.mapOutCoil >= 0) {
    uint16_t wv[MB_IMG_BITS];
    for (int i = 0; i < MB_IMG_BITS; i++) wv[i] = mbGetBit(ZN_OUT, i) ? 1 : 0;
    if (!masterTxRx(FC_WR_COILS, (uint16_t)S.mapOutCoil, MB_IMG_BITS, wv, MB_IMG_BITS, nullptr, &ex)) ST.werr++;
  }
  if (S.mapRHr >= 0) {
    uint16_t wv[MB_IMG_WORDS];
    for (int i = 0; i < MB_IMG_WORDS; i++) wv[i] = (uint16_t)M.r[i];
    if (!masterTxRx(FC_WR_REGS, (uint16_t)S.mapRHr, MB_IMG_WORDS, wv, MB_IMG_WORDS, nullptr, &ex)) ST.werr++;
  }
}

// ------------------------------------------------------- 示教指令统一入口 ----
bool mbReadOp(uint8_t fc, uint16_t addr, uint16_t qty, int16_t *out, char *err, int cap) {
  if (qty == 0 || qty > 16) { if (err) snprintf(err, cap, "qty 1..16"); return false; }
  if (s_mode == MBM_ARM) {
    uint8_t ex = 0;
    if (!masterTxRx(fc, addr, qty, nullptr, 0, out, &ex)) {
      if (err) snprintf(err, cap, ex ? "MB 异常 %02X" : "MB 超时/断链", ex);
      return false;
    }
    tLastSync = millis();
    return true;
  }
  // HOST / SLAVE / OFF：优先走映射，其次读本地从站存储
  MbZone z; int start; uint16_t avail;
  if (resolveMapped(fc, addr, qty, z, start, avail)) {
    uint16_t i = 0;
    for (; i < avail; i++) out[i] = (z == ZN_IN || z == ZN_OUT) ? (mbGetBit(z, start + i) ? 1 : 0) : mbGetWord(z, start + i);
    for (; i < qty; i++) out[i] = 0;
    return true;
  }
  for (uint16_t i = 0; i < qty; i++) {
    if (fc == FC_RD_COIL) { bool v; if (!mbCoilGet(addr + i, &v)) { if (err) snprintf(err, cap, "地址越界"); return false; } out[i] = v ? 1 : 0; }
    else if (fc == FC_RD_DISC) { if (addr + i >= DI_BITS) { if (err) snprintf(err, cap, "地址越界"); return false; } out[i] = mbDiGet(addr + i) ? 1 : 0; }
    else if (fc == FC_RD_INPUT) { uint16_t v; if (!mbIrGet(addr + i, &v)) { if (err) snprintf(err, cap, "地址越界"); return false; } out[i] = (int16_t)v; }
    else { uint16_t v; if (!mbHrGet(addr + i, &v)) { if (err) snprintf(err, cap, "地址越界"); return false; } out[i] = (int16_t)v; }
  }
  return true;
}

bool mbWriteOp(uint8_t fc, uint16_t addr, const int16_t *v, uint16_t qty, char *err, int cap) {
  if (qty == 0 || qty > 16) { if (err) snprintf(err, cap, "qty 1..16"); return false; }
  if (s_mode == MBM_ARM) {
    uint16_t wv[16]; for (uint16_t i = 0; i < qty; i++) wv[i] = (uint16_t)v[i];
    uint8_t ex = 0;
    if (!masterTxRx(fc, addr, qty, wv, qty, nullptr, &ex)) {
      if (err) snprintf(err, cap, ex ? "MB 异常 %02X" : "MB 超时/断链", ex);
      return false;
    }
    tLastSync = millis(); ST.writes++;
    return true;
  }
  MbZone z; int start; uint16_t avail;
  if (resolveMapped(fc, addr, qty, z, start, avail)) {
    for (uint16_t i = 0; i < avail; i++) {
      if (z == ZN_OUT || z == ZN_IN) mbSetBit(z, start + i, v[i] != 0);
      else mbSetWord(z, start + i, v[i]);
    }
  } else {
    for (uint16_t i = 0; i < qty; i++) {
      if (fc == FC_WR_COIL || fc == FC_WR_COILS) mbCoilSet(addr + i, v[i] != 0);
      else mbHrSet(addr + i, (uint16_t)v[i]);
    }
  }
  if (s_mode == MBM_HOST) mbWqAdd(fc, addr, v, qty);     // 上位机代发
  return true;
}

// --------------------------------------------------------- HOST 模式搬运 ----
int mbWqPeek(MbWantWrite *arr, int max) {
  int n = wqN < max ? wqN : max;
  for (int i = 0; i < n; i++) arr[i] = WQ[i];
  return n;
}
void mbWqClear() { wqN = 0; wqAckPending = true; }
void mbWqAdd(uint8_t fc, uint16_t addr, const int16_t *v, uint16_t qty) {
  if (wqN >= WQ_MAX) return;
  MbWantWrite &e = WQ[wqN++];
  e.fc = fc; e.addr = addr; e.qty = qty > 16 ? 16 : qty;
  for (uint16_t i = 0; i < e.qty; i++) e.v[i] = v[i];
}

// NEED 表：告诉上位机"要搬哪些"，格式（docs/02 §5）
//   |PUSH <zone> <start> <qty> FC<n> <AREA> Z<addr>   上位机去 PLC 读，再 PLC PUSH 给臂
//   |PULL <zone> <start> <qty> FC<n> <AREA> Z<addr>   上位机 PLC PULL 取臂值，再去写 PLC
int mbNeedList(char *buf, int cap) {
  buf[0] = 0;
  int cnt = 0;
  struct Need { MbZone z; const char *zn; int qty; uint8_t fc; const char *area; bool push; };
  const Need need[] = {
    { ZN_IN,  "IN",  MB_IMG_BITS,  FC_RD_COIL,  "COIL", true  },
    { ZN_EXT, "EXT", MB_IMG_WORDS, FC_RD_INPUT, "IR",   true  },
    { ZN_W,   "W",   MB_IMG_WORDS, FC_RD_HOLD,  "HR",   true  },
    { ZN_OUT, "OUT", MB_IMG_BITS,  FC_WR_COILS, "COIL", false },
    { ZN_R,   "R",   MB_IMG_WORDS, FC_WR_REGS,  "HR",   false },
  };
  for (auto &e : need) {
    uint8_t fc; uint16_t a; char ar;
    if (!mbMapAddr(e.z, 0, fc, a, ar)) continue;              // 该区映射被禁用
    char line[64];
    snprintf(line, sizeof(line), "|%s %s 0 %d FC%d %s Z%u", e.push ? "PUSH" : "PULL",
             e.zn, e.qty, e.fc, e.area, a);
    if ((int)(strlen(buf) + strlen(line)) >= cap - 1) break;  // 缓冲区满就截断
    strcat(buf, line);
    cnt++;
  }
  return cnt;
}

int mbHostPush(MbZone z, int start, const int16_t *vals, int qty) {
  if (start < 0) return 0;
  int done = 0;
  for (int i = 0; i < qty; i++) {
    int idx = start + i;
    if (z == ZN_IN  || z == ZN_OUT) { if (idx >= MB_IMG_BITS) break; mbSetBit(z, idx, vals[i] != 0); }
    else { if (idx >= MB_IMG_WORDS) break; mbSetWord(z, idx, vals[i]); }
    done++;
  }
  if (done) { tLastSync = millis(); ST.connUp = 1; }
  return done;
}

int mbHostPull(MbZone z, int start, int16_t *out, int qty) {
  int done = 0;
  for (int i = 0; i < qty; i++) {
    int idx = start + i;
    if (z == ZN_IN || z == ZN_OUT) { if (idx >= MB_IMG_BITS) break; out[i] = mbGetBit(z, idx) ? 1 : 0; }
    else { if (idx >= MB_IMG_WORDS) break; out[i] = mbGetWord(z, idx); }
    done++;
  }
  return done;
}
