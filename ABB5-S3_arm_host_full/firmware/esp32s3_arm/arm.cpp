// ============================================================================
//  arm.cpp — 运动内核实现
// ============================================================================
#include "arm.h"
#include "pca9685.h"
#include <math.h>
#include <strings.h>

Arm arm;

static const uint8_t MODE_JOINT = 0, MODE_LINE = 1, MODE_HOME = 2;

// ------------------------------------------------------------------ 初始化 ---
static void normalizeAxisCfg() {
  for (int a = 0; a < N_AXIS; a++) {
    AxisCal &x = S.ax[a];
    if (x.usMax <= x.usMin) { int16_t t = x.usMin; x.usMin = x.usMax; x.usMax = t; }   // 保证 µs 递增
    if (x.angAtMax <= x.angAtMin) { int16_t t = x.angAtMin; x.angAtMin = x.angAtMax; x.angAtMax = t; }
    if (x.dir != -1) x.dir = 1;
    if (x.speedMax < 10) x.speedMax = 10;
    if (x.jogSpeed < 5)  x.jogSpeed = 5;
    if (x.softLo < x.angAtMin) x.softLo = x.angAtMin;
    if (x.softHi > x.angAtMax) x.softHi = x.angAtMax;
    if (x.softLo >= x.softHi) { x.softLo = x.angAtMin; x.softHi = x.angAtMax; }
  }
  if (S.globalSpeedPct < 1) S.globalSpeedPct = 1;
  if (S.globalSpeedPct > 100) S.globalSpeedPct = 100;
  if (S.accelLevel < 1) S.accelLevel = 1;
  if (S.accelLevel > 10) S.accelLevel = 10;
}

bool Arm::begin() {
  _m = xSemaphoreCreateMutex();
  normalizeAxisCfg();
  KinGeom g{ S.L1, S.L2, S.L3, S.shoulderH, S.baseR };
  kin.setGeom(g);

  if (!pca.begin()) { setAlarm(ALM_I2C_FAIL, "PCA9685 I2C 无应答"); return false; }
  pca.setEnabled(false);
  for (int a = 0; a < N_AXIS; a++) {
    _us[a]  = (S.ax[a].usMin + S.ax[a].usMax) / 2;      // 上电先给中位（使能后臂会慢慢到中位）
    _ang[a] = angFromUs((uint8_t)a, _us[a]);
    _tgt[a] = _ang[a]; _from[a] = _ang[a]; _usTgt[a] = _us[a];
    _jogDir[a] = 0;
  }
  _servo = false;
  _state = MS_IDLE;
  _idleSince = millis();
  _lastMicros = micros();
  // 未用的通道（CH0..CH10）保持关闭
  for (int ch = 0; ch < 16; ch++) {
    bool used = false;
    for (int a = 0; a < N_AXIS; a++) if (CFG_CH_OF_AXIS[a] == ch) used = true;
    if (!used) pca.pulseToOff((uint8_t)ch);
  }
  return true;
}

// ------------------------------------------------------------------ 换算 ----
int16_t Arm::angFromUs(uint8_t ax, int us) const {
  if (ax >= N_AXIS) return 0;
  const AxisCal &x = S.ax[ax];
  int span = (int)x.usMax - (int)x.usMin;
  if (span < 1) return x.angAtMin;
  float k = (float)(x.angAtMax - x.angAtMin) / (float)span;
  float v;
  if (us <= x.usMin) v = (x.dir >= 0) ? x.angAtMin : x.angAtMax;
  else if (us >= x.usMax) v = (x.dir >= 0) ? x.angAtMax : x.angAtMin;
  else v = (x.dir >= 0) ? (x.angAtMin + k * (us - x.usMin))
                        : (x.angAtMax - k * (us - x.usMin));
  if (v > 32767.0f)  v = 32767.0f;
  if (v < -32768.0f) v = -32768.0f;
  return (int16_t)lroundf(v);
}

int Arm::usFromAng(uint8_t ax, int16_t a10) const {
  if (ax >= N_AXIS) return 1500;
  const AxisCal &x = S.ax[ax];
  int lo = softLo(ax), hi = softHi(ax);
  if (a10 < lo) a10 = lo;
  if (a10 > hi) a10 = hi;
  int aspan = (int)x.angAtMax - (int)x.angAtMin;
  if (aspan < 1) return (x.usMin + x.usMax) / 2;
  float t = (float)(a10 - x.angAtMin) / (float)aspan;    // 0..1
  if (x.dir < 0) t = 1.0f - t;                           // dir=-1：角度增大 → 脉宽减小
  return (int)lroundf(x.usMin + t * (x.usMax - x.usMin));
}

int16_t Arm::softLo(uint8_t ax) const {
  int16_t lo = S.ax[ax].angAtMin, sl = S.ax[ax].softLo;
  return lo > sl ? lo : sl;
}
int16_t Arm::softHi(uint8_t ax) const {
  int16_t hi = S.ax[ax].angAtMax, sh = S.ax[ax].softHi;
  return hi < sh ? hi : sh;
}
bool Arm::withinLimits(uint8_t ax, int16_t a10) const {
  if (ax >= N_AXIS) return false;
  return a10 >= softLo(ax) && a10 <= softHi(ax);
}

bool Arm::axisLimitHit(uint8_t ax) {
  if (ax >= N_AXIS) return false;
  lock();
  int16_t a = _ang[ax];
  int16_t lo = softLo(ax), hi = softHi(ax);
  unlock();
  // 贴到边界 3‰ 行程以内就算"已到限位"（舵机量化步进约 0.2~0.7°，不能用==）
  int16_t eps = (int16_t)((hi - lo) / 300 + 1);
  return (a <= lo + eps) || (a >= hi - eps);
}

// ------------------------------------------------------------------ 状态 ----
MState Arm::state()      { lock(); MState s = _state; unlock(); return s; }
bool   Arm::busy()       { MState s = state(); return s == MS_MOVE || s == MS_JOG || s == MS_HOME; }
bool   Arm::servoOn()    { return _servo; }
uint8_t Arm::alarmCode() { return _alarm; }
const char* Arm::alarmText() { return _alarmStr[0] ? _alarmStr : almName(_alarm); }
bool   Arm::inPos()      { return _state == MS_IDLE && (millis() - _idleSince >= (uint32_t)S.settleMs); }

void Arm::getAng(int16_t *o) { lock(); for (int i = 0; i < N_AXIS; i++) o[i] = _ang[i]; unlock(); }
void Arm::getTgt(int16_t *o) { lock(); for (int i = 0; i < N_AXIS; i++) o[i] = _tgt[i]; unlock(); }
void Arm::getUs(int16_t *o)  { lock(); for (int i = 0; i < N_AXIS; i++) o[i] = _us[i];  unlock(); }
void Arm::getPose(Pose &p)   { int16_t a[N_AXIS]; getAng(a); kin.forward(a, p); }

uint32_t Arm::moveRemainMs() {
  lock(); uint32_t r = 0;
  if (_state == MS_MOVE && _tMs < _durMs + _dwellMs) r = (uint32_t)(_durMs + _dwellMs - _tMs);
  unlock(); return r;
}
uint16_t Arm::movePct() {
  lock(); uint16_t p = 100;
  if (_state == MS_MOVE && _durMs + _dwellMs > 0) {
    float u = (float)(_tMs) / (float)(_durMs + _dwellMs);
    p = (uint16_t)(u * 100.0f); if (p > 100) p = 100;
  }
  unlock(); return p;
}
float Arm::leadAxisSpeed() {
  lock();
  float best = 0;
  if (_state == MS_MOVE && _durMs) {
    for (int i = 0; i < N_AXIS; i++) {
      float d = fabsf((float)_tgt[i] - (float)_from[i]);
      float sp = d * 1000.0f / (float)_durMs;         // 0.1°/s
      if (sp > best) best = sp;
    }
  } else if (_state == MS_JOG) {
    for (int i = 0; i < N_AXIS; i++)
      if (_jogDir[i]) { float sp = (float)S.ax[i].jogSpeed * (0.2f + 0.8f * _jogSpd[i] / 100.0f); if (sp > best) best = sp; }
  }
  unlock(); return best;
}

// --------------------------------------------------------------- 事件/报警 ---
const char* Arm::almName(uint8_t c) {
  switch (c) {
    case ALM_NONE: return "none";
    case ALM_ESTOP: return "ESTOP";
    case ALM_LIMIT: return "JOINT_LIMIT";
    case ALM_FB_LOSS: return "SERVO_FB_LOSS";
    case ALM_IK_FAIL: return "IK_FAIL";
    case ALM_COM_WDOG: return "COM_TIMEOUT";
    case ALM_WAITB_TO: return "WAITB_TIMEOUT";
    case ALM_I2C_FAIL: return "PCA9685_I2C_FAIL";
    case ALM_FS_FAIL: return "FS_FAIL";
    default: return "UNKNOWN";
  }
}
void Arm::setAlarm(uint8_t code, const char *text) {
  bool first = (_alarm != code);
  _alarm = code;
  if (text) { strncpy(_alarmStr, text, sizeof(_alarmStr) - 1); _alarmStr[sizeof(_alarmStr) - 1] = 0; }
  else if (first) _alarmStr[0] = 0;
  if (code != ALM_NONE && code != ALM_ESTOP) { stopMotion(); }
  if (first && onEvent) onEvent(code, alarmText());
}
void Arm::clearAlarm() { _alarm = ALM_NONE; _alarmStr[0] = 0; }

bool Arm::guardStart(uint8_t *why) {
  if (_estop)               { if (why) *why = 20; return false; }
  if (_alarm && _alarm != ALM_COM_WDOG) { if (why) *why = 21; return false; }
  if (!_servo)              { if (why) *why = 60; return false; }
  if (inhibit && inhibit()) { if (why) *why = 10; return false; }
  return true;
}

// ------------------------------------------------------------------ 使能 ----
bool Arm::setServo(bool on, uint8_t *why) {
  lock();
  if (on) {
    if (_estop) { unlock(); if (why) *why = 20; return false; }
    if (inhibit && inhibit()) { unlock(); if (why) *why = 10; return false; }
    pca.setEnabled(true);
    _servo = true;
    for (int a = 0; a < N_AXIS; a++) _us[a] = -1;      // 强制重刷一遍输出
    outputs();
  } else {
    _servo = false; _state = MS_IDLE; _jogDir[0] = 0;
    for (int i = 0; i < N_AXIS; i++) _jogDir[i] = 0;
    pca.setEnabled(false);
    _idleSince = millis();
  }
  unlock();
  if (onEvent) onEvent(200 + (on ? 1 : 0), on ? "SERVO ON" : "SERVO OFF");
  return true;
}

// ------------------------------------------------------------------ 输出 ----
void Arm::outputs() {
  if (!_servo) return;
  for (int a = 0; a < N_AXIS; a++) {
    int us = usFromAng((uint8_t)a, _ang[a]);
    if (us != _us[a]) {
      _us[a] = us; _usTgt[a] = us;
      pca.setPulseUs(CFG_CH_OF_AXIS[a], us);
    }
  }
}

// 归一化梯形位置（S 形太贵，梯形够工业用）
float Arm::rampPos(float tMs) const {
  if (_durMs == 0) return 1.0f;
  float T = (float)_durMs, tr = (float)_rampMs, t = tMs;
  if (t <= 0) return 0;
  if (t >= T) return 1.0f;
  float vmax = 1.0f / (T - tr);                       // tr = 每侧加速段时间
  if (t < tr)          return 0.5f * (vmax / tr) * t * t;
  if (t > T - tr)      { float e = T - t; return 1.0f - 0.5f * (vmax / tr) * e * e; }
  return 0.5f * vmax * tr + vmax * (t - tr);
}

bool Arm::startSeg(int16_t durMsIn, uint8_t mode, uint16_t dwellMs) {
  if (durMsIn < CFG_MIN_MOVE_MS) durMsIn = CFG_MIN_MOVE_MS;
  if (durMsIn > CFG_MAX_MOVE_MS) durMsIn = CFG_MAX_MOVE_MS;
  float frac = 0.5f - 0.045f * (float)(S.accelLevel - 1);     // 档位 1 最柔、10 最硬
  if (frac < 0.05f) frac = 0.05f;
  _durMs  = durMsIn;
  _rampMs = (uint32_t)((float)durMsIn * frac);
  if (_rampMs * 2 > (uint32_t)durMsIn) _rampMs = (uint32_t)durMsIn / 2;   // 2·tr ≤ T
  if (_rampMs < 10) _rampMs = 10;
  if (_rampMs * 2 > (uint32_t)durMsIn) _rampMs = (uint32_t)durMsIn / 2;   // 再夹一次，保证 T-tr>0
  _dwellMs = dwellMs;
  _tMs = 0; _u = 0;
  _mode = (_nextMode == MODE_HOME) ? MODE_HOME : mode;
  _nextMode = MODE_JOINT;
  for (int a = 0; a < N_AXIS; a++) _from[a] = _ang[a];
  if (_mode == MODE_LINE) kin.forward(_ang, _pFrom);
  _dwellMs = dwellMs;
  _state = MS_MOVE;
  return true;
}

// ------------------------------------------------------------- 运动指令 ------
bool Arm::moveAng(const int16_t *a10, uint8_t mask, uint16_t vPct, uint16_t dwellMs) {
  lock(); uint8_t why = 0;
  bool ok = guardStart(&why);
  int16_t tgt[N_AXIS];
  for (int i = 0; i < N_AXIS; i++) tgt[i] = (mask & (1 << i)) ? a10[i] : _ang[i];
  if (ok) {
    for (int i = 0; i < N_AXIS; i++)
      if ((mask & (1 << i)) && !withinLimits((uint8_t)i, tgt[i])) {
        unlock();
        char t[48]; snprintf(t, sizeof(t), "J%d 超限 %d (允许 %d..%d)", i + 1, tgt[i], softLo(i), softHi(i));
        setAlarm(ALM_LIMIT, t);
        if (why) *why = 22;
        return false;
      }  }
  if (ok) {
    float gv = (float)S.globalSpeedPct / 100.0f * (float)(vPct ? vPct : 100) / 100.0f;
    if (gv < 0.01f) gv = 0.01f;
    float tmax = (float)CFG_MIN_MOVE_MS;
    for (int i = 0; i < N_AXIS; i++) {
      if (!(mask & (1 << i))) continue;
      float d = fabsf((float)tgt[i] - (float)_ang[i]);
      float sp = (float)S.ax[i].speedMax * gv;
      if (sp < 1.0f) sp = 1.0f;
      float ti = d * 1000.0f / sp;
      if (ti > tmax) tmax = ti;
    }
    for (int i = 0; i < N_AXIS; i++) _tgt[i] = tgt[i];
    startSeg((int16_t)lroundf(tmax), MODE_JOINT, dwellMs);
    _mask = mask;
  }
  unlock();
  if (!ok) { if (why) *why = 21; return false; }
  return true;
}

bool Arm::moveUs(const int16_t *us, uint8_t mask, uint16_t vPct, uint16_t dwellMs) {
  int16_t a[N_AXIS];
  for (int i = 0; i < N_AXIS; i++) a[i] = (mask & (1 << i)) ? angFromUs((uint8_t)i, us[i]) : _ang[i];
  return moveAng(a, mask, vPct, dwellMs);
}
bool Arm::moveCounts(const uint16_t *cnt, uint8_t mask, uint16_t vPct, uint16_t dwellMs) {
  int16_t us[N_AXIS];
  for (int i = 0; i < N_AXIS; i++) {
    float f = pca.countsToUs((uint16_t)cnt[i]);
    us[i] = (mask & (1 << i)) ? (int16_t)lroundf(f) : 0;
  }
  return moveUs(us, mask, vPct, dwellMs);
}
bool Arm::moveUsAll(const int16_t *us, uint16_t ms) {
  // PLC 直控脉宽：给定过渡时间，不做速度推导
  lock(); uint8_t why = 0;
  if (!guardStart(&why)) { unlock(); return false; }
  for (int i = 0; i < N_AXIS; i++) {
    int16_t a = angFromUs((uint8_t)i, us[i]);
    if (!withinLimits((uint8_t)i, a)) { unlock(); setAlarm(ALM_LIMIT, "直控脉宽超软限位"); return false; }
    _tgt[i] = a;
  }
  startSeg((int16_t)ms, MODE_JOINT, 0);
  unlock();
  return true;
}

bool Arm::moveLinePose(const Pose &to, uint16_t vPct, uint16_t dwellMs) {
  int16_t t10[N_AXIS];
  int16_t cur[N_AXIS]; getAng(cur);
  // 先解目标；J5 保持
  if (!kin.inverse(to, S.ikElbow, t10)) { setAlarm(ALM_IK_FAIL, "目标位姿不可达"); return false; }
  for (int i = 0; i < 4; i++)
    if (!withinLimits((uint8_t)i, t10[i])) {
      char tx[48]; snprintf(tx, sizeof(tx), "MOVL 逆解后 J%d 超限", i + 1);
      setAlarm(ALM_LIMIT, tx); return false;
    }
  // 姿态角过大先做关节运动过渡，避免直线插补中途不可达（类 ABB 的"先调姿态再走直线"）
  float da = fabsf(degNorm(to.a - deg10ToD(cur[3] + cur[2] + cur[1])));
  lock(); uint8_t why = 0;
  if (!guardStart(&why)) { unlock(); return false; }
  for (int i = 0; i < N_AXIS; i++) _tgt[i] = (i < 4) ? t10[i] : cur[i];
  _pTo = to;
  float gv = (float)S.globalSpeedPct / 100.0f * (float)(vPct ? vPct : 100) / 100.0f;
  if (gv < 0.01f) gv = 0.01f;
  Pose p0; kin.forward(cur, p0);
  float dist = sqrtf(powf(to.x - p0.x, 2) + powf(to.y - p0.y, 2) + powf(to.z - p0.z, 2));
  float tt = dist * 10.0f / gv;                      // 经验：100 % 时末端约 100 mm/s
  if (da > 60.0f) tt += 400;
  if (tt < CFG_MIN_MOVE_MS) tt = CFG_MIN_MOVE_MS;
  startSeg((int16_t)lroundf(tt), MODE_LINE, dwellMs);
  unlock();
  return true;
}

bool Arm::moveLineAng(const int16_t *a10, uint16_t vPct, uint16_t dwellMs) {
  // 目标角 → 目标位姿 → 直线过去（J5 不参与位姿，直接沿用给定点）
  Pose p; kin.forward(a10, p);
  if (!moveLinePose(p, vPct, dwellMs)) return false;
  lock(); _tgt[4] = a10[4]; unlock();
  return true;
}

bool Arm::movePoint(uint8_t ptIdx, bool linear, uint16_t vPct) {
  if (ptIdx >= N_PT) return false;
  TeachPoint &p = PTS[ptIdx];
  uint16_t v = vPct ? vPct : p.v;
  if (linear) {
    int16_t a[N_AXIS];
    for (int i = 0; i < N_AXIS; i++) a[i] = angFromUs((uint8_t)i, p.us[i]);
    return moveLineAng(a, v, p.dwellMs);
  }
  int16_t a[N_AXIS];
  for (int i = 0; i < N_AXIS; i++) a[i] = angFromUs((uint8_t)i, p.us[i]);
  return moveAng(a, 0x1F, v, p.dwellMs);
}

// ---------------------------------------------------------------- 点动 ------
bool Arm::jog(uint8_t axis1, int8_t dir, uint8_t speedPct) {
  lock();
  if (axis1 < 1 || axis1 > N_AXIS) { unlock(); return false; }
  uint8_t a = axis1 - 1;
  if (dir > 1) dir = 1; if (dir < -1) dir = -1;
  if (dir != 0 && !guardStart(nullptr)) { unlock(); return false; }
  _jogDir[a] = dir ? (dir > 0 ? 1 : 2) : 0;
  _jogSpd[a] = speedPct ? speedPct : 100;
  bool any = false;
  for (int i = 0; i < N_AXIS; i++) if (_jogDir[i]) any = true;
  if (any) {
    _state = MS_JOG;
    _jogDeadline = millis() + 600;                   // 点动看门狗：上位机掉线 600ms 内自动停
  } else {
    _state = MS_IDLE; _idleSince = millis();
  }
  unlock();
  return true;
}

void Arm::jogTick(float dtMs) {
  if (millis() > _jogDeadline) {                     // 没有续期 → 认为上位机没了
    for (int i = 0; i < N_AXIS; i++) _jogDir[i] = 0;
    _state = MS_IDLE; _idleSince = millis(); return;
  }
  bool any = false;
  for (int i = 0; i < N_AXIS; i++) {
    if (!_jogDir[i]) continue;
    any = true;
    float sp = (float)S.ax[i].jogSpeed * (0.2f + 0.8f * (float)_jogSpd[i] / 100.0f)
             * ((float)S.globalSpeedPct / 100.0f);
    float d = sp * dtMs / 1000.0f;                   // 0.1°
    int32_t v = _ang[i] + (_jogDir[i] == 1 ? (int32_t)ceilf(d) : -(int32_t)ceilf(d));
    int16_t lo = softLo((uint8_t)i), hi = softHi((uint8_t)i);
    if (v > hi) v = hi; if (v < lo) v = lo;
    _ang[i] = (int16_t)v; _tgt[i] = _ang[i];
  }
  outputs();
  if (!any) { _state = MS_IDLE; _idleSince = millis(); }
}

// ---------------------------------------------------------------- 回零 ------
// 回零轨迹：J4 俯仰先水平 → J3 收小臂 → J2 抬大臂 → J1 底座回 0 → J5 夹具中位。
// 每段只动 1 个轴，顺序按"先让末端离开工件/地面，再收臂"的原则排列。
bool Arm::home(uint16_t vPct) {
  lock(); uint8_t why = 0;
  bool ok = guardStart(&why);
  if (ok) { _homeV = vPct ? vPct : 30; _homeStage = 0; _homeActive = true; }
  unlock();
  if (!ok) return false;
  homeAdvance();
  return true;
}

void Arm::homeAdvance() {
  static const uint8_t order[N_AXIS] = {3, 2, 1, 0, 4};   // 轴下标顺序（J4,J3,J2,J1,J5）
  lock();
  if (!_homeActive) { unlock(); return; }
  if (_homeStage >= N_AXIS) {                        // 全部完成
    _homeActive = false; _state = MS_IDLE; _idleSince = millis();
    unlock();
    if (onEvent) onEvent(210, "HOME DONE");
    return;
  }
  uint8_t ax = order[_homeStage++];
  int16_t tgt[N_AXIS];
  for (int i = 0; i < N_AXIS; i++) tgt[i] = _ang[i];
  tgt[ax] = S.ax[ax].homeAng;
  uint16_t v = _homeV;
  _nextMode = MODE_HOME;                             // 让本段轨迹结束时继续下一阶段
  unlock();

  if (!moveAng(tgt, (uint8_t)(1 << ax), v, 60)) {    // 被拒绝（联锁/急停/超限）→ 终止回零
    lock(); _homeActive = false; _nextMode = MODE_JOINT;
    _state = MS_IDLE; _idleSince = millis(); unlock();
  }
}

// ------------------------------------------------------- PLC 脉冲跟随 -------
// extVals[i]：来自 PLC 的偏移量，±1000 对应 ±整个标定行程；us = base + val*scale/1000
bool Arm::followExt(const int16_t *extVals, uint8_t qty, uint16_t ms, uint16_t vPct) {
  if (!extVals) return false;
  if (qty > N_AXIS) qty = N_AXIS;
  int16_t us[N_AXIS]; getUs(us);
  for (int i = 0; i < qty; i++) {
    int32_t v = (int32_t)extVals[i] * (int32_t)S.extFollowUsScale / 1000;
    us[i] = (int16_t)(S.extFollowUsBase + v);
  }
  uint8_t mask = (uint8_t)((1u << qty) - 1u);
  return ms ? moveUsAll(us, ms) : moveUs(us, mask, vPct, 0);
}

void Arm::stopMotion() {
  lock();
  for (int i = 0; i < N_AXIS; i++) { _jogDir[i] = 0; _tgt[i] = _ang[i]; }
  if (_state == MS_MOVE || _state == MS_JOG || _state == MS_HOME) {
    _state = MS_IDLE; _idleSince = millis(); _tMs = 0; _durMs = 0; _dwellMs = 0;
  }
  unlock();
}

void Arm::tripEstop(uint8_t code) {
  lock();
  _estop = true; _alarm = code;
  for (int i = 0; i < N_AXIS; i++) _jogDir[i] = 0;
  _state = MS_ESTOP; _servo = false;
  _durMs = 0; _dwellMs = 0;
  pca.setEnabled(false);
  snprintf(_alarmStr, sizeof(_alarmStr), "%s", almName(code));
  unlock();
  if (onEvent) onEvent(code, "ESTOP");
}

bool Arm::clearEstop() {
  if (!_estop) return true;
  lock();
  _estop = false; _alarm = ALM_NONE; _alarmStr[0] = 0;
  _state = MS_IDLE; _idleSince = millis();
  unlock();
  if (onEvent) onEvent(211, "ESTOP CLEARED");
  return true;
}

// ------------------------------------------------------------------ tick ----
void Arm::tick() {
  uint32_t now = micros();
  float dtMs = (float)(now - _lastMicros) / 1000.0f;
  _lastMicros = now;
  if (dtMs < 0) dtMs = 0;
  if (dtMs > 20) dtMs = 20;                          // 被长任务打断时不跳步
  _ticks++;
  lock();
  switch (_state) {
    case MS_MOVE: {
      _tMs += dtMs;
      float u = rampPos(_tMs);
      _u = u;
      if (_mode == MODE_LINE) {
        Pose p; kin.blend(_pFrom, _pTo, u, p);
        int16_t t10[N_AXIS];
        if (!kin.inverse(p, S.ikElbow, t10)) {       // 中途不可达：停在上一有效位置并报警
          unlock();
          setAlarm(ALM_IK_FAIL, "直线插补中途不可达，已停");
          lock(); _state = MS_IDLE; _idleSince = millis();
          break;
        }
        for (int i = 0; i < 4; i++) _ang[i] = t10[i];
        _ang[4] = _tgt[4];
      } else {
        for (int i = 0; i < N_AXIS; i++)
          _ang[i] = _from[i] + (int16_t)lroundf((_tgt[i] - _from[i]) * u);
      }
      outputs();
      if (_tMs >= _durMs) {                           // 轨迹结束：贴齐目标
        for (int i = 0; i < N_AXIS; i++) _ang[i] = _tgt[i];
        outputs();
        if (_tMs >= (uint32_t)(_durMs + _dwellMs)) {
          bool wasHome = (_mode == MODE_HOME);
          if (wasHome) {                             // 回零：继续下一阶段（homeAdvance 自己加锁）
            _mode = MODE_JOINT; unlock(); homeAdvance(); lock();
          } else { _state = MS_IDLE; _idleSince = millis(); }
        }
      }
      break;
    }
    case MS_JOG: jogTick(dtMs); break;
    case MS_HOME: unlock(); homeAdvance(); lock(); break;
    default: break;
  }
  unlock();
}

// ------------------------------------------------------------------ 标定 ----
bool Arm::calibApply(uint8_t ax, const char *end, int usVal) {
  if (ax >= N_AXIS || !end) return false;
  lock();
  AxisCal &x = S.ax[ax];
  int v = usVal ? usVal : _us[ax];
  if (v < 300 || v > 3000) { unlock(); return false; }
  if (!strcasecmp(end, "MIN")) x.usMin = (int16_t)v;
  else if (!strcasecmp(end, "MAX")) x.usMax = (int16_t)v;
  else if (!strcasecmp(end, "MID")) {          // 中点：把当前 µs 设为行程中点（按比例重算两端）
    int mid = (x.usMin + x.usMax) / 2;
    int d = v - mid; x.usMin += d; x.usMax += d;
  } else { unlock(); return false; }
  if (x.usMax - x.usMin < 100) { unlock(); return false; }
  normalizeAxisCfg();
  _ang[ax] = angFromUs(ax, _us[ax]); _tgt[ax] = _ang[ax];
  unlock();
  return true;
}
bool Arm::axisSetDir(uint8_t ax, int8_t dir) {
  if (ax >= N_AXIS) return false;
  lock(); S.ax[ax].dir = (dir < 0) ? -1 : 1; normalizeAxisCfg();
  _ang[ax] = angFromUs(ax, _us[ax]); _tgt[ax] = _ang[ax]; unlock();
  return true;
}
bool Arm::axisSetRange(uint8_t ax, int16_t span10) {
  if (ax >= N_AXIS || span10 < 10) return false;
  lock();
  int16_t mid = (int16_t)(((int32_t)S.ax[ax].angAtMin + S.ax[ax].angAtMax) / 2);
  S.ax[ax].angAtMin = (int16_t)(mid - span10 / 2);
  S.ax[ax].angAtMax = (int16_t)(mid + span10 / 2);
  S.ax[ax].softLo = S.ax[ax].angAtMin; S.ax[ax].softHi = S.ax[ax].angAtMax;
  normalizeAxisCfg();
  _ang[ax] = angFromUs(ax, _us[ax]); _tgt[ax] = _ang[ax];
  unlock();
  return true;
}
bool Arm::axisSetSpeed(uint8_t ax, int16_t sp10) {
  if (ax >= N_AXIS || sp10 < 10) return false;
  lock(); S.ax[ax].speedMax = sp10; unlock(); return true;
}
void Arm::applyCalibToAng() { normalizeAxisCfg(); lock(); for (int i = 0; i < N_AXIS; i++) { _ang[i] = angFromUs((uint8_t)i, _us[i]); _tgt[i] = _ang[i]; } unlock(); }
