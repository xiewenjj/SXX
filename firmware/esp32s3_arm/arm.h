// ============================================================================
//  arm.h — 5 轴运动内核（1 kHz tick、梯形插补、软限位、回零、急停、标定换算）
//
//  线程模型：
//    · tick() 只允许在 motion task 里调用（1 kHz）
//    · 其它方法（move*/jog/servo…）可以从 netTask / executor task 调用，内部用互斥量保护
//      —— 临界区只碰 RAM 状态，I²C 写在最坏情况 ~0.3 ms，对 1 kHz 周期可接受
//  位置反馈：本工程用舵机，没有编码器反馈。"到位"= 轨迹完成 + settleMs，
//    若现场把舵机驱动器的 ARR(到位) 信号接到了 PLC 映像，则配置 S.arrivalBit 后
//    额外要求该位为 1，超时报警 3（SERVO_FB_LOSS）。
// ============================================================================
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "config.h"
#include "storage.h"
#include "kinematics.h"

enum MState : uint8_t { MS_IDLE = 0, MS_MOVE = 1, MS_JOG = 2, MS_HOME = 3, MS_ESTOP = 4 };

// 报警码（与 docs/03 的错误码表一致）
#define ALM_NONE        0
#define ALM_ESTOP       1
#define ALM_LIMIT       2
#define ALM_FB_LOSS     3
#define ALM_IK_FAIL     4
#define ALM_COM_WDOG    5
#define ALM_WAITB_TO   22
#define ALM_I2C_FAIL   30
#define ALM_FS_FAIL    32

class Arm {
public:
  bool     begin();
  void     tick();                                  // 1 kHz

  // ---------------- 状态 ----------------
  MState   state();
  bool     busy();
  bool     inPos();
  bool     servoOn();
  bool     estopLatched() { return _estop; }
  uint8_t  alarmCode();
  const char* alarmText();
  void     getAng(int16_t *out10);                  // 当前命令角 0.1°
  void     getTgt(int16_t *out10);
  void     getUs(int16_t *out);
  void     getPose(Pose &p);
  uint32_t moveRemainMs();
  uint16_t movePct();
  float    leadAxisSpeed();                         // 0.1°/s，示波用

  // ---------------- 指令 ----------------
  bool     setServo(bool on, uint8_t *why = nullptr);
  bool     jog(uint8_t axis1, int8_t dir, uint8_t speedPct = 0);   // dir: -1/0/+1
  bool     moveAng(const int16_t *a10, uint8_t mask, uint16_t vPct, uint16_t dwellMs = 0);
  bool     moveUs(const int16_t *us, uint8_t mask, uint16_t vPct, uint16_t dwellMs = 0);
  bool     moveCounts(const uint16_t *cnt, uint8_t mask, uint16_t vPct, uint16_t dwellMs = 0);
  bool     moveUsAll(const int16_t *us, uint16_t ms);              // PLC 直控脉宽（给定过渡时间）
  bool     moveLinePose(const Pose &to, uint16_t vPct, uint16_t dwellMs = 0);
  bool     moveLineAng(const int16_t *a10, uint16_t vPct, uint16_t dwellMs = 0);
  bool     movePoint(uint8_t ptIdx, bool linear, uint16_t vPct);
  bool     home(uint16_t vPct = 30);
  void     homeAdvance();                           // 起回零的下一阶段（锁安全，可在别处调用）
  bool     homing() { return _homeActive; }
  // EXTFOLLOW：extVals[i] 是 PLC 送来的偏移量（±1000 = ±行程的 100 %）
  bool     followExt(const int16_t *extVals, uint8_t qty, uint16_t ms, uint16_t vPct);
  void     stopMotion();                            // 冻结当前位置（不断使能）
  void     tripEstop(uint8_t code = ALM_ESTOP);
  bool     clearEstop();
  void     setAlarm(uint8_t code, const char *text = nullptr);
  void     clearAlarm();
  void     setGlobalSpeed(uint8_t pct) { S.globalSpeedPct = pct; }

  // ---------------- 换算 / 标定 ----------------
  int16_t  angFromUs(uint8_t ax, int us) const;     // µs → 0.1°（含 dir）
  int      usFromAng(uint8_t ax, int16_t a10) const;
  int16_t  softLo(uint8_t ax) const;
  int16_t  softHi(uint8_t ax) const;
  bool     withinLimits(uint8_t ax, int16_t a10) const;
  bool     axisLimitHit(uint8_t ax);        // 当前角度已贴到软限位（DI 10019..10023 用）
  bool     calibApply(uint8_t ax, const char *end, int usVal);      // CALIB ax MIN/MAX/MID
  bool     axisSetDir(uint8_t ax, int8_t dir);
  bool     axisSetRange(uint8_t ax, int16_t angSpan10);
  bool     axisSetSpeed(uint8_t ax, int16_t sp10);
  void     applyCalibToAng();                       // 标定变了 → 重算当前 ang10（保持 µs 不变）

  // 由 main 注册的联锁检查（返回 true = 现在禁止任何运动，例如 PLC 安全信号没给）
  bool (*inhibit)() = nullptr;
  // 由 teach/acp 注册的事件出口（推 EVT 行 / 记日志），在 motion task 里被调用 → 必须很短
  void (*onEvent)(uint8_t code, const char *text) = nullptr;

  uint32_t ticks() const { return _ticks; }
  uint32_t i2cSkips() const { return _pcaSkip; }

private:
  void     lock()   { if (_m) xSemaphoreTake(_m, portMAX_DELAY); }
  void     unlock() { if (_m) xSemaphoreGive(_m); }
  bool     guardStart(uint8_t *why);
  void     outputs();                               // ang10 → µs → PCA9685（仅变化才写）
  float    rampPos(float tMs) const;                // 归一化梯形位置 u∈[0,1]
  bool     startSeg(int16_t durMsIn, uint8_t mode, uint16_t dwellMs);
  void     jogTick(float dtMs);
  static const char* almName(uint8_t c);

  SemaphoreHandle_t _m = nullptr;
  int16_t  _ang[N_AXIS]   = {0};
  int16_t  _tgt[N_AXIS]   = {0};
  int16_t  _from[N_AXIS]  = {0};
  int16_t  _us[N_AXIS]    = {0};
  int16_t  _usTgt[N_AXIS] = {0};
  uint8_t  _mask          = 0x1F;
  MState   _state         = MS_IDLE;
  uint8_t  _mode          = 0;                      // 0=JOINT 1=LINE 2=HOME
  uint32_t _tMs = 0, _durMs = 0, _rampMs = 0, _dwellMs = 0;
  uint32_t _idleSince = 0, _settledAt = 0;
  bool     _servo = false, _estop = false;
  uint8_t  _alarm = ALM_NONE;
  char     _alarmStr[48] = {0};
  uint8_t  _jogDir[N_AXIS] = {0};
  uint8_t  _jogSpd[N_AXIS] = {0};
  uint32_t _jogDeadline = 0;
  uint8_t  _homeStage = 0;                          // 回零阶段索引（俯仰→小臂→大臂→底座→夹具）
  uint8_t  _nextMode = 0;                           // 下一段用 MODE_JOINT / MODE_HOME
  bool     _homeActive = false;
  uint16_t _homeV = 30;
  Pose     _pFrom, _pTo;
  uint32_t _ticks = 0, _pcaSkip = 0;
  uint32_t _lastMicros = 0;
  float    _u = 0;
};

extern Arm arm;
