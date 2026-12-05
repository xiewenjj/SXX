// ============================================================================
//  storage.h — 配置 / 点位 / 示教程序 的持久化
//   · 配置 + 点位 → NVS (Preferences)，掉电保留、擦写寿命长
//   · 示教程序    → LittleFS 文本文件（CFG_USE_LITTLEFS=0 时退化为 NVS blob，
//                   或完全无文件系统时只留在 RAM，掉电丢失，日志会提示）
// ============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"

#define CFG_MAGIC   0x41424235u   // "ABB5"
// 结构体布局变了就必须 +1（cfgLoad() 见到不匹配会丢弃旧值用默认，避免读到错位数据）
// v2: 增加 arrivalBit / settleMs
#define CFG_VERSION 2

struct AxisCal {
  int16_t usMin, usMax;        // 标定行程两端脉宽
  int16_t angAtMin, angAtMax;  // 对应角度 0.1°（angAtMax > angAtMin 约定）
  int8_t  dir;                 // +1 / -1 轴方向
  int16_t speedMax;            // 0.1°/s
  int16_t jogSpeed;            // 0.1°/s
  int16_t softLo, softHi;      // 额外软限位（0.1°，在 angAtMin/Max 之内再收紧）
  int16_t homeAng;             // 回零角度 0.1°
};

struct Settings {
  uint32_t magic = CFG_MAGIC;
  uint16_t version = CFG_VERSION;
  uint16_t size = sizeof(Settings);

  // ---- 网络 ----
  uint8_t  ip[4], gw[4], mask[4], dns[4];
  uint8_t  useDhcp;
  char     hostname[16];
  uint16_t portModbus, portHttp, portAcp, portAcpRev;

  // ---- Modbus / PLC ----
  uint8_t  mbMode;             // 0=SLAVE 1=ARM 2=HOST 3=OFF
  uint8_t  mbUnit;
  uint8_t  plcIp[4];
  uint16_t plcPort;
  uint16_t mbPeriodMs, mbTimeoutMs, mbRetry;
  int16_t  mapInCoil, mapOutCoil, mapExtIr, mapWHr, mapRHr, mapDi; // 0 基地址，-1=禁用
  uint16_t comTimeoutMs;       // 通讯看门狗

  // ---- 运动/机械 ----
  AxisCal  ax[N_AXIS];
  float    L1, L2, L3, shoulderH, baseR, safeZ;
  int16_t  globalSpeedPct;     // 1..100
  uint8_t  accelLevel;         // 1..10
  uint8_t  ikElbow;            // 0/1
  uint8_t  ctrlMode;           // 0=ACP 1=角度 2=µs 3=count 4=笛卡尔
  uint16_t ctrlMoveMs;         // 直控每段过渡时间
  uint16_t extFollowCh, extFollowQty, extFollowUsBase, extFollowUsScale;

  // ---- 示教 ----
  uint8_t  waitbAction;        // 0=报警 1=忽略 2=跳E标签 3=重试
  uint8_t  hsoAutoClr;
  uint8_t  allowMbRaw;
  uint8_t  prgId;              // 当前程序号 0..7
  char     prgName[N_PRG][12];
  char     ptName[N_PT][PT_NAME_LEN];
  uint8_t  ptUsed[N_PT];

  // ---- 夹具 ----
  int16_t  gripCloseUs, gripOpenUs;
  uint8_t  gripIsAxis5;        // 1=J5 当夹爪（0=当法兰回转）

  // ---- 安全 ----
  uint8_t  estopPin, estopActiveLow;
  uint8_t  interlockBit;       // IN 位号，=0 时禁止运行；255=不启用
  uint8_t  arrivalBit;         // PLC 映像 IN 位号 = 真实"舵机到位"反馈（舵机驱动器 ARR 信号）；255=只看轨迹走完
  uint8_t  servoOnBoot;
  uint16_t settleMs;           // 轨迹结束后额外等待多久才算到位
  uint32_t saveCounter;
  uint32_t reserved[3];
};

struct TeachPoint {
  char    name[PT_NAME_LEN];
  int16_t us[N_AXIS];
  uint16_t v;
  uint16_t dwellMs;
  char     note[20];
};

extern Settings S;              // 运行期唯一配置实例
extern TeachPoint PTS[N_PT];

void fsInit();                          // LittleFS 挂载（失败则程序只放 RAM）
bool storageReady();
void cfgDefaults();                       // 填编译期默认值
bool cfgLoad();                           // 读 NVS（失败→defaults）
bool cfgSave();                           // 写 NVS
void cfgResetFactory();                   // 清 NVS + defaults + 删程序

// 存点位：us 由调用者从运动层取好传进来（storage 不依赖 arm.h，避免循环包含）
bool ptSaveUs(int idx, const char *name, const int16_t *us);
int  ptFind(const char *nameOrIdx);       // "P5"/"pick"/"3" → 下标，-1 未找到
bool ptSet(int idx, const int16_t *us, const char *name, uint16_t v);
bool ptDelete(int idx);
bool ptSaveAll();                         // 落盘

// ---- 示教程序文本 ----
bool prgExists(const char *name);
int  prgList(char buf[128]);              // "a,b,c" → 返回个数
bool prgWrite(const char *name, const char *text, uint16_t len);
int  prgRead(const char *name, char *out, int cap);   // 返回长度，-1=失败
bool prgDelete(const char *name);
bool prgValidate(const char *text, uint16_t len, int *errLine, char *errText, int errCap);
