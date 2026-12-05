// ============================================================================
//  pca9685.h/.cpp — 16 通道 PWM 舵机驱动（自带 I2C，无第三方库）
//
//  分辨率说明（重要）：PCA9685 的 ON/OFF 计数器只有 12 bit，一个 PWM 周期被
//  切成 4096 份，所以脉宽量化步进 = 周期/4096：
//      50 Hz → 20 ms / 4096 = 4.88 µs   → 0..300° 行程下约 0.73° 一跳（会抖）
//     100 Hz → 10 ms / 4096 = 2.44 µs   → 约 0.37°（本工程默认）
//     200 Hz →  5 ms / 4096 = 1.22 µs   → 约 0.18°（需舵机支持高刷新）
//  高刷新的代价：脉宽必须 < 周期（2500 µs 在 100 Hz 时占 25 %，安全；
//  500 Hz 就装不下了），且部分舵机在 <10 ms 刷新下会发热。按舵机手册取舍。
// ============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"

#define PCA_REG_MODE1      0x00
#define PCA_REG_MODE2      0x01
#define PCA_REG_LED0_ON_L  0x06
#define PCA_REG_LED_FULLON 0x10        // OFF_H bit4 = FULL ON
#define PCA_REG_T0ONLSB    0x90
#define PCA_REG_PRE_SCALE  0xFE
#define PCA_REG_TESTMODE   0xFD
#define PCA_REG_OUTTEST    0xFF

#define PCA_MODE1_SLEEP    0x01
#define PCA_MODE1_AI      0x20
#define PCA_MODE1_RESTART 0x80
#define PCA_MODE1_EXTCLK  0x40
#define PCA_MODE2_OUTDRV  0x04
#define PCA_TOFF_BIT      0x10         // LEDn_ON_H bit4: 强制最小导通 1 count

class Pca9685 {
public:
  bool     begin(uint8_t addr = CFG_PCA_ADDR);
  void     setFrequency(float hz);                 // 自动算 prescale（会先 sleep 再 restart）
  float    frequency() const { return _hz; }
  void     setEnabled(bool on);                    // 总开关（关=全部脉宽归零且停更新）
  bool     enabled() const { return _en; }
  bool     ok() const { return _ok; }

  // 12 bit 计数直接写（PLC 直控脉冲模式 CTRL_MODE=3 用）
  void     setCounts(uint8_t ch, uint16_t on, uint16_t off);
  uint16_t countsOf(uint8_t ch) const { return _off[ch]; }
  void     setPulseUs(uint8_t ch, int us);         // µs → 计数，带限幅与 FULL-ON 保护
  void     pulseToOff(uint8_t ch);                 // 关闭该通道输出
  uint16_t usToCounts(float us) const { return (uint16_t)lroundf(us * 4096.0f / periodUs()); }
  float    countsToUs(uint16_t c) const { return (float)c * periodUs() / 4096.0f; }
  float    maxPulseUs() const { return periodUs() * 0.72f; }   // 允许的最大占空 ~72 %

  void     allOff();
  void     dump(Stream &s);                        // 调试：打印 16 通道状态
  bool     probe();                                // 读 MODE1 验证地址在线
  float    periodUs() const { return 1000000.0f / (_hz > 1.0f ? _hz : 50.0f); }

private:
  uint8_t _addr = CFG_PCA_ADDR;
  float   _hz   = CFG_PCA_FREQ_HZ;
  bool    _en   = false;
  bool    _ok   = false;
  uint16_t _off[16] = {0};
  uint16_t _on[16]  = {0};
  bool    wr8(uint8_t r, uint8_t v);
  uint8_t rd8(uint8_t r, uint8_t *status = nullptr);   // status: 0=I2C 正常
};

extern Pca9685 pca;
uint32_t pcaI2cErrors();
