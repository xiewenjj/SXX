// ============================================================================
//  pca9685.cpp — 见 pca9685.h 顶部的分辨率说明
// ============================================================================
#include "pca9685.h"
#include <Wire.h>

Pca9685 pca;

// 各通道上升沿错开 count 数，避免 5 路舵机同时刻拉电流导致电源跌落 → W5500 掉线。
// 100 Hz 时 64 count ≈ 0.156 ms，5 路共占 0.78 ms，余量足够。
#ifndef CFG_PCA_STAGGER
#define CFG_PCA_STAGGER 1
#endif
#ifndef CFG_PCA_STAGGER_STEP
#define CFG_PCA_STAGGER_STEP 64
#endif

static uint32_t s_i2cErr = 0;
uint32_t pcaI2cErrors() { return s_i2cErr; }

bool Pca9685::begin(uint8_t addr) {
  _addr = addr;
#if CFG_PCA_OE_PIN >= 0
  pinMode(CFG_PCA_OE_PIN, OUTPUT);
  digitalWrite(CFG_PCA_OE_PIN, HIGH);      // OE 低有效：先关，等配好 PWM 再开
#endif
  // arduino-esp32 3.x 的 begin() 直接把频率当第 3 个参数，并且 setClock() 已不推荐；
  // 2.x 需要 begin(sda,scl) + setClock(hz)。用版本宏分别走，两边都能编。
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  Wire.begin(CFG_I2C_SDA, CFG_I2C_SCL, CFG_I2C_HZ);
#else
  Wire.begin(CFG_I2C_SDA, CFG_I2C_SCL);
  Wire.setClock(CFG_I2C_HZ);
#endif
  delay(2);

  // 软复位：MODE1 = AI|SLEEP 后再写 0x84(RESTART|SLEEP) 是官方推荐序列
  wr8(PCA_REG_MODE1, PCA_MODE1_AI | PCA_MODE1_SLEEP);
  delay(2);
  wr8(PCA_REG_MODE1, PCA_MODE1_RESTART | PCA_MODE1_SLEEP);
  delay(2);
  wr8(PCA_REG_MODE1, 0x00);            // AI 关闭, 内部 ACK 使能
  wr8(PCA_REG_MODE2, PCA_MODE2_OUTDRV); // 推挽输出（比开漏抗干扰）
  wr8(PCA_REG_TESTMODE, 0x00);
  wr8(PCA_REG_OUTTEST, 0x00);
  setFrequency(CFG_PCA_FREQ_HZ);
  allOff();
  _en = false;
  _ok = probe();
  return _ok;
}

void Pca9685::setFrequency(float hz) {
  if (hz < 24.0f)  hz = 24.0f;
  if (hz > 1526.0f) hz = 1526.0f;
  // PCA9685 内部时钟典型 25 MHz；prescale = round(fint/(hz*4096)) - 1
  uint8_t pre = (uint8_t)lroundf(25000000.0f / (hz * 4096.0f)) - 1;
  uint8_t m1  = rd8(PCA_REG_MODE1);
  wr8(PCA_REG_MODE1, (m1 | PCA_MODE1_SLEEP));
  delayMicroseconds(10);
  wr8(PCA_REG_PRE_SCALE, pre | 0x80);           // PRG=1 (必须写 auto-increment bit)
  delayMicroseconds(10);
  wr8(PCA_REG_MODE1, m1 & ~PCA_MODE1_SLEEP);
  delayMicroseconds(10);
  wr8(PCA_REG_MODE1, m1 | PCA_MODE1_RESTART);
  delayMicroseconds(10);
  _hz = 1000000.0f / (4096.0f * (pre + 1) / 25.0f / 1000.0f); // 反算实际频率
}

void Pca9685::setEnabled(bool on) {
  _en = on;
#if CFG_PCA_OE_PIN >= 0
  digitalWrite(CFG_PCA_OE_PIN, on ? LOW : HIGH);
#endif
  if (!on) allOff();
}

bool Pca9685::wr8(uint8_t r, uint8_t v) {
  Wire.beginTransmission(_addr);
  Wire.write(r);
  Wire.write(v);
  uint8_t e = Wire.endTransmission();
  if (e) { s_i2cErr++; return false; }
  return true;
}

uint8_t Pca9685::rd8(uint8_t r, uint8_t *st) {
  Wire.beginTransmission(_addr);
  Wire.write(r);
  uint8_t e = Wire.endTransmission(false);
  if (st) *st = e;
  if (e != 0) { s_i2cErr++; return 0; }
  if (Wire.requestFrom((int)_addr, (int)1) != 1) { s_i2cErr++; if (st) *st = 4; return 0; }
  return (uint8_t)Wire.read();
}

bool Pca9685::probe() {
  uint8_t st = 1;
  for (uint8_t i = 0; i < 3 && st; i++) rd8(PCA_REG_MODE1, &st);   // 读通即在线（最多试 3 次）
  return st == 0;
}

void Pca9685::setCounts(uint8_t ch, uint16_t on, uint16_t off) {
  if (ch >= 16) return;
  uint8_t base = PCA_REG_LED0_ON_L + 4 * ch;
  _on[ch] = on; _off[ch] = off;
  Wire.beginTransmission(_addr);
  Wire.write(base);
  Wire.write((uint8_t)(on & 0xFF));
#if CFG_PCA_INT_PULSE
  Wire.write((uint8_t)(((on >> 8) & 0x0F) | PCA_TOFF_BIT));  // 最小导通 1 count
#else
  Wire.write((uint8_t)((on >> 8) & 0x0F));
#endif
  Wire.write((uint8_t)(off & 0xFF));
  Wire.write((uint8_t)((off >> 8) & 0x0F));
  if (Wire.endTransmission() != 0) s_i2cErr++;
}

void Pca9685::setPulseUs(uint8_t ch, int us) {
  if (ch >= 16) return;
  if (us <= 0) { pulseToOff(ch); return; }
  float pu = periodUs();
  if (!_en) { _off[ch] = 0; return; }
  if ((float)us > pu * 0.75f) us = (int)(pu * 0.75f);       // 占空上限保护
  uint16_t width = usToCounts((float)us);
  uint16_t on    = CFG_PCA_STAGGER ? (uint16_t)((ch * CFG_PCA_STAGGER_STEP) & 0xFFF) : 0;
  setCounts(ch, on, (uint16_t)(on + width));                 // 12 bit 回绕由芯片支持
}

void Pca9685::pulseToOff(uint8_t ch) {
  if (ch >= 16) return;
  setCounts(ch, 0, 0);
}

void Pca9685::allOff() {
  for (uint8_t ch = 0; ch < 16; ch++) { _on[ch] = 0; _off[ch] = 0; }
  // 一次 auto-increment 把 0x06..0x45 全清零
  Wire.beginTransmission(_addr);
  Wire.write(PCA_REG_LED0_ON_L);
  for (uint8_t i = 0; i < 64; i++) Wire.write(0);
  if (Wire.endTransmission() != 0) s_i2cErr++;
}

void Pca9685::dump(Stream &s) {
  s.print(F("PCA f=")); s.print(_hz, 1); s.print(F("Hz per=")); s.print(periodUs() / 1000.0f, 2);
  s.print(F("ms en=")); s.print(_en ? 1 : 0); s.print(F(" i2cerr=")); s.println(s_i2cErr);
  for (uint8_t ch = 0; ch < 16; ch++) {
    if (!_on[ch] && !_off[ch]) continue;
    s.print(F("  CH")); if (ch < 10) s.print('0'); s.print(ch);
    s.print(F(" on=")); s.print(_on[ch]); s.print(F(" off=")); s.print(_off[ch]);
    s.print(F(" us=")); s.println(countsToUs((uint16_t)(_off[ch] - _on[ch] & 0xFFF)), 1);
  }
}
