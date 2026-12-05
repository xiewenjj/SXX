/*
  ESP32-S3 + PCA9685 + W5500 类 ABB 舵机机械臂固件
  库: Ethernet (arduino-libraries), Adafruit PWM Servo Driver Library
  开发板: ESP32S3 Dev Module

  接线
    W5500: SCLK=GPIO4  MISO=GPIO5  MOSI=GPIO6  SCS=GPIO10  (RST/INT 不接)
    PCA9685: SDA=GPIO8 SCL=GPIO9 (按你的实际接线改下面的 I2C_SDA/I2C_SCL)
    舵机通道: 15 底座, 14 大臂, 13 小臂, 12 夹具轴, 11 俯仰

  串口命令(115200): ip a.b.c.d / gw a.b.c.d (写入Flash, 重启生效) / show / reboot
  通信: Modbus TCP, 机械臂既是从站(端口502), 也可以做主站去轮询 PLC
  寄存器 (保持寄存器, 0 起始地址, 与 PLC 的 D 区对应: D0 -> 0)
    --- 命令区 (PLC/上位机 -> 机械臂), 共 20 个 ---
    0  CMD  位: b0 RUN启动程序(上升沿) b1 STOP停止(上升沿) b2 HOME回零(上升沿)
              b3 ESTOP急停(电平) b4 RESET复位急停(上升沿, 需先清b3)
              b5 MOVE一次性运动到目标(上升沿) b6 LOOP循环运行(电平) b7 FOLLOW持续跟随目标(电平) b8 MOTOFF松开舵机(电平)
    上升沿命令在固件内锁存, 短于20ms的脉冲也不会丢
    1  速度 1~100 (%)
    2  模式 0=角度 1=脉冲
    3  脉冲当量 (脉冲/度), 脉冲模式用
    5~9   目标角度 x10 (J1~J5), 如 900 = 90.0 度
    10~19 目标脉冲数 int32 x5 (低字在前, 信捷 DWORD 的习惯), 角度 = HOME + 脉冲/当量
    --- 状态区 (机械臂 -> PLC/上位机) ---
    20 状态位: b0 程序运行 b1 运动中 b2 在原点 b3 急停 b4 PLC链路OK b5 跟随中 b6 网线已连 b7 PCA9685正常 b8 舵机已松开
    21 错误码: 0无 2程序为空
    22 当前步  23 程序总步数  24~28 实际角度 x10  29 心跳
    --- 机械臂作主站的配置 (可掉电保存) ---
    40 标志: b0 启用主站 b1 读PLC寄存器块(->0~19) b2 读PLC线圈(6个->CMD低6位) b3 回写状态(20~29->PLC)
    41~44 PLC IP  45 端口  46 单元号  47 轮询周期ms  48 PLC读起始地址  49 PLC写起始地址
    50 PLC线圈起始地址  52 写1=保存配置到Flash  53 链路状态(只读)
    --- 示教程序 ---
    100 点数(<=32)   点i = 110+7*i : J1~J5(x10), 速度%, 延时(100ms)
*/
#include <SPI.h>
#include <Ethernet.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>

// ---------- 引脚 ----------
#define ETH_SCLK 4
#define ETH_MISO 5
#define ETH_MOSI 6
#define ETH_CS   10
#define I2C_SDA  8
#define I2C_SCL  9

// ---------- 网络 ----------
byte mac[] = {0x02, 0x08, 0x20, 0xA5, 0x00, 0x01};
IPAddress localIP(192, 168, 1, 50), gw(192, 168, 1, 1), mask(255, 255, 255, 0);

// ---------- 舵机 (按实际机械结构调整) ----------
const uint8_t CH[5]     = {15, 14, 13, 12, 11};
const float   MIN_A[5]  = {0, 0, 0, 0, 0};
const float   MAX_A[5]  = {180, 180, 180, 180, 180};
const float   HOME_A[5] = {90, 90, 90, 90, 90};
const bool    INV[5]    = {false, false, false, false, false};
#define US_MIN 500
#define US_MAX 2500
#define MAX_SPEED_DPS 120.0f   // 速度100%时的最大角速度 (度/秒)
#define ACC_DPS2      300.0f   // 加减速 (度/秒^2), 越小越柔和

// ---------- 寄存器 ----------
enum {
  R_CMD = 0, R_SPEED = 1, R_MODE = 2, R_PPD = 3, R_TGT = 5, R_PUL = 10,
  R_STATUS = 20, R_ERR = 21, R_STEP = 22, R_NSTEP = 23, R_ACT = 24, R_BEAT = 29,
  R_C_FLAGS = 40, R_C_IP = 41, R_C_PORT = 45, R_C_UNIT = 46, R_C_POLL = 47,
  R_C_RD = 48, R_C_WR = 49, R_C_COIL = 50, R_C_SAVE = 52, R_C_LINK = 53,
  R_PROG = 100, R_PT0 = 110, PT_REGS = 7, MAX_PTS = 32, NREG = 340
};
volatile uint16_t hr[NREG];
volatile bool saveFlag = false, ethLink = false;
volatile uint16_t cmdLatch = 0;   // 锁存的上升沿

Adafruit_PWMServoDriver pwm(0x40);
Preferences prefs;
bool pcaOK = false;

// ---------- 运动状态 ----------
float cur[5], tgt[5], lastW[5], spd = 36, vcur = 0;
bool motorsOff = false;
bool estop = false, prog = false, loopOn = false;
int step = 0, stepState = 0;
uint32_t waitUntil = 0;
uint16_t prevCmd = 0, err = 0;

static inline uint16_t be16(const uint8_t *p) { return (p[0] << 8) | p[1]; }
float clampJ(int j, float a) { return constrain(a, MIN_A[j], MAX_A[j]); }

void writeServo(int j, float a) {
  if (INV[j]) a = 180.0f - a;
  uint16_t us = US_MIN + (US_MAX - US_MIN) * a / 180.0f;
  if (pcaOK) pwm.writeMicroseconds(CH[j], us);
}

bool atTarget() {
  for (int j = 0; j < 5; j++) if (fabs(tgt[j] - cur[j]) > 0.05f) return false;
  return true;
}

void tgtFromRegs() {
  bool pm = hr[R_MODE] == 1;
  for (int j = 0; j < 5; j++) {
    float a;
    if (pm) {
      int32_t p = (int32_t)(((uint32_t)hr[R_PUL + 2 * j + 1] << 16) | hr[R_PUL + 2 * j]);
      a = HOME_A[j] + (hr[R_PPD] ? (float)p / hr[R_PPD] : 0);
    } else a = hr[R_TGT + j] / 10.0f;
    tgt[j] = clampJ(j, a);
  }
}

void holdHere() { for (int j = 0; j < 5; j++) tgt[j] = cur[j]; }

void handleCmd() {
  uint16_t c = hr[R_CMD];
  uint16_t l = cmdLatch; cmdLatch &= ~l;
  uint16_t r = (c & ~prevCmd) | l;   // 上升沿 = 电平变化 + 锁存
  prevCmd = c;
  loopOn = c & 64;
  bool off = c & 256;                // 松开舵机
  if (off != motorsOff) {
    motorsOff = off;
    if (off) { if (pcaOK) for (int j = 0; j < 5; j++) pwm.setPWM(CH[j], 0, 4096); }
    else for (int j = 0; j < 5; j++) lastW[j] = -999;
  }
  if ((c & 8) || (r & 8)) {          // 急停: 保持当前位置
    if (!estop) { estop = true; prog = false; holdHere(); }
    return;
  }
  if (estop) { if (r & 16) estop = false; else return; }
  if (!hr[R_SPEED]) hr[R_SPEED] = 30;
  if (!prog) spd = MAX_SPEED_DPS * constrain((int)hr[R_SPEED], 1, 100) / 100.0f;
  if (r & 2) { prog = false; holdHere(); }
  if (r & 4) { prog = false; for (int j = 0; j < 5; j++) tgt[j] = HOME_A[j]; }
  if (r & 1) {
    if (hr[R_PROG] == 0) err = 2;
    else { prog = true; step = 0; stepState = 0; err = 0; }
  }
  if (r & 32) { prog = false; tgtFromRegs(); }
  if ((c & 128) && !prog) tgtFromRegs();
}

void progTick() {
  if (!prog) return;
  uint16_t n = hr[R_PROG];
  if (stepState == 0) {
    if (step >= (int)n) {
      if (loopOn && n > 0) step = 0; else { prog = false; return; }
    }
    int b = R_PT0 + PT_REGS * step;
    for (int j = 0; j < 5; j++) tgt[j] = clampJ(j, hr[b + j] / 10.0f);
    spd = MAX_SPEED_DPS * constrain((int)hr[b + 5], 1, 100) / 100.0f;
    stepState = 1;
  } else if (stepState == 1) {
    if (atTarget()) { stepState = 2; waitUntil = millis() + hr[R_PT0 + PT_REGS * step + 6] * 100UL; }
  } else if (millis() >= waitUntil) { step++; stepState = 0; }
}

void motionTick(float dt) {
  float maxd = 0;
  for (int j = 0; j < 5; j++) maxd = max(maxd, fabsf(tgt[j] - cur[j]));
  if (maxd < 0.05f) {
    for (int j = 0; j < 5; j++) cur[j] = tgt[j];
    vcur = 0;
  } else {                            // 梯形速度曲线, 各轴按比例同步到位
    vcur = min(spd, vcur + ACC_DPS2 * dt);
    float v = max(min(vcur, sqrtf(2 * ACC_DPS2 * maxd)), 4.0f);
    float k = min(1.0f, v * dt / maxd);
    for (int j = 0; j < 5; j++) cur[j] += (tgt[j] - cur[j]) * k;
  }
  if (motorsOff) return;
  for (int j = 0; j < 5; j++)
    if (fabsf(cur[j] - lastW[j]) > 0.01f) { writeServo(j, cur[j]); lastW[j] = cur[j]; }
}

void updateStatus() {
  uint16_t s = 0;
  bool home = true;
  for (int j = 0; j < 5; j++) if (fabsf(cur[j] - HOME_A[j]) > 0.3f) home = false;
  if (prog) s |= 1;
  if (!atTarget()) s |= 2;
  if (home) s |= 4;
  if (estop) s |= 8;
  if (hr[R_C_LINK]) s |= 16;
  if (hr[R_CMD] & 128) s |= 32;
  if (ethLink) s |= 64;
  if (pcaOK) s |= 128;
  if (motorsOff) s |= 256;
  hr[R_STATUS] = s; hr[R_ERR] = err; hr[R_STEP] = step; hr[R_NSTEP] = hr[R_PROG];
  for (int j = 0; j < 5; j++) hr[R_ACT + j] = (uint16_t)lroundf(cur[j] * 10);
  hr[R_BEAT]++;
}

// ================= 网络 (跑在核心0) =================
EthernetServer server(502);
EthernetClient cl[3], mc;
uint16_t tid = 0;

void saveCfg() {
  uint16_t t[20];
  for (int i = 0; i < 20; i++) t[i] = hr[R_C_FLAGS + i];
  prefs.begin("arm", false); prefs.putBytes("cfg", t, sizeof(t)); prefs.end();
}
void loadCfg() {
  uint16_t t[20];
  prefs.begin("arm", true);
  if (prefs.getBytes("cfg", t, sizeof(t)) == sizeof(t)) for (int i = 0; i < 20; i++) hr[R_C_FLAGS + i] = t[i];
  prefs.end();
}

void setCmd(uint16_t v) {            // 写 CMD 时锁存上升沿
  cmdLatch |= v & ~hr[R_CMD];
  hr[R_CMD] = v;
}

void hrWrite(uint16_t a, uint16_t v) {
  if ((a >= 20 && a < 40) || a == R_C_LINK) return;   // 状态区只读
  if (a == R_CMD) { setCmd(v); return; }
  hr[a] = v;
  if (a == R_C_SAVE && v == 1) saveFlag = true;
}

int mbExec(const uint8_t *in, uint8_t *out) {
  memcpy(out, in, 8);
  uint8_t fc = in[7];
  uint16_t a = be16(in + 8), q = be16(in + 10);
  int pl;
  auto exc = [&](uint8_t code) { out[7] = fc | 0x80; out[8] = code; return 2; };
  if (fc == 3 || fc == 4) {
    if (q < 1 || q > 125) pl = exc(3);
    else if (a + q > NREG) pl = exc(2);
    else {
      out[8] = q * 2;
      for (int i = 0; i < q; i++) { out[9 + 2 * i] = hr[a + i] >> 8; out[10 + 2 * i] = hr[a + i] & 0xFF; }
      pl = 2 + q * 2;
    }
  } else if (fc == 6) {
    if (a >= NREG) pl = exc(2);
    else { hrWrite(a, be16(in + 10)); memcpy(out + 8, in + 8, 4); pl = 5; }
  } else if (fc == 16) {
    if (q < 1 || q > 123 || in[12] != q * 2) pl = exc(3);
    else if (a + q > NREG) pl = exc(2);
    else { for (int i = 0; i < q; i++) hrWrite(a + i, be16(in + 13 + 2 * i)); memcpy(out + 8, in + 8, 4); pl = 5; }
  } else pl = exc(1);
  out[4] = (1 + pl) >> 8; out[5] = (1 + pl) & 0xFF;
  return 7 + pl;
}

void serveClients() {
  EthernetClient nc = server.accept();
  if (nc) {
    bool placed = false;
    for (auto &c : cl) if (!c || !c.connected()) { c = nc; placed = true; break; }
    if (!placed) nc.stop();
  }
  for (auto &c : cl) {
    if (!c) continue;
    int n = c.available();
    if (n <= 0) { if (!c.connected()) c.stop(); continue; }
    uint8_t buf[260], out[270];
    n = c.read(buf, min(n, 260));
    int o = 0;
    while (n - o >= 12) {
      int L = 6 + be16(buf + o + 4);
      if (L > n - o || L < 8) break;
      int rl = mbExec(buf + o, out);
      c.write(out, rl);
      o += L;
    }
  }
}

// 作为主站发一帧并等待响应, resp 返回 PDU
bool mbTxn(uint8_t unit, const uint8_t *pdu, int pl, uint8_t *resp, int &rl) {
  uint8_t pkt[270];
  pkt[0] = tid >> 8; pkt[1] = tid & 0xFF; tid++;
  pkt[2] = 0; pkt[3] = 0; pkt[4] = (pl + 1) >> 8; pkt[5] = (pl + 1) & 0xFF; pkt[6] = unit;
  memcpy(pkt + 7, pdu, pl);
  mc.write(pkt, 7 + pl);
  uint32_t t = millis();
  while (mc.available() < 7) { if (millis() - t > 400 || !mc.connected()) return false; vTaskDelay(1); }
  uint8_t h[7]; mc.read(h, 7);
  int len = be16(h + 4) - 1;
  if (len < 2 || len > 260) return false;
  t = millis();
  while (mc.available() < len) { if (millis() - t > 400 || !mc.connected()) return false; vTaskDelay(1); }
  mc.read(resp, len); rl = len;
  return !(resp[0] & 0x80);
}

void masterPoll() {
  static uint32_t last = 0, lastTry = 0;
  uint16_t fl = hr[R_C_FLAGS];
  if (!(fl & 1)) { if (mc.connected()) mc.stop(); hr[R_C_LINK] = 0; return; }
  uint32_t now = millis();
  if (now - last < max(20, (int)hr[R_C_POLL])) return;
  last = now;
  if (!mc.connected()) {
    hr[R_C_LINK] = 0;
    if (now - lastTry < 2000) return;
    lastTry = now;
    mc.setConnectionTimeout(300);
    if (!mc.connect(IPAddress(hr[R_C_IP], hr[R_C_IP + 1], hr[R_C_IP + 2], hr[R_C_IP + 3]),
                    hr[R_C_PORT] ? hr[R_C_PORT] : 502)) return;
  }
  uint8_t unit = hr[R_C_UNIT] ? hr[R_C_UNIT] : 1, pdu[64], resp[260];
  int rl; bool ok = true;
  if (ok && (fl & 2)) {                       // 读 PLC 寄存器块 -> 命令区 0~19
    uint16_t a = hr[R_C_RD];
    pdu[0] = 3; pdu[1] = a >> 8; pdu[2] = a & 0xFF; pdu[3] = 0; pdu[4] = 20;
    ok = mbTxn(unit, pdu, 5, resp, rl) && rl >= 42;
    if (ok) { setCmd(be16(resp + 2)); for (int i = 1; i < 20; i++) hr[i] = be16(resp + 2 + 2 * i); }
  }
  if (ok && (fl & 4)) {                       // 读 PLC 线圈 -> CMD 低6位
    uint16_t a = hr[R_C_COIL];
    pdu[0] = 1; pdu[1] = a >> 8; pdu[2] = a & 0xFF; pdu[3] = 0; pdu[4] = 6;
    ok = mbTxn(unit, pdu, 5, resp, rl) && rl >= 3;
    if (ok) setCmd((hr[R_CMD] & ~0x3F) | (resp[2] & 0x3F));
  }
  if (ok && (fl & 8)) {                       // 回写状态 20~29 -> PLC
    uint16_t a = hr[R_C_WR];
    pdu[0] = 16; pdu[1] = a >> 8; pdu[2] = a & 0xFF; pdu[3] = 0; pdu[4] = 10; pdu[5] = 20;
    for (int i = 0; i < 10; i++) { pdu[6 + 2 * i] = hr[R_STATUS + i] >> 8; pdu[7 + 2 * i] = hr[R_STATUS + i] & 0xFF; }
    ok = mbTxn(unit, pdu, 26, resp, rl);
  }
  hr[R_C_LINK] = ok;
  if (!ok) mc.stop();
}

void netTask(void *) {
  SPI.begin(ETH_SCLK, ETH_MISO, ETH_MOSI, ETH_CS);
  Ethernet.init(ETH_CS);
  Ethernet.begin(mac, localIP, gw, gw, mask);
  Serial.printf("W5500: %s, IP %s\n",
                Ethernet.hardwareStatus() == EthernetNoHardware ? "未检测到(检查接线)" : "OK",
                Ethernet.localIP().toString().c_str());
  server.begin();
  uint32_t lk = 0;
  for (;;) {
    if (millis() - lk > 500) { lk = millis(); ethLink = Ethernet.linkStatus() == LinkON; }
    serveClients();
    masterPoll();
    if (saveFlag) { saveCfg(); saveFlag = false; hr[R_C_SAVE] = 0; }
    vTaskDelay(2);
  }
}

// ================= 主程序 (核心1: 舵机) =================
void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  Wire.beginTransmission(0x40);
  pcaOK = (Wire.endTransmission() == 0);
  Serial.println(pcaOK ? "PCA9685 OK" : "未找到 PCA9685 (检查 SDA/SCL)");
  if (pcaOK) { pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50); }
  for (int j = 0; j < 5; j++) { cur[j] = tgt[j] = HOME_A[j]; lastW[j] = -999; hr[R_TGT + j] = HOME_A[j] * 10; }
  hr[R_SPEED] = 30; hr[R_PPD] = 100; hr[R_C_PORT] = 502; hr[R_C_UNIT] = 1; hr[R_C_POLL] = 50;
  hr[R_C_RD] = 0; hr[R_C_WR] = 20; hr[R_C_COIL] = 0;
  loadCfg();
  Serial.setTimeout(50);
  prefs.begin("net", true);
  if (prefs.getUInt("ip", 0)) localIP = IPAddress(prefs.getUInt("ip", 0));
  if (prefs.getUInt("gw", 0)) gw = IPAddress(prefs.getUInt("gw", 0));
  prefs.end();
  xTaskCreatePinnedToCore(netTask, "net", 8192, NULL, 1, NULL, 0);
}

void handleSerial() {
  if (!Serial.available()) return;
  String l = Serial.readStringUntil('\n'); l.trim();
  IPAddress ip;
  if (l.startsWith("ip ") && ip.fromString(l.substring(3))) {
    prefs.begin("net", false); prefs.putUInt("ip", (uint32_t)ip); prefs.end(); Serial.println("IP 已保存, 输入 reboot 生效");
  } else if (l.startsWith("gw ") && ip.fromString(l.substring(3))) {
    prefs.begin("net", false); prefs.putUInt("gw", (uint32_t)ip); prefs.end(); Serial.println("网关已保存, 输入 reboot 生效");
  } else if (l == "show") {
    Serial.printf("IP %s  link=%d  PLC链路=%d  PCA9685=%d\n", Ethernet.localIP().toString().c_str(), ethLink, hr[R_C_LINK], pcaOK);
  } else if (l == "reboot") ESP.restart();
}

void loop() {
  static uint32_t t0 = 0;
  uint32_t now = millis();
  if (now - t0 < 20) { delay(1); return; }
  float dt = min((now - t0) / 1000.0f, 0.1f); t0 = now;
  handleSerial(); handleCmd(); progTick(); motionTick(dt); updateStatus();
}
