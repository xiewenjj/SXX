/*
 * =====================================================================
 *  Arduino Uno R3 (预留 ESP32-S3 升级架构) 5舵机机械臂控制固件 v13.5
 *  —— 修复 J1 行程截断、J4 俯仰轴 (CH12/A3) 与 D13 夹具轴 (CH11) 无响应问题
 * =====================================================================
 *  【实测硬件接线 (与 compact_robot_arm_code.ino 100% 对齐)】
 *    PCA9685 舵机通道 (50Hz):
 *      - J1 底座 (base)     : CH15  <- 电位器 A0
 *      - J2 大臂 (shoulder) : CH14  <- 电位器 A1
 *      - J3 小臂 (elbow)    : CH13  <- 电位器 A2
 *      - J4 腕俯仰 (wrist)  : CH12  <- 电位器 A3
 *      - 夹爪 (hand)        : CH11  <- 按钮 D13 (INPUT_PULLUP: LOW=180闭合, HIGH=90张开)
 *
 *  【v13.5 核心修复】
 *    1. 取消 650~2350us 窄幅截断：保留原版 map(potVal, 800, 240, 650, 2350) 斜率，
 *       将安全脉宽输出放宽至 450~2550us，彻底解决 A3 俯仰轴偏置时被卡死无响应及 J1 行程被提前截断的问题。
 *    2. 直接以微秒 (us) 与 fabsf() 驱动各轴，消除 AVR 上 abs(float) 截断与二次角度限幅错误。
 *    3. D13 夹具按钮改为 loop() 实时扫描 + 立即写入 pwm.setPWM(CH11, 0, 180/90) 零延迟响应；
 *       默认与原版一致 (按住闭合/松开张开)，同时支持串口发送 !BTNMODE 1 切换为“点按一下切换夹紧/松开”。
 *    4. I2C 刷新改为 50Hz (20ms，与舵机周期一致) + 25ms 超时保护，避免 200Hz 刷总线导致尾部通道 CH12/CH11 丢包。
 *    5. 更新 EEPROM 校验头 ('R','5')，烧录后自动加载 CH15~11 默认配置，杜绝旧 EEPROM 残留。
 */

#include <Wire.h>
#include <SPI.h>
#include <EEPROM.h>
#include <math.h>
#include <Adafruit_PWMServoDriver.h>

// ================= 硬件模式开关 =================
// 0 = USB + D13 夹爪按钮模式 (不初始化 W5500，绝不占用 D10~D13!)
// 1 = 启用 W5500 以太网模块 (UDP 8888 + Modbus TCP 502)，启用时请将 GRIPPER_BTN_PIN 改为 7
#define ENABLE_W5500_ETHERNET   0
#define GRIPPER_BTN_PIN         13

#if defined(ESP32)
  #include <WiFi.h>
  #include <WiFiUdp.h>
  #define IS_ESP32_BOARD        1
  #define ADC_MAX_VAL           4095
  #define NUM_POTS              4
  const uint8_t POT_PINS[NUM_POTS] = { 1, 2, 4, 5 };
  const char* WIFI_SSID = "Your_WiFi_SSID";
  const char* WIFI_PASS = "Your_WiFi_Password";
  WiFiUDP udp;
  WiFiServer mbServer(502);
  WiFiClient mbSrvClient;
  WiFiClient mbMasterClient;
#else
  #define IS_ESP32_BOARD        0
  #define ADC_MAX_VAL           1023
  #define NUM_POTS              4
  const uint8_t POT_PINS[NUM_POTS] = { A0, A1, A2, A3 };
  #if ENABLE_W5500_ETHERNET
    #include <Ethernet.h>
    #include <EthernetUdp.h>
    byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
    IPAddress localIp(192, 168, 1, 177);
    EthernetUDP udp;
    EthernetServer mbServer(502);
    EthernetClient mbSrvClient;
    EthernetClient mbMasterClient;
  #endif
#endif

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

// ================= 网络与 Modbus 基础配置 =================
#define UDP_LOCAL_PORT          8888
#define MODBUS_TCP_PORT         502
#define MODBUS_SLAVE_ID         1

bool netInitialized = false;
bool hostSeenBinary = false;
uint16_t mbTransId = 1;

enum ChannelType : uint8_t { CH_SERIAL = 0, CH_UDP = 1 };
ChannelType lastCmdChannel = CH_SERIAL;
ChannelType potChannel     = CH_SERIAL;
bool potPushAsync          = false;
#if defined(ESP32) || ENABLE_W5500_ETHERNET
IPAddress pcUdpIp(0, 0, 0, 0);
uint16_t pcUdpPort = 0;
#endif

// ================= 实测脉宽、夹爪 Tick 与 PCA9685 通道配置 =================
#define MAP_MIN_PULSE_US        650     // 原版 map() 基准下限 (对应 pot=800)
#define MAP_MAX_PULSE_US        2350    // 原版 map() 基准上限 (对应 pot=240)
#define HARD_MIN_PULSE_US       450     // 放宽电气保护下限 (支持 270° 舵机全行程与偏置电位器)
#define HARD_MAX_PULSE_US       2550    // 放宽电气保护上限
#define HOST_MIN_PULSE_US       500.0f  // 上位机 0° 对应 500us
#define HOST_MAX_PULSE_US       2500.0f // 上位机 270° 对应 2500us
#define FREQUENCY               50
#define SERVO_MAX_ANGLE         270.0f

#define POT_ADC_MIN_PULSE       800
#define POT_ADC_MAX_PULSE       240

#define GRIPPER_CLOSE_TICK      180     // Grab (0%)
#define GRIPPER_OPEN_TICK       90      // Release (100%)
#define NUM_JOINTS              4

// 默认对齐实测接线: J1=CH15, J2=CH14, J3=CH13, J4=CH12, 夹爪=CH11
uint8_t SERVO_CH[5]       = { 15, 14, 13, 12, 11 };
int8_t  SERVO_DIR[5]      = { 1, 1, 1, 1, 1 };
float   SERVO_INIT_DEG[5] = { 135.0f, 135.0f, 135.0f, 135.0f, 100.0f };
uint8_t POT_TO_JOINT[4]   = { 0, 1, 2, 3 }; // A0->J1, A1->J2, A2->J3, A3->J4
uint8_t GRIP_BTN_MODE     = 0;              // 0=按住闭合/松开张开(同原版), 1=点按切换闭合/张开

// EEPROM 配置区 (900..940)，更新 Magic 为 'R','5' 确保全新干净默认值
#define CFG_EEPROM_BASE         900
#define CFG_MAGIC_0             0x52
#define CFG_MAGIC_1             0x35

// ================= 电位器与 D13 按钮状态 =================
bool potModeEnabled = true;     // 通电默认可直接手拖电位器 + 按 D13 夹爪
bool potHostLocked  = false;    // 上位机主动锁定手轮时为 true
bool potAutoWake    = true;     // 上位机接管后，手拧电位器超阈值自动切回手动拖拽

int lastPotAdc[NUM_POTS]   = { 520, 520, 520, 520 };
int potAnchorAdc[NUM_POTS] = { 520, 520, 520, 520 };
uint8_t potWakeHits[NUM_POTS] = { 0, 0, 0, 0 };

// D13 物理按钮实时消抖状态
int btnStableState = HIGH;
int btnLastRaw     = HIGH;
unsigned long btnLastChangeMs = 0;
bool gripToggleClosed = false;

const int POT_DEADBAND   = (IS_ESP32_BOARD ? 10 : 2);
const int POT_WAKE_DELTA = (IS_ESP32_BOARD ? 70 : 18);
unsigned long lastPotPollMs = 0;
const unsigned long POT_POLL_INTERVAL_MS = 25; // 40Hz

// ================= 串口三协议解析 =================
#define FRAME_HEADER            0xAA
#define MAX_PAYLOAD             28

enum RxState : uint8_t { WAIT_HEADER, WAIT_LEN, WAIT_CMD, WAIT_PAYLOAD, WAIT_CHK };
RxState rxState = WAIT_HEADER;
uint8_t rxLen = 0, rxCmd = 0, rxPos = 0, rxChk = 0;
uint8_t rxPayload[MAX_PAYLOAD];
uint8_t txBuf[36];

uint8_t rtuBuf[32];
uint8_t rtuLen = 0;
unsigned long lastRtuRxMs = 0;

char diagBuf[48];
uint8_t diagLen = 0;
bool diagActive = false;

// ================= 微秒级实时伺服状态 =================
float currentUs[NUM_JOINTS] = { 1500.0f, 1500.0f, 1500.0f, 1500.0f };
float targetUs[NUM_JOINTS]  = { 1500.0f, 1500.0f, 1500.0f, 1500.0f };
float currentGripper = 100.0f;  // 100%=90 ticks (Release), 0%=180 ticks (Grab)
float targetGripper  = 100.0f;

const float SMOOTH_FACTOR = 0.45f;             // 50Hz 下 0.45 兼具即时跟手与丝滑防抖
const unsigned long UPDATE_INTERVAL_US = 20000; // 20ms (50Hz，严格匹配 PWM 周期，杜绝 I2C 拥塞!)
unsigned long lastUpdateMicros = 0;
bool isEmergencyStop = false;
bool spiInitialized = false;
uint8_t coilOutMask = 0;

// 函数声明
void setServoUs(uint8_t ch, uint16_t pulseUs);
void setGripperPctImmediate(float pct);
int  readPotAveraged(uint8_t potIdx);
float potAdcToRawPulseUs(int potVal);
int  potAdcToNormTelemetry(int potVal);
float hostDegToPhysicalUs(uint8_t idx, float hostDeg);
float physicalUsToHostDeg(uint8_t idx, float physUs);
void snapshotPotAnchors();
void pollGripperButtonFast();
void packConfigPayload(uint8_t* out25);
bool applyConfigPayload(const uint8_t* in25);
void resetServoDefaults();
void readSerialMultiProtocol();
void dispatchBinaryCommand();
void handleDiagCommand(char* line);
void updateServosSmoothly();
void updatePotentiometers();
void checkPotAutoWake();
void loadServoConfig();
void saveServoConfig();
void printServoConfig();
uint16_t calcModbusCrc16(const uint8_t* buf, uint8_t len);
bool processModbusPdu(const uint8_t* pdu, uint8_t pduLen, uint8_t* resp, uint8_t& respLen);
#if defined(ESP32) || ENABLE_W5500_ETHERNET
void readUdpFrames();
void handleModbusTcpServer();
bool modbusTcpMasterExchange(IPAddress ip, uint16_t port, uint8_t unit, uint8_t func,
                             uint16_t regAddr, uint16_t valOrCnt, uint8_t* outData, uint8_t& outLen);
#endif

// ================= 脉宽与角度换算核心 =================
float potAdcToRawPulseUs(int potVal) {
  // 与您实测可用的 compact_robot_arm_code.ino 保持完全一致的线性斜率，
  // 仅做安全电气保护 [450, 2550]us，绝不在 650/2350us 截断卡死！
  long us = map((long)potVal, (long)POT_ADC_MIN_PULSE, (long)POT_ADC_MAX_PULSE,
                (long)MAP_MIN_PULSE_US, (long)MAP_MAX_PULSE_US);
  return (float)constrain(us, (long)HARD_MIN_PULSE_US, (long)HARD_MAX_PULSE_US);
}

int potAdcToNormTelemetry(int potVal) {
  float us = potAdcToRawPulseUs(potVal);
  float ratio = (us - HOST_MIN_PULSE_US) / (HOST_MAX_PULSE_US - HOST_MIN_PULSE_US);
  return (int)constrain((long)(ratio * ADC_MAX_VAL + 0.5f), 0L, (long)ADC_MAX_VAL);
}

float degToUs(float deg) {
  float a = constrain(deg, 0.0f, SERVO_MAX_ANGLE);
  return HOST_MIN_PULSE_US + (a / SERVO_MAX_ANGLE) * (HOST_MAX_PULSE_US - HOST_MIN_PULSE_US);
}

float usToDeg(float us) {
  float ratio = (us - HOST_MIN_PULSE_US) / (HOST_MAX_PULSE_US - HOST_MIN_PULSE_US);
  return constrain(ratio * SERVO_MAX_ANGLE, 0.0f, SERVO_MAX_ANGLE);
}

float hostDegToPhysicalUs(uint8_t idx, float hostDeg) {
  float relDeg = hostDeg - (SERVO_MAX_ANGLE * 0.5f);
  float physDeg = constrain(SERVO_INIT_DEG[idx] + (float)SERVO_DIR[idx] * relDeg, 0.0f, SERVO_MAX_ANGLE);
  return degToUs(physDeg);
}

float physicalUsToHostDeg(uint8_t idx, float physUs) {
  float physDeg = usToDeg(physUs);
  float relDeg = (physDeg - SERVO_INIT_DEG[idx]) * (float)SERVO_DIR[idx];
  return constrain((SERVO_MAX_ANGLE * 0.5f) + relDeg, 0.0f, SERVO_MAX_ANGLE);
}

void setServoUs(uint8_t ch, uint16_t pulseUs) {
  uint16_t clamped = constrain(pulseUs, (uint16_t)HARD_MIN_PULSE_US, (uint16_t)HARD_MAX_PULSE_US);
  uint16_t tick = (uint16_t)(((float)clamped / 1000000.0f) * (float)FREQUENCY * 4096.0f);
  pwm.setPWM(ch, 0, tick);
}

void setGripperPctImmediate(float pct) {
  float p = constrain(pct, 0.0f, 100.0f);
  if (SERVO_DIR[4] < 0) p = 100.0f - p;
  // 0% -> 180 ticks (Grab), 100% -> 90 ticks (Release)
  uint16_t tick = (uint16_t)((float)GRIPPER_CLOSE_TICK + (p / 100.0f) * (float)(GRIPPER_OPEN_TICK - GRIPPER_CLOSE_TICK) + 0.5f);
  pwm.setPWM(SERVO_CH[4], 0, tick);
}

// ================= 硬件配置打包 / 解析 / EEPROM 读写 =================
void packConfigPayload(uint8_t* out25) {
  for (uint8_t i = 0; i < 5; i++) out25[i] = SERVO_CH[i];
  for (uint8_t i = 0; i < 5; i++) out25[5 + i] = (uint8_t)SERVO_DIR[i];
  for (uint8_t i = 0; i < 5; i++) {
    uint16_t d10 = (uint16_t)(constrain(SERVO_INIT_DEG[i], 0.0f, SERVO_MAX_ANGLE) * 10.0f + 0.5f);
    out25[10 + i * 2]     = (uint8_t)(d10 & 0xFF);
    out25[10 + i * 2 + 1] = (uint8_t)(d10 >> 8);
  }
  for (uint8_t i = 0; i < 4; i++) out25[20 + i] = POT_TO_JOINT[i];
  out25[24] = potAutoWake ? 1 : 0;
}

bool applyConfigPayload(const uint8_t* in25) {
  for (uint8_t i = 0; i < 5; i++) SERVO_CH[i] = constrain(in25[i], (uint8_t)0, (uint8_t)15);
  for (uint8_t i = 0; i < 5; i++) SERVO_DIR[i] = ((int8_t)in25[5 + i] < 0) ? -1 : 1;
  for (uint8_t i = 0; i < 5; i++) {
    uint16_t d10 = (uint16_t)in25[10 + i * 2] | ((uint16_t)in25[10 + i * 2 + 1] << 8);
    if (d10 <= (uint16_t)(SERVO_MAX_ANGLE * 10.0f)) SERVO_INIT_DEG[i] = d10 / 10.0f;
  }
  for (uint8_t i = 0; i < 4; i++) POT_TO_JOINT[i] = constrain(in25[20 + i], (uint8_t)0, (uint8_t)3);
  potAutoWake = (in25[24] != 0);
  saveServoConfig();
  return true;
}

void resetServoDefaults() {
  SERVO_CH[0] = 15; SERVO_CH[1] = 14; SERVO_CH[2] = 13; SERVO_CH[3] = 12; SERVO_CH[4] = 11;
  for (uint8_t i = 0; i < 5; i++) {
    SERVO_DIR[i] = 1;
    SERVO_INIT_DEG[i] = (i < 4) ? 135.0f : 100.0f;
  }
  for (uint8_t i = 0; i < 4; i++) POT_TO_JOINT[i] = i;
  potAutoWake = true;
  GRIP_BTN_MODE = 0;
  saveServoConfig();
}

void loadServoConfig() {
#if !defined(ESP32)
  if (EEPROM.read(CFG_EEPROM_BASE) == CFG_MAGIC_0 && EEPROM.read(CFG_EEPROM_BASE + 1) == CFG_MAGIC_1) {
    uint8_t buf[25];
    for (uint8_t i = 0; i < 25; i++) buf[i] = EEPROM.read(CFG_EEPROM_BASE + 2 + i);
    for (uint8_t i = 0; i < 5; i++) if (buf[i] <= 15) SERVO_CH[i] = buf[i];
    for (uint8_t i = 0; i < 5; i++) SERVO_DIR[i] = ((int8_t)buf[5 + i] < 0) ? -1 : 1;
    for (uint8_t i = 0; i < 5; i++) {
      uint16_t d10 = (uint16_t)buf[10 + i * 2] | ((uint16_t)buf[10 + i * 2 + 1] << 8);
      if (d10 <= (uint16_t)(SERVO_MAX_ANGLE * 10.0f)) SERVO_INIT_DEG[i] = d10 / 10.0f;
    }
    for (uint8_t i = 0; i < 4; i++) if (buf[20 + i] < NUM_JOINTS) POT_TO_JOINT[i] = buf[20 + i];
    potAutoWake = (buf[24] != 0);
    uint8_t bm = EEPROM.read(CFG_EEPROM_BASE + 27);
    if (bm <= 1) GRIP_BTN_MODE = bm;
  }
#endif
}

void saveServoConfig() {
#if !defined(ESP32)
  uint8_t buf[25];
  packConfigPayload(buf);
  EEPROM.update(CFG_EEPROM_BASE, CFG_MAGIC_0);
  EEPROM.update(CFG_EEPROM_BASE + 1, CFG_MAGIC_1);
  for (uint8_t i = 0; i < 25; i++) EEPROM.update(CFG_EEPROM_BASE + 2 + i, buf[i]);
  EEPROM.update(CFG_EEPROM_BASE + 27, GRIP_BTN_MODE);
#endif
}

int readPotAveraged(uint8_t potIdx) {
  if (potIdx >= NUM_POTS) return 520;
  uint8_t pin = POT_PINS[potIdx];
  analogRead(pin);
  int sum = 0;
  for (uint8_t k = 0; k < 4; k++) sum += analogRead(pin);
  return sum >> 2;
}

void snapshotPotAnchors() {
  for (uint8_t i = 0; i < NUM_POTS; i++) {
    int v = readPotAveraged(i);
    potAnchorAdc[i] = v;
    lastPotAdc[i] = v;
    potWakeHits[i] = 0;
  }
}

void printServoConfig() {
  Serial.println(F("=== OmniCore v13.5 ==="));
  Serial.print(F("Mode: "));
  Serial.print(potModeEnabled ? F("POT_DRAG") : F("HOST_CTRL"));
  Serial.print(F(" | BtnMode=")); Serial.println(GRIP_BTN_MODE == 0 ? F("HOLD(0)") : F("TOGGLE(1)"));
  Serial.print(F("CH  [J1..J4,G]: "));
  for (uint8_t i = 0; i < 5; i++) { Serial.print(SERVO_CH[i]); Serial.print(' '); }
  Serial.print(F("\nDIR [J1..J4,G]: "));
  for (uint8_t i = 0; i < 5; i++) { Serial.print(SERVO_DIR[i]); Serial.print(' '); }
  Serial.print(F("\nPOT A0~A3     : "));
  for (uint8_t i = 0; i < NUM_POTS; i++) {
    int v = readPotAveraged(i);
    Serial.print('A'); Serial.print(i); Serial.print('='); Serial.print(v);
    Serial.print('('); Serial.print((int)potAdcToRawPulseUs(v)); Serial.print(F("us) "));
  }
  Serial.print(F("\nD")); Serial.print(GRIPPER_BTN_PIN);
  Serial.println(digitalRead(GRIPPER_BTN_PIN) == LOW ? F("=LOW(Grab/180)") : F("=HIGH(Release/90)"));
}

void setup() {
  Serial.begin(115200);
  loadServoConfig();

  pwm.begin();
  pwm.setPWMFreq(FREQUENCY);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true); // 25ms 标准超时，防止误截断 CH12/CH11 I2C 写入
#endif

#if !(ENABLE_W5500_ETHERNET && !defined(ESP32) && (GRIPPER_BTN_PIN >= 10 && GRIPPER_BTN_PIN <= 13))
  pinMode(GRIPPER_BTN_PIN, INPUT_PULLUP);
  btnStableState = digitalRead(GRIPPER_BTN_PIN);
  btnLastRaw = btnStableState;
#endif

  // 通电立即同步 A0~A3 与 D13 当前物理状态
  snapshotPotAnchors();
  for (uint8_t i = 0; i < NUM_POTS; i++) {
    uint8_t j = POT_TO_JOINT[i];
    if (j < NUM_JOINTS) {
      float us = potAdcToRawPulseUs(lastPotAdc[i]);
      currentUs[j] = us;
      targetUs[j]  = us;
      setServoUs(SERVO_CH[j], (uint16_t)(us + 0.5f));
    }
  }
  gripToggleClosed = (btnStableState == LOW);
  currentGripper = (btnStableState == LOW) ? 0.0f : 100.0f;
  targetGripper  = currentGripper;
  setGripperPctImmediate(currentGripper);

#if defined(ESP32)
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long wt0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wt0 < 8000) delay(200);
  netInitialized = (WiFi.status() == WL_CONNECTED);
  if (netInitialized) {
    udp.begin(UDP_LOCAL_PORT);
    mbServer.begin();
  }
#elif ENABLE_W5500_ETHERNET
  Ethernet.init(10);
  Ethernet.begin(mac, localIp);
  spiInitialized = true;
  netInitialized = (Ethernet.hardwareStatus() != EthernetNoHardware);
  if (netInitialized) {
    udp.begin(UDP_LOCAL_PORT);
    mbServer.begin();
  }
#else
  netInitialized = false;
#endif
}

// ================= D13 物理夹具按钮高频实时检测 (零延迟立即驱动 CH11!) =================
void pollGripperButtonFast() {
#if !(ENABLE_W5500_ETHERNET && !defined(ESP32) && (GRIPPER_BTN_PIN >= 10 && GRIPPER_BTN_PIN <= 13))
  if (isEmergencyStop) return;
  int raw = digitalRead(GRIPPER_BTN_PIN);
  unsigned long nowMs = millis();
  if (raw != btnLastRaw) {
    btnLastRaw = raw;
    btnLastChangeMs = nowMs;
  }
  if ((nowMs - btnLastChangeMs) >= 15) {
    if (raw != btnStableState) {
      btnStableState = raw;
      if (GRIP_BTN_MODE == 0) {
        // 模式 0 (默认，同 compact_robot_arm_code.ino)：按住 LOW=闭合(180)，松开 HIGH=张开(90)
        targetGripper = (btnStableState == LOW) ? 0.0f : 100.0f;
        currentGripper = targetGripper;
        setGripperPctImmediate(currentGripper);
      } else {
        // 模式 1 (点按切换自锁)：每次按下(下降沿)在闭合/张开间切换
        if (btnStableState == LOW) {
          gripToggleClosed = !gripToggleClosed;
          targetGripper = gripToggleClosed ? 0.0f : 100.0f;
          currentGripper = targetGripper;
          setGripperPctImmediate(currentGripper);
        }
      }
    }
  }
#endif
}

void loop() {
  readSerialMultiProtocol();
  pollGripperButtonFast();

#if defined(ESP32) || ENABLE_W5500_ETHERNET
  if (netInitialized) {
    readUdpFrames();
    handleModbusTcpServer();
  }
#endif

  unsigned long nowMs = millis();
  if (nowMs - lastPotPollMs >= POT_POLL_INTERVAL_MS) {
    lastPotPollMs = nowMs;
    if (potModeEnabled) {
      updatePotentiometers();
    } else if (potAutoWake && !isEmergencyStop) {
      checkPotAutoWake();
    }
  }

  unsigned long nowUs = micros();
  if (nowUs - lastUpdateMicros >= UPDATE_INTERVAL_US) {
    lastUpdateMicros = nowUs;
    if (!isEmergencyStop) {
      updateServosSmoothly();
    }
  }
}

// ================= 串口诊断命令处理器 ('!' 开头) =================
static int parseInts(const char* s, int* out, int maxCount) {
  int cnt = 0;
  while (*s && cnt < maxCount) {
    while (*s == ' ' || *s == ',' || *s == '\t') s++;
    if (!*s) break;
    int sign = 1;
    if (*s == '-') { sign = -1; s++; }
    else if (*s == '+') { s++; }
    if (*s < '0' || *s > '9') {
      while (*s && *s != ' ' && *s != ',') s++;
      continue;
    }
    int v = 0;
    while (*s >= '0' && *s <= '9') { v = v * 10 + (*s - '0'); s++; }
    out[cnt++] = sign * v;
  }
  return cnt;
}

void handleDiagCommand(char* line) {
  if (line[0] == '!') line++;
  for (uint8_t i = 0; line[i]; i++) {
    if (line[i] >= 'a' && line[i] <= 'z') line[i] = line[i] - 'a' + 'A';
  }

  if (strncmp(line, "SHOW", 4) == 0 || (strncmp(line, "POT", 3) == 0 && strncmp(line, "POTMAP", 6) != 0 && strncmp(line, "POTAUTO", 7) != 0)) {
    printServoConfig();
  } else if (strncmp(line, "BTNMODE", 7) == 0) {
    int vals[1];
    if (parseInts(line + 7, vals, 1) == 1) {
      GRIP_BTN_MODE = (vals[0] != 0) ? 1 : 0;
      saveServoConfig();
      printServoConfig();
    }
  } else if (strncmp(line, "POTMAP", 6) == 0) {
    int vals[4];
    if (parseInts(line + 6, vals, 4) == 4) {
      for (uint8_t i = 0; i < 4; i++) POT_TO_JOINT[i] = (uint8_t)constrain(vals[i], 0, 3);
      saveServoConfig();
      printServoConfig();
    }
  } else if (strncmp(line, "POTAUTO", 7) == 0) {
    int vals[1];
    if (parseInts(line + 7, vals, 1) == 1) {
      potAutoWake = (vals[0] != 0);
      saveServoConfig();
      printServoConfig();
    }
  } else if (strncmp(line, "SCAN", 4) == 0) {
    bool prevPot = potModeEnabled;
    potModeEnabled = false;
    for (uint8_t ch = 11; ch <= 15; ch++) {
      Serial.print(F("-> CH")); Serial.println(ch);
      if (ch == SERVO_CH[4]) {
        pwm.setPWM(ch, 0, GRIPPER_OPEN_TICK); delay(350);
        pwm.setPWM(ch, 0, GRIPPER_CLOSE_TICK); delay(350);
        pwm.setPWM(ch, 0, GRIPPER_OPEN_TICK); delay(250);
      } else {
        setServoUs(ch, 1500); delay(250);
        setServoUs(ch, 1650); delay(400);
        setServoUs(ch, 1500); delay(300);
      }
    }
    snapshotPotAnchors();
    potModeEnabled = prevPot;
    Serial.println(F("SCAN done!"));
  } else if (strncmp(line, "MAP", 3) == 0) {
    int vals[5];
    if (parseInts(line + 3, vals, 5) == 5) {
      for (uint8_t i = 0; i < 5; i++) SERVO_CH[i] = (uint8_t)constrain(vals[i], 0, 15);
      saveServoConfig();
      printServoConfig();
    }
  } else if (strncmp(line, "DIR", 3) == 0) {
    int vals[5];
    if (parseInts(line + 3, vals, 5) == 5) {
      for (uint8_t i = 0; i < 5; i++) SERVO_DIR[i] = (vals[i] < 0) ? -1 : 1;
      saveServoConfig();
      printServoConfig();
    }
  } else if (strncmp(line, "INIT", 4) == 0) {
    int vals[5];
    if (parseInts(line + 4, vals, 5) == 5) {
      for (uint8_t i = 0; i < 5; i++) SERVO_INIT_DEG[i] = constrain((float)vals[i], 0.0f, SERVO_MAX_ANGLE);
      saveServoConfig();
      printServoConfig();
    }
  } else if (strncmp(line, "RESET", 5) == 0) {
    resetServoDefaults();
    potModeEnabled = true;
    potHostLocked = false;
    printServoConfig();
  } else {
    Serial.println(F("Cmds: !SHOW | !SCAN | !BTNMODE 0/1 | !MAP c1..c5 | !DIR d1..d5 | !INIT a1..a5 | !RESET"));
  }
}

// ================= Modbus CRC16 计算 =================
uint16_t calcModbusCrc16(const uint8_t* buf, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t pos = 0; pos < len; pos++) {
    crc ^= (uint16_t)buf[pos];
    for (uint8_t i = 0; i < 8; i++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

uint8_t buildStatusByte() {
  uint8_t st = 0;
  if (isEmergencyStop) st |= (1 << 0);
  if (potModeEnabled)  st |= (1 << 1);
  if (netInitialized)  st |= (1 << 2);
  if (IS_ESP32_BOARD)  st |= (1 << 3);
  if (potHostLocked)   st |= (1 << 4);
  if (potAutoWake)     st |= (1 << 5);
  return st;
}

// ================= Modbus 寄存器与线圈统一访问表 =================
uint16_t readHoldingReg(uint16_t addr) {
  if (addr < NUM_JOINTS) return (uint16_t)(physicalUsToHostDeg(addr, targetUs[addr]) * 100.0f + 0.5f);
  if (addr == 4) return (uint16_t)(targetGripper + 0.5f);
  if (addr == 6) return (uint16_t)buildStatusByte();
  if (addr == 7) return (uint16_t)ADC_MAX_VAL;
  if (addr >= 10 && addr <= 14) {
    uint8_t jointIdx = (uint8_t)(addr - 10);
    for (uint8_t p = 0; p < NUM_POTS; p++) {
      if (POT_TO_JOINT[p] == jointIdx) {
        if (!potModeEnabled) lastPotAdc[p] = readPotAveraged(p);
        return (uint16_t)potAdcToNormTelemetry(lastPotAdc[p]);
      }
    }
    return (uint16_t)((targetGripper / 100.0f) * ADC_MAX_VAL);
  }
  if (addr >= 20 && addr < 20 + NUM_JOINTS) return (uint16_t)(physicalUsToHostDeg(addr - 20, currentUs[addr - 20]) * 100.0f + 0.5f);
  if (addr == 24) return (uint16_t)(currentGripper + 0.5f);
  return 0;
}

bool writeHoldingReg(uint16_t addr, uint16_t val) {
  if (addr < NUM_JOINTS) {
    if (!potHostLocked) {
      if (potModeEnabled) { potModeEnabled = false; snapshotPotAnchors(); }
      isEmergencyStop = false;
      targetUs[addr] = hostDegToPhysicalUs(addr, val / 100.0f);
    }
    return true;
  }
  if (addr == 4) {
    if (!potHostLocked) {
      if (potModeEnabled) { potModeEnabled = false; snapshotPotAnchors(); }
      isEmergencyStop = false;
      targetGripper = constrain((float)val, 0.0f, 100.0f);
      currentGripper = targetGripper;
      setGripperPctImmediate(currentGripper);
    }
    return true;
  }
  if (addr == 5) {
    if (val == 1) {
      isEmergencyStop = true;
      potModeEnabled = false;
      potHostLocked = false;
      for (int i = 0; i < NUM_JOINTS; i++) targetUs[i] = currentUs[i];
      targetGripper = currentGripper;
    } else if (val == 2) {
      isEmergencyStop = false;
      potModeEnabled = false;
      potHostLocked = false;
      potPushAsync = false;
      snapshotPotAnchors();
      for (int i = 0; i < NUM_JOINTS; i++) targetUs[i] = degToUs(SERVO_INIT_DEG[i]);
      targetGripper = 100.0f;
      currentGripper = 100.0f;
      setGripperPctImmediate(100.0f);
    } else if (val == 3) {
      isEmergencyStop = false;
      potModeEnabled = true;
      potHostLocked = true;
      potPushAsync = false;
      for (int i = 0; i < NUM_POTS; i++) lastPotAdc[i] = -100;
    } else if (val == 4) {
      potModeEnabled = false;
      potHostLocked = false;
      potPushAsync = false;
      snapshotPotAnchors();
    } else if (val == 5) {
      isEmergencyStop = false;
      for (int i = 0; i < NUM_JOINTS; i++) targetUs[i] = currentUs[i];
      targetGripper = currentGripper;
      snapshotPotAnchors();
    }
    return true;
  }
  return false;
}

bool readCoilBit(uint16_t addr) {
  if (addr == 0) return isEmergencyStop;
  if (addr == 1) return potModeEnabled;
  if (addr >= 2 && addr <= 9) return (coilOutMask >> (addr - 2)) & 0x01;
  return false;
}

bool writeCoilBit(uint16_t addr, bool state) {
  if (addr == 0) {
    isEmergencyStop = state;
    for (int i = 0; i < NUM_JOINTS; i++) targetUs[i] = currentUs[i];
    targetGripper = currentGripper;
    if (state) {
      potModeEnabled = false;
      potHostLocked = false;
    } else {
      snapshotPotAnchors();
    }
    return true;
  }
  if (addr == 1) {
    potModeEnabled = state;
    potHostLocked = state;
    potPushAsync = false;
    if (state) {
      isEmergencyStop = false;
      for (int i = 0; i < NUM_POTS; i++) lastPotAdc[i] = -100;
    } else {
      snapshotPotAnchors();
    }
    return true;
  }
  if (addr >= 2 && addr <= 9) {
    pinMode((uint8_t)addr, OUTPUT);
    digitalWrite((uint8_t)addr, state ? HIGH : LOW);
    if (state) coilOutMask |= (1 << (addr - 2));
    else coilOutMask &= ~(1 << (addr - 2));
    return true;
  }
  return false;
}

// ================= 公共 Modbus PDU 处理核心 =================
bool processModbusPdu(const uint8_t* pdu, uint8_t pduLen, uint8_t* resp, uint8_t& respLen) {
  if (pduLen < 5) return false;
  uint8_t fc = pdu[0];
  uint16_t addr = ((uint16_t)pdu[1] << 8) | pdu[2];
  uint16_t valOrCnt = ((uint16_t)pdu[3] << 8) | pdu[4];

  if (fc == 0x01) {
    if (valOrCnt < 1 || valOrCnt > 16) valOrCnt = 1;
    uint8_t byteCnt = (valOrCnt + 7) / 8;
    resp[0] = 0x01;
    resp[1] = byteCnt;
    for (uint8_t b = 0; b < byteCnt; b++) resp[2 + b] = 0;
    for (uint16_t i = 0; i < valOrCnt; i++) {
      if (readCoilBit(addr + i)) resp[2 + (i / 8)] |= (1 << (i % 8));
    }
    respLen = 2 + byteCnt;
    return true;
  } else if (fc == 0x03) {
    if (valOrCnt < 1 || valOrCnt > 12) valOrCnt = 1;
    resp[0] = 0x03;
    resp[1] = (uint8_t)(valOrCnt * 2);
    for (uint16_t i = 0; i < valOrCnt; i++) {
      uint16_t rv = readHoldingReg(addr + i);
      resp[2 + i * 2]     = (uint8_t)(rv >> 8);
      resp[2 + i * 2 + 1] = (uint8_t)(rv & 0xFF);
    }
    respLen = 2 + valOrCnt * 2;
    return true;
  } else if (fc == 0x05) {
    writeCoilBit(addr, valOrCnt == 0xFF00);
    memcpy(resp, pdu, 5);
    respLen = 5;
    return true;
  } else if (fc == 0x06) {
    writeHoldingReg(addr, valOrCnt);
    memcpy(resp, pdu, 5);
    respLen = 5;
    return true;
  } else if (fc == 0x10) {
    if (pduLen < 6) return false;
    uint8_t byteCnt = pdu[5];
    if (valOrCnt < 1 || valOrCnt > 10 || pduLen < (uint8_t)(6 + byteCnt)) return false;
    for (uint16_t i = 0; i < valOrCnt; i++) {
      uint16_t rv = ((uint16_t)pdu[6 + i * 2] << 8) | pdu[7 + i * 2];
      writeHoldingReg(addr + i, rv);
    }
    memcpy(resp, pdu, 5);
    respLen = 5;
    return true;
  }
  resp[0] = fc | 0x80;
  resp[1] = 0x01;
  respLen = 2;
  return true;
}

#if defined(ESP32) || ENABLE_W5500_ETHERNET
void handleModbusTcpServer() {
  if (!mbSrvClient || !mbSrvClient.connected()) mbSrvClient = mbServer.available();
  if (!mbSrvClient || !mbSrvClient.connected() || mbSrvClient.available() < 8) return;

  uint8_t mbap[7];
  if (mbSrvClient.readBytes(mbap, 7) != 7) return;
  uint16_t mbLen = ((uint16_t)mbap[4] << 8) | mbap[5];
  uint8_t unitId = mbap[6];
  if (mbLen < 2 || mbLen > 32) {
    while (mbSrvClient.available()) mbSrvClient.read();
    return;
  }

  uint8_t pduLen = (uint8_t)(mbLen - 1);
  uint8_t pdu[32];
  unsigned long t0 = millis();
  while (mbSrvClient.available() < pduLen && millis() - t0 < 80) delay(1);
  if (mbSrvClient.available() < pduLen) return;
  mbSrvClient.readBytes(pdu, pduLen);
  if (unitId != MODBUS_SLAVE_ID && unitId != 0 && unitId != 255) return;

  uint8_t respPdu[32];
  uint8_t respLen = 0;
  if (processModbusPdu(pdu, pduLen, respPdu, respLen)) {
    uint8_t out[40];
    out[0] = mbap[0]; out[1] = mbap[1];
    out[2] = 0; out[3] = 0;
    uint16_t outLen = respLen + 1;
    out[4] = (uint8_t)(outLen >> 8);
    out[5] = (uint8_t)(outLen & 0xFF);
    out[6] = unitId;
    memcpy(&out[7], respPdu, respLen);
    mbSrvClient.write(out, 7 + respLen);
  }
}

bool modbusTcpMasterExchange(IPAddress ip, uint16_t port, uint8_t unit, uint8_t func,
                             uint16_t regAddr, uint16_t valOrCnt, uint8_t* outData, uint8_t& outLen) {
  outLen = 0;
  if (!netInitialized) return false;
  if (mbMasterClient.connected()) mbMasterClient.stop();
  mbMasterClient.setTimeout(300);
  if (!mbMasterClient.connect(ip, port)) return false;

  mbTransId++;
  uint8_t req[12] = {
    (uint8_t)(mbTransId >> 8), (uint8_t)(mbTransId & 0xFF),
    0x00, 0x00, 0x00, 0x06,
    unit, func,
    (uint8_t)(regAddr >> 8), (uint8_t)(regAddr & 0xFF),
    (uint8_t)(valOrCnt >> 8), (uint8_t)(valOrCnt & 0xFF)
  };
  mbMasterClient.write(req, 12);

  unsigned long t0 = millis();
  while (mbMasterClient.available() < 9 && millis() - t0 < 350) delay(2);
  if (mbMasterClient.available() < 9) { mbMasterClient.stop(); return false; }

  uint8_t hdr[8];
  mbMasterClient.readBytes(hdr, 8);
  if (hdr[7] & 0x80) { mbMasterClient.stop(); return false; }

  if (func == 0x01 || func == 0x03) {
    uint8_t byteCount = mbMasterClient.read();
    if (byteCount > 24) byteCount = 24;
    t0 = millis();
    while (mbMasterClient.available() < byteCount && millis() - t0 < 200) delay(1);
    outLen = mbMasterClient.readBytes(outData, byteCount);
    mbMasterClient.stop();
    return (outLen == byteCount);
  } else {
    uint8_t dummy[4];
    mbMasterClient.readBytes(dummy, 4);
    outData[0] = 1;
    outLen = 1;
    mbMasterClient.stop();
    return true;
  }
}

void readUdpFrames() {
  int pktSize = udp.parsePacket();
  if (pktSize < 4 || pktSize > 36) {
    if (pktSize > 0) udp.flush();
    return;
  }
  uint8_t buf[36];
  int n = udp.read(buf, sizeof(buf));
  if (n < 4 || buf[0] != FRAME_HEADER) return;
  uint8_t len = buf[1];
  uint8_t cmd = buf[2];
  if (len > MAX_PAYLOAD || n < (int)(len + 4)) return;
  uint8_t chk = FRAME_HEADER + len + cmd;
  for (uint8_t i = 0; i < len; i++) {
    rxPayload[i] = buf[3 + i];
    chk += rxPayload[i];
  }
  if (chk == buf[3 + len]) {
    pcUdpIp = udp.remoteIP();
    pcUdpPort = udp.remotePort();
    lastCmdChannel = CH_UDP;
    hostSeenBinary = true;
    rxLen = len;
    rxCmd = cmd;
    dispatchBinaryCommand();
  }
}
#endif

// ================= Modbus RTU 从站辅助 =================
void tryProcessRtuFrame() {
  if (rtuLen < 8 || rtuBuf[0] != MODBUS_SLAVE_ID) return;
  uint16_t rxCrc = (uint16_t)rtuBuf[rtuLen - 2] | ((uint16_t)rtuBuf[rtuLen - 1] << 8);
  uint16_t calc  = calcModbusCrc16(rtuBuf, rtuLen - 2);
  if (rxCrc != calc) return;

  uint8_t respPdu[32];
  uint8_t respLen = 0;
  if (processModbusPdu(&rtuBuf[1], rtuLen - 3, respPdu, respLen)) {
    uint8_t out[36];
    out[0] = MODBUS_SLAVE_ID;
    memcpy(&out[1], respPdu, respLen);
    uint16_t crc = calcModbusCrc16(out, 1 + respLen);
    out[1 + respLen] = (uint8_t)(crc & 0xFF);
    out[2 + respLen] = (uint8_t)(crc >> 8);
    Serial.write(out, 3 + respLen);
  }
}

uint8_t expectedRtuLength() {
  if (rtuLen < 2) return 0;
  uint8_t fc = rtuBuf[1];
  if (fc == 0x01 || fc == 0x03 || fc == 0x05 || fc == 0x06) return 8;
  if (fc == 0x10 && rtuLen >= 7) return (uint8_t)(9 + rtuBuf[6]);
  return 0;
}

// ================= 串口三协议接收器 =================
void readSerialMultiProtocol() {
  while (Serial.available() > 0) {
    uint8_t b = Serial.read();

    if (diagActive) {
      if (b == '\n' || b == '\r') {
        diagBuf[diagLen] = '\0';
        if (diagLen > 0) handleDiagCommand(diagBuf);
        diagLen = 0;
        diagActive = false;
      } else if (diagLen < sizeof(diagBuf) - 1) {
        diagBuf[diagLen++] = (char)b;
      }
      continue;
    }

    if (rxState == WAIT_HEADER && rtuLen > 0) {
      if (millis() - lastRtuRxMs > 30) {
        rtuLen = 0;
      } else {
        if (rtuLen < sizeof(rtuBuf)) rtuBuf[rtuLen++] = b;
        lastRtuRxMs = millis();
        uint8_t expLen = expectedRtuLength();
        if (expLen > 0 && rtuLen >= expLen) {
          tryProcessRtuFrame();
          rtuLen = 0;
        }
        continue;
      }
    }

    switch (rxState) {
      case WAIT_HEADER:
        if (b == FRAME_HEADER) {
          rxChk = b; rxState = WAIT_LEN;
        } else if (b == MODBUS_SLAVE_ID) {
          rtuBuf[0] = b; rtuLen = 1; lastRtuRxMs = millis();
        } else if (b == '!') {
          diagActive = true; diagLen = 0; diagBuf[diagLen++] = '!';
        }
        break;
      case WAIT_LEN:
        if (b <= MAX_PAYLOAD) { rxLen = b; rxChk += b; rxState = WAIT_CMD; }
        else { rxState = WAIT_HEADER; }
        break;
      case WAIT_CMD:
        rxCmd = b; rxChk += b; rxPos = 0;
        rxState = (rxLen == 0) ? WAIT_CHK : WAIT_PAYLOAD;
        break;
      case WAIT_PAYLOAD:
        rxPayload[rxPos++] = b; rxChk += b;
        if (rxPos >= rxLen) rxState = WAIT_CHK;
        break;
      case WAIT_CHK:
        if (b == rxChk) {
          lastCmdChannel = CH_SERIAL;
          hostSeenBinary = true;
          dispatchBinaryCommand();
        }
        rxState = WAIT_HEADER;
        break;
    }
  }

  if (rtuLen > 0 && (millis() - lastRtuRxMs > 25)) {
    tryProcessRtuFrame();
    rtuLen = 0;
  }
}

void sendResponseTo(ChannelType ch, uint8_t cmd, const uint8_t* data, uint8_t len) {
  uint8_t chk = FRAME_HEADER + len + cmd;
  txBuf[0] = FRAME_HEADER;
  txBuf[1] = len;
  txBuf[2] = cmd;
  for (uint8_t i = 0; i < len; i++) {
    txBuf[3 + i] = data[i];
    chk += data[i];
  }
  txBuf[3 + len] = chk;

#if defined(ESP32) || ENABLE_W5500_ETHERNET
  if (ch == CH_UDP) {
    if (netInitialized && pcUdpPort != 0) {
      udp.beginPacket(pcUdpIp, pcUdpPort);
      udp.write(txBuf, 4 + len);
      udp.endPacket();
    }
    return;
  }
#endif
  (void)ch;
  Serial.write(txBuf, 4 + len);
}

void sendResponse(uint8_t cmd, const uint8_t* data, uint8_t len) {
  sendResponseTo(lastCmdChannel, cmd, data, len);
}

void sendAck(uint8_t cmd, uint8_t status = 1) {
  sendResponseTo(lastCmdChannel, cmd, &status, 1);
}

// ================= 手动拧动电位器自动唤醒拖拽 =================
void checkPotAutoWake() {
  for (uint8_t i = 0; i < NUM_POTS; i++) {
    int adc = readPotAveraged(i);
    if (abs(adc - potAnchorAdc[i]) >= POT_WAKE_DELTA) {
      potWakeHits[i]++;
      if (potWakeHits[i] >= 2) {
        potModeEnabled = true;
        if (hostSeenBinary) {
          potChannel = lastCmdChannel;
          potPushAsync = true;
        }
        for (uint8_t k = 0; k < NUM_POTS; k++) {
          potWakeHits[k] = 0;
          lastPotAdc[k] = -100;
        }
        updatePotentiometers();
        return;
      }
    } else {
      potWakeHits[i] = 0;
    }
  }
}

// ================= 外置电位器 (A0~A3) 直接微秒映射驱动 =================
void updatePotentiometers() {
  int normAdcs[5] = { 512, 512, 512, 512, (int)((targetGripper / 100.0f) * ADC_MAX_VAL) };
  for (uint8_t i = 0; i < NUM_POTS; i++) {
    int adc = readPotAveraged(i);
    if (abs(adc - lastPotAdc[i]) >= POT_DEADBAND) {
      lastPotAdc[i] = adc;
    } else {
      adc = lastPotAdc[i];
    }
    uint8_t j = POT_TO_JOINT[i];
    if (j < NUM_JOINTS) {
      normAdcs[j] = potAdcToNormTelemetry(adc);
      if (!isEmergencyStop) {
        float rawUs = potAdcToRawPulseUs(adc);
        if (SERVO_DIR[j] < 0) {
          rawUs = (HOST_MIN_PULSE_US + HOST_MAX_PULSE_US) - rawUs;
        }
        targetUs[j] = constrain(rawUs, (float)HARD_MIN_PULSE_US, (float)HARD_MAX_PULSE_US);
      }
    }
  }
  normAdcs[4] = (int)((targetGripper / 100.0f) * ADC_MAX_VAL);

  if (potPushAsync) {
    uint8_t resp[10];
    for (uint8_t j = 0; j < 5; j++) {
      resp[j * 2]     = (uint8_t)(normAdcs[j] & 0xFF);
      resp[j * 2 + 1] = (uint8_t)(normAdcs[j] >> 8);
    }
    sendResponseTo(potChannel, 0x81, resp, 10);
  }
}

// ================= 自定义二进制协议分发 =================
void dispatchBinaryCommand() {
  switch (rxCmd) {
    case 0x00: {
      uint8_t resp[4] = { 1, (uint8_t)(ADC_MAX_VAL & 0xFF), (uint8_t)(ADC_MAX_VAL >> 8), 135 };
      sendResponse(0x00, resp, 4);
      break;
    }
    case 0x01: {
      if (rxLen != 9 || potHostLocked) break;
      if (potModeEnabled) {
        potModeEnabled = false;
        potPushAsync = false;
        snapshotPotAnchors();
      }
      isEmergencyStop = false;
      for (int i = 0; i < NUM_JOINTS; i++) {
        int16_t raw = (int16_t)(rxPayload[i * 2] | (rxPayload[i * 2 + 1] << 8));
        targetUs[i] = hostDegToPhysicalUs(i, raw / 100.0f);
      }
      float newGrip = constrain((float)rxPayload[8], 0.0f, 100.0f);
      if (fabsf(newGrip - targetGripper) > 0.5f) {
        targetGripper = newGrip;
        currentGripper = newGrip;
        setGripperPctImmediate(currentGripper);
      }
      break;
    }
    case 0x02: {
      isEmergencyStop = true;
      potModeEnabled = false;
      potHostLocked = false;
      potPushAsync = false;
      for (int i = 0; i < NUM_JOINTS; i++) targetUs[i] = currentUs[i];
      targetGripper = currentGripper;
      sendAck(0x02, 1);
      break;
    }
    case 0x03: {
      isEmergencyStop = false;
      potModeEnabled = false;
      potHostLocked = false;
      potPushAsync = false;
      snapshotPotAnchors();
      for (int i = 0; i < NUM_JOINTS; i++) targetUs[i] = degToUs(SERVO_INIT_DEG[i]);
      targetGripper = 100.0f;
      currentGripper = 100.0f;
      setGripperPctImmediate(100.0f);
      sendAck(0x03, 1);
      break;
    }
    case 0x04: {
      isEmergencyStop = false;
      for (int i = 0; i < NUM_JOINTS; i++) targetUs[i] = currentUs[i];
      targetGripper = currentGripper;
      snapshotPotAnchors();
      sendAck(0x04, 1);
      break;
    }
    case 0x80: {
      if (rxLen < 1) break;
      bool en = (rxPayload[0] != 0);
      potModeEnabled = en;
      potHostLocked  = en;
      potPushAsync   = en;
      if (en) {
        potChannel = lastCmdChannel;
        isEmergencyStop = false;
        for (int i = 0; i < NUM_POTS; i++) lastPotAdc[i] = -100;
      } else {
        snapshotPotAnchors();
      }
      sendAck(0x80, en ? 1 : 0);
      break;
    }
    case 0x82: {
      uint8_t cfg[25];
      packConfigPayload(cfg);
      sendResponse(0x82, cfg, 25);
      break;
    }
    case 0x83: {
      if (rxLen < 25) { sendAck(0x83, 0); break; }
      bool ok = applyConfigPayload(rxPayload);
      sendAck(0x83, ok ? 1 : 0);
      break;
    }
    case 0x84: {
      uint8_t resp[10];
      for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        uint16_t raw = (uint16_t)(physicalUsToHostDeg(i, currentUs[i]) * 100.0f + 0.5f);
        resp[i * 2]     = (uint8_t)(raw & 0xFF);
        resp[i * 2 + 1] = (uint8_t)(raw >> 8);
      }
      resp[8] = (uint8_t)constrain((int)(currentGripper + 0.5f), 0, 100);
      resp[9] = buildStatusByte();
      sendResponse(0x84, resp, 10);
      break;
    }
    case 0x85: {
      resetServoDefaults();
      sendAck(0x85, 1);
      break;
    }
    case 0x86: {
      for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        SERVO_INIT_DEG[i] = constrain(usToDeg(currentUs[i]), 0.0f, SERVO_MAX_ANGLE);
      }
      saveServoConfig();
      uint8_t cfg[25];
      packConfigPayload(cfg);
      sendResponse(0x86, cfg, 25);
      break;
    }
    case 0x10: {
      if (rxLen < 2) break;
      uint8_t m = rxPayload[1] == 1 ? OUTPUT : (rxPayload[1] == 2 ? INPUT_PULLUP : INPUT);
      pinMode(rxPayload[0], m);
      sendAck(0x10, 1);
      break;
    }
    case 0x11: {
      if (rxLen < 2) break;
      digitalWrite(rxPayload[0], rxPayload[1] ? HIGH : LOW);
      sendAck(0x11, 1);
      break;
    }
    case 0x12: {
      if (rxLen < 1) break;
      uint8_t resp[2] = { rxPayload[0], (uint8_t)digitalRead(rxPayload[0]) };
      sendResponse(0x12, resp, 2);
      break;
    }
    case 0x13: {
      if (rxLen < 2) break;
      analogWrite(rxPayload[0], rxPayload[1]);
      sendAck(0x13, 1);
      break;
    }
    case 0x14: {
      if (rxLen < 1) break;
      uint16_t val = analogRead(rxPayload[0]);
      uint8_t resp[3] = { rxPayload[0], (uint8_t)(val & 0xFF), (uint8_t)(val >> 8) };
      sendResponse(0x14, resp, 3);
      break;
    }
    case 0x15: {
      if (rxLen < 4) break;
      uint8_t pin = rxPayload[0];
      uint8_t st  = rxPayload[1] ? HIGH : LOW;
      unsigned long timeoutUs = (unsigned long)(rxPayload[2] | (rxPayload[3] << 8)) * 10UL;
      unsigned long dur = pulseIn(pin, st, timeoutUs);
      uint8_t resp[4] = {
        (uint8_t)(dur & 0xFF), (uint8_t)((dur >> 8) & 0xFF),
        (uint8_t)((dur >> 16) & 0xFF), (uint8_t)((dur >> 24) & 0xFF)
      };
      sendResponse(0x15, resp, 4);
      break;
    }
    case 0x20: {
      if (rxLen < 3) break;
      uint8_t ch = rxPayload[0];
      uint16_t us = rxPayload[1] | (rxPayload[2] << 8);
      potModeEnabled = false;
      snapshotPotAnchors();
      setServoUs(ch, constrain(us, (uint16_t)HARD_MIN_PULSE_US, (uint16_t)HARD_MAX_PULSE_US));
      sendAck(0x20, 1);
      break;
    }
    case 0x30: {
      if (rxLen < 2) break;
      Wire.beginTransmission(rxPayload[0]);
      for (uint8_t i = 1; i < rxLen; i++) Wire.write(rxPayload[i]);
      sendAck(0x30, Wire.endTransmission());
      break;
    }
    case 0x31: {
      if (rxLen < 3) break;
      uint8_t addr = rxPayload[0], reg = rxPayload[1];
      uint8_t rlen = min((uint8_t)MAX_PAYLOAD, rxPayload[2]);
      Wire.beginTransmission(addr);
      Wire.write(reg);
      Wire.endTransmission(false);
      Wire.requestFrom(addr, rlen);
      uint8_t buf[MAX_PAYLOAD], cnt = 0;
      while (Wire.available() && cnt < rlen) buf[cnt++] = Wire.read();
      sendResponse(0x31, buf, cnt);
      break;
    }
    case 0x40: {
      if (rxLen < 2) break;
      if (!spiInitialized) { SPI.begin(); spiInitialized = true; }
      uint8_t cs = rxPayload[0], n = rxLen - 1;
      uint8_t rxData[MAX_PAYLOAD];
      pinMode(cs, OUTPUT);
      digitalWrite(cs, LOW);
      for (uint8_t i = 0; i < n; i++) rxData[i] = SPI.transfer(rxPayload[1 + i]);
      digitalWrite(cs, HIGH);
      sendResponse(0x40, rxData, n);
      break;
    }
    case 0x50: {
      if (rxLen < 5) break;
      uint8_t pin = rxPayload[0];
      uint16_t freq = rxPayload[1] | (rxPayload[2] << 8);
      uint16_t dur  = rxPayload[3] | (rxPayload[4] << 8);
      if (freq == 0) noTone(pin);
      else if (dur == 0) tone(pin, freq);
      else tone(pin, freq, dur);
      sendAck(0x50, 1);
      break;
    }
    case 0x60: {
      if (rxLen < 3) break;
      uint8_t rw = rxPayload[0];
      uint16_t addr = (rxPayload[1] | (rxPayload[2] << 8)) % CFG_EEPROM_BASE;
      if (rw == 1 && rxLen >= 4) {
        EEPROM.update(addr, rxPayload[3]);
        sendAck(0x60, rxPayload[3]);
      } else {
        uint8_t v = EEPROM.read(addr);
        sendResponse(0x60, &v, 1);
      }
      break;
    }
    case 0x70: {
      if (rxLen < 12) break;
      uint8_t resp[26];
      uint8_t dLen = 0;
      bool ok = false;
#if defined(ESP32) || ENABLE_W5500_ETHERNET
      IPAddress plcIp(rxPayload[0], rxPayload[1], rxPayload[2], rxPayload[3]);
      uint16_t port = rxPayload[4] | (rxPayload[5] << 8);
      uint8_t unit  = rxPayload[6];
      uint8_t func  = rxPayload[7];
      uint16_t reg  = rxPayload[8] | (rxPayload[9] << 8);
      uint16_t val  = rxPayload[10] | (rxPayload[11] << 8);
      ok = modbusTcpMasterExchange(plcIp, port, unit, func, reg, val, &resp[1], dLen);
#endif
      resp[0] = ok ? 1 : 0;
      sendResponse(0x70, resp, 1 + dLen);
      break;
    }
    default:
      break;
  }
}

void updateServosSmoothly() {
  for (int i = 0; i < NUM_JOINTS; i++) {
    float diff = targetUs[i] - currentUs[i];
    if (fabsf(diff) > 1.0f) {
      currentUs[i] += diff * SMOOTH_FACTOR;
      if (fabsf(targetUs[i] - currentUs[i]) <= 1.5f) currentUs[i] = targetUs[i];
      setServoUs(SERVO_CH[i], (uint16_t)(currentUs[i] + 0.5f));
    }
  }
}
