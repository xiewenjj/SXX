// ============================================================================
//  esp32s3_arm.ino — 类 ABB 5 轴机械臂控制器（ESP32-S3 + PCA9685 + W5500）
//
//  任务划分（FreeRTOS）：
//    motionTask  优先级 6，绑核 1，1 kHz   → 插补/点动/限位/急停（不受网络影响）
//    netTask     优先级 3，绑核 0，尽量快   → W5500 独占（SPI 无需加锁）+ HTTP/WS/Modbus/ACP
//    execTask    优先级 2，绑核 0，5 ms    → 示教程序状态机
//    hbTask      优先级 1                    → 100 Hz mbTick + 心跳/统计
//
//  接线：W5500 SCLK=GPIO4 MISO=GPIO5 MOSI=GPIO6 SCS=GPIO10（无 RST/INT，软复位+轮询）
//        PCA9685 SDA=GPIO8 SCL=GPIO9，通道 15/14/13/11/12 = 底座/大臂/小臂/俯仰/夹具轴
//  全部引脚与端口在 config.h 里改。
// ============================================================================
#include <Arduino.h>
#include "config.h"
#include "storage.h"
#include "pca9685.h"
#include "kinematics.h"
#include "arm.h"
#include "modbus.h"
#include "teach.h"
#include "acp.h"
#include "net.h"

static TaskHandle_t hMotion, hNet, hExec, hHb;
static volatile bool s_netWantRestart = false;
static volatile bool s_isrEstop = false;

// 前置声明（定义在本文件末尾）
static bool      g_ps_isIdleForDirect();
static uint16_t  mbStatDwell();
const char*      mbModeTxt();

// -------------------------------------------------- 直控（PLC 送脉冲/信号）---
static void applyDirectTarget() {
  if (!g_ps_isIdleForDirect()) return;   // 示教程序在跑 → 直控让路（docs/03）                 // 示教程序在跑就别抢（见下方实现）
  uint16_t ms = S.ctrlMoveMs ? S.ctrlMoveMs : 300;
  if (S.ctrlMode == 1) {
    int16_t a[N_AXIS];
    for (int i = 0; i < N_AXIS; i++) { uint16_t v; mbHrGet(H_TGT_ANG + i, &v); a[i] = (int16_t)v; }
    arm.moveAng(a, 0x1F, 100, mbStatDwell());
  } else if (S.ctrlMode == 2) {
    int16_t us[N_AXIS];
    for (int i = 0; i < N_AXIS; i++) { uint16_t v; mbHrGet(H_TGT_US + i, &v); us[i] = (int16_t)v; }
    arm.moveUsAll(us, ms);
  } else if (S.ctrlMode == 3) {
    uint16_t c[N_AXIS];
    for (int i = 0; i < N_AXIS; i++) { uint16_t v; mbHrGet(H_TGT_CNT + i, &v); c[i] = v; }   // count 区无符号
    arm.moveCounts(c, 0x1F, 100, 0);
  } else if (S.ctrlMode == 4) {
    uint16_t x, y, z, a;
    mbHrGet(H_TGT_CART + 0, &x); mbHrGet(H_TGT_CART + 1, &y);
    mbHrGet(H_TGT_CART + 2, &z); mbHrGet(H_TGT_CART + 3, &a);
    Pose p{ (int16_t)x / 10.0f, (int16_t)y / 10.0f, (int16_t)z / 10.0f, (int16_t)a / 10.0f };
    arm.moveLinePose(p, 100, 0);
  } else if (S.ctrlMode == 5) {                                  // EXT 脉冲跟随
    int16_t ext[MB_IMG_WORDS];
    for (int i = 0; i < MB_IMG_WORDS; i++) ext[i] = mbGetWord(ZN_EXT, i);
    arm.followExt(ext + S.extFollowCh, (uint8_t)S.extFollowQty, ms, 100);
  }
}

// 示教程序是否在跑（用 teach 的状态判断，避免直接依赖内部变量）
static bool s_directBusy = false;
static void directBusyUpdate() { s_directBusy = teachIsRunning(); }

// ------------------------------------------------------------- ACP 命令码 ----
static void onMbCommand(uint16_t cmd, uint16_t arg) {
  char e[48] = {0};
  switch (cmd) {
    case 1: prgRun(arg < N_PRG && S.prgName[arg][0] ? S.prgName[arg] : nullptr, e, sizeof(e)); break;
    case 2: prgPause(); break;
    case 3: prgResume(); break;
    case 4: prgStop(); break;
    case 5: arm.home((uint16_t)(arg ? arg : 30)); break;
    case 6: prgStep((uint8_t)(arg ? arg : 1), e, sizeof(e)); break;
    case 7: arm.setServo(true); break;
    case 8: teachSetCycleStop(true); break;
    case 9: arm.setServo(false); break;
    case 10: arm.clearAlarm(); break;
    case 11: arm.tripEstop(ALM_ESTOP); break;
    case 12: arm.clearEstop(); break;
    default: break;
  }
}

// ------------------------------------------------------------------ 任务 -----
static void motionTask(void *) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t per = pdMS_TO_TICKS(1000 / CFG_TICK_HZ);
  for (;;) {
    if (s_isrEstop) { s_isrEstop = false; arm.tripEstop(ALM_ESTOP); }
    arm.tick();
    vTaskDelayUntil(&last, per);
  }
}
static void netTask(void *) {
  for (;;) {
    netService();
    mbServeJobs();                       // 执行器投递的 Modbus 作业
    if (mbMode() == MBM_ARM) mbMasterTick();
    if (s_netWantRestart) { s_netWantRestart = false; netInit(); }
  }
}
static void execTask(void *) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    directBusyUpdate();
    teachTick();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(5));
  }
}
static void hbTask(void *) {
  TickType_t last = xTaskGetTickCount();
  uint32_t hb = 0;
  for (;;) {
    mbTick();
    acpTick();
    if (millis() - hb > 2000) {
      hb = millis();
      if (S.comTimeoutMs && wdogTripped() && arm.busy()) { /* 冻结已在 acp 做过 */ }
      // 可选：广播心跳（上位机掉线检测用；只在有 ACP/WS 连接时才发，避免空转）
      if (netActiveChannels()) {
        char line[120];
        snprintf(line, sizeof(line), "ARP HB ip=%d.%d.%d.%d sn=%s run=%s", 0, 0, 0, 0, snStr(), teachRunField());
        netUdpBroadcast(line);
      }
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
  }
}

// ---------------------------------------------------------------- setup ------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.printf("=== %s v%s (%s) ===\n", FW_NAME, FW_VERSION, FW_BUILD);

  fsInit();
  if (!cfgLoad()) Serial.println(F("配置：用默认值（首次上电或 NVS 版本不匹配）"));
  KinGeom g{ S.L1, S.L2, S.L3, S.shoulderH, S.baseR };
  kin.setGeom(g);

  if (!arm.begin()) Serial.println(F("!! PCA9685 初始化失败：查 SDA=8/SCL=9、地址 0x40、共地"));
  pca.setEnabled(S.servoOnBoot != 0);

  mbInit();
  teachInit();
  mbOnCommand = onMbCommand;
  mbOnTargetUpdate = applyDirectTarget;
  arm.inhibit = []() -> bool { return !mbInterlockOk(); };
  arm.onEvent = acpEvent;
  teachEventSink = acpEvent;
  netSetAcpHandler(acpLine);

  if (S.estopPin < 40) {
    pinMode(S.estopPin, INPUT_PULLUP);
    // ISR 里绝不能拿互斥量 → 只置标志，由 motionTask 下一拍（≤1 ms）执行断使能
    attachInterrupt(digitalPinToInterrupt(S.estopPin), []() { s_isrEstop = true; },
                    S.estopActiveLow ? FALLING : RISING);
  }

  netInit();
  acpInit();
  acpResetWdog();
  if (!netLinkUp()) Serial.println(F("!! 网线未插 / W5500 未就绪（link=DOWN）"));
  Serial.printf("IP=%d.%d.%d.%d  Modbus=%d Web=%d ACP=%d  MB模式=%s\n",
                S.ip[0], S.ip[1], S.ip[2], S.ip[3], S.portModbus, S.portHttp, S.portAcp, mbModeTxt());

  xTaskCreatePinnedToCore(motionTask, "motion", CFG_TASK_STACK_MOTION, nullptr, 6, &hMotion, 1);
  xTaskCreatePinnedToCore(netTask,    "net",    CFG_TASK_STACK_NET,    nullptr, 3, &hNet,    0);
  xTaskCreatePinnedToCore(execTask,   "exec",   CFG_TASK_STACK_EXEC,   nullptr, 2, &hExec,   0);
  xTaskCreatePinnedToCore(hbTask,     "hb",     3072,                   nullptr, 1, &hHb,    0);
}

void loop() {
  static uint32_t t = 0;
  if (millis() - t > 1000) {
    t = millis();
    if (!w55.present() || !netLinkUp()) {             // 掉线自愈：软复位 + 重建 socket
      Serial.print(F("W5500 掉线，软复位…"));
      w55.softReset();
      uint8_t mac[6] = { CFG_MAC_BYTES };
      Ip4 ip = ipFromU32(((uint32_t)S.ip[0] << 24) | ((uint32_t)S.ip[1] << 16) | ((uint32_t)S.ip[2] << 8) | S.ip[3]);
      Ip4 gw = ipFromU32(((uint32_t)S.gw[0] << 24) | ((uint32_t)S.gw[1] << 16) | ((uint32_t)S.gw[2] << 8) | S.gw[3]);
      Ip4 mk = ipFromU32(((uint32_t)S.mask[0] << 24) | ((uint32_t)S.mask[1] << 16) | ((uint32_t)S.mask[2] << 8) | S.mask[3]);
      Ip4 dn = ipFromU32(((uint32_t)S.dns[0] << 24) | ((uint32_t)S.dns[1] << 16) | ((uint32_t)S.dns[2] << 8) | S.dns[3]);
      w55.setNetwork(ip, gw, mk, mac, dn, S.useDhcp != 0);
      s_netWantRestart = true;
      Serial.println(netLinkUp() ? F("恢复") : F("仍无链路"));
    }
    if (pcaI2cErrors() > 20 && arm.alarmCode() != ALM_I2C_FAIL) arm.setAlarm(ALM_I2C_FAIL, "I2C 持续失败");
  }
  delay(20);
}

// ------------------------------------------------------------- 小工具 --------
static bool g_ps_isIdleForDirect() { return !teachIsRunning() && !arm.homing(); }
static uint16_t mbStatDwell() { uint16_t v; mbHrGet(H_TGT_DWELL, &v); return v; }
const char* mbModeTxt() {
  switch (mbMode()) { case MBM_ARM: return "ARM(臂轮询PLC)"; case MBM_HOST: return "HOST(上位机轮询PLC)";
                      case MBM_OFF: return "OFF"; default: return "SLAVE(臂被轮询)"; }
}
