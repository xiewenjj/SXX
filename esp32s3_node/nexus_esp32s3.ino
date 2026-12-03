/*
 * NexusArm ESP32-S3 Controller Node v4.1 (Sketch folder & file aligned)
 * Pinout:
 *  - I2C PCA9685 : SDA = GPIO 8, SCL = GPIO 9 (0x40)
 *  - W5500 SPI   : SCLK = GPIO 4, MISO = GPIO 5, MOSI = GPIO 6, SCS = GPIO 10
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <math.h>

namespace pinmap {
  constexpr int I2C_SDA      = 8;
  constexpr int I2C_SCL      = 9;
  constexpr int W5500_SCLK   = 4;
  constexpr int W5500_MISO   = 5;
  constexpr int W5500_MOSI   = 6;
  constexpr int W5500_CS     = 10;

  constexpr uint8_t PCA_ADDR = 0x40;
  constexpr float PWM_HZ       = 50.0f;
  constexpr float US_MIN       = 500.0f;
  constexpr float US_MAX       = 2500.0f;
  constexpr float SERVO_SPAN   = 270.0f;
  constexpr int AXIS_COUNT     = 4;
  constexpr uint16_t ETH_PORT  = 7788;
}

static byte W5500_MAC[6] = { 0xDE, 0xAD, 0xBE, 0xEF, 0x32, 0x54 };
static IPAddress W5500_FALLBACK_IP(192, 168, 1, 177);

struct AxisSpec {
  uint8_t channel;
  int8_t sign;
  float zero_deg;
  float min_deg;
  float max_deg;
};

struct ControllerConfig {
  AxisSpec axes[pinmap::AXIS_COUNT];
  uint8_t grip_ch;
  int8_t grip_sign;
  float grip_close_us;
  float grip_open_us;
  float grip_home_pct;
  float default_sec;
};

struct MotionSegment {
  bool active = false;
  float elapsed = 0.0f;
  float duration = 1.0f;
  float q_start[pinmap::AXIS_COUNT] = {0};
  float q_target[pinmap::AXIS_COUNT] = {0};
  float g_start = 50.0f;
  float g_target = 50.0f;
};

static Adafruit_PWMServoDriver g_pca(pinmap::PCA_ADDR);
static Preferences g_nvs;
static EthernetUDP g_eth_udp;
static SemaphoreHandle_t g_mtx = nullptr;

static ControllerConfig g_cfg = {
  .axes = {
    { 0,  1, 135.0f, -135.0f, 135.0f },
    { 1,  1, 135.0f, -135.0f, 135.0f },
    { 2,  1, 135.0f, -135.0f, 135.0f },
    { 3,  1, 135.0f, -135.0f, 135.0f },
  },
  .grip_ch = 4,
  .grip_sign = 1,
  .grip_close_us = 2150.0f,
  .grip_open_us = 580.0f,
  .grip_home_pct = 50.0f,
  .default_sec = 0.9f
};

static float g_q_now[pinmap::AXIS_COUNT] = {0};
static float g_g_now = 50.0f;
static bool g_estop = false;
static bool g_eth_ready = false;
static MotionSegment g_seg;

static inline float clampf(float x, float lo, float hi) {
  if (isnan(x) || isinf(x)) return lo;
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline float minJerk(float u) {
  u = clampf(u, 0.0f, 1.0f);
  return u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
}

static uint16_t usToTicks(float us) {
  us = clampf(us, pinmap::US_MIN, pinmap::US_MAX);
  float t = (us * pinmap::PWM_HZ * 4096.0f) / 1000000.0f;
  return (uint16_t)clampf(t + 0.5f, 0.0f, 4095.0f);
}

static float jointToUs(int idx, float rel_deg) {
  const AxisSpec& ax = g_cfg.axes[idx];
  float r = clampf(rel_deg, ax.min_deg, ax.max_deg);
  float abs_d = clampf(ax.zero_deg + (float)ax.sign * r, 0.0f, pinmap::SERVO_SPAN);
  return pinmap::US_MIN + (abs_d / pinmap::SERVO_SPAN) * (pinmap::US_MAX - pinmap::US_MIN);
}

static float gripToUs(float pct) {
  float p = clampf(pct, 0.0f, 100.0f);
  if (g_cfg.grip_sign < 0) p = 100.0f - p;
  return g_cfg.grip_close_us + (p / 100.0f) * (g_cfg.grip_open_us - g_cfg.grip_close_us);
}

static void driveServos(const float q[pinmap::AXIS_COUNT], float grip_pct) {
  for (int i = 0; i < pinmap::AXIS_COUNT; i++) {
    g_pca.setPWM(g_cfg.axes[i].channel, 0, usToTicks(jointToUs(i, q[i])));
  }
  g_pca.setPWM(g_cfg.grip_ch, 0, usToTicks(gripToUs(grip_pct)));
}

static void loadNvs() {
  g_nvs.begin("nexus_cpp_v4", true);
  g_cfg.grip_ch = g_nvs.getUChar("gc", g_cfg.grip_ch);
  g_cfg.grip_sign = (int8_t)g_nvs.getChar("gs", g_cfg.grip_sign);
  g_cfg.grip_close_us = g_nvs.getFloat("gcls", g_cfg.grip_close_us);
  g_cfg.grip_open_us = g_nvs.getFloat("gopn", g_cfg.grip_open_us);
  g_cfg.grip_home_pct = g_nvs.getFloat("ghom", g_cfg.grip_home_pct);
  g_cfg.default_sec = g_nvs.getFloat("msec", g_cfg.default_sec);
  for (int i = 0; i < pinmap::AXIS_COUNT; i++) {
    char k[12];
    snprintf(k, sizeof(k), "c%d", i);  g_cfg.axes[i].channel = g_nvs.getUChar(k, g_cfg.axes[i].channel);
    snprintf(k, sizeof(k), "s%d", i);  g_cfg.axes[i].sign = (int8_t)g_nvs.getChar(k, g_cfg.axes[i].sign);
    snprintf(k, sizeof(k), "z%d", i);  g_cfg.axes[i].zero_deg = g_nvs.getFloat(k, g_cfg.axes[i].zero_deg);
    snprintf(k, sizeof(k), "lo%d", i); g_cfg.axes[i].min_deg = g_nvs.getFloat(k, g_cfg.axes[i].min_deg);
    snprintf(k, sizeof(k), "hi%d", i); g_cfg.axes[i].max_deg = g_nvs.getFloat(k, g_cfg.axes[i].max_deg);
  }
  g_nvs.end();
}

static void saveNvs() {
  g_nvs.begin("nexus_cpp_v4", false);
  g_nvs.putUChar("gc", g_cfg.grip_ch);
  g_nvs.putChar("gs", (int8_t)g_cfg.grip_sign);
  g_nvs.putFloat("gcls", g_cfg.grip_close_us);
  g_nvs.putFloat("gopn", g_cfg.grip_open_us);
  g_nvs.putFloat("ghom", g_cfg.grip_home_pct);
  g_nvs.putFloat("msec", g_cfg.default_sec);
  for (int i = 0; i < pinmap::AXIS_COUNT; i++) {
    char k[12];
    snprintf(k, sizeof(k), "c%d", i);  g_nvs.putUChar(k, g_cfg.axes[i].channel);
    snprintf(k, sizeof(k), "s%d", i);  g_nvs.putChar(k, (int8_t)g_cfg.axes[i].sign);
    snprintf(k, sizeof(k), "z%d", i);  g_nvs.putFloat(k, g_cfg.axes[i].zero_deg);
    snprintf(k, sizeof(k), "lo%d", i); g_nvs.putFloat(k, g_cfg.axes[i].min_deg);
    snprintf(k, sizeof(k), "hi%d", i); g_nvs.putFloat(k, g_cfg.axes[i].max_deg);
  }
  g_nvs.end();
}

static void enqueueMove(const float q_goal[pinmap::AXIS_COUNT], float g_goal, float dur_s) {
  if (xSemaphoreTake(g_mtx, pdMS_TO_TICKS(25)) == pdTRUE) {
    if (!g_estop) {
      g_seg.active = true;
      g_seg.elapsed = 0.0f;
      g_seg.duration = clampf(dur_s, 0.04f, 10.0f);
      for (int i = 0; i < pinmap::AXIS_COUNT; i++) {
        g_seg.q_start[i] = g_q_now[i];
        g_seg.q_target[i] = clampf(q_goal[i], g_cfg.axes[i].min_deg, g_cfg.axes[i].max_deg);
      }
      g_seg.g_start = g_g_now;
      g_seg.g_target = clampf(g_goal, 0.0f, 100.0f);
    }
    xSemaphoreGive(g_mtx);
  }
}

static void handleCommand(const String& raw, String& out) {
  String cmd = raw;
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "HELLO" || cmd == "PING") {
    out = "OK NODE NEXUS_ESP32S3_CPP_V4";
    return;
  }
  if (cmd == "ESTOP") {
    if (xSemaphoreTake(g_mtx, pdMS_TO_TICKS(25)) == pdTRUE) {
      g_estop = true;
      g_seg.active = false;
      xSemaphoreGive(g_mtx);
    }
    out = "OK ESTOP";
    return;
  }
  if (cmd == "UNLOCK") {
    if (xSemaphoreTake(g_mtx, pdMS_TO_TICKS(25)) == pdTRUE) {
      g_estop = false;
      xSemaphoreGive(g_mtx);
    }
    out = "OK UNLOCK";
    return;
  }
  if (cmd.startsWith("HOME")) {
    float dur = g_cfg.default_sec;
    int sp = cmd.indexOf(' ');
    if (sp > 0) dur = cmd.substring(sp + 1).toFloat();
    float z[pinmap::AXIS_COUNT] = {0, 0, 0, 0};
    enqueueMove(z, g_cfg.grip_home_pct, dur);
    out = "OK HOME";
    return;
  }
  if (cmd.startsWith("MOVE ")) {
    String body = cmd.substring(5);
    float vals[6] = {0, 0, 0, 0, g_g_now, g_cfg.default_sec};
    int cnt = 0, pos = 0;
    while (cnt < 6 && pos <= (int)body.length()) {
      int c = body.indexOf(',', pos);
      String tok = (c < 0) ? body.substring(pos) : body.substring(pos, c);
      tok.trim();
      if (tok.length() > 0) vals[cnt++] = tok.toFloat();
      if (c < 0) break;
      pos = c + 1;
    }
    if (cnt >= 4) {
      float qg[pinmap::AXIS_COUNT] = {vals[0], vals[1], vals[2], vals[3]};
      enqueueMove(qg, vals[4], vals[5]);
      out = "OK MOVE";
    } else {
      out = "ERR BAD_MOVE";
    }
    return;
  }
  if (cmd.startsWith("CFG_J4_ZERO ")) {
    g_cfg.axes[3].zero_deg = clampf(cmd.substring(12).toFloat(), 0.0f, pinmap::SERVO_SPAN);
    saveNvs();
    out = "OK CFG_J4_ZERO";
    return;
  }
  if (cmd.startsWith("CFG_GRIP_HOME ")) {
    g_cfg.grip_home_pct = clampf(cmd.substring(14).toFloat(), 0.0f, 100.0f);
    saveNvs();
    out = "OK CFG_GRIP_HOME";
    return;
  }
  if (cmd.startsWith("CFG_DUR ")) {
    g_cfg.default_sec = clampf(cmd.substring(8).toFloat(), 0.1f, 8.0f);
    saveNvs();
    out = "OK CFG_DUR";
    return;
  }
  if (cmd == "STATUS") {
    char buf[220];
    float q_cp[pinmap::AXIS_COUNT] = {0};
    float g_cp = 50.0f;
    bool est = false;
    if (xSemaphoreTake(g_mtx, pdMS_TO_TICKS(25)) == pdTRUE) {
      for (int i = 0; i < pinmap::AXIS_COUNT; i++) q_cp[i] = g_q_now[i];
      g_cp = g_g_now;
      est = g_estop;
      xSemaphoreGive(g_mtx);
    }
    IPAddress ip = Ethernet.localIP();
    snprintf(buf, sizeof(buf), "STAT q=%.2f,%.2f,%.2f,%.2f grip=%.1f ip=%u.%u.%u.%u estop=%d",
             q_cp[0], q_cp[1], q_cp[2], q_cp[3], g_cp, ip[0], ip[1], ip[2], ip[3], est ? 1 : 0);
    out = String(buf);
    return;
  }
  out = "ERR UNKNOWN";
}

static void servoControlTask(void* arg) {
  (void)arg;
  constexpr TickType_t ticks = pdMS_TO_TICKS(10);
  TickType_t last = xTaskGetTickCount();
  const float dt = 0.01f;

  for (;;) {
    vTaskDelayUntil(&last, ticks);
    float q_out[pinmap::AXIS_COUNT] = {0};
    float g_out = 50.0f;
    bool ok_out = false;

    if (xSemaphoreTake(g_mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
      if (!g_estop) {
        if (g_seg.active) {
          g_seg.elapsed += dt;
          float s = minJerk(g_seg.elapsed / g_seg.duration);
          for (int i = 0; i < pinmap::AXIS_COUNT; i++) {
            g_q_now[i] = g_seg.q_start[i] + s * (g_seg.q_target[i] - g_seg.q_start[i]);
          }
          g_g_now = g_seg.g_start + s * (g_seg.g_target - g_seg.g_start);
          if (g_seg.elapsed >= g_seg.duration) {
            for (int i = 0; i < pinmap::AXIS_COUNT; i++) g_q_now[i] = g_seg.q_target[i];
            g_g_now = g_seg.g_target;
            g_seg.active = false;
          }
        }
        for (int i = 0; i < pinmap::AXIS_COUNT; i++) q_out[i] = g_q_now[i];
        g_out = g_g_now;
        ok_out = true;
      }
      xSemaphoreGive(g_mtx);
    }

    if (ok_out) {
      driveServos(q_out, g_out);
    }
  }
}

static void initW5500() {
  SPI.begin(pinmap::W5500_SCLK, pinmap::W5500_MISO, pinmap::W5500_MOSI, pinmap::W5500_CS);
  Ethernet.init(pinmap::W5500_CS);
  if (Ethernet.begin(W5500_MAC, 2500, 1000) == 0) {
    Ethernet.begin(W5500_MAC, W5500_FALLBACK_IP);
  }
  if (Ethernet.hardwareStatus() != EthernetNoHardware) {
    g_eth_udp.begin(pinmap::ETH_PORT);
    g_eth_ready = true;
  }
}

void setup() {
  Serial.begin(115200);
  g_mtx = xSemaphoreCreateMutex();
  loadNvs();

  // SCL = GPIO 9, SDA = GPIO 8
  Wire.begin(pinmap::I2C_SDA, pinmap::I2C_SCL);
  Wire.setClock(400000);
  g_pca.begin();
  g_pca.setPWMFreq(pinmap::PWM_HZ);

  g_g_now = g_cfg.grip_home_pct;
  driveServos(g_q_now, g_g_now);

  initW5500();

  xTaskCreatePinnedToCore(servoControlTask, "ServoCtrl", 4096, nullptr, 3, nullptr, 1);
  Serial.println("OK NODE NEXUS_ESP32S3_CPP_V4");
}

static String s_serial_buf;

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (s_serial_buf.length() > 0) {
        String resp;
        handleCommand(s_serial_buf, resp);
        Serial.println(resp);
        s_serial_buf = "";
      }
    } else if (s_serial_buf.length() < 240) {
      s_serial_buf += c;
    }
  }

  if (g_eth_ready) {
    int pkt_len = g_eth_udp.parsePacket();
    if (pkt_len > 0) {
      char rx[241];
      int n = g_eth_udp.read(rx, sizeof(rx) - 1);
      if (n > 0) {
        rx[n] = '\0';
        String resp;
        handleCommand(String(rx), resp);
        g_eth_udp.beginPacket(g_eth_udp.remoteIP(), g_eth_udp.remotePort());
        g_eth_udp.print(resp);
        g_eth_udp.print("\n");
        g_eth_udp.endPacket();
      }
    }
  }

  delay(2);
}
