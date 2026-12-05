// ============================================================================
//  config.h  —  ABB5-S3 机械臂控制器 编译期配置（唯一需要改的文件）
//  目标板: ESP32-S3-DevKitC-1 / 任意 ESP32-S3 (Arduino core 2.0.x 或 3.x)
//  依赖:   仅 Wire + SPI（W5500/PCA9685 驱动为本工程自带，无需第三方库）
// ============================================================================
#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------- 网络引脚 ----
// 用户实际只接了 4 根线: SCLK/MISO/MOSI/SCS  →  RST=-1(软复位) INT=-1(纯轮询)
#define CFG_W5500_SCLK        4
#define CFG_W5500_MISO        5
#define CFG_W5500_MOSI        6
#define CFG_W5500_CS          10
#define CFG_W5500_RST         -1     // 未接。接了 GPIO13 就写 13（更可靠）
#define CFG_W5500_INT         -1     // 未接。接了 GPIO11 就写 11（省 CPU/吞吐更高）
#define CFG_W5500_SPI_HZ      20000000UL   // 排线长/供电弱 → 降到 8000000 或 4000000

// ------------------------------------------------------------------ IP --------
#define CFG_IP_STATIC         1
#define CFG_IP_ADDR           192,168,1,66
#define CFG_IP_GW             192,168,1,1
#define CFG_IP_MASK           255,255,255,0
#define CFG_IP_DNS            192,168,1,1
#define CFG_HOSTNAME          "abb5s3"
#define CFG_MAC_BYTES         0x02,0x11,0x22,0x33,0x44,0x01   // 02: 本地管理地址

// ----------------------------------------------------------------- 端口 ------
#define PORT_MODBUS_SLAVE     502      // 臂=从站, PLC/上位机轮询
#define PORT_HTTP             80       // 内嵌 Web 上位机 (+WebSocket)
#define PORT_ACP              5000     // 文本协议 (telnet 可直连)
#define PORT_ACP_REVERSE      5002     // 臂主动连上位机时用(上位机监听口)
#define PORT_UDP_DISCOVERY    48898    // 广播发现/心跳

// -------------------------------------------------------------- I2C/舵机 -----
#define CFG_I2C_SDA           8
#define CFG_I2C_SCL           9
#define CFG_I2C_HZ            400000UL
#define CFG_PCA_ADDR          0x40     // AI0..AI5 全悬空
#define CFG_PCA_OE_PIN        -1       // 接了 OE 就写 GPIO 号
#define CFG_PCA_INT_PULSE     1        // 1=用 Toff 强制 1..2µs 最小脉宽(防某些舵机不认 0)
// PWM 刷新率 = PCA9685 脉宽分辨率。50Hz→4.88µs(约0.7°一跳, 会抖)，
// 100Hz→2.44µs(0.37°)，200Hz→1.22µs(0.18°，需舵机支持高刷新且脉宽<5ms)。
// 大多数模拟/数字舵机接受 100Hz；若你的舵机手册只写 50Hz 就改回 50。
#define CFG_PCA_FREQ_HZ       100.0f

#define N_AXIS                5
// 轴序: J1 底座, J2 大臂, J3 小臂, J4 俯仰, J5 夹具轴
// 通道映射（你指定的）: 15=底座 14=大臂 13=小臂 11=俯仰 12=夹具轴
static const uint8_t CFG_CH_OF_AXIS[N_AXIS] = {15, 14, 13, 11, 12};
// 出厂默认脉宽行程（µs）— 现场用 CALIB 覆盖后存 NVS
static const int16_t CFG_US_MIN_DEFAULT[N_AXIS]  = { 500,  700,  700,  600,  500};
static const int16_t CFG_US_MAX_DEFAULT[N_AXIS]  = {2500, 2300, 2300, 2400, 2500};
// 与上面行程对应的角度（0.1°）
static const int16_t CFG_ANG_AT_MIN[N_AXIS]      = {-1500,  -600, -300, -900,     0};
static const int16_t CFG_ANG_AT_MAX[N_AXIS]      = { 1500,  1200, 1400,  900,  1200};
static const int8_t  CFG_DIR_DEFAULT[N_AXIS]     = {    1,    -1,    1,    1,     1};
static const int16_t CFG_SPEED_MAX[N_AXIS]       = {  800,   600,  700,  600,  1000}; // 0.1°/s
static const int16_t CFG_JOG_SPEED[N_AXIS]       = {  200,   150,  150,  150,   300}; // 0.1°/s
// 机械臂连杆（mm）。J1 底座旋转, 肩高 Z0, 大臂 L1, 小臂 L2, 腕到法兰 L3
#define CFG_LINK_L1           150.0f
#define CFG_LINK_L2           140.0f
#define CFG_LINK_L3            45.0f   // 腕关节→法兰（含夹具固定部分）
#define CFG_SHOULDER_H        95.0f    // 肩轴离底座回转中心的高度 Z0
#define CFG_BASE_R            45.0f    // 底座回转中心→肩平面的水平偏移
// 上电安全
#define CFG_SERVO_ON_BOOT     0        // 0=上电默认断使能（强烈建议）
// HOME 位（0.1°）。注意：以前这里写成 `#define CFG_HOME_ANG[N_AXIS] {...}`，
// 宏名不能带方括号，展开后变成 "[N_AXIS] {..}[a]" → 必然编译失败，故改成数组。
static const int16_t CFG_HOME_ANG_DEFAULT[N_AXIS] = {0, 600, -1100, 0, 0};
#define CFG_SAFE_Z            120.0f   // MOVL 时允许的最小法兰高度(mm), 防止插地

// ------------------------------------------------------------ 运动限制 ------
#define CFG_ACCEL_STEPS       10       // 加速度档数
#define CFG_MIN_MOVE_MS       40
#define CFG_MAX_MOVE_MS       120000
#define CFG_TICK_HZ           1000     // 运动内核周期
#define CFG_MBLVL_DEFAULT     100      // 全局速度倍率 %
#define CFG_IK_ELBOW          1        // 0=肘下 1=肘上（本机构建议 1）

// ------------------------------------------------------------- Modbus -------
#define CFG_MB_UNIT           1
#define CFG_MB_MODE_DEFAULT   0        // 0=SLAVE 1=ARM 2=HOST 3=OFF   (见 modbus.h)
#define CFG_MB_PERIOD_MS      50       // ARM 模式轮询周期
#define CFG_MB_TIMEOUT_MS     300
#define CFG_MB_RETRY          2
#define CFG_MB_SLAVE_PORT     502      // 远端 PLC 端口
#define CFG_MB_SERVER_MAXCONN 4        // 同时允许几个主站连臂
#define CFG_COM_TIMEOUT_MS    3000     // 通讯看门狗（0=关）

// 默认 PLC 映射（ARM 主站模式）——可在 ACP 里 MBCFG MAP 改并存 NVS
#define CFG_MAP_IN_COIL_BASE  0        // PLC 线圈 0..15   → 臂 IN0..15   (FC01)
#define CFG_MAP_OUT_COIL_BASE 16       // 臂 OUT0..15     → PLC 线圈16..31 (FC15)
#define CFG_MAP_EXT_IR_BASE   0        // PLC 输入寄存器0..15 → 臂 EXT0..15 (FC04)
#define CFG_MAP_W_HR_BASE     0        // PLC 保持寄存器0..15 → 臂 W0..15   (FC03)
#define CFG_MAP_R_HR_BASE     16       // 臂 R0..15 → PLC 保持寄存器16..31  (FC16)
#define CFG_MAP_DI_BASE       0        // PLC 离散输入0..7 → 臂 IN16..23    (FC02)

// ------------------------------------------------------------- 示教/程序 -----
#define N_PRG                 8
#define PRG_MAX_LINES         300
#define PRG_MAX_BYTES         4000
#define N_PT                  32
#define PT_NAME_LEN           12
#define CFG_WAITB_ACTION      0        // 0=报警停机 1=忽略继续 2=跳 E<label> 3=无限重试
#define CFG_HSO_AUTOCLR       1
#define CFG_MAX_WHILE         100000
#define CFG_ALLOW_MBRAW       1

// ------------------------------------------------------------- 服务/其它 -----
#define CFG_USE_LITTLEFS      1        // 0=程序存 NVS blob（无文件系统也能用）
#define CFG_WS_ENABLE         1
#define CFG_WEBUI_EMBED       1        // 0=不内嵌网页（省 flash，只用 ACP/PC 上位机）；网页由 tools/mkwebui.py 生成 webui.h
#define CFG_LOG_RING          24
#define CFG_TASK_STACK_NET    6144
#define CFG_TASK_STACK_MOTION 3072
#define CFG_TASK_STACK_EXEC   4096
#define CFG_MONITOR_HZ        10

// 固件标识。CI 可以用 -DFW_VERSION_STRING='"1.2.0"' 覆盖（platformio.ini 里从 VERSION 注入），
// 覆盖时请同时传 MAJOR/MINOR，否则 30038 寄存器里的版本号会和字符串不一致。
#ifndef FW_VERSION_STRING
#define FW_VERSION_STRING "1.0.0"
#endif
#ifndef FW_VERSION_MAJOR
#define FW_VERSION_MAJOR 1
#endif
#ifndef FW_VERSION_MINOR
#define FW_VERSION_MINOR 0
#endif
#define FW_NAME               "ABB5S3"
#define FW_VERSION            FW_VERSION_STRING
#define FW_BUILD              __DATE__ " " __TIME__
