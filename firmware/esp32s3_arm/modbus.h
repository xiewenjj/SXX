// ============================================================================
//  modbus.h — Modbus TCP：从站(臂被轮询) + 主站(臂轮询 PLC) + PLC 信号映像
//
//  四种拓扑（MB_MODE）：
//    MBM_SLAVE  臂只当从站，映像就是自己的 40040/00101 区，外部主站读写
//    MBM_ARM    臂当主站，按 MBCFG MAP 周期搬运 PLC 数据进/出映像
//    MBM_HOST   上位机当主站，臂等 "PLC PUSH/PULL/PLCWQ" 搬运（示教程序无感知）
//    MBM_OFF    映像纯本地（面板按钮 / 内部信号 / 调试）
//
//  唯一数据源是映像（inBits/outBits/w/r/u/ext），从站地址空间只是它的**路由视图**：
//    线圈 100..131 → IN0..31      线圈 200..231 → OUT0..31
//    HR 39..54 → W0..15  55..70 → R0..15  71..86 → U0..15
//    IR 40..55 → EXT0..15 56..71 → W 72..87 → R
//  这样"PLC 直接控臂"与"示教程序读写同一信号"永远不会出现两份数据不同步。
//
//  ★ 线程：从站处理 + 主站搬运都在 netTask；示教执行器要用主站时走 mbPostJob()/
//    mbWaitJob() 投递任务（执行器任务里绝不直接碰 SPI）。
// ============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"
#include "storage.h"

#define MB_IMG_WORDS   16
#define MB_IMG_BITS    32

// 区（ACP 里叫 COIL/DISC/HR/IR，映像里叫 IN/OUT/W/R/U/EXT）
enum MbZone : uint8_t { ZN_IN = 0, ZN_OUT, ZN_W, ZN_R, ZN_U, ZN_EXT, ZN_COUNT };
enum MbMode : uint8_t { MBM_SLAVE = 0, MBM_ARM = 1, MBM_HOST = 2, MBM_OFF = 3 };

// 功能码
#define FC_RD_COIL      0x01
#define FC_RD_DISC      0x02
#define FC_RD_HOLD      0x03
#define FC_RD_INPUT     0x04
#define FC_WR_COIL      0x05
#define FC_WR_HOLD      0x06
#define FC_WR_COILS     0x0F
#define FC_WR_REGS      0x10
// 异常码
#define MB_EX_LEN       0x01
#define MB_EX_SLAVE_EX  0x02
#define MB_EX_ADDR      0x03
#define MB_EX_VALUE     0x04
#define MB_EX_FAIL      0x05
#define MB_EX_BUSY      0x06

// 从站地址空间（习惯地址 → 0 基见 docs/03）
#define CL_CMD_BASE       0      // 00001.. 命令线圈
#define CL_JOGP_BASE      10     // 00011.. 点动+
#define CL_JOGM_BASE      15     // 00016.. 点动−
#define CL_IN_BASE        100    // 00101..132 → 映像 IN0..31
#define CL_OUT_BASE       200    // 00201..232 → 映像 OUT0..31
#define CL_PRC_BASE       240    // 00241.. 程序选择位
#define COIL_BITS         256
#define DI_BITS           64
#define HR_SIZE           256
#define IR_SIZE           256
// 保持寄存器索引（0 基；习惯地址 = 索引 + 40001）
#define H_CTRL_CMD        0
#define H_CTRL_ARG        1
#define H_CTRL_MODE       2
#define H_SPEED_OVR       3
#define H_JOG_SPEED       4
#define H_ACCEL           5
#define H_PRG_ID          6
#define H_MAP_CTRL        7
#define H_TGT_ANG         9      // 40010..14
#define H_TGT_US          14     // 40015..19
#define H_TGT_CNT         19     // 40020..24
#define H_TGT_MOVE_MS     24     // 40025 直控每段过渡时间 ms
#define H_TGT_DWELL       25     // 40026 到位后保持 ms
#define H_TGT_CART        29     // 40030..33
#define H_W_BASE          39     // 40040..55
#define H_R_BASE          55     // 40056..71
#define H_U_BASE          71     // 40072..87
#define H_ST_BASE         99     // 40100.. 状态镜像
#define I_ST_BASE         0      // 30001..
#define I_EXT_BASE        40     // 30041..
#define I_W_MIRROR        56
#define I_R_MIRROR        72

struct MbStats {
  uint32_t ageMs;        // 距上次成功同步
  uint16_t rerr, werr, pend, reads, writes;
  uint8_t  connUp;
  uint16_t mapVer;
};

struct MbWantWrite {       // HOST 模式下臂→上位机的原始待办（示教程序用了非映射地址）
  uint8_t  fc;
  uint16_t addr;           // 0 基 PLC 地址
  uint16_t qty;
  int16_t  v[16];
};

void     mbInit();
void     mbTick();                       // 100 Hz：刷新状态区 / 到位判定 / 统计
void     mbMasterTick();                 // 由 netTask 调用：ARM 模式周期搬运
int      mbServerHandle(const uint8_t *req, int reqlen, uint8_t *rsp, int cap);   // 从站一帧

// ---- 映像 ----
bool     mbGetBit(MbZone z, int i);
void     mbSetBit(MbZone z, int i, bool v);
int16_t  mbGetWord(MbZone z, int i);
void     mbSetWord(MbZone z, int i, int16_t v);
uint32_t mbInMask();
uint32_t mbOutMask();
int      mbZoneWords(MbZone z);           // 位区=4(个 16bit)/字区=16
const char* mbZoneName(MbZone z);
bool     mbZoneByName(const char *s, MbZone &z);
uint8_t  mbMode();
void     mbSetMode(uint8_t m);
void     mbGetStats(MbStats &st);
uint32_t mbAgeMs();                       // 距上次成功同步（SLAVE/OFF 返回 0xFFFFFFFF）
void     mbResetStats();
bool     mbInterlockOk();                 // 联锁：S.interlockBit 指定的 IN 位
int      mbNeedList(char *buf, int cap);  // "PUSH IN 0 16 FC1 COIL Z0|PULL OUT ..."
int      mbHostPush(MbZone z, int start, const int16_t *vals, int qty);
int      mbHostPull(MbZone z, int start, int16_t *out, int qty);
int      mbWqPeek(MbWantWrite *arr, int max);
void     mbWqClear();
void     mbWqAdd(uint8_t fc, uint16_t addr, const int16_t *v, uint16_t qty);

// ---- 从站地址 ↔ 映像 路由 ----
bool     mbCoilGet(uint16_t bit, bool *val);
bool     mbCoilSet(uint16_t bit, bool val);   // 会触发命令线圈的动作（start/home/estop…）
bool     mbDiGet(uint16_t bit);
bool     mbHrGet(uint16_t idx, uint16_t *v);
bool     mbHrSet(uint16_t idx, uint16_t v);   // 含控制区副作用（直控目标、命令码）
bool     mbIrGet(uint16_t idx, uint16_t *v);

// ---- 示教指令用的标准 Modbus 读写（三模式统一入口）----
bool     mbReadOp(uint8_t fc, uint16_t addr, uint16_t qty, int16_t *out, char *err, int cap);
bool     mbWriteOp(uint8_t fc, uint16_t addr, const int16_t *v, uint16_t qty, char *err, int cap);
bool     mbMapAddr(MbZone z, int idx, uint8_t &fc, uint16_t &plcAddr, char &area); // 反查映射（给 NEED 用）

// ---- 主站作业队列（执行器任务 ↔ netTask）----
struct MbJob {
  uint8_t  fc; uint16_t addr, qty; uint16_t v[16];
  volatile uint8_t state;      // 0 空闲 1 待处理 2 成功 3 失败
  volatile uint8_t ex;         // 异常码或 0xFF=超时
  uint32_t postedAt;
};
bool mbPostJob(MbJob *j, uint8_t fc, uint16_t addr, uint16_t qty, const uint16_t *v);
bool mbWaitJob(MbJob *j, uint32_t timeoutMs);   // true=state 2/3
void mbServeJobs();                             // netTask 调用

// ---- 外部依赖（net.cpp 实现）----
bool netMbOpen();                                       // 确保到 PLC 的 client socket 已连
int  netMbSendFrame(const uint8_t *adu, int len);       // 发到 PLC
int  netMbRecvFrame(uint8_t *buf, int cap, uint32_t timeoutMs);  // 收一帧（含 MBAP）
void netMbDrop();                                       // 断开重连

// 命令线圈/控制区动作回调（由 main 注册，避免 modbus→teach 的编译依赖）
extern void (*mbOnCommand)(uint16_t cmd, uint16_t arg);   // CTRL_CMD 写 1..16
extern void (*mbOnCoilCmd)(uint16_t bit);
extern void (*mbOnTargetUpdate)();                        // 直控目标变了
extern void (*mbOnImageChanged)(MbZone z, int start, int qty);

// 由 teach.cpp / esp32s3_arm.ino 提供（状态区刷新用，声明在这里避免循环 include）
uint16_t teachCurLine();          // 当前行（1 基，0=未运行）
uint16_t teachCurTotal();         // 装载程序总行数
bool     teachWaitingPlc();       // 正卡在 WAITB/WAITW
bool     teachCycleStop();        // 本循环结束后停
bool     wdogTripped();           // 通讯看门狗已超时（main 实现）
