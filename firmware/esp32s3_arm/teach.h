// ============================================================================
//  teach.h — 示教程序：装载 / 校验 / 逐步执行的状态机
//
//  执行模型（为什么不预编译成字节码）：程序 ≤4000 B / ≤300 行，文本常驻 RAM；
//  装载时只做**语法校验 + 跳转配对（LBL/IF/LOOP/WHILE）**，执行时按当前行重新
//  解析操作数。示教程序一步至少几毫秒，重解析的开销完全无所谓，换来的是
//  状态极小、没有字节码与文本不同步的问题、且 PRG GET 永远能回显原程序。
//
//  等待类指令（WAITB/WAITW/HSO/HSI/MBREAD…）都是**非阻塞状态机**：
//  执行器任务每 5 ms 推进一次，等 PLC 期间上位机照样能 JOG/读状态/急停。
// ============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"
#include "storage.h"
#include "modbus.h"

enum Top : uint8_t {                    // opcode
  OP_NONE = 0, OP_MOVEJ, OP_MOVL, OP_PULSEJ, OP_EXTFOLLOW,
  OP_SPEED, OP_ACCEL, OP_GRIP, OP_HOME, OP_SERVO, OP_WAITINPOS, OP_DLY,
  OP_WAITB, OP_WAITW, OP_HSO, OP_HSI, OP_OUTB, OP_OUTW, OP_SET, OP_CLR, OP_PULSEB,
  OP_MBREAD, OP_MBWRITE, OP_MBPULSE, OP_MBRAW, OP_MBSWAP, OP_MBBITS,
  OP_LBL, OP_JMP, OP_JMPIF, OP_IF, OP_ELSE, OP_ENDIF,
  OP_LOOP, OP_ENDLOOP, OP_WHILE, OP_ENDWHILE, OP_CALL, OP_RET, OP_END, OP_STOPP,
  OP_LET, OP_INCV, OP_DECV, OP_CLRVAR, OP_LOG, OP_EVT, OP_PAUSE, OP_BREAKPT,
  OP_COUNT
};

enum PrgSt : uint8_t {
  PS_IDLE = 0, PS_EXEC, PS_WAIT_MOTION, PS_WAIT_DWELL, PS_WAIT_PLC,
  PS_WAIT_MB, PS_WAIT_DLY, PS_HOLD, PS_STEP, PS_FINISHED, PS_ERROR,
  PS_WAIT_ARRIVAL, PS_WAIT_PULSEB
};

struct Stmt {                            // 装载期解析出的行信息
  uint16_t off, len;                     // 在程序文本中的位置（显示/回显用）
  uint16_t lineNo;                       // 用户写的行号（没写则为 0，显示用序号）
  Top      op;
  int16_t  jmp;                          // 跳转目标（stmt 下标）或 -1
  int16_t  jmp2;                         // IF 的 ELSE / LOOP 的出口
  uint8_t  errKind;                      // 校验错误类型
  char     errText[24];
};

struct PrgInfo {
  char     name[16];
  uint16_t lines;
  uint16_t bytes;
  uint8_t  cycleStop;
  int16_t  labels;                       // 标签数
};

void     teachInit();
// 校验 + 装载到执行器（不写 Flash）。errLine/err 给出第一个语法错误
bool     prgCompile(const char *text, uint16_t len, int *errLine, char *err, int errCap);
bool     prgLoadName(const char *name, char *err, int errCap);     // 从存储装入
bool     prgRun(const char *name /*可 nullptr=已装入*/, char *err, int errCap);
bool     prgPause();
bool     prgResume();
bool     prgStop();
bool     prgStep(uint8_t n, char *err, int errCap);
void     teachTick();                     // 执行器任务每 5 ms 调一次
PrgSt    teachState();
const char* teachStateName(PrgSt s);
int      teachPc();                       // 当前 stmt 下标
String   teachCurText();                  // 当前行源码
String   teachCurInstr();                 // 当前行的指令名（PRG STATE 用）
bool     prgLoaded();
bool     teachIsRunning();          // PS_* 在跑（含等待）→ 直控应让路
void     prgInfoGet(PrgInfo &pi);
void     teachStateLine(char *buf, int cap);      // "RUN st=RUN line=12/34 instr=..." 一整个 ACP 数据行

// ---- modbus.h / ACP 需要的钩子 ----
uint16_t teachCurLine();
uint16_t teachCurTotal();
bool     teachWaitingPlc();
bool     teachCycleStop();
void     teachSetCycleStop(bool on);
const char* teachOpName(Top op);
// 事件出口：net/acp 注册后，示教程序的 LOG/EVT/报警才会推到上位机（未注册时走 Serial）
extern void (*teachEventSink)(uint8_t code, const char *text);
void     teachEmitEvent(uint8_t code, const char *text);
// 统一给 STA run= 用：IDLE/RUN/HOLD/STEP/ESTOP/ALARM
const char* teachRunField();

// ---- 表达式求值（也供 ACP 的 SIG/调试复用）----
// 支持：常数(十进制/0x1F)、R0-15 W0-15 U0-15 EXT0-15 IN0-31 OUT0-31、别名、
//       + - * / % ( ) 以及比较 <,>,=,==,!=,>=,<= 与 && ||
bool     exprEval(const char *s, int len, int32_t *out, char *err, int errCap);
bool     sigRef(const char *tok, int len, MbZone &z, int &idx, bool &isBit);  // "IN5"/"W3"/"START"→引用
