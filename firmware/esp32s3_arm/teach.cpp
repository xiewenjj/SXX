// ============================================================================
//  teach.cpp — 示教程序：装载 / 校验 / 执行
//  指令表与语法必须与 docs/04_示教指令手册.md 一致
//
//  ★ 执行模型（重要）：每条指令分 **begin → poll → advance** 三步。
//    begin 把该行需要的东西一次性解析成 Ctx（信号引用、比较符、右侧表达式文本、
//    超时、错误标签、自动复位的位…），poll 每 5 ms 用 Ctx 重新求值。
//    这样等待期间**不会重复执行副作用**（HSO 不会反复置位、MBREAD 不会反复发帧、
//    GRIP 不会反复起运动），也不需要在等待时重新解析文本。
// ============================================================================
#include "teach.h"
#include "arm.h"
#include "pca9685.h"
#include <string.h>
#include <ctype.h>
#include <stdarg.h>
#include <strings.h>   // strcasecmp/strncasecmp 在这里声明（别指望传递包含）

// ------------------------------------------------------------ 程序存储 -------
static char     g_text[PRG_MAX_BYTES + 2];
static uint16_t g_len = 0;
static Stmt     g_st[T_MAX + 2];
static uint16_t g_n = 0;
static struct { char name[14]; int16_t idx; } g_lbl[64];
static int      g_nl = 0;
static PrgInfo  g_pi;

// ------------------------------------------------------------ 执行状态 -------
static PrgSt    g_ps = PS_IDLE;
static int      g_pc = 0;
static uint32_t g_t0 = 0;
static uint8_t  g_cycleStop = 0;
static char     g_err[48] = {0};
static int      g_stepLeft = 0;
static bool     g_singleStep = false;
static MbJob    g_job;
static uint32_t g_whileIter = 0;
static uint8_t  g_runTag = 0;                 // 记录本次运行的启动来源（PLC/上位机/面板）
static PrgSt    g_psBeforeHold = PS_EXEC;    // 暂停前的等待状态，恢复时回它（不重跑副作用）

// 等待上下文
struct Ctx {
  uint8_t  kind;              // WK_*
  // 条件
  bool     lhsIsRef; char lhsTxt[24];
  MbZone   z; int idx; bool bit;
  char     opTxt[4]; char rhsTxt[40];
  // HSO/HSI 自动复位
  bool     autoClr; MbZone oz; int oidx;
  // MB
  uint8_t  fc; uint16_t addr, qty; MbZone dz; int di;
  // 其它
  uint32_t tmo; int16_t errLbl;               // errLbl = 标签表下标，-1 无
  uint16_t pulseIdx;                          // PULSEB/MBPULSE 要复位的位/地址
  uint8_t  stage;                             // MBPULSE: 0=已置1待延时 1=已延时待置0
  uint8_t  mbFcOfPulse;                       // MBPULSE 用的功能码（写回时用）
};
enum { WK_NONE = 0, WK_COND, WK_MOTION, WK_DLY, WK_MB, WK_PULSEB, WK_ARRIVAL };

static Ctx   g_c;
struct LoopFr { int bodyStart; int16_t cnt; };
static LoopFr g_loop[8]; static int g_loopN = 0;
static int    g_callSt[8]; static int g_callN = 0;

// 事件出口（net/acp 注册）
void (*teachEventSink)(uint8_t code, const char *text) = nullptr;
void teachEmitEvent(uint8_t code, const char *text) {
  if (teachEventSink) teachEventSink(code, text ? text : "");
  else { Serial.print(F("EVT ")); Serial.print(code); Serial.print(' '); Serial.println(text); }
}

// 现场常见信号命名（等价于固定下标的 IN/OUT 位）
struct Alias { const char *name; MbZone z; int idx; };
static const Alias ALIASES[] = {
  { "START",    ZN_IN,  0 }, { "PART",     ZN_IN,  1 }, { "SAFE",     ZN_IN,  2 },
  { "DOOR",     ZN_IN,  3 }, { "GRIP_OK",  ZN_IN,  4 }, { "PRESS_OK", ZN_IN,  5 },
  { "ENABLE",   ZN_IN,  6 }, { "ALM_RST",  ZN_IN,  7 },
  { "READY",    ZN_OUT, 0 }, { "RUNNING",  ZN_OUT, 1 }, { "CYC_DONE", ZN_OUT, 2 },
  { "GRIP_CMD", ZN_OUT, 3 }, { "ALARM",    ZN_OUT, 4 }, { "BUSY",     ZN_OUT, 5 },
};

// ============================================================ 文本工具 ========
static int tokLine(const char *s, int n, char *tk /*[cnt][24]*/, int max) {
  int cnt = 0, i = 0;
  while (i < n && cnt < max) {
    while (i < n && isspace((unsigned char)s[i])) i++;
    if (i >= n) break;
    int st = i;
    if (s[i] == '"') { i++; while (i < n && s[i] != '"') i++; if (i < n) i++; }
    else while (i < n && !isspace((unsigned char)s[i])) i++;
    int L = i - st; if (L > 23) L = 23;
    memcpy(tk + cnt * 24, s + st, L); tk[cnt * 24 + L] = 0;
    cnt++;
  }
  return cnt;
}
static bool isNumTok(const char *t) {
  if (!*t) return false;
  if (*t == '-' || *t == '+') t++;
  if (!*t) return false;
  if (t[0] == '0' && (t[1] == 'x' || t[1] == 'X')) {
    t += 2; if (!*t) return false;
    for (; *t; t++) if (!isxdigit((unsigned char)*t)) return false;
    return true;
  }
  for (; *t; t++) if (!isdigit((unsigned char)*t)) return false;
  return true;
}
static int32_t toI32(const char *t) {
  if (t[0] == '0' && (t[1] == 'x' || t[1] == 'X')) return (int32_t)strtol(t, nullptr, 16);
  return (int32_t)atol(t);
}
static bool kvNum(const char *t, const char *prefix, int32_t *v) {
  size_t pl = strlen(prefix);
  if (strncasecmp(t, prefix, pl)) return false;
  const char *p = t + pl;
  if (*p == '=') p++;
  if (!*p || !isNumTok(p)) return false;
  *v = toI32(p);
  return true;
}
static bool areaAddr(const char *areaTok, const char *addrTok, uint8_t &fc, uint16_t &addr, bool write) {
  char a[8]; strncpy(a, areaTok, 7); a[7] = 0;
  for (char *q = a; *q; q++) *q = (char)toupper((unsigned char)*q);
  if (!addrTok || !*addrTok) return false;
  int32_t v;
  if (addrTok[0] == 'Z' || addrTok[0] == 'z') v = atol(addrTok + 1);
  else {
    v = atol(addrTok);
    if (v >= 40001) v -= 40001;
    else if (v >= 30001) v -= 30001;
    else if (v >= 10001) v -= 10001;
    else if (v >= 1)    v -= 1;
  }
  if (v < 0 || v > 65535) return false;
  if      (!strcasecmp(a, "COIL") || !strcasecmp(a, "0X"))  fc = write ? FC_WR_COIL : FC_RD_COIL;
  else if (!strcasecmp(a, "DISC") || !strcasecmp(a, "1X"))  { if (write) return false; fc = FC_RD_DISC; }
  else if (!strcasecmp(a, "HR")   || !strcasecmp(a, "4X"))  fc = write ? FC_WR_HOLD : FC_RD_HOLD;
  else if (!strcasecmp(a, "IR")   || !strcasecmp(a, "INPUT") || !strcasecmp(a, "3X"))
                                                             { if (write) return false; fc = FC_RD_INPUT; }
  else return false;
  addr = (uint16_t)v;
  return true;
}
// 哪个功能码是"读"
static bool fcIsRead(uint8_t fc) { return fc == FC_RD_COIL || fc == FC_RD_DISC || fc == FC_RD_HOLD || fc == FC_RD_INPUT; }
static bool splitCond(const char *t, char *lhs, int lc, char *op, char *rhs, int rc) {
  int n = (int)strlen(t);
  for (int i = 0; i < n; i++) {
    const char *cand = nullptr; int cl = 0;
    if      (t[i] == '!' && i + 1 < n && t[i+1] == '=') { cand = "!="; cl = 2; }
    else if (t[i] == '>' && i + 1 < n && t[i+1] == '=') { cand = ">="; cl = 2; }
    else if (t[i] == '<' && i + 1 < n && t[i+1] == '=') { cand = "<="; cl = 2; }
    else if (t[i] == '=' && i + 1 < n && t[i+1] == '=') { cand = "=="; cl = 2; }
    else if (t[i] == '>' || t[i] == '<')                { char tmp[2] = { t[i], 0 }; op[0] = 0; strncat(op, tmp, 3); cand = nullptr; cl = 1; }
    else if (t[i] == '=')                               { cand = "="; cl = 1; }
    else continue;
    if (cand == nullptr && cl == 1) {                 // 单字符 > < 已写进 op
      int l = i; if (l >= lc) l = lc - 1;
      memcpy(lhs, t, l); lhs[l] = 0;
      int r = n - i - cl; if (r >= rc) r = rc - 1;
      memcpy(rhs, t + i + cl, r); rhs[r] = 0;
      return true;
    }
    if (!cand) continue;
    int l = i; if (l >= lc) l = lc - 1;
    memcpy(lhs, t, l); lhs[l] = 0;
    op[0] = 0; strncat(op, cand, cl); op[3] = 0;
    int r = n - i - cl; if (r >= rc) r = rc - 1;
    memcpy(rhs, t + i + cl, r); rhs[r] = 0;
    return true;
  }
  return false;
}

// ============================================================ 表达式 =========
struct P { const char *s; int i, n; char lastOp[4]; bool ok; char err[40]; };
static int32_t pExpr(P &p);
static void psp(P &p) { while (p.i < p.n && isspace((unsigned char)p.s[p.i])) p.i++; }

bool sigRef(const char *tok, int len, MbZone &z, int &idx, bool &isBit) {
  if (len <= 0 || len > 23) return false;
  char t[24]; memcpy(t, tok, len); t[len] = 0;
  if (!t[0]) return false;
  for (auto &a : ALIASES) if (!strcasecmp(t, a.name)) { z = a.z; idx = a.idx; isBit = true; return true; }
  auto digits = [](const char *q, int &v) -> bool {
    if (!*q) return false;
    int x = 0;
    for (; *q; q++) { if (!isdigit((unsigned char)*q)) return false; x = x * 10 + (*q - '0'); }
    v = x; return true;
  };
  int v;
  if (!strncasecmp(t, "IN", 2)  && digits(t + 2, v) && v < MB_IMG_BITS)  { z = ZN_IN;  idx = v; isBit = true;  return true; }
  if (!strncasecmp(t, "OUT", 3) && digits(t + 3, v) && v < MB_IMG_BITS)  { z = ZN_OUT; idx = v; isBit = true;  return true; }
  if (!strncasecmp(t, "EXT", 3) && digits(t + 3, v) && v < MB_IMG_WORDS) { z = ZN_EXT; idx = v; isBit = false; return true; }
  if ((t[0] == 'W' || t[0] == 'w') && digits(t + 1, v) && v < MB_IMG_WORDS) { z = ZN_W; idx = v; isBit = false; return true; }
  if ((t[0] == 'R' || t[0] == 'r') && digits(t + 1, v) && v < MB_IMG_WORDS) { z = ZN_R; idx = v; isBit = false; return true; }
  if ((t[0] == 'U' || t[0] == 'u') && digits(t + 1, v) && v < MB_IMG_WORDS) { z = ZN_U; idx = v; isBit = false; return true; }
  return false;
}
static bool readVar(const char *tok, int len, int32_t *v) {
  MbZone z; int idx; bool bit;
  if (!sigRef(tok, len, z, idx, bit)) return false;
  *v = bit ? (mbGetBit(z, idx) ? 1 : 0) : (int32_t)mbGetWord(z, idx);
  return true;
}
static bool writeVar(const char *tok, int len, int32_t v, char *err, int ecap) {
  MbZone z; int idx; bool bit;
  if (!sigRef(tok, len, z, idx, bit)) { snprintf(err, ecap, "不能对 %s 赋值", tok); return false; }
  if (z == ZN_IN || z == ZN_EXT)     { snprintf(err, ecap, "%s 是只读区", tok); return false; }
  if (bit) mbSetBit(z, idx, v != 0); else mbSetWord(z, idx, (int16_t)v);
  return true;
}
static int32_t pPri(P &p) {
  psp(p);
  if (p.i >= p.n) { p.ok = false; strcpy(p.err, "表达式不完整"); return 0; }
  if (p.s[p.i] == '(') {
    p.i++; int32_t v = pExpr(p); psp(p);
    if (!p.ok) return 0;
    if (p.i >= p.n || p.s[p.i] != ')') { p.ok = false; strcpy(p.err, "括号不匹配"); return 0; }
    p.i++; return v;
  }
  if (p.s[p.i] == '-') { p.i++; return -pPri(p); }
  if (p.s[p.i] == '+') { p.i++; return  pPri(p); }
  int st = p.i;
  if (p.s[p.i] == '0' && p.i + 1 < p.n && (p.s[p.i+1] == 'x' || p.s[p.i+1] == 'X')) {
    p.i += 2;
    while (p.i < p.n && isxdigit((unsigned char)p.s[p.i])) p.i++;
    char tmp[12]; int L = p.i - st; if (L >= (int)sizeof(tmp)) L = sizeof(tmp) - 1;
    memcpy(tmp, p.s + st, L); tmp[L] = 0;
    return (int32_t)strtol(tmp, nullptr, 16);
  }
  if (isdigit((unsigned char)p.s[p.i])) {
    while (p.i < p.n && isdigit((unsigned char)p.s[p.i])) p.i++;
    char tmp[12]; int L = p.i - st; if (L >= (int)sizeof(tmp)) L = sizeof(tmp) - 1;
    memcpy(tmp, p.s + st, L); tmp[L] = 0;
    return atol(tmp);
  }
  while (p.i < p.n && (isalnum((unsigned char)p.s[p.i]) || p.s[p.i] == '_')) p.i++;
  int L = p.i - st;
  if (L <= 0 || L >= 24) { p.ok = false; strcpy(p.err, "变量名非法"); return 0; }
  int32_t v;
  if (readVar(p.s + st, L, &v)) return v;
  p.ok = false; snprintf(p.err, sizeof(p.err), "未知变量 %.*s", L, p.s + st);
  return 0;
}
static int32_t pMul(P &p) {
  int32_t v = pPri(p);
  for (;;) {
    if (!p.ok) return 0;
    psp(p); if (p.i >= p.n) break;
    char c = p.s[p.i];
    if (c != '*' && c != '/' && c != '%') break;
    p.i++; int32_t b = pPri(p);
    if (!p.ok) return 0;
    if (c == '*') v *= b;
    else if (c == '/') { if (!b) { p.ok = false; strcpy(p.err, "除零"); return 0; } v /= b; }
    else { if (!b) { p.ok = false; p.err[0] = 0; strcpy(p.err, "取模零"); return 0; } v %= b; }
  }
  return v;
}
static int32_t pAdd(P &p) {
  int32_t v = pMul(p);
  for (;;) {
    if (!p.ok) return 0;
    psp(p); if (p.i >= p.n) break;
    char c = p.s[p.i];
    if (c != '+' && c != '-') break;
    p.i++; int32_t b = pMul(p);
    if (!p.ok) return 0;
    v += (c == '+') ? b : -b;
  }
  return v;
}
static bool pOp(P &p, const char *op) {
  int l = (int)strlen(op);
  if (p.i + l > p.n) return false;
  if (strncmp(p.s + p.i, op, l)) return false;
  if (l == 1 && p.i + 1 < p.n) {                                  // 双字符优先
    char a = p.s[p.i], c = p.s[p.i+1];
    if ((a == '=' && c == '=') || (a == '!' && c == '=') || (a == '<' && c == '=') || (a == '>' && c == '=')) {
      if (!(l == 2 && ((a == '<' && c == p.lastOp[0]) || true) && false)) return false;
    }
  }
  strncpy(p.lastOp, op, 3); p.lastOp[3] = 0;
  p.i += l;
  return true;
}
static int32_t pCmpLevel(P &p) {
  int32_t v = pAdd(p);
  if (!p.ok) return 0;
  for (;;) {
    psp(p); int save = p.i;
    if (!(pOp(p, "!=") || pOp(p, ">=") || pOp(p, "<=") || pOp(p, "==") ||
          pOp(p, "=")  || pOp(p, ">")  || pOp(p, "<"))) { p.i = save; break; }
    int32_t b = pAdd(p);
    if (!p.ok) return 0;
    const char *o = p.lastOp;
    if      (!strcmp(o, ">"))  v = (v >  b) ? 1 : 0;
    else if (!strcmp(o, "<"))  v = (v <  b) ? 1 : 0;
    else if (!strcmp(o, ">=")) v = (v >= b) ? 1 : 0;
    else if (!strcmp(o, "<=")) v = (v <= b) ? 1 : 0;
    else if (!strcmp(o, "!=")) v = (v != b) ? 1 : 0;
    else                       v = (v == b) ? 1 : 0;
  }
  return v;
}
static int32_t pExpr(P &p) {
  int32_t v = pCmpLevel(p);
  if (!p.ok) return 0;
  for (;;) {
    psp(p); int save = p.i;
    if (p.i + 1 < p.n && p.s[p.i] == '&' && p.s[p.i+1] == '&') {
      p.i += 2; int32_t b = pCmpLevel(p); if (!p.ok) return 0; v = (v && b) ? 1 : 0; continue;
    }
    if (p.i + 1 < p.n && p.s[p.i] == '|' && p.s[p.i+1] == '|') {
      p.i += 2; int32_t b = pCmpLevel(p); if (!p.ok) return 0; v = (v || b) ? 1 : 0; continue;
    }
    p.i = save; break;
  }
  return v;
}
bool exprEval(const char *s, int len, int32_t *out, char *err, int errCap) {
  if (!s || len <= 0) { if (err) snprintf(err, errCap, "空表达式"); return false; }
  P p; p.s = s; p.i = 0; p.n = len; p.ok = true; p.err[0] = 0; p.lastOp[0] = 0;
  int32_t v = pExpr(p);
  if (!p.ok) { if (err) snprintf(err, errCap, "%s", p.err); return false; }
  psp(p);
  if (p.i < p.n) { if (err) snprintf(err, errCap, "表达式尾部有多余字符"); return false; }
  *out = v;
  return true;
}
// 用 Ctx 求条件值（等待期间每 5ms 调一次）
static bool ctxCondTrue(Ctx &c, char *err, int ecap) {
  int32_t lv;
  if (c.lhsIsRef) {
    MbZone z = c.z; int idx = c.idx;
    lv = c.bit ? (mbGetBit(z, idx) ? 1 : 0) : (int32_t)mbGetWord(z, idx);
  } else {
    if (!exprEval(c.lhsTxt, strlen(c.lhsTxt), &lv, err, ecap)) return false;
  }
  int32_t rv;
  if (!exprEval(c.rhsTxt, strlen(c.rhsTxt), &rv, err, ecap)) return false;
  const char *o = c.opTxt;
  if (!o[0]) return lv != 0;                                    // 只给信号名 → 非 0 即真
  if (!strcmp(o, ">"))  return lv >  rv;
  if (!strcmp(o, "<"))  return lv <  rv;
  if (!strcmp(o, ">=")) return lv >= rv;
  if (!strcmp(o, "<=")) return lv <= rv;
  if (!strcmp(o, "!=")) return lv != rv;
  return lv == rv;
}

// ============================================================ opcode 表 =======
struct OpDef { const char *name; Top op; };
static const OpDef OPS[] = {
  { "MOVEJ", OP_MOVEJ }, { "MOVJ", OP_MOVEJ },
  { "MOVL", OP_MOVL }, { "MOVC", OP_MOVL }, { "MOVEL", OP_MOVL },
  { "PULSEJ", OP_PULSEJ }, { "EXTFOLLOW", OP_EXTFOLLOW },
  { "SPEED", OP_SPEED }, { "ACCEL", OP_ACCEL },
  { "GRIP", OP_GRIP }, { "HOME", OP_HOME }, { "SERVO", OP_SERVO },
  { "WAITIN", OP_WAITINPOS }, { "WAITAXIS", OP_WAITINPOS }, { "DLY", OP_DLY }, { "DWELL", OP_DLY },
  { "WAITB", OP_WAITB }, { "WAITW", OP_WAITW }, { "WAITBANY", OP_WAITB },
  { "HSO", OP_HSO }, { "HSI", OP_HSI },
  { "OUT", OP_OUTB }, { "SET", OP_SET }, { "CLR", OP_CLR }, { "PULSEB", OP_PULSEB },
  { "MBREAD", OP_MBREAD }, { "MBRD", OP_MBREAD },
  { "MBWRITE", OP_MBWRITE }, { "MBWR", OP_MBWRITE },
  { "MBPULSE", OP_MBPULSE }, { "MBRAW", OP_MBRAW }, { "MBWAIT", OP_WAITW }, { "MBSWAP", OP_MBSWAP },
  { "LBL", OP_LBL }, { "JMP", OP_JMP }, { "GOTO", OP_JMP }, { "JMPIF", OP_JMPIF },
  { "IF", OP_IF }, { "ELSE", OP_ELSE }, { "ENDIF", OP_ENDIF },
  { "LOOP", OP_LOOP }, { "ENDLOOP", OP_ENDLOOP }, { "REPT", OP_LOOP },
  { "WHILE", OP_WHILE }, { "ENDWHILE", OP_ENDWHILE },
  { "CALL", OP_CALL }, { "RET", OP_RET }, { "END", OP_END }, { "STOPP", OP_STOPP },
  { "LET", OP_LET }, { "INC", OP_INCV }, { "DEC", OP_DECV }, { "CLRVAR", OP_CLRVAR },
  { "LOG", OP_LOG }, { "EVT", OP_EVT }, { "PAUSE", OP_PAUSE }, { "NOTE", OP_LOG },
};
static Top opOf(const char *t) { for (auto &o : OPS) if (!strcasecmp(t, o.name)) return o.op; return OP_NONE; }
const char* teachOpName(Top op) {
  switch (op) {
    case OP_MOVEJ: return "MOVEJ"; case OP_MOVL: return "MOVL"; case OP_PULSEJ: return "PULSEJ";
    case OP_EXTFOLLOW: return "EXTFOLLOW"; case OP_WAITB: return "WAITB"; case OP_WAITW: return "WAITW";
    case OP_HSO: return "HSO"; case OP_HSI: return "HSI"; case OP_MBREAD: return "MBREAD";
    case OP_MBWRITE: return "MBWRITE"; case OP_MBPULSE: return "MBPULSE"; case OP_OUTB: return "OUT";
    case OP_END: return "END"; case OP_NONE: return "?";
    default: for (auto &o : OPS) if (o.op == op) return o.name; return "?";
  }
}
static bool opNeedsArg(Top op) {
  switch (op) {
    case OP_MOVEJ: case OP_MOVL: case OP_WAITB: case OP_WAITW: case OP_OUTB: case OP_SET:
    case OP_CLR: case OP_PULSEB: case OP_LBL: case OP_JMP: case OP_JMPIF: case OP_IF:
    case OP_LOOP: case OP_WHILE: case OP_LET: case OP_INCV: case OP_DECV: case OP_MBREAD:
    case OP_MBWRITE: case OP_MBPULSE: case OP_HSO: case OP_HSI: case OP_CALL: case OP_PULSEJ:
    case OP_GRIP: case OP_EXTFOLLOW: case OP_MBRAW: case OP_MBSWAP: case OP_SPEED: case OP_ACCEL:
    case OP_DLY: case OP_SERVO: return true;
    default: return false;
  }
}

// ============================================================ 装载/校验 =======
static int findLabel(const char *name) {
  for (int i = 0; i < g_nl; i++) if (!strcasecmp(g_lbl[i].name, name)) return g_lbl[i].idx;
  return -1;
}
static int findLabelIdx(const char *name) {                 // 标签表下标（-1 无）
  for (int i = 0; i < g_nl; i++) if (!strcasecmp(g_lbl[i].name, name)) return i;
  return -1;
}
static bool addLabel(const char *name, int idx) {
  if (g_nl >= 64 || !name || !*name) return false;
  strncpy(g_lbl[g_nl].name, name, 13); g_lbl[g_nl].name[13] = 0;
  g_lbl[g_nl].idx = idx; g_nl++;
  return true;
}

bool prgValidate(const char *text, uint16_t len, int *errLine, char *errText, int errCap) {
  return prgCompile(text, len, errLine, errText, errCap);
}

bool prgCompile(const char *text, uint16_t len, int *errLine, char *err, int errCap) {
  if (errLine) *errLine = 0;
  if (err) err[0] = 0;
  if (!text || !len) { if (err) snprintf(err, errCap, "程序为空"); return false; }
  if (len > PRG_MAX_BYTES) { if (err) snprintf(err, errCap, "程序太长 %u>%u", (unsigned)len, (unsigned)PRG_MAX_BYTES); return false; }
  memcpy(g_text, text, len); g_text[len] = '\n'; g_text[len + 1] = 0; g_len = len;

  g_n = 0; g_nl = 0;
  char tk[16 * 24];
  uint16_t i = 0;
  while (i < g_len && g_n < T_MAX) {
    uint16_t st = i;
    while (i < g_len && g_text[i] != '\n') i++;
    uint16_t e = i; if (i < g_len) i++;
    uint16_t cut = e;
    for (uint16_t k = st; k < e; k++) {
      if (g_text[k] == '"') { k++; while (k < e && g_text[k] != '"') k++; continue; }
      if (g_text[k] == ';' || g_text[k] == '#' || (k == st && g_text[k] == '!')) { cut = k; break; }
    }
    while (cut > st && isspace((unsigned char)g_text[cut - 1])) cut--;
    uint16_t l = cut - st;
    if (!l) continue;
    int nt = tokLine(g_text + st, l, tk, 16);
    if (!nt) continue;

    int b = 0; uint16_t lineNo = (uint16_t)(g_n + 1);
    if (isNumTok(tk)) {                                   // 行号 + 指令
      lineNo = (uint16_t)toI32(tk); b = 1;
      if (nt < 2) { if (err) snprintf(err, errCap, "第 %u 行只有行号", (unsigned)lineNo); if (errLine) *errLine = g_n + 1; return false; }
    }
    char *first = tk + b * 24;
    char *colon = strchr(first, ':');
    if (colon && colon != first && !colon[1]) {           // "name:" 标签
      *colon = 0;
      g_st[g_n].off = st; g_st[g_n].len = l; g_st[g_n].lineNo = lineNo;
      g_st[g_n].op = OP_LBL; g_st[g_n].jmp = -1; g_st[g_n].jmp2 = -1;
      g_st[g_n].errKind = 0; g_st[g_n].errText[0] = 0;
      if (!addLabel(first, g_n)) { if (err) snprintf(err, errCap, "标签太多(>64)"); if (errLine) *errLine = g_n + 1; return false; }
      g_n++; continue;
    }
    Top op = opOf(first);
    if (op == OP_NONE) {
      if (err) snprintf(err, errCap, "未知指令 %s", first);
      if (errLine) *errLine = g_n + 1; return false;
    }
    if (opNeedsArg(op) && nt - b < 2 && op != OP_MBREAD) {
      if (err) snprintf(err, errCap, "%s 缺参数", first);
      if (errLine) *errLine = g_n + 1; return false;
    }
    if (op == OP_MBRAW && !S.allowMbRaw) {
      if (err) snprintf(err, errCap, "MBRAW 已被 allowMbRaw 关闭");
      if (errLine) *errLine = g_n + 1; return false;
    }
    g_st[g_n].off = st; g_st[g_n].len = l; g_st[g_n].lineNo = lineNo;
    g_st[g_n].op = op; g_st[g_n].jmp = -1; g_st[g_n].jmp2 = -1;
    g_st[g_n].errKind = 0; g_st[g_n].errText[0] = 0;
    if (op == OP_LBL) {
      if (!addLabel(tk + (b + 1) * 24, g_n)) { if (err) snprintf(err, errCap, "标签太多(>64)"); if (errLine) *errLine = g_n + 1; return false; }
    }
    g_n++;
  }
  if (!g_n) { if (err) snprintf(err, errCap, "程序为空"); return false; }

  // --- 第二遍：结构配对 / 跳转 ---
  struct Fr { Top op; int idx; int elseIdx; };
  Fr sf[16]; int sp = 0;
  for (int k = 0; k < (int)g_n; k++) {
    Top op = (Top)g_st[k].op;
    if (op == OP_IF || op == OP_LOOP || op == OP_WHILE) {
      if (sp >= 16) { if (err) snprintf(err, errCap, "第 %u 行嵌套超过 16 层", g_st[k].lineNo); if (errLine) *errLine = k + 1; return false; }
      sf[sp++] = { op, k, -1 };
      continue;
    }
    if (op == OP_ELSE || op == OP_ENDIF || op == OP_ENDLOOP || op == OP_ENDWHILE) {
      Top want = (op == OP_ELSE || op == OP_ENDIF) ? OP_IF : (op == OP_ENDLOOP) ? OP_LOOP : OP_WHILE;
      if (!sp || sf[sp-1].op != want) {
        if (err) snprintf(err, errCap, "第 %u 行 %s 没有配对", g_st[k].lineNo, teachOpName(op));
        if (errLine) *errLine = k + 1; return false;
      }
      int m = sf[sp-1].idx;
      if (op == OP_ELSE) { g_st[m].jmp = k; sf[sp-1].elseIdx = k; }
      else if (op == OP_ENDIF) {
        if (g_st[m].jmp < 0) g_st[m].jmp = k;              // 没有 ELSE → IF 假时跳 ENDIF
        g_st[k].jmp = k;                                   // 无用，占位
        if (sf[sp-1].elseIdx >= 0) g_st[sf[sp-1].elseIdx].jmp2 = k;  // ELSE 体末尾跳 ENDIF
        sp--;
      } else if (op == OP_ENDLOOP) { g_st[k].jmp = m; g_st[m].jmp2 = m + 1; sp--; }
      else { g_st[k].jmp = m; g_st[m].jmp = k; sp--; }      // ENDWHILE→WHILE；WHILE 假→jmp(=ENDWHILE)+1
      continue;
    }
    if (op == OP_JMP || op == OP_JMPIF || op == OP_CALL || op == OP_WAITB || op == OP_WAITW ||
        op == OP_IF || op == OP_WHILE || op == OP_MBPULSE || op == OP_HSO || op == OP_HSI) {
      int nt = tokLine(g_text + g_st[k].off, g_st[k].len, tk, 16);
      int b = (nt && isNumTok(tk)) ? 1 : 0;                 // 跳过行号
      if (op == OP_JMP || op == OP_JMPIF || op == OP_CALL) {
        if (nt < b + 2) { if (err) snprintf(err, errCap, "第 %u 行跳转缺目标", g_st[k].lineNo); if (errLine) *errLine = k + 1; return false; }
        char *arg = tk + (b + (op == OP_JMP ? 1 : (op == OP_CALL ? 1 : 1))) * 24;
        if (op == OP_JMPIF) {                              // JMPIF <cond> <lbl>
          if (nt < b + 3) { if (err) snprintf(err, errCap, "JMPIF 要写成 JMPIF R0>5 LBL_A"); if (errLine) *errLine = k + 1; return false; }
          arg = tk + (b + 2) * 24;
          char tmp[64]; snprintf(tmp, sizeof(tmp), "%s", tk + (b + 1) * 24);
          int32_t r; char e2[40];
          if (!exprEval(tmp, strlen(tmp), &r, e2, sizeof(e2))) { /* 变量后面才定义也允许，装载期不拦 */ }
        }
        if (isNumTok(arg)) g_st[k].jmp = (int16_t)(toI32(arg) - 1);
        else {
          int li = findLabel(arg);
          if (li < 0) { if (err) snprintf(err, errCap, "第 %u 行找不到标签 %s", g_st[k].lineNo, arg); if (errLine) *errLine = k + 1; return false; }
          g_st[k].jmp = (int16_t)li;
        }
        continue;
      }
      if (op == OP_WAITB || op == OP_WAITW) {
        if (nt < b + 2) { if (err) snprintf(err, errCap, "第 %u 行等待条件不完整", g_st[k].lineNo); if (errLine) *errLine = k + 1; return false; }
        char lhs[32], o2[4], rhs[40];
        if (!splitCond(tk + (b + 1) * 24, lhs, sizeof(lhs), o2, rhs, sizeof(rhs))) {
          if (err) snprintf(err, errCap, "第 %u 行条件要写成 IN5=1 / W3>=100", g_st[k].lineNo);
          if (errLine) *errLine = k + 1; return false;
        }
      }
      if (op == OP_MBREAD && nt < b + 3) { if (err) snprintf(err, errCap, "MBREAD 要写 MBREAD HR 40011 2 TO R0"); if (errLine) *errLine = k + 1; return false; }
    }
  }
  if (sp) {
    if (err) snprintf(err, errCap, "第 %u 行 %s 没有 ENDIF/ENDLOOP/ENDWHILE",
                      g_st[sf[sp-1].idx].lineNo, teachOpName((Top)sf[sp-1].op));
    if (errLine) *errLine = sf[sp-1].idx + 1;
    return false;
  }
  g_pi.lines = g_n; g_pi.bytes = g_len; g_pi.labels = (int16_t)g_nl; g_pi.cycleStop = g_cycleStop;
  g_pi.name[0] = 0;
  return true;
}

// ============================================================ 执行 ===========
static void resetRt() { g_loopN = 0; g_callN = 0; g_whileIter = 0; g_err[0] = 0; memset(&g_c, 0, sizeof(g_c)); g_job.state = 0; }
void teachInit() { g_ps = PS_IDLE; g_pc = 0; resetRt(); }

static void gotoStmt(int idx) {
  if (idx < 0) idx = 0;
  if (idx >= (int)g_n) { g_ps = PS_FINISHED; return; }
  g_pc = idx; g_ps = PS_EXEC; g_t0 = millis(); memset(&g_c, 0, sizeof(g_c)); g_c.kind = WK_NONE;
}
static void advance() {
  if (g_cycleStop) { g_ps = PS_FINISHED; g_cycleStop = 0; return; }
  gotoStmt(g_pc + 1);
}

static bool armArrived() {
  if (!arm.inPos()) return false;
  if (S.arrivalBit < MB_IMG_BITS && !mbGetBit(ZN_IN, S.arrivalBit)) return false;
  return true;
}

// ---- 参数取值 ----
struct Args { char tk[16 * 24]; int nt; int b; };
static void parseArgs(int stmtIdx, Args &A) {
  const char *s = g_text + g_st[stmtIdx].off;
  A.nt = tokLine(s, g_st[stmtIdx].len, A.tk, 16);
  A.b = (A.nt && isNumTok(A.tk)) ? 1 : 0;
}
static char* A(Args &a, int k) { return (k + a.b) < a.nt ? a.tk + (k + a.b) * 24 : (char*)""; }
// 扫描 V/T/A/E 参数
struct Opts { int32_t v, t, a, dwell; int16_t errLbl; char errName[14]; bool hasV, hasT; };
static void scanOpts(Args &a, Opts &o) {
  o.v = o.t = o.a = o.dwell = -1; o.errLbl = -1; o.errName[0] = 0; o.hasV = o.hasT = false;
  for (int i = 1; i < 16 - a.b; i++) {
    char *t = A(a, i);
    if (!t[0]) break;
    int32_t x;
    if (kvNum(t, "V", &x)) { o.v = x; o.hasV = true; continue; }
    if (kvNum(t, "T", &x)) { o.t = x; o.hasT = true; continue; }
    if (kvNum(t, "A", &x)) { o.a = x; continue; }
    if ((t[0] == 'E' || t[0] == 'e') && t[1] && !isNumTok(t)) {
      const char *p = strchr(t, '='); const char *nm = p ? p + 1 : t + 1;
      if (*nm && strcasecmp(nm, "LSE") && strcasecmp(nm, "NDIF") && strcasecmp(nm, "NDLOOP") &&
          strcasecmp(nm, "NDWHILE") && strcasecmp(nm, "ND")) {
        strncpy(o.errName, nm, 13); o.errName[13] = 0;
        o.errLbl = (int16_t)findLabelIdx(nm);
      }
    }
  }
}
// 把 "lhs op rhs" 写进 Ctx
static bool fillCond(Ctx &c, const char *cond, char *err, int ecap) {
  char lhs[32], o2[4], rhs[40];
  c.lhsIsRef = false; c.lhsTxt[0] = 0; c.opTxt[0] = 0; c.rhsTxt[0] = 0;
  if (splitCond(cond, lhs, sizeof(lhs), o2, rhs, sizeof(rhs))) {
    MbZone z; int idx; bool bit;
    if (sigRef(lhs, strlen(lhs), z, idx, bit)) { c.lhsIsRef = true; c.z = z; c.idx = idx; c.bit = bit; }
    else { c.lhsIsRef = false; strncpy(c.lhsTxt, lhs, 23); c.lhsTxt[23] = 0; }
    strncpy(c.opTxt, o2, 3); c.opTxt[3] = 0;
    strncpy(c.rhsTxt, rhs, 39); c.rhsTxt[39] = 0;
    // 立刻做一次语法检查，避免"写错变量名"要等到超时才暴露
    int32_t d;
    if (!c.lhsIsRef && !exprEval(c.lhsTxt, strlen(c.lhsTxt), &d, err, ecap)) return false;
    char e2[40] = {0};
    if (!exprEval(c.rhsTxt, strlen(c.rhsTxt), &d, e2, sizeof(e2))) { snprintf(err, ecap, "右侧表达式: %s", e2); return false; }
    return true;
  }
  // 没比较符：只给信号名（非 0 为真）
  MbZone z; int idx; bool bit;
  if (sigRef(cond, strlen(cond), z, idx, bit)) { c.lhsIsRef = true; c.z = z; c.idx = idx; c.bit = bit; c.opTxt[0] = 0; strcpy(c.rhsTxt, "0"); return true; }
  int32_t d;
  if (!exprEval(cond, strlen(cond), &d, err, ecap)) return false;
  c.lhsIsRef = false; strncpy(c.lhsTxt, cond, 23); c.lhsTxt[23] = 0; c.opTxt[0] = 0; strcpy(c.rhsTxt, "0");
  return true;
}

// ---- 目标点解析 ----
static bool parseMoveArg(char *arg, int16_t *out10, uint8_t *mask, char *err, int ecap) {
  if (!arg[0]) { snprintf(err, ecap, "MOVE 缺目标"); return false; }
  if (!strcasecmp(arg, "@CUR") || !strcasecmp(arg, "CUR")) { arm.getAng(out10); *mask = 0x1F; return true; }
  if (arg[0] == 'J' || arg[0] == 'j') {
    char *s = arg + 1;
    if (*s == 'd' || *s == 'D') s++;                 // Jd = 度
    bool usMode = (*s == 'u' || *s == 'U'); if (usMode) s++;
    int16_t vals[N_AXIS]; int n = 0;
    char *q = strtok(s, ",");
    while (q && n < N_AXIS) { vals[n++] = (int16_t)atoi(q); q = strtok(nullptr, ","); }
    if (n < 2) { snprintf(err, ecap, "J 形式要给 5 个数"); return false; }
    arm.getAng(out10);
    for (int i = 0; i < n && i < N_AXIS; i++) {
      out10[i] = usMode ? arm.angFromUs((uint8_t)i, vals[i]) : vals[i];   // Jd 数值单位=0.1°
      *mask |= (uint8_t)(1 << i);
    }
    return true;
  }
  int idx = ptFind(arg);
  if (idx < 0) { snprintf(err, ecap, "找不到点位 %s", arg); return false; }
  TeachPoint &p = PTS[idx];
  for (int i = 0; i < N_AXIS; i++) out10[i] = arm.angFromUs((uint8_t)i, p.us[i]);
  *mask = 0x1F;
  return true;
}

// ---- MB 作业 ----
static void mbApplyReadResult() {
  for (uint16_t i = 0; i < g_c.qty; i++) {
    int idx = g_c.di + i;
    if (idx >= MB_IMG_WORDS) break;
    mbSetWord(g_c.dz, idx, (int16_t)g_job.v[i]);
  }
}
static bool mbBegin(uint8_t fc, uint16_t addr, uint16_t qty, const uint16_t *wv) {
  g_c.fc = fc; g_c.addr = addr; g_c.qty = qty;
  if (mbMode() != MBM_ARM) {                          // 同步路径（HOST/SLAVE/OFF 只动映像/本地存储）
    char e[40];
    if (fcIsRead(fc)) {
      int16_t out[16];
      if (!mbReadOp(fc, addr, qty, out, e, sizeof(e))) { snprintf(g_err, sizeof(g_err), "%s", e); return false; }
      for (int i = 0; i < qty; i++) g_job.v[i] = (uint16_t)out[i];
      mbApplyReadResult();
      g_job.state = 2;
      return true;
    }
    int16_t v[16]; for (int i = 0; i < qty; i++) v[i] = (int16_t)wv[i];
    if (!mbWriteOp(fc, addr, v, qty, e, sizeof(e))) { snprintf(g_err, sizeof(g_err), "%s", e); return false; }
    g_job.state = 2;
    return true;
  }
  mbPostJob(&g_job, fc, addr, qty, wv);
  g_t0 = millis();
  g_c.kind = WK_MB; g_ps = PS_WAIT_MB;
  return true;
}

// ---------------------------------------------------- 指令 begin -------------
// 返回 true = 本行立即完成（可 advance）；false = 保持本行（等待中 / 出错）
static bool stmtBegin(char *err, int ecap) {
  Stmt *s = &g_st[g_pc];
  Args a; parseArgs(g_pc, a);
  Opts o; scanOpts(a, o);
  Top op = (Top)s->op;
  memset(&g_c, 0, sizeof(g_c));
  g_c.errLbl = o.errLbl;
  if (g_c.errLbl >= 0 && g_c.errLbl < g_nl) g_c.kind = WK_NONE;

  switch (op) {
    // ---------------------------------------------------- 运动 --------------
    case OP_MOVEJ: case OP_MOVL: {
      int16_t tgt[N_AXIS]; uint8_t mask = 0;
      arm.getAng(tgt);
      if (!parseMoveArg(A(a, 0), tgt, &mask, err, ecap)) return false;
      uint16_t v = o.hasV ? (uint16_t)o.v : 0;
      bool ok = (op == OP_MOVL) ? arm.moveLineAng(tgt, v ? v : 30, 0)
                                : arm.moveAng(tgt, mask, v ? v : 30, 0);
      if (!ok) { snprintf(err, ecap, "%s", arm.alarmText()); return false; }
      g_c.kind = WK_MOTION; return false;
    }
    case OP_PULSEJ: {
      char buf[64]; strncpy(buf, A(a, 0), 63); buf[63] = 0;
      int16_t us[N_AXIS], cur[N_AXIS]; arm.getUs(cur);
      int n = 0; char *q = strtok(buf, ",");
      while (q && n < N_AXIS) { us[n++] = (int16_t)atoi(q); q = strtok(nullptr, ","); }
      if (!n) { snprintf(err, ecap, "PULSEJ 要给脉宽"); return false; }
      for (int i = n; i < N_AXIS; i++) us[i] = cur[i];
      if (!arm.moveUs(us, (uint8_t)((1u << n) - 1u), o.hasV ? (uint16_t)o.v : 40, o.hasT ? (uint16_t)o.t : 0)) {
        snprintf(err, ecap, "%s", arm.alarmText()); return false;
      }
      g_c.kind = WK_MOTION; return false;
    }
    case OP_EXTFOLLOW: {
      int ch0 = 0, qty = 4;
      for (int i = 0; i < 16 - a.b; i++) {
        char *t = A(a, i); if (!t[0]) break;
        int32_t x;
        if (!strncasecmp(t, "SRC", 3)) { char tmp[24]; strncpy(tmp, t + 3, 23); tmp[23] = 0;
          MbZone z; int idx; bool bit;
          if (sigRef(tmp, strlen(tmp), z, idx, bit) && z == ZN_EXT) ch0 = idx;
          continue; }
        if (kvNum(t, "QTY", &x)) { qty = x; continue; }
      }
      if (qty > N_AXIS) qty = N_AXIS;
      int16_t ext[MB_IMG_WORDS]; for (int i = 0; i < MB_IMG_WORDS; i++) ext[i] = mbGetWord(ZN_EXT, i);
      if (!arm.followExt(ext + ch0, (uint8_t)qty, o.hasT ? (uint16_t)o.t : 0, o.hasV ? (uint16_t)o.v : 40)) {
        snprintf(err, ecap, "EXTFOLLOW 被拒绝"); return false;
      }
      if (o.hasT) { g_c.kind = WK_MOTION; return false; }
      return true;
    }
    case OP_SPEED: { int32_t x = o.hasV ? o.v : (isNumTok(A(a,0)) ? toI32(A(a,0)) : -1);
                     if (x < 1 || x > 100) { snprintf(err, ecap, "SPEED 要 1..100"); return false; }
                     S.globalSpeedPct = (int16_t)x; return true; }
    case OP_ACCEL: { int32_t x = o.a >= 0 ? o.a : (isNumTok(A(a,0)) ? toI32(A(a,0)) : -1);
                     if (x < 1 || x > 10) { snprintf(err, ecap, "ACCEL 要 1..10"); return false; }
                     S.accelLevel = (uint8_t)x; return true; }
    case OP_GRIP: {
      if (!isNumTok(A(a, 0))) { snprintf(err, ecap, "GRIP 要百分数"); return false; }
      int32_t pct = constrain((int)toI32(A(a, 0)), 0, 100);
      int us = S.gripCloseUs + (int32_t)(S.gripOpenUs - S.gripCloseUs) * pct / 100;
      int16_t cur[N_AXIS], t[N_AXIS]; arm.getUs(cur);
      for (int i = 0; i < N_AXIS; i++) t[i] = cur[i];
      t[N_AXIS - 1] = (int16_t)us;
      if (!arm.moveUs(t, (uint8_t)(1 << (N_AXIS - 1)), o.hasV ? (uint16_t)o.v : 60, 0)) {
        snprintf(err, ecap, "%s", arm.alarmText()); return false;
      }
      g_c.kind = WK_MOTION; return false;
    }
    case OP_HOME:  if (!arm.home(o.hasV ? (uint16_t)o.v : 30)) { snprintf(err, ecap, "HOME 被拒绝"); return false; }
                   g_c.kind = WK_MOTION; return false;
    case OP_SERVO: { bool on = !strcasecmp(A(a,0), "ON") || !strcmp(A(a,0), "1");
                   if (!arm.setServo(on)) { snprintf(err, ecap, "使能被拒绝"); return false; } return true; }
    case OP_WAITINPOS: g_c.kind = WK_ARRIVAL; return false;
    case OP_DLY: { int32_t ms = o.hasT ? o.t : (isNumTok(A(a,0)) ? toI32(A(a,0)) : 0);
                   if (ms <= 0) return true;
                   g_t0 = millis(); g_c.kind = WK_DLY; g_c.tmo = (uint32_t)ms; return false; }

    // ---------------------------------------------------- PLC 等待 ----------
    case OP_WAITB: case OP_WAITW: {
      if (!fillCond(g_c, A(a, 0), err, ecap)) return false;
      g_c.tmo = o.hasT ? (uint32_t)o.t : 0;
      g_t0 = millis();
      char e2[40];
      if (ctxCondTrue(g_c, e2, sizeof(e2))) { if (e2[0]) { snprintf(err, ecap, "%s", e2); return false; } return true; }
      if (e2[0]) { snprintf(err, ecap, "%s", e2); return false; }
      g_c.kind = WK_COND; return false;
    }
    case OP_HSO: {
      if (!fillCond(g_c, A(a, 0), err, ecap)) return false;
      if (!g_c.lhsIsRef || !g_c.bit) { snprintf(err, ecap, "HSO 第一段要写成 OUT1=1"); return false; }
      if (g_c.z == ZN_IN) { snprintf(err, ecap, "HSO 不能写只读区 IN"); return false; }
      int32_t rv; char e3[40];
      if (!exprEval(g_c.rhsTxt, strlen(g_c.rhsTxt), &rv, e3, sizeof(e3))) { snprintf(err, ecap, "%s", e3); return false; }
      mbSetBit(g_c.z, g_c.idx, rv != 0);                    // 置输出
      const char *inTok = A(a, 1);
      if (!inTok[0]) return true;                            // 没给输入量 → 只置位
      MbZone z2; int i2; bool b2;
      if (!sigRef(inTok, strlen(inTok), z2, i2, b2)) { snprintf(err, ecap, "HSO 输入量非法"); return false; }
      g_c.autoClr = S.hsoAutoClr != 0; g_c.oz = g_c.z; g_c.oidx = g_c.idx;
      // 条件改成"等输入位 == 期望值"
      g_c.lhsIsRef = true; g_c.z = z2; g_c.idx = i2; g_c.bit = b2;
      strcpy(g_c.opTxt, "="); strcpy(g_c.rhsTxt, "1");
      g_c.tmo = o.hasT ? (uint32_t)o.t : 0; g_t0 = millis();
      char e4[40];
      if (ctxCondTrue(g_c, e4, sizeof(e4))) { if (g_c.autoClr) mbSetBit(g_c.oz, g_c.oidx, false); return true; }
      g_c.kind = WK_COND; return false;
    }
    case OP_HSI: {
      if (!fillCond(g_c, A(a, 0), err, ecap)) return false;
      char e5[40];
      if (!ctxCondTrue(g_c, e5, sizeof(e5))) {
        if (e5[0]) { snprintf(err, ecap, "%s", e5); return false; }
        g_c.tmo = o.hasT ? (uint32_t)o.t : 0; g_t0 = millis(); g_c.kind = WK_COND; return false;
      }
      const char *outTok = A(a, 1);
      MbZone z2; int i2; bool b2;
      if (outTok[0] && sigRef(outTok, strlen(outTok), z2, i2, b2)) {
        if (z2 == ZN_IN) { snprintf(err, ecap, "HSI 输出量不能是 IN"); return false; }
        if (b2) mbSetBit(z2, i2, true);
      }
      return true;
    }
    case OP_OUTB: case OP_SET: case OP_CLR: {
      const char *t0 = A(a, 0);
      if (op == OP_SET || op == OP_CLR) {
        MbZone z; int idx; bool bit;
        if (!sigRef(t0, strlen(t0), z, idx, bit)) { snprintf(err, ecap, "未知信号 %s", t0); return false; }
        if (z == ZN_IN || z == ZN_EXT) { snprintf(err, ecap, "只读区"); return false; }
        if (bit) mbSetBit(z, idx, op == OP_SET); else mbSetWord(z, idx, op == OP_SET ? 1 : 0);
        return true;
      }
      // 形式 A：OUT COIL 21 1 / OUT HR 40011 123（直写 PLC 或本地存储）
      {
        uint8_t fc; uint16_t addr;
        if (areaAddr(t0, A(a, 1), fc, addr, true)) {
          int32_t xv; char e7[40];
          if (!exprEval(A(a, 2), strlen(A(a, 2)), &xv, e7, sizeof(e7))) { snprintf(err, ecap, "%s", e7); return false; }
          uint16_t wv = (uint16_t)xv; g_job.state = 0;
          if (!mbBegin(fc == FC_RD_COIL ? FC_WR_COIL : FC_WR_HOLD, addr, 1, &wv)) return false;
          return g_c.kind == WK_MB ? false : true;
        }
      }
      // 形式 B：OUT W0=R2*2 / OUT OUT3=1（写映像）
      char lhs[32], o2[4], rhs[40];
      if (!splitCond(t0, lhs, sizeof(lhs), o2, rhs, sizeof(rhs))) { snprintf(err, ecap, "OUT 要写成 X=Y 或 OUT 区 地址 值"); return false; }
      int32_t v; char e6[40];
      if (!exprEval(rhs, strlen(rhs), &v, e6, sizeof(e6))) { snprintf(err, ecap, "右侧: %s", e6); return false; }
      MbZone z; int idx; bool bit;
      if (sigRef(lhs, strlen(lhs), z, idx, bit)) {
        if (z == ZN_IN || z == ZN_EXT) { snprintf(err, ecap, "只读区"); return false; }
        if (bit) mbSetBit(z, idx, v != 0); else mbSetWord(z, idx, (int16_t)v);
        return true;
      }
      snprintf(err, ecap, "OUT 目标非法（%s）", lhs); return false;
    }
    case OP_PULSEB: {
      MbZone z; int idx; bool bit;
      if (!sigRef(A(a, 0), strlen(A(a, 0)), z, idx, bit)) { snprintf(err, ecap, "未知信号 %s", A(a,0)); return false; }
      if (z == ZN_IN) { snprintf(err, ecap, "只读区"); return false; }
      if (!bit) { snprintf(err, ecap, "PULSEB 要位信号"); return false; }
      mbSetBit(z, idx, true);
      g_c.oz = z; g_c.pulseIdx = (uint16_t)idx; g_c.tmo = o.hasT ? (uint32_t)o.t : 100;
      g_t0 = millis(); g_c.kind = WK_PULSEB; return false;
    }

    // ---------------------------------------------------- MODBUS ------------
    case OP_MBREAD: {
      uint8_t fc; uint16_t addr;
      if (!areaAddr(A(a, 0), A(a, 1), fc, addr, false)) { snprintf(err, ecap, "MBREAD 区/地址非法"); return false; }
      int qty = isNumTok(A(a, 2)) ? atoi(A(a, 2)) : 1;
      if (qty < 1 || qty > 16) { snprintf(err, ecap, "数量要 1..16"); return false; }
      MbZone dz = ZN_R; int di = 0;
      for (int i = 1; i < 16 - a.b; i++) {
        char *t = A(a, i); if (!t[0]) break;
        if (!strcasecmp(t, "TO")) { char *d = A(a, i + 1); bool bt;
          if (!sigRef(d, strlen(d), dz, di, bt) || bt) { snprintf(err, ecap, "TO 目标要字区(R/W/U)"); return false; }
          break; }
      }
      g_c.dz = dz; g_c.di = di; g_job.state = 0;
      if (!mbBegin(fc, addr, (uint16_t)qty, nullptr)) { if (!g_err[0]) snprintf(err, ecap, "MB 读失败"); return false; }
      if (g_c.kind != WK_MB) return true;                  // 非 ARM 模式：同步已完成
      return false;
    }
    case OP_MBWRITE: {
      uint8_t fcR; uint16_t addr;
      if (!areaAddr(A(a, 0), A(a, 1), fcR, addr, true)) { snprintf(err, ecap, "MBWRITE 区/地址非法"); return false; }
      int qty = isNumTok(A(a, 2)) ? atoi(A(a, 2)) : 1;
      if (qty < 1 || qty > 16) { snprintf(err, ecap, "数量要 1..16"); return false; }
      int16_t v[16]; int got = 0;
      for (int i = 1; i < 16 - a.b && got < qty; i++) {
        char *t = A(a, i); if (!t[0]) break;
        if (!strncasecmp(t, "V", 1)) {
          char *c = strchr(t, '='); const char *list = c ? c + 1 : t + 1;
          char tmp[80]; strncpy(tmp, list, 79); tmp[79] = 0;
          char *q = strtok(tmp, ",");
          while (q && got < qty) { int32_t x; char e7[40];
            if (exprEval(q, strlen(q), &x, e7, sizeof(e7))) v[got++] = (int16_t)x;
            else { snprintf(err, ecap, "值 %s: %s", q, e7); return false; }
            q = strtok(nullptr, ","); }
          continue;
        }
        if (isNumTok(t)) { v[got++] = (int16_t)toI32(t); continue; }
        MbZone z; int idx; bool bt;
        if (sigRef(t, strlen(t), z, idx, bt)) { v[got++] = bt ? (mbGetBit(z, idx) ? 1 : 0) : mbGetWord(z, idx); continue; }
      }
      if (!got) { snprintf(err, ecap, "MBWRITE 没有数据"); return false; }
      while (got < qty) v[got++] = 0;
      uint8_t fc = fcR;
      if (fcR == FC_RD_COIL) fc = (qty == 1) ? FC_WR_COIL : FC_WR_COILS;
      if (fcR == FC_RD_HOLD) fc = (qty == 1) ? FC_WR_HOLD : FC_WR_REGS;
      uint16_t wv[16]; for (int i = 0; i < qty; i++) wv[i] = (uint16_t)v[i];
      g_job.state = 0;
      if (!mbBegin(fc, addr, (uint16_t)qty, wv)) return false;
      if (g_c.kind != WK_MB) return true;
      return false;
    }
    case OP_MBPULSE: {                                         // MBPULSE COIL 21 T200：置1 → 延时 → 置0
      uint8_t fcR; uint16_t addr;
      if (!areaAddr(A(a, 0), A(a, 1), fcR, addr, true)) { snprintf(err, ecap, "MBPULSE 区/地址非法"); return false; }
      uint8_t fc = (fcR == FC_RD_HOLD) ? FC_WR_HOLD : FC_WR_COIL;
      uint16_t one = (fc == FC_WR_COIL) ? 0xFF00 : 1;
      g_c.mbFcOfPulse = fc; g_c.stage = 0; g_c.pulseIdx = addr;
      g_c.tmo = o.hasT ? (uint32_t)o.t : 100;
      g_job.state = 0;
      if (!mbBegin(fc, addr, 1, &one)) return false;
      if (g_c.kind != WK_MB) {                                 // HOST/SLAVE/OFF：同步搬运，立刻补复位
        uint16_t z0 = 0;
        if (!mbBegin(fc, addr, 1, &z0)) return false;
        return true;
      }
      return false;
    }
    case OP_MBRAW: {
      if (!S.allowMbRaw) { snprintf(err, ecap, "MBRAW 已关闭"); return false; }
      if (!isNumTok(A(a, 0))) { snprintf(err, ecap, "MBRAW 功能码要是数字"); return false; }
      uint8_t fc = (uint8_t)atoi(A(a, 0));
      uint16_t addr = (uint16_t)atol(A(a, 1));
      int qty = atoi(A(a, 2));
      if (qty < 1 || qty > 16) { snprintf(err, ecap, "数量要 1..16"); return false; }
      g_c.dz = ZN_R; g_c.di = 0;
      for (int i = 1; i < 16 - a.b; i++) { char *t = A(a, i); if (!t[0]) break;
        if (!strcasecmp(t, "TO")) { char *d = A(a, i+1); bool bt; if (sigRef(d, strlen(d), g_c.dz, g_c.di, bt) && !bt) break; } }
      if (fcIsRead(fc)) { g_job.state = 0; return mbBegin(fc, addr, (uint16_t)qty, nullptr) && g_c.kind == WK_MB ? false : true; }
      uint16_t wv[16]; int got = 0;
      for (int i = 3; i < 16 - a.b && got < qty; i++) { char *t = A(a, i); if (!t[0]) break; if (isNumTok(t)) wv[got++] = (uint16_t)toI32(t); }
      while (got < qty) wv[got++] = 0;
      g_job.state = 0;
      if (!mbBegin(fc, addr, (uint16_t)qty, wv)) return false;
      return g_c.kind == WK_MB ? false : true;
    }
    case OP_MBSWAP: snprintf(err, ecap, "MBSWAP 未实现，用 MBREAD+LET 组合"); return false;

    // ---------------------------------------------------- 流程 --------------
    case OP_LBL: return true;
    case OP_JMP: gotoStmt(s->jmp); return false;
    case OP_JMPIF: {
      char buf[64]; strncpy(buf, A(a, 0), 63); buf[63] = 0;
      int32_t r; char e8[40];
      if (!exprEval(buf, strlen(buf), &r, e8, sizeof(e8))) { snprintf(err, ecap, "JMPIF: %s", e8); return false; }
      if (r) { gotoStmt(s->jmp); return false; }
      return true;
    }
    case OP_IF: {
      const char *line = g_text + s->off; int q = 0;
      while (q < (int)s->len && !isspace((unsigned char)line[q])) q++;
      while (q < (int)s->len && isspace((unsigned char)line[q])) q++;
      char full[80]; int k = 0;
      for (; q < (int)s->len && k < 78; q++) if (!isspace((unsigned char)line[q])) full[k++] = line[q];
      full[k] = 0;
      int32_t r; char e9[40];
      if (!exprEval(full, strlen(full), &r, e9, sizeof(e9))) { snprintf(err, ecap, "IF: %s", e9); return false; }
      if (!r) { gotoStmt(s->jmp >= 0 ? s->jmp : g_pc + 1); return false; }
      return true;
    }
    case OP_ELSE: gotoStmt(s->jmp2 >= 0 ? s->jmp2 : g_pc + 1); return false;
    case OP_ENDIF: return true;
    case OP_LOOP: {
      int32_t n = 1;
      if (isNumTok(A(a, 0))) n = toI32(A(a, 0));
      else { int32_t r; char ea[40]; if (exprEval(A(a, 0), strlen(A(a, 0)), &r, ea, sizeof(ea))) n = r; else { snprintf(err, ecap, "LOOP: %s", ea); return false; } }
      if (g_loopN >= 8) { snprintf(err, ecap, "LOOP 嵌套超过 8"); return false; }
      if (n <= 0) {
        int el = g_pc + 1; while (el < (int)g_n && (Top)g_st[el].op != OP_ENDLOOP) el++;
        gotoStmt(el + 1); return false;
      }
      g_loop[g_loopN].bodyStart = s->jmp2 >= 0 ? s->jmp2 : g_pc + 1;
      g_loop[g_loopN].cnt = (int16_t)n; g_loopN++;
      return true;
    }
    case OP_ENDLOOP: {
      if (!g_loopN) { snprintf(err, ecap, "ENDLOOP 没有配对 LOOP"); return false; }
      g_loop[g_loopN - 1].cnt--;
      if (g_loop[g_loopN - 1].cnt > 0) { gotoStmt(g_loop[g_loopN - 1].bodyStart); return false; }
      g_loopN--;
      return true;
    }
    case OP_WHILE: {
      char buf[64]; strncpy(buf, A(a, 0), 63); buf[63] = 0;
      int32_t r; char eb[40];
      if (!exprEval(buf, strlen(buf), &r, eb, sizeof(eb))) { snprintf(err, ecap, "WHILE: %s", eb); return false; }
      if (!r) { gotoStmt(s->jmp + 1); return false; }
      if (++g_whileIter > (uint32_t)CFG_MAX_WHILE) { snprintf(err, ecap, "WHILE 次数超上限(疑死循环)"); return false; }
      return true;
    }
    case OP_ENDWHILE: gotoStmt(s->jmp); return false;
    case OP_CALL: {
      if (g_callN >= 8) { snprintf(err, ecap, "CALL 嵌套超过 8"); return false; }
      g_callSt[g_callN++] = g_pc + 1;
      gotoStmt(s->jmp); return false;
    }
    case OP_RET: {
      if (!g_callN) { g_ps = PS_FINISHED; return false; }
      gotoStmt(g_callSt[--g_callN]); return false;
    }
    case OP_END: case OP_STOPP: g_ps = PS_FINISHED; return false;
    case OP_PAUSE: g_ps = PS_HOLD; teachEmitEvent(245, "程序 PAUSE（指令）"); return false;

    // ---------------------------------------------------- 变量 --------------
    case OP_LET: {
      const char *line = g_text + s->off; int q = 0;
      while (q < (int)s->len && !isspace((unsigned char)line[q])) q++;
      while (q < (int)s->len && isspace((unsigned char)line[q])) q++;
      int ss = q;
      while (q < (int)s->len && line[q] != '=') q++;
      if (q >= (int)s->len) { snprintf(err, ecap, "LET 缺 ="); return false; }
      char lhs[24]; int L = q - ss; if (L >= (int)sizeof(lhs)) L = sizeof(lhs) - 1;
      while (L > 0 && isspace((unsigned char)line[ss + L - 1])) L--;
      memcpy(lhs, line + ss, L); lhs[L] = 0;
      q++; int rs = q;
      while (rs < (int)s->len && isspace((unsigned char)line[rs])) rs++;
      int rl = s->len - rs;
      int32_t v; char e10[40];
      if (!exprEval(line + rs, rl, &v, e10, sizeof(e10))) { snprintf(err, ecap, "LET: %s", e10); return false; }
      if (!writeVar(lhs, L, v, err, ecap)) return false;
      return true;
    }
    case OP_INCV: case OP_DECV: {
      MbZone z; int idx; bool bit;
      if (!sigRef(A(a, 0), strlen(A(a, 0)), z, idx, bit)) { snprintf(err, ecap, "未知变量 %s", A(a,0)); return false; }
      if (bit || z == ZN_IN || z == ZN_EXT) { snprintf(err, ecap, "INC/DEC 要字区变量"); return false; }
      mbSetWord(z, idx, (int16_t)(mbGetWord(z, idx) + (op == OP_INCV ? 1 : -1)));
      return true;
    }
    case OP_CLRVAR: { for (int i = 0; i < MB_IMG_WORDS; i++) mbSetWord(ZN_R, i, 0); return true; }
    case OP_LOG: {
      const char *line = g_text + s->off; int q = 0;
      while (q < (int)s->len && !isspace((unsigned char)line[q])) q++;
      while (q < (int)s->len && isspace((unsigned char)line[q])) q++;
      char txt[112]; int k = 0;
      for (; q < (int)s->len && k < (int)sizeof(txt) - 1; q++) if (line[q] != '"') txt[k++] = line[q];
      txt[k] = 0;
      teachEmitEvent(240, txt);
      return true;
    }
    case OP_EVT: {
      int32_t code = isNumTok(A(a, 0)) ? toI32(A(a, 0)) : 250;
      teachEmitEvent((uint8_t)code, A(a, 1)[0] ? A(a, 1) : "EVT");
      return true;
    }
    default: snprintf(err, ecap, "未实现指令 %s", teachOpName(op)); return false;
  }
}

// ---------------------------------------------------- 等待状态 poll ----------
static void pollWaits() {
  char e[48];
  switch (g_ps) {
    case PS_WAIT_MOTION:
      if (arm.estopLatched()) { strcpy(g_err, "急停中止程序"); g_ps = PS_ERROR; break; }
      if (armArrived()) advance();
      break;
    case PS_WAIT_DLY:
      if (millis() - g_t0 >= g_c.tmo) {
        if ((Top)g_st[g_pc].op == OP_MBPULSE && g_c.stage == 1) {   // 脉冲宽度到 → 写回 0
          uint16_t z0 = 0; g_job.state = 0;
          if (!mbBegin(g_c.mbFcOfPulse, g_c.pulseIdx, 1, &z0)) { g_c.kind = WK_NONE; g_ps = PS_EXEC; break; }
          if (g_c.kind == WK_MB) break;                             // ARM 模式：等这次写完再推进
        }
        advance();
      }
      break;
    case PS_WAIT_PULSEB:
      if (millis() - g_t0 >= g_c.tmo) { mbSetBit((MbZone)g_c.oz, g_c.pulseIdx, false); advance(); }
      break;
    case PS_WAIT_ARRIVAL:
      if (armArrived()) advance();
      else if (millis() - g_t0 > 60000) { snprintf(g_err, sizeof(g_err), "等待到位超时"); g_ps = PS_ERROR; }
      break;
    case PS_WAIT_MB: {
      if (g_job.state == 2) {
        bool wasRead = fcIsRead(g_c.fc);
        if (wasRead) mbApplyReadResult();
        g_job.state = 0;
        if (!wasRead && (Top)g_st[g_pc].op == OP_MBPULSE && g_c.stage == 0) {   // 置 1 完成 → 开始延时
          g_c.stage = 1; g_t0 = millis(); g_c.kind = WK_DLY; g_ps = PS_WAIT_DLY; break;
        }
        advance();
      } else if (g_job.state == 3) {
        uint8_t ex = g_job.ex; g_job.state = 0;
        if (g_c.errLbl >= 0 && g_c.errLbl < g_nl) { teachEmitEvent(246, "Modbus 失败 → 跳 E 标签"); gotoStmt(g_lbl[g_c.errLbl].idx); break; }
        snprintf(g_err, sizeof(g_err), "Modbus 失败 fc=%02X addr=%u %s", g_c.fc, g_c.addr, ex == 0xFF ? "超时" : "异常");
        g_ps = PS_ERROR; arm.setAlarm(ALM_COM_WDOG, g_err); teachEmitEvent(244, g_err);
      } else if (millis() - g_t0 > (uint32_t)S.mbTimeoutMs * (S.mbRetry + 1) + 200) {
        g_job.state = 0;
        snprintf(g_err, sizeof(g_err), "Modbus 应答超时(PLC 无响应?)");
        g_ps = PS_ERROR; arm.setAlarm(ALM_COM_WDOG, g_err); teachEmitEvent(244, g_err);
      }
      break;
    }
    case PS_WAIT_PLC: {
      if (arm.estopLatched()) { strcpy(g_err, "急停中止程序"); g_ps = PS_ERROR; break; }
      char ec[40];
      bool tr = ctxCondTrue(g_c, ec, sizeof(ec));
      if (ec[0]) { snprintf(g_err, sizeof(g_err), "%s", ec); g_ps = PS_ERROR; break; }
      if (tr) { if (g_c.autoClr) mbSetBit(g_c.oz, g_c.oidx, false); advance(); break; }
      if (g_c.tmo && millis() - g_t0 > g_c.tmo) {
        if (g_c.errLbl >= 0 && g_c.errLbl < g_nl && (S.waitbAction == 2 || S.waitbAction == 0)) {
          teachEmitEvent(242, "等待 PLC 超时 → 跳 E 标签");
          gotoStmt(g_lbl[g_c.errLbl].idx); break;
        }
        if (S.waitbAction == 1) { teachEmitEvent(242, "等待 PLC 超时 → 忽略继续"); advance(); break; }
        if (S.waitbAction == 3) { teachEmitEvent(242, "等待 PLC 超时 → 重试本行"); g_t0 = millis(); break; }
        snprintf(g_err, sizeof(g_err), "等待 PLC 信号超时(第 %u 行)", g_st[g_pc].lineNo);
        g_ps = PS_ERROR; arm.setAlarm(ALM_WAITB_TO, g_err); teachEmitEvent(243, g_err);
      }
      break;
    }
    default: break;
  }
}

static PrgSt psFromKind(uint8_t k) {
  switch (k) {
    case WK_COND:    return PS_WAIT_PLC;
    case WK_MOTION:  return PS_WAIT_MOTION;
    case WK_DLY:     return PS_WAIT_DLY;
    case WK_MB:      return PS_WAIT_MB;
    case WK_PULSEB:  return PS_WAIT_PULSEB;
    case WK_ARRIVAL: return PS_WAIT_ARRIVAL;
    default:         return PS_EXEC;
  }
}

void teachTick() {
  if (g_ps == PS_EXEC) {
    char e[48] = {0};
    int before = g_pc;
    bool done = stmtBegin(e, sizeof(e));
    if (e[0]) {
      strcpy(g_err, e);
      teachEmitEvent(241, e);
      if (S.waitbAction == 1 && ((Top)g_st[g_pc].op == OP_WAITB || (Top)g_st[g_pc].op == OP_WAITW)) { advance(); return; }
      arm.setAlarm(ALM_WAITB_TO, e);
      g_ps = PS_ERROR;
      return;
    }
    if (g_pc != before) return;                    // 本条已完成跳转（JMP/CALL/IF…）→ 下拍再执行新行
    if (done) {
      if (g_singleStep) { g_singleStep = false; g_ps = PS_HOLD; }
      else advance();
    } else {
      PrgSt w = psFromKind(g_c.kind);              // 进入等待状态（等待期间不重复执行副作用）
      if (w != PS_EXEC) g_ps = w;
      else advance();                              // 明确"立即完成"但返回 false 的指令
    }
    return;
  }
  pollWaits();
  if (g_pc >= (int)g_n && g_ps != PS_IDLE && g_ps != PS_ERROR) g_ps = PS_FINISHED;
}

// ============================================================ 对外 API ========
bool prgLoaded() { return g_n > 0; }
bool teachIsRunning() { return g_ps != PS_IDLE && g_ps != PS_FINISHED && g_ps != PS_ERROR; }
void prgInfoGet(PrgInfo &pi) { pi = g_pi; }
int  teachPc() { return g_pc; }
PrgSt teachState() { return g_ps; }
const char* teachStateName(PrgSt s) {
  switch (s) {
    case PS_IDLE: return "IDLE"; case PS_EXEC: return "EXEC"; case PS_WAIT_MOTION: return "MOTION";
    case PS_WAIT_DWELL: return "DWELL"; case PS_WAIT_PLC: return "WAIT_PLC"; case PS_WAIT_MB: return "WAIT_MB";
    case PS_WAIT_DLY: return "DLY"; case PS_HOLD: return "HOLD"; case PS_STEP: return "STEP";
    case PS_FINISHED: return "DONE"; case PS_ERROR: return "ERROR"; default: return "?";
  }
}
String teachCurText() {
  if (g_pc < 0 || g_pc >= (int)g_n) return String();
  return String(g_text + g_st[g_pc].off, g_st[g_pc].len);
}
String teachCurInstr() { return String(teachOpName((Top)g_st[g_pc].op)); }
uint16_t teachCurLine()  { return (g_ps == PS_IDLE || g_ps == PS_FINISHED) ? 0 : g_st[g_pc].lineNo; }
uint16_t teachCurTotal() { return g_n; }
bool teachWaitingPlc()   { return g_ps == PS_WAIT_PLC || g_ps == PS_WAIT_MB; }
bool teachCycleStop()    { return g_cycleStop != 0; }
void teachSetCycleStop(bool on) { g_cycleStop = on ? 1 : 0; }

bool prgRun(const char *name, char *err, int errCap) {
  if (name && *name && !prgLoadName(name, err, errCap)) return false;
  if (!g_n) { snprintf(err, errCap, "没有装载程序"); return false; }
  if (arm.estopLatched()) { snprintf(err, errCap, "急停有效，先 ESTOP CLR"); return false; }
  if (arm.alarmCode() != ALM_NONE) { snprintf(err, errCap, "有报警(%s)，先 ALARM CLR", arm.alarmText()); return false; }
  if (!arm.servoOn()) { snprintf(err, errCap, "舵机未使能（先 SERVO 1）"); return false; }
  if (!mbInterlockOk()) { snprintf(err, errCap, "PLC 联锁未满足（IN%d=0）", S.interlockBit); return false; }
  resetRt();
  g_singleStep = false;
  g_cycleStop = 0;
  g_psBeforeHold = PS_EXEC;
  gotoStmt(0);
  g_ps = PS_EXEC;
  teachEmitEvent(247, "程序启动");
  return true;
}
bool prgPause() {
  if (g_ps == PS_IDLE || g_ps == PS_ERROR || g_ps == PS_HOLD) return false;
  g_psBeforeHold = g_ps;
  arm.stopMotion();                          // 轨迹中暂停 = 停在当前位（运动内核冻结，使能保持）
  g_ps = PS_HOLD;
  teachEmitEvent(245, "程序暂停");
  return true;
}
bool prgResume() {
  if (g_ps != PS_HOLD) return false;
  if (arm.estopLatched()) return false;
  if (!arm.servoOn()) return false;
  if (g_psBeforeHold == PS_EXEC) { g_ps = PS_EXEC; return true; }   // 停在行边界：继续下一行
  g_pc++;                                                        // 等待中的指令已经生效过，直接推进
  g_ps = (g_pc >= (int)g_n) ? PS_FINISHED : PS_EXEC;
  teachEmitEvent(246, "程序继续");
  return true;
}
bool prgStop() {
  g_ps = PS_IDLE; resetRt(); arm.stopMotion(); g_pc = 0;
  teachEmitEvent(248, "程序停止");
  return true;
}
bool prgStep(uint8_t n, char *err, int errCap) {
  if (g_ps == PS_IDLE) {
    if (!g_n) { snprintf(err, errCap, "没有装载程序"); return false; }
    if (!arm.servoOn()) { snprintf(err, errCap, "舵机未使能"); return false; }
    resetRt(); gotoStmt(0);
  }
  if (n == 0) n = 1;
  g_stepLeft = n; g_singleStep = true;
  g_ps = PS_EXEC;
  return true;
}
bool prgLoadName(const char *name, char *err, int errCap) {
  char buf[PRG_MAX_BYTES + 2];
  int n = prgRead(name, buf, sizeof(buf));
  if (n < 0) { snprintf(err, errCap, "程序 %s 不存在", name); return false; }
  int el = 0; char e[64] = {0};
  if (!prgCompile(buf, (uint16_t)n, &el, e, sizeof(e))) {
    snprintf(err, errCap, "第 %d 行: %s", el, e); return false;
  }
  strncpy(g_pi.name, name, sizeof(g_pi.name) - 1); g_pi.name[sizeof(g_pi.name) - 1] = 0;
  return true;
}

void teachStateLine(char *buf, int cap) {
  int total = (int)g_n;
  int line = (g_ps == PS_IDLE) ? 0 : (g_pc + 1);
  char src[80];
  String s = teachCurText();
  strncpy(src, s.c_str(), 60); src[60] = 0;
  for (char *q = src; *q; q++) if (*q == '"') *q = '\'';
  const char *stn = (g_ps == PS_IDLE) ? "IDLE" : (g_ps == PS_HOLD) ? "HOLD" :
                    (g_ps == PS_FINISHED) ? "DONE" : (g_ps == PS_ERROR) ? "ERROR" : "RUN";
  const char *w = (g_ps == PS_WAIT_PLC) ? "PLC" : (g_ps == PS_WAIT_MB) ? "MB" :
                  (g_ps == PS_WAIT_MOTION || g_ps == PS_WAIT_ARRIVAL) ? "MOTION" :
                  (g_ps == PS_WAIT_DLY || g_ps == PS_WAIT_PULSEB) ? "TIME" : "-";
  snprintf(buf, cap, "RUN st=%s line=%d total=%d instr=\"%s\" wait=%s err=\"%s\"",
           stn, line, total, src, w, g_err);
}

// STA 行的 run= 字段（IDLE/RUN/HOLD/STEP/ESTOP/ALARM/HOMING）
const char* teachRunField() {
  if (arm.estopLatched()) return "ESTOP";
  if (g_ps == PS_ERROR) return "ALARM";
  if (arm.homing()) return "HOMING";
  switch (g_ps) {
    case PS_IDLE: case PS_FINISHED: return "IDLE";
    case PS_HOLD: return g_singleStep ? "STEP" : "HOLD";
    default: return "RUN";
  }
}
