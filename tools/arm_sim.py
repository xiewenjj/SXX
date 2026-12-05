#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tools/arm_sim.py — 无硬件假机械臂（协议与 firmware/esp32s3_arm 完全一致）

它同时监听：
  TCP 5000  ACP 文本协议   ← host/gui_app.py、tools/selftest.py、telnet 手敲
  TCP 502   Modbus TCP 从站 ← 让真 PLC 或 tools/plc_sim.py 反过来轮询它
  TCP 5030  Modbus TCP 主站的"靶子"（--plc-target 时起，模拟 PLC 侧端口）
  UDP 48898 发现/心跳

实现的语义（与 docs/02·03·04 对齐）：
  · 5 轴 µs↔角度 线性换算 + 软限位 + 梯形时间估算（1 kHz 不需要，这里 20 ms 步进）
  · PLC 信号映像 IN/OUT(32位) + W/R/U/EXT(16字)，四种 MB_MODE 行为都实现了
  · 示教程序解释器：MOVEJ/MOVL/DLY/WAITB/WAITW/HSO/HSI/OUT/SET/CLR/PULSEB/
    MBREAD/MBWRITE/MBPULSE/LET/INC/DEC/JMP/JMPIF/IF/ELSE/ENDIF/LOOP/ENDLOOP/
    WHILE/ENDWHILE/CALL/RET/SERVO/HOME/GRIP/SPEED/ACCEL/LOG/EVT/END
  · PRG BEGIN … END. 上传、PRG COMMIT 语法校验、PRG STATE 等待状态
  · 报警/急停/联锁/通讯看门狗/MON 推送

用法：
  python3 -I tools/arm_sim.py                 # 监听 0.0.0.0，默认 MB_MODE=SLAVE
  python3 -I tools/arm_sim.py --mb-mode HOST  # 等上位机 PlcBridge 搬运
  python3 -I tools/arm_sim.py --quiet
"""
import argparse
import math
import os
import re
import socket
import struct
import sys
import threading
import time

N_AXIS = 5
AXIS_NAME = ["J1 底座", "J2 大臂", "J3 小臂", "J4 俯仰", "J5 夹具轴"]
CH_OF_AXIS = [15, 14, 13, 11, 12]
PRG_MAX_BYTES = 4000
N_PT = 32
MBits = 32
WORDS = 16

VER = "1.0.0-sim"
MODES = {"SLAVE": 0, "ARM": 1, "HOST": 2, "OFF": 3}

ACP_ERROR_TEXT = {10: "NOT_READY", 20: "ESTOP_ACTIVE", 21: "IK_FAIL", 22: "LIMIT",
                  30: "PRG_SYNTAX", 31: "PRG_NOT_LOADED", 32: "PT_NOT_FOUND",
                  40: "MB_TIMEOUT", 41: "MB_EXCEPTION", 42: "MB_MODE_MISMATCH",
                  50: "CFG_LOCKED", 60: "SERVO_OFF", 90: "INTERNAL"}


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


# ================================================================ 臂模型 ======
class ArmModel(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.us = [1500] * N_AXIS
        self.ang = [0.0] * N_AXIS           # 度
        self.tgt = [0.0] * N_AXIS
        self.lo = [-150.0, -60.0, -30.0, -90.0, 0.0]
        self.hi = [150.0, 120.0, 140.0, 90.0, 120.0]
        self.usMin = [500, 700, 700, 600, 500]
        self.usMax = [2500, 2300, 2300, 2400, 2500]
        self.speed = [80.0, 60.0, 70.0, 60.0, 100.0]     # deg/s
        self.jogSpd = [20.0, 15.0, 15.0, 15.0, 30.0]
        self.dirsign = [1, -1, 1, 1, 1]
        self.homeAng = [0.0, 60.0, -110.0, 0.0, 0.0]
        self.servo = False
        self.estop = False
        self.alarm = 0
        self.alarmText = ""
        self.globalSpeed = 100
        self.accel = 5
        self.mode = "MANUAL"
        self.ctrlMode = 0
        self.comTimeout = 3000
        self.lastAct = time.time()
        self.jog = [0] * N_AXIS
        self.jogDeadline = 0.0
        self.moveT = 0.0
        self.moveDur = 0.0
        self.moveRamp = 0.0
        self.moving = False
        self.fromAng = [0.0] * N_AXIS
        self.settleMs = 200
        self.idleSince = time.time()
        self.gripPct = 0
        self.L1, self.L2, self.L3, self.H, self.R = 150.0, 140.0, 45.0, 95.0, 45.0

    # -------- µs ↔ 角度（与 arm.cpp 同一套线性模型 + dir） --------
    def angFromUs(self, a, us):
        span = self.usMax[a] - self.usMin[a]
        if span < 1:
            return self.lo[a]
        k = (self.hi[a] - self.lo[a]) / float(span)
        us = clamp(us, self.usMin[a], self.usMax[a])
        v = self.lo[a] + k * (us - self.usMin[a]) if self.dirsign[a] >= 0 else self.hi[a] - k * (us - self.usMin[a])
        return round(v, 1)

    def usFromAng(self, a, ang):
        ang = clamp(ang, self.lo[a], self.hi[a])
        span = self.usMax[a] - self.usMin[a]
        aspan = self.hi[a] - self.lo[a]
        if abs(aspan) < 1e-6:
            return (self.usMax[a] + self.usMin[a]) // 2
        t = (ang - self.lo[a]) / aspan
        if self.dirsign[a] < 0:
            t = 1.0 - t
        return int(round(self.usMin[a] + t * span))

    def limitsOk(self, targets):
        for i, v in enumerate(targets):
            if v is None:
                continue
            if v < self.lo[i] - 1e-6 or v > self.hi[i] + 1e-6:
                return i
        return -1

    def busy(self):
        return self.moving or any(self.jog)

    def inPos(self):
        return (not self.moving) and not any(self.jog) and (time.time() - self.idleSince) >= self.settleMs / 1000.0

    def startMove(self, targets, vPct=0, dwellMs=0, mode="J"):
        """返回 None=接受，否则返回 (errCode, text)"""
        with self.lock:
            if self.estop:
                return (20, ACP_ERROR_TEXT[20])
            if self.alarm:
                return (21, "ALARM_ACTIVE:%s" % self.alarmText)
            if not self.servo:
                return (60, ACP_ERROR_TEXT[60])
            bad = self.limitsOk(targets)
            if bad >= 0:
                self.setAlarm(22, "J%d 超限" % (bad + 1))
                return (22, "J%d 超出软限位 [%.1f..%.1f]" % (bad + 1, self.lo[bad], self.hi[bad]))
            gv = (self.globalSpeed / 100.0) * ((vPct or 100) / 100.0)
            if gv <= 0:
                gv = 0.01
            dur = 40.0
            for i, v in enumerate(targets):
                if v is None:
                    continue
                d = abs(v - self.ang[i])
                dur = max(dur, d * 1000.0 / max(1.0, self.speed[i] * gv))
            dur = clamp(dur, 40.0, 120000.0)
            self.fromAng = list(self.ang)
            self.tgt = [self.ang[i] if targets[i] is None else targets[i] for i in range(N_AXIS)]
            self.moveDur = dur / 1000.0
            frac = max(0.05, 0.5 - 0.045 * (self.accel - 1))
            self.moveRamp = min(dur / 1000.0 * frac, dur / 2000.0)
            self.moveT = 0.0
            self.moving = True
            self.dwell = dwellMs / 1000.0
            self.modeName = mode
        return None

    def setAlarm(self, code, text=""):
        self.alarm = code
        self.alarmText = text or ACP_ERROR_TEXT.get(code, "ALARM")
        self.moving = False
        self.jog = [0] * N_AXIS
        self.idleSince = time.time()

    def clearAlarm(self):
        self.alarm = 0
        self.alarmText = ""

    def tripEstop(self):
        with self.lock:
            self.estop = True
            self.servo = False
            self.moving = False
            self.jog = [0] * N_AXIS
            self.alarm = 1
            self.alarmText = "ESTOP"

    def clearEstop(self):
        with self.lock:
            self.estop = False
            self.alarm = 0
            self.alarmText = ""
            self.idleSince = time.time()

    # -------- 梯形位置 --------
    def _trap(self, t):
        T, tr = self.moveDur, self.moveRamp
        if T <= 0:
            return 1.0
        tr = min(tr, T / 2.0 - 1e-6)
        if tr <= 0:
            return clamp(t / T, 0.0, 1.0)
        vmax = 1.0 / (T - tr)
        if t <= tr:
            return 0.5 * (vmax / tr) * t * t
        if t >= T - tr:
            e = T - t
            return 1.0 - 0.5 * (vmax / tr) * e * e
        return 0.5 * vmax * tr + vmax * (t - tr)

    def tick(self, dt):
        """推进运动（sim 里 dt 可以大一些，比如 0.02 s）"""
        with self.lock:
            self.lastAct = min(self.lastAct, self.lastAct)      # 保留接口
            if self.moving:
                self.moveT += dt
                u = self._trap(min(self.moveT, self.moveDur))
                for i in range(N_AXIS):
                    self.ang[i] = round(self.fromAng[i] + (self.tgt[i] - self.fromAng[i]) * u, 2)
                    self.us[i] = self.usFromAng(i, self.ang[i])
                if self.moveT >= self.moveDur + self.dwell:
                    self.ang = [round(x, 2) for x in self.tgt]
                    self.us = [self.usFromAng(i, self.ang[i]) for i in range(N_AXIS)]
                    self.moving = False
                    self.idleSince = time.time()
            elif any(self.jog):
                if time.time() > self.jogDeadline:
                    self.jog = [0] * N_AXIS
                    self.idleSince = time.time()
                else:
                    for i in range(N_AXIS):
                        if not self.jog[i]:
                            continue
                        step = (self.jogSpd[i] * (0.2 + 0.8 * (self.jogPct[i] / 100.0))
                                * (self.globalSpeed / 100.0) * dt * self.dirsign[i] * self.jog[i])
                        self.ang[i] = round(clamp(self.ang[i] + step, self.lo[i], self.hi[i]), 2)
                        self.us[i] = self.usFromAng(i, self.ang[i])
                        self.tgt[i] = self.ang[i]

    # -------- 正解（与 kinematics.cpp 同式） --------
    def pose(self):
        j1, j2, j3, j4 = [math.radians(x) for x in self.ang[:4]]
        a23 = j2 + j3
        phi = a23 + j4
        local = self.R + self.L1 * math.cos(j2) + self.L2 * math.cos(a23) + self.L3 * math.cos(phi)
        z = self.H + self.L1 * math.sin(j2) + self.L2 * math.sin(a23) + self.L3 * math.sin(phi)
        return (round(local * math.cos(j1), 1), round(local * math.sin(j1), 1), round(z, 1),
                round(math.degrees(phi), 1))

    def ik(self, x, y, z, a_deg, elbow=1):
        """与 kinematics.cpp 同样的解析解。返回 (ang[5] 前4项) 或 None"""
        r = math.hypot(x, y)
        j1 = math.degrees(math.atan2(y, x)) if r > 1e-4 else self.ang[0]
        local = r
        phi = math.radians(a_deg)
        dx = local - self.R - self.L3 * math.cos(phi)
        dz = z - self.H - self.L3 * math.sin(phi)
        d2 = dx * dx + dz * dz
        s, dfc = self.L1 + self.L2, abs(self.L1 - self.L2)
        if d2 > s * s + 1e-3 or d2 < dfc * dfc - 1e-3:
            return None
        c = clamp((d2 - self.L1 ** 2 - self.L2 ** 2) / (2.0 * self.L1 * self.L2), -1.0, 1.0)
        a3 = math.acos(c) * (1 if elbow else -1)
        a2 = math.atan2(dz, dx) - math.atan2(self.L2 * math.sin(a3), self.L1 + self.L2 * math.cos(a3))
        j2 = math.degrees(a2)
        j3 = math.degrees(a3)
        j4 = (a_deg - (j2 + j3) + 180.0) % 360.0 - 180.0
        return [round(j1, 1), round(j2, 1), round(j3, 1), round(j4, 1), None]


# ============================================================ PLC 映像 ========
class Image(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.IN = [0] * MBits
        self.OUT = [0] * MBits
        self.W = [0] * WORDS
        self.R = [0] * WORDS
        self.U = [0] * WORDS
        self.EXT = [0] * WORDS
        self.tSync = 0.0
        self.wq = []           # HOST 模式待办 (area, addr0, [vals])
        self.mapVer = 7

    def zone(self, name):
        n = name.upper()
        for k in ("IN", "OUT", "W", "R", "U", "EXT"):
            if k == n or (k == "EXT" and n == "PULSE"):
                return getattr(self, k), k
        return None, None

    def push(self, zname, start, vals):
        arr, key = self.zone(zname)
        if arr is None:
            return 0
        with self.lock:
            n = 0
            for i, v in enumerate(vals):
                idx = start + i
                if idx >= len(arr):
                    break
                arr[idx] = 1 if key in ("IN", "OUT") and v else int(v)
                if key in ("IN", "OUT"):
                    arr[idx] = 1 if v else 0
                n += 1
            self.tSync = time.time()
            return n

    def pull(self, zname, start, qty):
        arr, key = self.zone(zname)
        if arr is None:
            return []
        with self.lock:
            return [arr[i] for i in range(start, min(start + qty, len(arr)))]

    def ageMs(self):
        if not self.tSync:
            return -1
        return int((time.time() - self.tSync) * 1000)


# ============================================================ 示教程序 ========
ALIAS = {"START": ("IN", 0), "PART": ("IN", 1), "SAFE": ("IN", 2), "DOOR": ("IN", 3),
         "GRIP_OK": ("IN", 4), "PRESS_OK": ("IN", 5), "ENABLE": ("IN", 6), "ALM_RST": ("IN", 7),
         "READY": ("OUT", 0), "RUNNING": ("OUT", 1), "CYC_DONE": ("OUT", 2),
         "GRIP_CMD": ("OUT", 3), "ALARM": ("OUT", 4), "BUSY": ("OUT", 5)}

COND_RE = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*(!=|>=|<=|==|=|>|<)\s*(.+?)\s*$")
VAR_RE = re.compile(r"^(IN|OUT|EXT|W|R|U)(\d+)$", re.I)


class Teach(object):
    """示教程序装载 + 执行（状态机，语义对齐 teach.cpp）"""

    def __init__(self, sim):
        self.sim = sim
        self.lock = threading.RLock()
        self.text = ""
        self.lines = []          # (idx, raw)
        self.st = "IDLE"
        self.pc = 0
        self.waitKind = "-"
        self.waitT0 = 0.0
        self.waitTmo = 0.0
        self.waitErrLbl = None
        self.cycleStop = False
        self.err = ""
        self.labels = {}
        self.match = {}          # IF→ELSE/ENDIF, LOOP→ENDLOOP, WHILE→ENDWHILE
        self.loopStack = []
        self.callStack = []
        self.singleStep = False
        self.prgName = ""

    # ------------------- 装载 -------------------
    def compile(self, text):
        """返回 (ok, errLine, errText)"""
        lines = []
        for i, raw in enumerate(text.replace("\r\n", "\n").split("\n")):
            s = raw
            cut = len(s)
            inq = False
            for k, ch in enumerate(s):
                if ch == '"':
                    inq = not inq
                if not inq and ch in ";#" :
                    cut = k
                    break
                if not inq and k == 0 and ch == "!":
                    cut = 0
                    break
            s = s[:cut].strip()
            if not s:
                continue
            lines.append(s)
        if not lines:
            return (False, 0, "程序为空")
        if len(text) > PRG_MAX_BYTES:
            return (False, 0, "程序太长 %d>%d" % (len(text), PRG_MAX_BYTES))
        labels, errs = {}, []
        first = {}
        for i, s in enumerate(lines):
            t = s.split()
            b = 1 if re.match(r"^[-+]?\d+$", t[0]) else 0
            if b >= len(t):
                continue
            head = t[b]
            if head.endswith(":") and len(head) > 1:
                labels[head[:-1].lower()] = i
                continue
            op = head.upper()
            if op in ("LBL", "LOOP", "ENDLOOP", "WHILE", "ENDWHILE", "IF", "ELSE", "ENDIF"):
                first.setdefault(op, []).append(i)
            known = set(["MOVEJ", "MOVJ", "MOVL", "MOVC", "PULSEJ", "EXTFOLLOW", "SPEED", "V", "ACCEL", "A",
                         "GRIP", "HOME", "SERVO", "WAITIN", "WAITAXIS", "DLY", "DWELL", "WAITB", "WAITW",
                         "WAITBI", "WAITBANY", "MBWAIT", "HSO", "HSI", "OUT", "OUTA", "SET", "CLR", "PULSEB",
                         "MBREAD", "MBRD", "MBWRITE", "MBWR", "MBPULSE", "MBRAW", "MBSWAP", "LBL", "JMP",
                         "GOTO", "JMPIF", "IF", "ELSE", "ENDIF", "LOOP", "ENDLOOP", "REPT", "WHILE", "ENDWHILE",
                         "CALL", "RET", "END", "STOPP", "LET", "INC", "DEC", "CLRVAR", "LOG", "EVT", "PAUSE",
                         "NOTE"])
            if op not in known:
                errs.append((i + 1, "未知指令 %s" % head))
        # 结构配对
        stack = []
        for i, s in enumerate(lines):
            op = s.split()[0 if not re.match(r"^[-+]?\d+$", s.split()[0]) else 1].upper().rstrip(":")
            if op in ("IF", "LOOP", "WHILE"):
                stack.append((op, i))
            elif op in ("ELSE", "ENDIF", "ENDLOOP", "ENDWHILE"):
                want = "IF" if op in ("ELSE", "ENDIF") else ("LOOP" if op == "ENDLOOP" else "WHILE")
                if not stack or stack[-1][0] != want:
                    errs.append((i + 1, "%s 没有配对" % op))
                    continue
                m = stack[-1][1]
                if op == "ELSE":
                    self.match.setdefault(m, {})["else"] = i
                    stack.pop()
                    stack.append(("IF", m))
                elif op == "ENDIF":
                    self.match.setdefault(m, {})["endif"] = i
                    stack.pop()
                elif op == "ENDLOOP":
                    self.match[m] = {"endloop": i}
                    self.match[i] = {"loop": m}
                    stack.pop()
                else:
                    self.match[m] = {"endwhile": i}
                    self.match[i] = {"while": m}
                    stack.pop()
        for op, i in stack:
            errs.append((i + 1, "%s 没有 END" % op))
        if errs:
            return (False, errs[0][0], errs[0][1])
        self.labels = labels
        self.lines = lines
        return (True, 0, "")

    # ------------------- 数值/条件 -------------------
    def readSig(self, tok):
        tok = tok.strip()
        up = tok.upper()
        if up in ALIAS:
            z, i = ALIAS[up]
            return self.sim.img.zname_val(z, i)
        m = VAR_RE.match(tok)
        if not m:
            return None
        z, i = m.group(1).upper(), int(m.group(2))
        arr = getattr(self.sim.img, z, None)
        if arr is None or i >= len(arr):
            return None
        return arr[i]

    def evalExpr(self, s):
        """支持 常数/变量/+ - * / % ( )，整型截断"""
        s = s.strip()
        if not s:
            raise ValueError("空表达式")
        def repl(m):
            v = self.readSig(m.group(0))
            if v is None:
                raise ValueError("未知变量 %s" % m.group(0))
            return str(int(v))
        expr = re.sub(r"[A-Za-z_][A-Za-z0-9_]*", lambda m: (self.readSig_token(m)), s)
        expr = expr.replace("%", "%")
        if re.search(r"[A-Za-z_]", expr):
            raise ValueError("表达式里有多余内容")
        try:
            v = eval(expr, {"__builtins__": {}}, {})
        except ZeroDivisionError:
            raise ValueError("除零")
        return int(v.real) if isinstance(v, (float, complex)) else int(v)

    def readSig_token(self, m):
        tok = m.group(0)
        up = tok.upper()
        if up in ALIAS:
            z, i = ALIAS[up]
            return str(int(self.sim.img.zname_val(z, i)))
        mm = VAR_RE.match(tok)
        if not mm:
            raise ValueError("未知变量 %s" % tok)
        z, i = mm.group(1).upper(), int(mm.group(2))
        arr = getattr(self.sim.img, z, None)
        if arr is None or i >= len(arr):
            raise ValueError("变量越界 %s" % tok)
        return str(int(arr[i]))

    def condTrue(self, cond):
        m = COND_RE.match(cond)
        if not m:
            return self.evalExpr(cond) != 0
        lhs, op, rhs = m.group(1), m.group(2), m.group(3)
        l = self.readSig(lhs)
        if l is None:
            l = self.evalExpr(lhs)
        r = self.evalExpr(rhs)
        if op in ("=", "=="):
            return l == r
        if op == "!=":
            return l != r
        if op == ">":
            return l > r
        if op == "<":
            return l < r
        if op == ">=":
            return l >= r
        if op == "<=":
            return l <= r
        return False

    def writeSig(self, tok, val):
        tok = tok.strip().upper()
        if tok in ALIAS:
            z, i = ALIAS[tok]
            self.sim.img.set_sig(z, i, 1 if val else 0)
            return True
        m = VAR_RE.match(tok)
        if not m:
            return False
        z, i = m.group(1).upper(), int(m.group(2))
        arr = getattr(self.sim.img, z, None)
        if arr is None or i >= len(arr) or z == "IN":
            return False
        arr[i] = (1 if val else 0) if z == "OUT" else int(val)
        return True

    # ------------------- 执行 -------------------
    def start(self, name=""):
        sim = self.sim
        if not self.lines:
            return (False, "没有装载程序")
        if sim.arm.estop:
            return (False, "急停有效，先 ESTOP CLR")
        if sim.arm.alarm:
            return (False, "有报警(%s)" % sim.arm.alarmText)
        if not sim.arm.servo:
            return (False, "舵机未使能（先 SERVO 1）")
        if not sim.interlockOk():
            return (False, "PLC 联锁未满足")
        with self.lock:
            self.pc = 0
            self.st = "RUN"
            self.err = ""
            self.loopStack = []
            self.callStack = []
            self.cycleStop = False
            self.waitKind = "-"
            self.prgName = name or self.prgName
        return (True, "")

    def tick(self):
        if self.st not in ("RUN", "STEP"):
            return
        if self.waitKind != "-":                       # 等待中：只轮询，绝不重复执行副作用
            self.poll()
            return
        if self.pc >= len(self.lines):
            self.st = "DONE"
            return
        pc0 = self.pc
        line = self.lines[self.pc]
        try:
            self.execLine(line)
        except ValueError as e:
            self.err = str(e)
            self.st = "ERROR"
            self.sim.arm.setAlarm(22, str(e))
            self.sim.emit(241, str(e))
            return
        except Exception as e:                          # 执行器绝不能因为一条指令崩掉
            self.err = "SIM: %r" % (e,)
            self.st = "ERROR"
            self.sim.emit(241, self.err)
            return
        if self.st not in ("RUN", "STEP"):
            return
        if self.pc != pc0:
            return                                      # JMP/CALL/IF/ENDLOOP 已经改过 pc
        if self.waitKind != "-":
            return                                      # 进入等待（motion/dly/plc/pulseb/mb）
        self.advance()                                  # 同步完成的指令：SERVO/OUT/LET/MBREAD…

    def advance(self):
        if self.cycleStop and self.st in ("RUN",):
            self.st = "DONE"
            self.cycleStop = False
            return
        self.pc += 1
        if self.pc >= len(self.lines):
            self.st = "DONE"
        if self.singleStep:
            self.singleStep = False
            self.st = "HOLD"

    def poll(self):
        w = self.waitKind
        if w == "motion":
            if self.sim.arm.inPos():
                self.waitKind = "-"
                self.advance()
            elif self.sim.arm.estop:
                self.err = "急停中止程序"
                self.st = "ERROR"
        elif w == "dly":
            if time.time() - self.waitT0 >= self.waitTmo:
                self.waitKind = "-"
                self.advance()
        elif w == "plc":
            ok, cond = self._recheck()
            if ok and cond:
                if getattr(self, "autoClr", None):
                    self.writeSig(self.autoClr, 0)
                self.waitKind = "-"
                self.advance()
            elif cond is None:
                self.err = ok
                self.st = "ERROR"
            elif self.waitTmo and time.time() - self.waitT0 > self.waitTmo:
                self.timeout()
        elif w == "pulseb":
            if time.time() - self.waitT0 >= self.waitTmo:
                if getattr(self, "pulseArea", None):
                    self.sim.mbProgramWrite(self.pulseArea, self.pulseAddr, [0])   # MBPULSE：写回 0
                else:
                    self.writeSig(self.pulseTok, 0)                                 # PULSEB：清映像位
                self.waitKind = "-"
                self.advance()

    def _recheck(self):
        try:
            return (True, self.condTrue(self.waitCond))
        except ValueError as e:
            return (str(e), None)

    def timeout(self):
        act = self.sim.cfg["tch.waitbAction"]
        if self.waitErrLbl is not None and act in (0, 2):
            self.emitJump()
            return
        if act == 1:
            self.sim.emit(242, "等待 PLC 超时 → 忽略继续")
            self.waitKind = "-"
            self.advance()
            return
        if act == 3:
            self.sim.emit(242, "等待 PLC 超时 → 重试本行")
            self.waitT0 = time.time()
            return
        self.err = "等待 PLC 信号超时(第 %d 行)" % (self.pc + 1)
        self.st = "ERROR"
        self.sim.arm.setAlarm(22, self.err)
        self.sim.emit(243, self.err)

    def emitJump(self):
        self.sim.emit(242, "等待超时 → 跳 E 标签")
        self.waitKind = "-"
        self.pc = self.waitErrLbl
        self.st = "RUN"

    def wait(self, kind, cond=None, tmo=0.0, elbl=None):
        self.waitKind = kind
        self.waitCond = cond
        self.waitT0 = time.time()
        self.waitTmo = tmo
        self.waitErrLbl = elbl

    # ------------------- 单条指令 -------------------
    def execLine(self, line):
        t = line.split()
        b = 1 if re.match(r"^[-+]?\d+$", t[0]) else 0
        op = t[b].upper().rstrip(":")
        rest = t[b + 1:]
        arm = self.sim.arm
        kw = {}
        pos = []
        raw = list(rest)          # 原始 token：MBWRITE 的 V=… 数据列表要从这里取
        for x in rest:
            m = re.match(r"^[VTA](=|-)?(\d+)$", x, re.I)
            if m and m.group(1) is not None or (m and m.group(0)[0].upper() in "VTA" and m.group(0)[1:].isdigit()):
                kw[m.group(0)[0].upper()] = int(m.group(2))
            elif re.match(r"^[Ee]=?([A-Za-z_]\w*)$", x):
                nm = re.sub(r"^[Ee]=?", "", x).lower()
                if nm in self.labels:
                    kw["E"] = self.labels[nm]
            else:
                pos.append(x)
        self.autoClr = None

        if op in ("MOVEJ", "MOVJ", "MOVL", "MOVC", "MOVEP"):
            v = kw.get("V", 30)
            tgt = self.pointTargets(pos[0] if pos else "")
            if tgt is None:
                raise ValueError("找不到点位 %s" % (pos[0] if pos else ""))
            if op in ("MOVL", "MOVC", "MOVEP"):
                pose = self.poseOfAng(tgt)
                got = arm.ik(*pose)
                if got is None:
                    arm.setAlarm(4, "IK_FAIL")
                    raise ValueError("逆解失败(目标不可达)")
                tgt = list(tgt)
                bad = arm.limitsOk(tgt)
                if bad >= 0:
                    raise ValueError("MOVL 逆解后 J%d 超限" % (bad + 1))
            e = arm.startMove(tgt, v)
            if e:
                raise ValueError(e[1])
            self.wait("motion")
        elif op == "PULSEJ":
            us = [int(x) for x in pos[0].split(",")]
            while len(us) < N_AXIS:
                us.append(arm.us[len(us)])
            tgt = [arm.angFromUs(i, us[i]) for i in range(N_AXIS)]
            e = arm.startMove(tgt, kw.get("V", 40), kw.get("T", 0))
            if e:
                raise ValueError(e[1])
            self.wait("motion")
        elif op == "EXTFOLLOW":
            ch0, qty = 0, 4
            for i, x in enumerate(pos):
                if x.upper() == "SRC" and i + 1 < len(pos):
                    m = VAR_RE.match(pos[i + 1])
                    if m:
                        ch0 = int(m.group(2))
                if x.upper().startswith("QTY"):
                    qty = int(re.sub(r"\D", "", x) or 4)
            tgt = []
            for i in range(N_AXIS):
                v = self.sim.img.EXT[ch0 + i] if ch0 + i < WORDS else 0
                tgt.append(arm.angFromUs(i, int(self.sim.cfg["ext.base"] + v * self.sim.cfg["ext.scale"] / 1000)))
            e = arm.startMove(tgt, kw.get("V", 40), 0)
            if e:
                raise ValueError(e[1])
            if "T" in kw:
                self.wait("motion")
            else:
                self.waitKind = "-"
        elif op == "SPEED":
            self.sim.cfg["mov.speed"] = clamp(int(pos[0]), 1, 100)
            arm.globalSpeed = self.sim.cfg["mov.speed"]
        elif op == "ACCEL":
            self.sim.cfg["mov.accel"] = clamp(int(pos[0]), 1, 10)
            arm.accel = self.sim.cfg["mov.accel"]
        elif op == "GRIP":
            pct = clamp(int(pos[0]), 0, 100)
            us = int(self.sim.cfg["grip.closeUs"] + (self.sim.cfg["grip.openUs"] - self.sim.cfg["grip.closeUs"]) * pct / 100)
            tgt = [arm.ang[i] for i in range(N_AXIS)]
            tgt[N_AXIS - 1] = arm.angFromUs(N_AXIS - 1, us)
            e = arm.startMove(tgt, kw.get("V", 60), kw.get("T", 0))
            if e:
                raise ValueError(e[1])
            arm.gripPct = pct
            self.wait("motion")
        elif op == "HOME":
            e = arm.startMove(list(arm.homeAng), kw.get("V", 30))
            if e:
                raise ValueError(e[1])
            self.wait("motion")
        elif op == "SERVO":
            on = pos[0].upper() in ("ON", "1")
            if on:
                arm.servo = True
                arm.clearAlarm()
            else:
                arm.servo = False
                arm.moving = False
        elif op in ("WAITIN", "WAITAXIS"):
            if arm.inPos():
                return
            self.wait("plc", cond="1=1", tmo=(kw.get("T", 0) / 1000.0) if "T" in kw else 0.0)
            self.waitKind = "motion"
        elif op in ("DLY", "DWELL"):
            ms = kw.get("T", 0) or (int(pos[0]) if pos and pos[0].isdigit() else 0)
            self.wait("dly", tmo=ms / 1000.0)
        elif op in ("WAITB", "WAITW", "WAITBI", "MBWAIT"):
            cond = " ".join(pos)
            ok, res = (True, self.condTrue(cond))
            self.wait("plc", cond=cond, tmo=kw.get("T", 0) / 1000.0, elbl=kw.get("E"))
            if res:
                self.waitKind = "-"
                self.advance()
        elif op == "HSO":
            cond = pos[0]
            m = COND_RE.match(cond)
            if not m:
                raise ValueError("HSO 第一段要写成 OUT1=1")
            self.writeSig(m.group(1), 1 if self.evalExpr(m.group(3)) else 0)
            if m.group(1).upper() == "IN" or VAR_RE.match(m.group(1)).group(1).upper() == "IN":
                raise ValueError("HSO 不能写只读区")
            if len(pos) > 1:
                self.autoClr = m.group(1) if self.sim.cfg["tch.hsoAutoClr"] else None
                self.wait("plc", cond="%s=1" % pos[1], tmo=kw.get("T", 0) / 1000.0, elbl=kw.get("E"))
        elif op == "HSI":
            cond = pos[0]
            if self.condTrue(cond):
                if len(pos) > 1:
                    self.writeSig(pos[1], 1)
            else:
                self.wait("plc", cond=cond, tmo=kw.get("T", 0) / 1000.0, elbl=kw.get("E"))
        elif op in ("OUT", "OUTA"):
            if op == "OUT" and len(pos) >= 3 and pos[0].upper() in ("COIL", "HR", "IR", "DISC", "0X", "4X"):
                fc_addr = pos[0].upper(), pos[1]
                v = self.evalExpr(" ".join(pos[2:]))
                self.sim.mbProgramWrite(fc_addr[0], fc_addr[1], [v])
                return
            txt = " ".join(pos)
            m = COND_RE.match(txt)
            if not m:
                raise ValueError("OUT 要写成 X=Y")
            v = self.evalExpr(m.group(3))
            if not self.writeSig(m.group(1), v):
                raise ValueError("OUT 目标非法 %s" % m.group(1))
        elif op in ("SET", "CLR"):
            if not self.writeSig(pos[0], 1 if op == "SET" else 0):
                raise ValueError("未知信号 %s" % pos[0])
        elif op == "PULSEB":
            if not self.writeSig(pos[0], 1):
                raise ValueError("未知信号 %s" % pos[0])
            self.pulseTok = pos[0]
            self.wait("pulseb", tmo=kw.get("T", 100) / 1000.0)
        elif op in ("MBREAD", "MBRD"):
            area, addr, qty = pos[0].upper(), pos[1], int(pos[2]) if len(pos) > 2 else 1
            dest = "R0"
            if "TO" in [p.upper() for p in pos]:
                i = [p.upper() for p in pos].index("TO")
                dest = pos[i + 1]
            vals = self.sim.mbProgramRead(area, addr, qty)
            m = VAR_RE.match(dest)
            if not m:
                raise ValueError("TO 目标要字区")
            z, di = m.group(1).upper(), int(m.group(2))
            arr = getattr(self.sim.img, z)
            for i, v in enumerate(vals):
                if di + i < len(arr):
                    arr[di + i] = v
        elif op in ("MBWRITE", "MBWR"):
            area, addr = pos[0].upper(), pos[1]
            qty = int(pos[2]) if len(pos) > 2 and re.match(r"^\d+$", pos[2]) else 1
            if qty < 1 or qty > 16:
                raise ValueError("数量要 1..16（写法 MBWRITE HR 40040 2 V=1,2）")
            vals = []
            for p in raw[3:]:
                if p.upper().startswith("V"):
                    for x in re.sub(r"^[Vv]=?", "", p).split(","):
                        vals.append(self.evalExpr(x))
                else:
                    vals.append(self.evalExpr(p))
            while len(vals) < qty:
                vals.append(0)
            self.sim.mbProgramWrite(area, addr, vals[:qty])
        elif op == "MBPULSE":
            area, addr = pos[0].upper(), pos[1]
            self.sim.mbProgramWrite(area, addr, [1])
            self.pulseArea, self.pulseAddr = area, addr
            self.pulseTok = None                          # 走 PLC 地址复位，不是映像位
            self.wait("pulseb", tmo=kw.get("T", 100) / 1000.0)
        elif op == "MBRAW":
            fc, addr, qty = int(pos[0]), pos[1], int(pos[2])
            if not self.sim.cfg["tch.allowMbRaw"]:
                raise ValueError("MBRAW 已关闭")
            if fc in (1, 2, 3, 4):
                vals = self.sim.mbProgramReadByFc(fc, addr, qty)
                arr = getattr(self.sim.img, "R")
                for i, v in enumerate(vals):
                    if i < len(arr):
                        arr[i] = v
            else:
                vals = [self.evalExpr(x) for x in pos[3:3 + qty]] or [0]
                self.sim.mbProgramWriteByFc(fc, addr, vals)
        elif op == "LBL":
            return
        elif op == "JMP":
            self.goto(pos[0])
        elif op == "GOTO":
            self.goto(pos[0])
        elif op == "JMPIF":
            cond, lbl = " ".join(pos[:-1]), pos[-1]
            if self.condTrue(cond):
                self.goto(lbl)
            else:
                return
        elif op == "IF":
            cond = " ".join(pos)
            mp = self.match.get(self.pc, {})
            if not self.condTrue(cond):
                self.pc = mp.get("else", mp.get("endif", self.pc + 1))
                if self.pc == self.pc:
                    self.pc += 1
                return
            self.ifTail = mp
        elif op == "ELSE":
            mp = getattr(self, "ifTail", {})
            self.pc = mp.get("endif", self.pc + 1)
            return
        elif op == "ENDIF":
            return
        elif op in ("LOOP", "REPT"):
            n = self.evalExpr(" ".join(pos)) if pos and not pos[0].isdigit() else int(pos[0] if pos else 1)
            end = self.match.get(self.pc, {}).get("endloop", len(self.lines) - 1)
            if n <= 0:
                self.pc = end
                return
            self.loopStack.append([end, n])
            return
        elif op == "ENDLOOP":
            if not self.loopStack:
                raise ValueError("ENDLOOP 没有配对 LOOP")
            end, cnt = self.loopStack[-1]
            cnt -= 1
            if cnt > 0:
                self.loopStack[-1][1] = cnt
                self.pc = self.loopStack[-1][0] - 1
                self.advance()
                self.pc -= 1
                return
            self.loopStack.pop()
            return
        elif op == "WHILE":
            cond = " ".join(pos)
            end = self.match.get(self.pc, {}).get("endwhile", len(self.lines) - 1)
            if not self.condTrue(cond):
                self.pc = end
                return
            self.whileStart = self.pc
            return
        elif op == "ENDWHILE":
            self.pc = getattr(self, "whileStart", self.pc) - 1
            return
        elif op == "CALL":
            self.callStack.append(self.pc + 1)
            self.goto(pos[0])
        elif op == "RET":
            if not self.callStack:
                self.st = "DONE"
                return
            self.pc = self.callStack.pop() - 1
            return
        elif op in ("END", "STOPP"):
            self.st = "DONE"
            return
        elif op == "PAUSE":
            self.st = "HOLD"
            self.sim.emit(245, "程序 PAUSE（指令）")
            return
        elif op == "LET":
            txt = line.split(None, 1)[-1] if b == 0 else line.split(None, 2)[-1]
            if "=" not in txt:
                raise ValueError("LET 缺 =")
            lhs, rhs = txt.split("=", 1)
            if not self.writeSig(lhs.strip(), self.evalExpr(rhs)):
                raise ValueError("LET 目标非法 %s" % lhs)
        elif op in ("INC", "DEC"):
            v = self.readSig(pos[0])
            if v is None:
                raise ValueError("未知变量 %s" % pos[0])
            self.writeSig(pos[0], v + (1 if op == "INC" else -1))
        elif op == "CLRVAR":
            for i in range(WORDS):
                self.sim.img.R[i] = 0
        elif op == "LOG":
            self.sim.emit(240, " ".join(pos).replace('"', ""))
        elif op == "NOTE":
            self.sim.emit(240, " ".join(pos).replace('"', ""))
        elif op == "EVT":
            self.sim.emit(int(pos[0]) if pos and pos[0].isdigit() else 250, " ".join(pos[1:]) or "EVT")
        else:
            raise ValueError("未实现指令 %s" % op)

    def goto(self, tok):
        if tok.isdigit():
            target = int(tok) - 1
            # 行号 → 下标（示教程序里行号可能不连续，这里按"第 N 行"处理）
            if 0 <= target < len(self.lines):
                self.pc = target
                return
            raise ValueError("跳转行号超范围 %s" % tok)
        lbl = tok.lower()
        if lbl not in self.labels:
            raise ValueError("找不到标签 %s" % tok)
        self.pc = self.labels[lbl]

    def pointTargets(self, tok):
        i = self.sim.ptIndex(tok)
        if i < 0:
            return None
        us = self.sim.pts[i]["us"]
        return [self.sim.arm.angFromUs(k, us[k]) for k in range(N_AXIS)]

    def poseOfAng(self, ang):
        j1, j2, j3, j4 = [math.radians(x) for x in ang[:4]]
        a23 = j2 + j3
        phi = a23 + j4
        local = self.sim.arm.R + self.sim.arm.L1 * math.cos(j2) + self.sim.arm.L2 * math.cos(a23) + self.sim.arm.L3 * math.cos(phi)
        z = self.sim.arm.H + self.sim.arm.L1 * math.sin(j2) + self.sim.arm.L2 * math.sin(a23) + self.sim.arm.L3 * math.sin(phi)
        return (round(local * math.cos(j1), 1), round(local * math.sin(j1), 1), round(z, 1), round(math.degrees(phi), 1))

    def stateLine(self):
        line = self.lines[self.pc] if 0 <= self.pc < len(self.lines) else ""
        return {"st": self.st, "line": self.pc + 1 if self.st != "IDLE" else 0,
                "total": len(self.lines), "instr": line, "wait": self.waitKind if self.waitKind != "-" else "-",
                "err": self.err}


# ================================================================ 假臂 =======
class SimArm(object):
    def __init__(self, mb_mode="SLAVE", plc_ip="127.0.0.1", plc_port=502, quiet=False):
        self.arm = ArmModel()
        self.img = Image()
        self.teach = Teach(self)
        self.arm.jogPct = [100] * N_AXIS
        self.events = []
        self.evSeq = 0
        self.chans = {}          # chan_id → socket
        self.pendingEv = set()   # 待推送的事件序号
        self.pts = []
        for i in range(N_PT):
            self.pts.append({"name": "P%d" % (i + 1), "us": [1500] * N_AXIS, "v": 30, "used": 0, "note": ""})
        self.prgs = {}
        self.cfg = {
            "net.ip": "192.168.1.66", "net.gw": "192.168.1.1", "net.mask": "255.255.255.0",
            "net.dhcp": 0, "net.host": "abb5s3-sim", "net.portAcpRev": 0,
            "mb.mode": mb_mode, "mb.plcIp": plc_ip, "mb.plcPort": plc_port, "mb.unit": 1,
            "mb.period": 50, "mb.timeout": 300, "mb.retry": 2, "mb.comTimeout": 3000,
            "mb.mapInCoil": 0, "mb.mapOutCoil": 16, "mb.mapExtIr": 0, "mb.mapWHr": 0,
            "mb.mapRHr": 16, "mb.mapDi": 0,
            "mov.speed": 100, "mov.accel": 5, "mov.settle": 200, "mov.arrivalBit": 255,
            "mov.interlockBit": 255, "mov.ctrlMode": 0, "mov.servoOnBoot": 0,
            "kin.L1": 150.0, "kin.L2": 140.0, "kin.L3": 45.0, "kin.H": 95.0, "kin.R": 45.0,
            "kin.safeZ": 120.0, "kin.elbow": 1,
            "grip.closeUs": 900, "grip.openUs": 2100, "grip.isAxis5": 1,
            "tch.waitbAction": 0, "tch.hsoAutoClr": 1, "tch.allowMbRaw": 1, "tch.prgId": 0,
            "ext.base": 1500, "ext.scale": 1000,
        }
        for a in range(1, 6):
            self.cfg["ax%d.ch" % a] = CH_OF_AXIS[a - 1]
            self.cfg["ax%d.usMin" % a] = self.arm.usMin[a - 1]
            self.cfg["ax%d.usMax" % a] = self.arm.usMax[a - 1]
            self.cfg["ax%d.angMin" % a] = self.arm.lo[a - 1]
            self.cfg["ax%d.angMax" % a] = self.arm.hi[a - 1]
            self.cfg["ax%d.softLo" % a] = self.arm.lo[a - 1]
            self.cfg["ax%d.softHi" % a] = self.arm.hi[a - 1]
            self.cfg["ax%d.dir" % a] = self.arm.dirsign[a - 1]
            self.cfg["ax%d.speed" % a] = self.arm.speed[a - 1]
            self.cfg["ax%d.jog" % a] = self.arm.jogSpd[a - 1]
            self.cfg["ax%d.home" % a] = self.arm.homeAng[a - 1]
        self.tgt = [None] * 5
        self.tgtUs = [1500] * 5
        self.tgtCnt = [0] * 5
        self.tgtCart = [0.0, 0.0, 0.0, 0.0]
        self.tgtMoveMs = 500
        self.tgtDwell = 0
        self.wq = []
        self.quiet = quiet
        self.sn = "021122334401"
        self.monSubs = set()
        self.evSubs = set()
        self.tgtDirty = False
        self.coils = [0] * 256
        self.discrete = [0] * 64
        self.hr = [0] * 256
        self.ir = [0] * 256
        self.lastMbError = ""

    # ------------------------------------------------------------ 通用 -------
    def emit(self, code, text):
        self.evSeq += 1
        self.events.append({"seq": self.evSeq, "ms": int((time.time() - T0) * 1000), "level": code, "text": text})
        if len(self.events) > 200:
            self.events.pop(0)
        self.pendingEv.add(self.evSeq)
        if not self.quiet and code >= 240:
            print("  [EVT %d] %s" % (code, text))

    def interlockOk(self):
        b = int(self.cfg["mov.interlockBit"])
        return True if b >= MBits else bool(self.img.IN[b])

    def syncCfg(self):
        a = self.arm
        a.globalSpeed = int(self.cfg["mov.speed"])
        a.accel = int(self.cfg["mov.accel"])
        a.settleMs = int(self.cfg["mov.settle"])
        a.comTimeout = int(self.cfg["mb.comTimeout"])
        a.lo = [float(self.cfg["ax%d.angMin" % i]) for i in range(1, 6)]
        a.hi = [float(self.cfg["ax%d.angMax" % i]) for i in range(1, 6)]
        a.usMin = [int(self.cfg["ax%d.usMin" % i]) for i in range(1, 6)]
        a.usMax = [int(self.cfg["ax%d.usMax" % i]) for i in range(1, 6)]
        a.dirsign = [int(self.cfg["ax%d.dir" % i]) for i in range(1, 6)]
        a.speed = [float(self.cfg["ax%d.speed" % i]) for i in range(1, 6)]
        a.jogSpd = [float(self.cfg["ax%d.jog" % i]) for i in range(1, 6)]
        a.homeAng = [float(self.cfg["ax%d.home" % i]) for i in range(1, 6)]
        a.L1, a.L2, a.L3, a.H, a.R = (float(self.cfg["kin.L1"]), float(self.cfg["kin.L2"]), float(self.cfg["kin.L3"]),
                                      float(self.cfg["kin.H"]), float(self.cfg["kin.R"]))

    def ptIndex(self, tok):
        if not tok:
            return -1
        t = tok.strip()
        if t.isdigit():
            i = int(t) - 1
            return i if 0 <= i < N_PT else -1
        for i, p in enumerate(self.pts):
            if p["name"].lower() == t.lower():
                return i
        m = re.match(r"[Pp](\d+)$", t)
        if m:
            i = int(m.group(1)) - 1
            return i if 0 <= i < N_PT else -1
        return -1

    def zname_val(self, z, i):
        arr = getattr(self.img, z)
        return arr[i] if 0 <= i < len(arr) else 0

    def set_sig(self, z, i, v):
        arr = getattr(self.img, z)
        if 0 <= i < len(arr) and z != "IN":
            arr[i] = 1 if z == "OUT" and v else int(v)
            if z == "OUT" and v is not None:
                arr[i] = 1 if v else 0

    # ------------------------------------------------- PLC 数据搬运 ---------
    def mbProgramRead(self, area, addrTok, qty):
        fc = {"COIL": 1, "0X": 1, "DISC": 2, "1X": 2, "HR": 3, "4X": 3, "IR": 4, "INPUT": 4, "3X": 4}[area]
        return self.mbProgramReadByFc(fc, addrTok, qty)

    @staticmethod
    def _letter(fc):
        return {1: "C", 5: "C", 15: "C", 2: "D", 3: "H", 6: "H", 16: "H", 4: "I"}.get(fc, "H")

    def _zero(self, areaTok, addrTok):
        """习惯地址 → 0 基：40011→10、30005→4、10001→0、00021→20；Z 前缀表示已经是 0 基"""
        a = str(addrTok)
        if a.upper().startswith("Z"):
            return int(a[1:], 0)
        v = int(a, 0)
        k = str(areaTok)[0].upper()
        base = {"H": 40001, "I": 30001, "D": 10001, "C": 1}.get(k, 1)
        return max(0, v - base) if v >= base else v

    def mbProgramReadByFc(self, fc, addrTok, qty):
        mode = str(self.cfg["mb.mode"]).upper()
        if mode == "ARM":
            return self._plcRoundTrip(fc, self._zero(self._letter(fc), addrTok), qty)
        if mode in ("HOST", "OFF", "SLAVE"):
            a0 = self._zero(self._letter(fc), addrTok)
            got = self._imageFromFc(fc, a0, qty)
            if got is not None:
                return got
            return self._localStore(fc, a0, qty)
        return [0] * qty

    def mbProgramWrite(self, area, addrTok, vals):
        fc = {"COIL": 5, "0X": 5, "DISC": 5, "1X": 5, "HR": 6, "4X": 6, "IR": 6, "INPUT": 6, "3X": 6}[area]
        return self.mbProgramWriteByFc(fc, addrTok, vals)

    def mbProgramWriteByFc(self, fc, addrTok, vals):
        mode = str(self.cfg["mb.mode"]).upper()
        addr = self._zero(self._letter(fc), addrTok)
        if mode == "ARM":
            return self._plcRoundTripW(fc, addr, vals)
        mapped = self._imageToFc(fc, addr, vals)
        if mapped:
            return True
        if mode == "HOST":
            self.img.wq.append({"fc": fc, "addr": addr, "vals": list(vals)})
            return True
        self._writeLocal(fc, addr, vals)
        return True

    def _mapped(self, fc, addr):
        """按 cfg 映射找出映像位置，返回 (zonename, start) 或 None"""
        pairs = [(1, int(self.cfg["mb.mapInCoil"]), "IN", MBits),
                 (3, int(self.cfg["mb.mapWHr"]), "W", WORDS),
                 (4, int(self.cfg["mb.mapExtIr"]), "EXT", WORDS)]
        for f, base, z, n in pairs:
            if fc == f and base >= 0 and base <= addr < base + n:
                return (z, addr - base)
        for f, base, z, n in [(2, int(self.cfg["mb.mapDi"]), "IN", 8)]:
            if fc == f and base >= 0 and base <= addr < base + n:
                return (z, addr - base + 16)
        return None

    def _imageFromFc(self, fc, addr, qty):
        m = self._mapped(fc, addr)
        if not m:
            return None
        z, s = m
        arr = getattr(self.img, z)
        return [arr[s + i] if s + i < len(arr) else 0 for i in range(qty)]

    def _imageToFc(self, fc, addr, vals):
        """(fc, 0 基地址) 命中 MBCFG MAP → 写进映像；否则 False（调用者落本地存储）"""
        tables = (("mb.mapOutCoil", "OUT", MBits, (5, 15)),
                  ("mb.mapRHr", "R", WORDS, (6, 16)),
                  ("mb.mapInCoil", "IN", MBits, (1, 5, 15)),
                  ("mb.mapWHr", "W", WORDS, (3, 6, 16)),
                  ("mb.mapExtIr", "EXT", WORDS, (4,)))
        for key, z, n, fcs in tables:
            base = int(self.cfg[key])
            if base < 0 or fc not in fcs:
                continue
            if base <= addr < base + n:
                arr = getattr(self.img, z)
                for i, v in enumerate(vals):
                    if addr - base + i < len(arr):
                        arr[addr - base + i] = (1 if v else 0) if z in ("IN", "OUT") else int(v)
                return True
        return False

    def _localStore(self, fc, addr, qty):
        if fc in (1, 5, 15):
            return [self.coils[addr + i] & 1 if addr + i < 256 else 0 for i in range(qty)]
        if fc in (2,):
            return [self.discrete[addr + i] if addr + i < 64 else 0 for i in range(qty)]
        if fc in (3, 6, 16):
            return [self.hr[addr + i] & 0xFFFF if addr + i < 256 else 0 for i in range(qty)]
        return [self.ir[addr + i] & 0xFFFF if addr + i < 256 else 0 for i in range(qty)]

    def _writeLocal(self, fc, addr, vals):
        if fc in (1, 5, 15):
            for i, v in enumerate(vals):
                if addr + i < 256:
                    self.coils[addr + i] = 1 if v else 0
                    self.onCoilWrite(addr + i, bool(v))
        elif fc in (3, 6, 16):
            for i, v in enumerate(vals):
                if addr + i < 256:
                    self.hr[addr + i] = int(v) & 0xFFFF
                    self.onHrWrite(addr + i, int(v) & 0xFFFF)

    # -------- ARM 模式：真去连 PLC 做主站 --------
    def _plc(self):
        if getattr(self, "_plcSock", None):
            return self._plcSock
        s = None
        try:
            s = socket.create_connection((str(self.cfg["mb.plcIp"]), int(self.cfg["mb.plcPort"])),
                                         timeout=0.5)
            s.settimeout(float(self.cfg["mb.timeout"]) / 1000.0)
            self._plcSock = s
            self._tid = 0
            self.emit(251, "已连接 PLC %s:%s" % (self.cfg["mb.plcIp"], self.cfg["mb.plcPort"]))
        except OSError as e:
            self.lastMbError = "PLC 连不上: %s" % e
            self._plcSock = None
        return s

    def _plcRoundTrip(self, fc, addr, qty):      # addr: 0 基
        vals = self._plcTxRx(fc, addr, qty, None)
        if vals is None:
            raise ValueError(self.lastMbError or "MB 超时/断链")
        m = self._mapped(fc, addr)
        if m:
            z, s = m
            arr = getattr(self.img, z)
            for i, v in enumerate(vals):
                if s + i < len(arr):
                    arr[s + i] = (1 if v else 0) if z in ("IN", "OUT") else int(v)
        self.img.tSync = time.time()
        return vals

    def _plcRoundTripW(self, fc, addr, vals):
        if self._plcTxRx(fc, addr, len(vals), vals) is None:
            raise ValueError(self.lastMbError or "MB 写失败")
        self.img.tSync = time.time()
        return True

    def _plcTxRx(self, fc, addr, qty, vals):
        s = self._plc()
        if not s:
            return None
        self._tid = getattr(self, "_tid", 0) + 1
        if fc in (1, 2, 3, 4):
            pdu = struct.pack(">BHH", fc, addr, qty)
        elif fc == 5:
            pdu = struct.pack(">BHH", fc, addr, 0xFF00 if vals[0] else 0)
        elif fc == 6:
            pdu = struct.pack(">BHH", fc, addr, int(vals[0]) & 0xFFFF)
        elif fc == 15:
            nb = (qty + 7) // 8
            packed = bytearray(nb)
            for i, v in enumerate(vals):
                if v:
                    packed[i >> 3] |= 1 << (i & 7)
            pdu = struct.pack(">BHHB", fc, addr, qty, nb) + bytes(packed)
        else:
            data = b"".join(struct.pack(">H", int(v) & 0xFFFF) for v in vals)
            pdu = struct.pack(">BHHB", fc, addr, qty, len(data)) + data
        adu = struct.pack(">HHHB", self._tid, 0, len(pdu) + 1, int(self.cfg["mb.unit"])) + pdu
        try:
            s.sendall(adu)
            head = self._recvN(s, 8)
            if not head:
                raise OSError("无应答")
            _, _, ln, _, rcvFc = struct.unpack(">HHHBB", head)
            body = self._recvN(s, ln - 2)
            if rcvFc & 0x80:
                raise ValueError("MB 异常 %02X" % (body[0] if body else 0))
            if fc in (1, 2):
                nb = body[0]
                return [(body[1 + (i >> 3)] >> (i & 7)) & 1 for i in range(qty)]
            if fc in (3, 4):
                return [struct.unpack(">H", body[1 + 2 * i:3 + 2 * i])[0] for i in range(qty)]
            return [0] * 0
        except (OSError, ValueError, struct.error) as e:
            self.lastMbError = str(e)
            try:
                s.close()
            except OSError:
                pass
            self._plcSock = None
            return None

    @staticmethod
    def _recvN(s, n):
        buf = b""
        while len(buf) < n:
            c = s.recv(n - len(buf))
            if not c:
                return None
            buf += c
        return buf

    # -------- 从站侧：命令线圈 / 控制区副作用 --------
    def onCoilWrite(self, bit, val):
        if not val:
            if 10 <= bit < 20:
                a = (bit - 10) % 5
                self.jogAxis(a + 1, 0)
            return
        if bit == 0:
            self.arm.servo = True
        elif bit == 1:
            self.teach.start()
        elif bit == 2:
            self.teach.st = "HOLD"
        elif bit == 3:
            self.arm.tripEstop()
            self.teach.st = "ERROR"
        elif bit == 4:
            self.arm.clearEstop()
        elif bit == 5:
            self.arm.startMove(list(self.arm.homeAng), 30)
        elif bit == 6:
            self.teach.singleStep = True
            self.teach.st = "RUN"
        elif bit == 9:
            self.arm.clearAlarm()
        elif 10 <= bit < 20:
            self.jogAxis((bit - 10) % 5 + 1, 1 if bit < 15 else -1)
        elif 100 <= bit < 132:
            self.img.IN[bit - 100] = 1
        elif 200 <= bit < 232:
            self.img.OUT[bit - 200] = 1

    def jogAxis(self, ax1, d):
        a = self.arm
        if not a.servo or a.estop:
            return
        a.jog = [0] * N_AXIS
        if d:
            a.jog[ax1 - 1] = d
            a.jogPct[ax1 - 1] = int(self.hr[4]) or 30
            a.jogDeadline = time.time() + 0.6

    def onHrWrite(self, idx, v):
        if idx == 0:
            self.onMbCommand(v, self.hr[1])
        elif idx == 2:
            self.cfg["mov.ctrlMode"] = v
            self.tgtDirty = True
        elif idx == 3:
            self.cfg["mov.speed"] = clamp(v, 1, 100)
            self.arm.globalSpeed = self.cfg["mov.speed"]
        elif idx == 5:
            self.cfg["mov.accel"] = clamp(v, 1, 10)
        elif idx == 6:
            self.cfg["tch.prgId"] = v
        elif 9 <= idx < 14:
            self.tgt[idx - 9] = self._s16(v) / 10.0        # 40010.. 是有符号 0.1°
            self.tgtDirty = True
        elif 14 <= idx < 19:
            self.tgtUs[idx - 14] = v
            self.tgtDirty = True
        elif 19 <= idx < 24:
            self.tgtCnt[idx - 19] = v
            self.tgtDirty = True
        elif idx == 24:
            self.tgtMoveMs = v
        elif idx == 25:
            self.tgtDwell = v
        elif 29 <= idx < 33:
            self.tgtCart[idx - 29] = self._s16(v) / 10.0   # 40030.. 有符号 0.1mm/0.1°
            self.tgtDirty = True
        elif 39 <= idx < 55:
            self.img.W[idx - 39] = self._s16(v)
        elif 55 <= idx < 71:
            self.img.R[idx - 55] = self._s16(v)
        elif 71 <= idx < 87:
            self.img.U[idx - 71] = self._s16(v)

    @staticmethod
    def _s16(v):
        return v - 65536 if v > 32767 else v

    def onMbCommand(self, cmd, arg):
        if cmd == 1:
            self.teach.start()
        elif cmd == 2:
            self.teach.st = "HOLD"
        elif cmd == 3:
            if self.teach.st == "HOLD":
                self.teach.st = "RUN"
        elif cmd == 4:
            self.teach.st = "DONE"
        elif cmd == 5:
            self.arm.startMove(list(self.arm.homeAng), arg or 30)
        elif cmd == 6:
            self.teach.singleStep = True
        elif cmd == 8:
            self.teach.cycleStop = True

    def applyDirect(self):
        if not self.tgtDirty:
            return
        self.tgtDirty = False
        if self.teach.st in ("RUN", "STEP"):
            return
        m = int(self.cfg["mov.ctrlMode"])
        if m == 1:
            self.arm.startMove(list(self.tgt), 100)
        elif m == 2:
            self.arm.startMove([self.arm.angFromUs(i, self.tgtUs[i]) for i in range(N_AXIS)], 100)
        elif m == 3:
            self.arm.startMove([self.arm.angFromUs(i, int(500 + self.tgtCnt[i] * 20000.0 / 4096 / 10)) for i in range(N_AXIS)], 100)
        elif m == 4:
            g = self.arm.ik(*self.tgtCart)
            if g:
                t = list(g)
                t[4] = self.arm.ang[4]
                self.arm.startMove(t, 100)
        elif m == 5:
            self.arm.startMove([self.arm.angFromUs(i, int(self.cfg["ext.base"])) for i in range(N_AXIS)], 100)

    def step_plc_master(self):
        """MB_MODE=ARM：按 mb.period 周期搬运 PLC 数据（与固件 mbMasterTick 同语义）"""
        c = self.cfg
        if str(c["mb.mode"]).upper() != "ARM":
            return
        now = time.time()
        if now - getattr(self, "_nextPoll", 0.0) < float(c["mb.period"]) / 1000.0:
            return
        self._nextPoll = now + float(c["mb.period"]) / 1000.0
        img = self.img
        try:
            if int(c["mb.mapInCoil"]) >= 0:
                v = self._plcRoundTrip(1, int(c["mb.mapInCoil"]), MBits)
                if v is not None:
                    for i, x in enumerate(v):
                        img.IN[i] = 1 if x else 0
            if int(c["mb.mapExtIr"]) >= 0:
                v = self._plcRoundTrip(4, int(c["mb.mapExtIr"]), WORDS)
                if v is not None:
                    img.EXT = [int(x) for x in v]
            if int(c["mb.mapWHr"]) >= 0:
                v = self._plcRoundTrip(3, int(c["mb.mapWHr"]), WORDS)
                if v is not None:
                    img.W = [self._s16(int(x)) for x in v]
            if int(c["mb.mapOutCoil"]) >= 0:
                self._plcRoundTripW(15, int(c["mb.mapOutCoil"]), [x & 1 for x in img.OUT])
            if int(c["mb.mapRHr"]) >= 0:
                self._plcRoundTripW(16, int(c["mb.mapRHr"]), [int(x) & 0xFFFF for x in img.R])
            self.lastMbError = ""
        except ValueError as e:
            self.lastMbError = str(e)

    # -------- 状态镜像到 IR / DI --------
    def refreshStatus(self):
        a = self.arm
        st = {"IDLE": 0, "RUN": 1, "HOLD": 2, "STEP": 3, "HOMING": 4, "ESTOP": 5, "ALARM": 6}.get(teachRun(a, self.teach), 0)
        bm = (1 if a.servo else 0) | (4 if self.interlockOk() else 0) | (8 if self.teach.waitKind in ("plc",) else 0) | (16 if a.inPos() else 0)
        pose = a.pose()
        ir = [st, bm, a.alarm, self.teach.pc + 1 if self.teach.st != "IDLE" else 0, len(self.teach.lines),
              int(a.moveT / max(a.moveDur, 1e-6) * 100) if a.moving else 100]
        ir += [int(round(x * 10)) & 0xFFFF for x in a.ang]          # 30007..11 实际角
        ir += [int(round(x * 10)) & 0xFFFF for x in a.tgt]          # 30012..16 目标角
        ir += [a.usFromAng(i, a.ang[i]) for i in range(N_AXIS)]     # 30017..21 输出脉宽
        ir += [int(round(pose[0] * 10)) & 0xFFFF, int(round(pose[1] * 10)) & 0xFFFF,
               int(round(pose[2] * 10)) & 0xFFFF, int(round(pose[3] * 10)) & 0xFFFF]
        low = 0
        for i in range(16):
            low |= (self.img.IN[i] & 1) << i
        ir += [low & 0xFFFF, (low >> 16) & 0xFFFF]
        hi = 0
        for i in range(16):
            hi |= (self.img.OUT[i] & 1) << i
        ir += [hi & 0xFFFF, (hi >> 16) & 0xFFFF]
        up = int(time.time() - T0)
        ir += [up & 0xFFFF, (up >> 16) & 0xFFFF, 0, self.img.ageMs() & 0xFFFF]
        ir += [0, 0, int(self.cfg["mov.speed"]), 100, 100, 0x0100, 0]
        for i, v in enumerate(ir[:64]):
            self.ir[i] = v & 0xFFFF
        for i in range(WORDS):
            self.ir[40 + i] = self.img.EXT[i] & 0xFFFF
            self.ir[56 + i] = self.img.W[i] & 0xFFFF
            self.ir[72 + i] = self.img.R[i] & 0xFFFF
        for i in range(40):
            self.hr[99 + i] = self.ir[i]
        d = [True, a.servo, a.moving, a.inPos(), self.teach.waitKind == "plc", bool(a.alarm), a.estop,
             str(self.cfg["mb.mode"]).upper() == "ARM"]
        for i, v in enumerate(d):
            self.discrete[i] = 1 if v else 0
        for i in range(N_AXIS):
            self.discrete[18 + i] = 1 if (abs(a.ang[i] - a.lo[i]) < 0.5 or abs(a.ang[i] - a.hi[i]) < 0.5) else 0


def pushPending(sim):
    """把 MON/EVT 订阅者该收的行发出去（与固件 acpTick 的 TST/EVT 推送等价）"""
    now = time.time()
    if sim.monSubs and now - getattr(sim, "_monT", 0) >= 0.1:
        sim._monT = now
        try:
            line = sim.disp_ref_line()
        except Exception:
            line = None
        if line:
            for ch in list(sim.monSubs):
                s = sim.chans.get(ch)
                try:
                    if s:
                        s.sendall((line + "\r\n").encode())
                except OSError:
                    sim.monSubs.discard(ch)
    if sim.evSubs and sim.pendingEv:
        for e in list(sim.events):
            if e["seq"] in sim.pendingEv:
                txt = "EVT %d %d %s\r\n" % (e["seq"], e["level"], e["text"])
                for ch in list(sim.evSubs):
                    s = sim.chans.get(ch)
                    if s is None:
                        sim.evSubs.discard(ch)
                        continue
                    try:
                        s.sendall(txt.encode())
                    except OSError:
                        sim.evSubs.discard(ch)
                sim.pendingEv.discard(e["seq"])


def teachRun(arm, teach):
    if arm.estop:
        return "ESTOP"
    if teach.st == "ERROR" or arm.alarm:
        return "ALARM"
    return {"IDLE": "IDLE", "DONE": "IDLE", "HOLD": "HOLD", "ERROR": "ALARM"}.get(teach.st, "RUN")


T0 = time.time()


# ============================================================== ACP 命令 ======
def kvNum(tok, prefix):
    m = re.match(r"^%s=?(-?\d+)$" % prefix, tok, re.I)
    return int(m.group(1)) if m else None


class Dispatcher(object):
    """把一行 ACP 变成应答行列表。语义严格照 docs/02。"""

    def __init__(self, sim):
        self.sim = sim
        sim.dispatcher = self                      # pushPending() 用 sta() 生成 TST 行
        sim.disp_ref_line = lambda: self.sta().replace("STA ", "TST ", 1)

    # ---------- 输出小工具 ----------
    def sta(self):
        a, t, s = self.sim.arm, self.sim.teach, self.sim
        img = s.img
        di = "".join(str(x & 1) for x in img.IN)
        do = "".join(str(x & 1) for x in img.OUT)
        pose = a.pose()
        return ("STA run=%s servo=%d mode=%s alarm=%d line=%d/%d prg=%s pct=%d "
                "j=%.1f,%.1f,%.1f,%.1f,%.1f cart=%.1f,%.1f,%.1f,%.1f us=%d,%d,%d,%d,%d "
                "t=%d wdog=%d plcAge=%d di=%s do=%s" % (
                    teachRun(a, t), 1 if a.servo else 0, "AUTO" if int(s.cfg["mov.ctrlMode"]) else "MANUAL",
                    a.alarm, t.pc + 1 if t.st != "IDLE" else 0, len(t.lines), t.prgName or "-",
                    int(a.moveT / max(a.moveDur, 1e-6) * 100) if a.moving else 0,
                    a.ang[0], a.ang[1], a.ang[2], a.ang[3], a.ang[4],
                    pose[0], pose[1], pose[2], pose[3],
                    a.us[0], a.us[1], a.us[2], a.us[3], a.us[4],
                    int((time.time() - T0) * 1000),
                    int(max(0, a.comTimeout / 1000.0 - (time.time() - a.lastAct)) * 1000) if a.comTimeout else -1,
                    img.ageMs(), di, do))

    def mbCfgLines(self):
        s, c = self.sim, self.sim.cfg
        img = s.img
        return ["MBCFG mode=%s plc=%s port=%s period=%s timeout=%s unit=%s com=%s" % (
                    c["mb.mode"], c["mb.plcIp"], c["mb.plcPort"], c["mb.period"], c["mb.timeout"], c["mb.unit"], c["mb.comTimeout"]),
                "MBCFG conn=%s err=%d age=%d pend=%d mapVer=%d" % (
                    "UP" if img.tSync else "DOWN", len(img.wq), img.ageMs(), len(img.wq), img.mapVer),
                "MBCFG map=IN:COIL%s|OUT:COIL%s|EXT:IR%s|W:HR%s|R:HR%s|DI:DISC%s" % (
                    c["mb.mapInCoil"], c["mb.mapOutCoil"], c["mb.mapExtIr"], c["mb.mapWHr"], c["mb.mapRHr"], c["mb.mapDi"])]

    def needLines(self):
        c, n = self.sim.cfg, []
        if int(c["mb.mapInCoil"]) >= 0:
            n.append("|PUSH IN 0 %d FC1 COIL Z%d" % (MBits, c["mb.mapInCoil"]))
        if int(c["mb.mapExtIr"]) >= 0:
            n.append("|PUSH EXT 0 %d FC4 IR Z%d" % (WORDS, c["mb.mapExtIr"]))
        if int(c["mb.mapWHr"]) >= 0:
            n.append("|PUSH W 0 %d FC3 HR Z%d" % (WORDS, c["mb.mapWHr"]))
        if int(c["mb.mapOutCoil"]) >= 0:
            n.append("|PULL OUT 0 %d FC15 COIL Z%d" % (MBits, c["mb.mapOutCoil"]))
        if int(c["mb.mapRHr"]) >= 0:
            n.append("|PULL R 0 %d FC16 HR Z%d" % (WORDS, c["mb.mapRHr"]))
        return ["NEED n=%d %s" % (len(n), "".join(n))]

    def cfgLines(self, key=None):
        out = []
        items = [k for k in self.sim.cfg if key is None or k == key]
        for k in sorted(items):
            v = self.sim.cfg[k]
            out.append("CFGK %s %s |%s" % (k, v, CFG_HELP.get(k, "")))
        return out

    # ---------- 主分发 ----------
    def run(self, line, chan=None):
        self.chan = chan
        s = self.sim
        a = s.arm
        line = line.strip()
        if not line:
            return []
        a.lastAct = time.time()
        chan = self.chan
        t = line.split()
        c0 = t[0].upper()
        try:
            return self._d(c0, t, line, chan)
        except ValueError as e:
            return ["ERR 90 %s" % e]
        except Exception as e:                                   # 仿真器绝不静默崩
            return ["ERR 90 SIM 内部错误: %r" % (e,)]

    def _d(self, c0, t, line, chan=None):
        s, a, img, tc = self.sim, self.sim.arm, self.sim.img, self.sim.teach
        P = lambda i: t[i] if i < len(t) else ""
        N = lambda i, d=0: int(float(P(i))) if P(i) and re.match(r"^[-+]?\d", P(i)) else d
        F = lambda i, d=0.0: float(P(i)) if P(i) else d

        if c0 in ("HELLO", "VER", "INFO"):
            return ["INFO arm=ABB5S3 ver=%s sn=%s build=sim mode=%s link=UP fw=%s" % (VER, s.sn, str(s.cfg["mb.mode"]).upper(), VER), "OK"]
        if c0 == "NET":
            return ["NET ip=%s gw=%s mask=%s dhcp=%s link=UP spi=sim ws=%d" % (
                s.cfg["net.ip"], s.cfg["net.gw"], s.cfg["net.mask"], "ON" if s.cfg["net.dhcp"] else "OFF", len(s.monSubs)), "OK"]
        if c0 in ("STA", "STATUS"):
            return [self.sta(), "OK"]
        if c0 == "MON":
            if P(1).upper() == "STOP":
                s.monSubs.discard(chan or 0)
            else:
                s.monSubs.add(chan or 0)
            return ["OK"]
        if c0 == "EVT":
            if P(1).upper() == "OFF":
                s.evSubs.discard(chan or 0)
            else:
                s.evSubs.add(chan or 0)
                s.pendingEv.add(s.evSeq)                # 立刻补发最近一条，方便确认链路
            return ["OK"]
        if c0 == "PING":
            return ["OK"]
        if c0 == "HELP":
            return ["HELLO NET STA MON EVT PING REBOOT WDT",
                    "SERVO ESTOP MODE SPEED ACCEL JOG JNT POS GRIP HOME ALARM LOG",
                    "PT LIST|GET|SAVE|SET|DEL|CLR|NOTE",
                    "PRG LIST|GET|BEGIN|COMMIT|ABORT|LOAD|RUN|PAUSE|RESUME|STOP|STEP|STATE|NEW|DEL",
                    "MBCFG [MODE|PLC|PERIOD|TIMEOUT|RETRY|UNIT|MAP]  MBRD MBWR",
                    "PLC NEED|PUSH|PULL|WQ|STAT|RESET   SIG [GET|名=值]",
                    "CFG [key [value]] SAVE FACTORY CALIB AXIS DH", "OK"]
        if c0 == "REBOOT":
            return ["OK"]
        if c0 == "WDT":
            a.comTimeout = N(1, 3000) * 1000
            s.cfg["mb.comTimeout"] = N(1, 3000)
            return ["OK"]

        # ---------------- 运动 ----------------
        if c0 == "SERVO":
            on = P(1) not in ("0", "OFF")
            if on and (a.estop or not s.interlockOk()):
                return ["ERR 20 急停有效" if a.estop else "ERR 10 PLC 联锁未满足"]
            a.servo = bool(on)
            if on:
                a.clearAlarm()
            return ["OK"]
        if c0 == "ESTOP":
            if P(1).upper() == "CLR":
                a.clearEstop()
                return ["OK"]
            a.tripEstop()
            tc.st = "ERROR"
            tc.err = "急停"
            s.emit(201, "ESTOP")
            return ["OK"]
        if c0 == "MODE":
            s.cfg["mov.ctrlMode"] = 1 if P(1).upper() == "AUTO" else 0
            return ["OK"]
        if c0 == "SPEED":
            s.cfg["mov.speed"] = clamp(N(1, 50), 1, 100)
            a.globalSpeed = s.cfg["mov.speed"]
            return ["OK"]
        if c0 == "ACCEL":
            s.cfg["mov.accel"] = clamp(N(1, 5), 1, 10)
            a.accel = s.cfg["mov.accel"]
            return ["OK"]
        if c0 == "JOG":
            ax, d = N(1), clamp(N(2), -1, 1)
            if not 1 <= ax <= N_AXIS:
                return ["ERR 90 轴号 1..5"]
            if not a.servo:
                return ["ERR 60 舵机未使能"]
            a.jog = [0] * N_AXIS
            if d:
                a.jog[ax - 1] = d
                a.jogPct[ax - 1] = N(3, 100)
                a.jogDeadline = time.time() + 0.6
            else:
                a.idleSince = time.time()
            return ["OK"]
        if c0 in ("JNT", "MOVEJ"):
            vals = P(1).split(",")
            cur = list(a.ang)
            tgt = []
            for i in range(N_AXIS):
                v = vals[i] if i < len(vals) else "-"
                tgt.append(cur[i] if v in ("-", "", "*") else float(v))
            e = a.startMove(tgt, N(2, 0) or 40)
            return ["OK"] if not e else ["ERR %d %s" % e]
        if c0 in ("POS", "MOVEL"):
            g = a.ik(F(1), F(2), F(3), F(4))
            if g is None:
                a.setAlarm(4, "IK_FAIL")
                return ["ERR 21 逆解失败：目标不在工作空间"]
            t5 = list(g)
            t5[4] = a.ang[4]
            e = a.startMove(t5, N(5, 30))
            return ["OK"] if not e else ["ERR %d %s" % e]
        if c0 == "GRIP":
            if P(1).upper() == "CLR":
                return ["GRIP state=%s pct=%d" % ("OPEN" if a.gripPct > 50 else "CLOSE", a.gripPct), "OK"]
            pct = clamp(N(1), 0, 100)
            us = int(s.cfg["grip.closeUs"] + (s.cfg["grip.openUs"] - s.cfg["grip.closeUs"]) * pct / 100)
            tgt = list(a.ang)
            tgt[N_AXIS - 1] = a.angFromUs(N_AXIS - 1, us)
            e = a.startMove(tgt, N(2, 60))
            a.gripPct = pct
            return ["OK"] if not e else ["ERR %d %s" % e]
        if c0 == "HOME":
            e = a.startMove(list(a.homeAng), N(1, 30))
            return ["OK"] if not e else ["ERR 60 回零被拒绝"]
        if c0 == "ALARM":
            if P(1).upper() == "CLR":
                a.clearAlarm()
                return ["OK"]
            return (["ALARM code=%d text=%s" % (a.alarm, a.alarmText)] if a.alarm else ["ALARM none"]) + ["OK"]
        if c0 == "LOG":
            n = min(N(1, 10), len(s.events))
            out = ["LOGT %d %d %d %s" % (e["seq"], e["ms"], e["level"], e["text"]) for e in s.events[-n:]]
            return out + ["OK"]

        # ---------------- 点位 ----------------
        if c0 == "PT":
            sub = P(1).upper()
            names = [p["name"] for p in s.pts if p["used"]]
            if sub == "LIST":
                return ["PTN n=%d names=%s" % (len(names), ",".join(names) or "-"), "OK"]
            if sub == "GET":
                i = s.ptIndex(P(2))
                if i < 0:
                    return ["ERR 32 点位不存在"]
                p = s.pts[i]
                ang = [a.angFromUs(k, p["us"][k]) for k in range(N_AXIS)]
                return ["PT %s=%s us=%s v=%d note=%s" % (
                    p["name"], ",".join("%.1f" % x for x in ang), ",".join(str(x) for x in p["us"]), p["v"], p["note"] or ""), "OK"]
            if sub in ("SAVE", "SET"):
                nm = P(2)
                i = s.ptIndex(nm)
                if i < 0:
                    free = [k for k, p in enumerate(s.pts) if not p["used"]]
                    if not free:
                        return ["ERR 32 点位区已满(32)"]
                    i = free[0]
                    if nm:
                        if any(p["used"] and p["name"].lower() == nm.lower() for p in s.pts):
                            return ["ERR 32 点位重名"]
                        s.pts[i]["name"] = nm[:12]
                if sub == "SET" and P(3):
                    cur = list(a.ang)
                    vals = P(3).split(",")
                    tgt = [cur[k] if (k >= len(vals) or vals[k] in ("-", "")) else float(vals[k]) for k in range(N_AXIS)]
                    s.pts[i]["us"] = [a.usFromAng(k, tgt[k]) for k in range(N_AXIS)]
                    s.pts[i]["v"] = N(4, 30)
                else:
                    s.pts[i]["us"] = list(a.us)
                s.pts[i]["used"] = 1
                return ["OK name=%s idx=%d" % (s.pts[i]["name"], i + 1)]
            if sub == "DEL":
                i = s.ptIndex(P(2))
                if i < 0:
                    return ["ERR 32 点位不存在"]
                s.pts[i] = {"name": "P%d" % (i + 1), "us": [1500] * N_AXIS, "v": 30, "used": 0, "note": ""}
                return ["OK"]
            if sub == "CLR":
                for i in range(N_PT):
                    s.pts[i] = {"name": "P%d" % (i + 1), "us": [1500] * N_AXIS, "v": 30, "used": 0, "note": ""}
                return ["OK"]
            if sub == "NOTE":
                i = s.ptIndex(P(2))
                if i < 0:
                    return ["ERR 32 点位不存在"]
                s.pts[i]["note"] = line.split(None, 3)[3] if len(line.split(None, 3)) > 3 else ""
                return ["OK"]
            return ["ERR 90 PT LIST|GET|SAVE|SET|DEL|CLR|NOTE"]

        # ---------------- 程序 ----------------
        if c0 == "PRG":
            sub = P(1).upper()
            if sub == "LIST":
                ks = sorted(s.prgs)
                return ["PRGS n=%d names=%s" % (len(ks), ",".join(ks) or "-"), "OK"]
            if sub == "GET":
                txt = s.prgs.get(P(2))
                if txt is None:
                    return ["ERR 31 程序不存在"]
                out = ["L%d %s" % (i + 1, l) for i, l in enumerate(txt.replace("\r\n", "\n").split("\n"))]
                return out + ["OK lines=%d" % len(out)]
            if sub == "NEW":
                nm = P(2) or "new1"
                tpl = ("!NAME=%s\n10 SERVO ON\n20 MOVEJ P1 V30\n30 WAITB IN1=1 T5000 E=TMO\n"
                       "40 GRIP 0 T500\n50 MBPULSE COIL 21 T200\n60 OUT OUT2=1\n70 DLY 300\n"
                       "80 JMP 20\n90 LBL TMO\n100 OUT OUT3=1\n110 END\n") % nm
                s.prgs[nm] = tpl
                return ["OK name=%s bytes=%d" % (nm, len(tpl))]
            if sub == "DEL":
                if P(2) not in s.prgs:
                    return ["ERR 31 删除失败"]
                s.prgs.pop(P(2))
                return ["OK"]
            if sub == "COMMIT":
                if not s.ingest:
                    return ["ERR 30 缓冲为空"]
                txt = s.ingest
                s.ingest = None
                ok, el, et = tc.compile(txt)
                if not ok:
                    return ["ERR 30 line=%d %s" % (el, et)]
                s.prgs[s.ingestName or "demo"] = txt
                return ["OK name=%s bytes=%d" % (s.ingestName or "demo", len(txt))]
            if sub == "ABORT":
                s.ingest = None
                return ["OK"]
            if sub == "LOAD":
                txt = s.prgs.get(P(2))
                if txt is None:
                    return ["ERR 31 程序不存在"]
                ok, el, et = tc.compile(txt)
                if not ok:
                    return ["ERR 30 line=%d %s" % (el, et)]
                tc.prgName = P(2)
                return ["OK"]
            if sub == "RUN":
                nm = P(2)
                if nm and nm in s.prgs:
                    ok, el, et = tc.compile(s.prgs[nm])
                    if not ok:
                        return ["ERR 30 line=%d %s" % (el, et)]
                    tc.prgName = nm
                elif not tc.lines:
                    return ["ERR 31 没有装载程序"]
                ok, msg = tc.start(nm)
                return ["OK"] if ok else ["ERR 31 %s" % msg]
            if sub == "PAUSE":
                tc.st = "HOLD"
                return ["OK"]
            if sub == "RESUME":
                if tc.st != "HOLD":
                    return ["ERR 31 当前不在暂停"]
                tc.st = "RUN"
                return ["OK"]
            if sub == "STOP":
                tc.st = "IDLE"
                tc.pc = 0
                tc.waitKind = "-"
                a.moving = False
                a.jog = [0] * N_AXIS
                return ["OK"]
            if sub == "STEP":
                if not tc.lines:
                    return ["ERR 31 没有装载程序"]
                tc.singleStep = True
                if tc.st == "IDLE":
                    tc.pc = 0
                    tc.st = "RUN"
                return ["OK"]
            if sub == "STATE":
                d = tc.stateLine()
                return ["RUN st=%s line=%d total=%d instr=\"%s\" wait=%s err=\"%s\"" % (
                    d["st"], d["line"], d["total"], d["instr"].replace('"', "'"), d["wait"], d["err"]), "OK"]
            return ["ERR 90 PRG LIST|GET|BEGIN|COMMIT|ABORT|LOAD|RUN|PAUSE|RESUME|STOP|STEP|STATE|NEW|DEL"]

        # ---------------- Modbus / PLC ----------------
        if c0 == "MBCFG":
            if not P(1):
                return self.mbCfgLines() + ["OK"]
            k = P(1).upper()
            if k == "MODE":
                v = P(2).upper()
                if v not in MODES:
                    return ["ERR 90 MODE ARM|HOST|SLAVE|OFF"]
                s.cfg["mb.mode"] = v
                if getattr(s, "_plcSock", None):
                    try:
                        s._plcSock.close()
                    except OSError:
                        pass
                    s._plcSock = None
                return ["OK"]
            if k == "PLC":
                s.cfg["mb.plcIp"] = P(2)
                if P(3):
                    s.cfg["mb.plcPort"] = N(3)
                return ["OK"]
            if k in ("PERIOD", "TIMEOUT", "RETRY", "UNIT"):
                s.cfg["mb." + k.lower()] = N(2)
                return ["OK"]
            if k == "MAP":
                spec = P(2)
                if spec.upper() == "CLEAR":
                    for x in ("mb.mapInCoil", "mb.mapOutCoil", "mb.mapExtIr", "mb.mapWHr", "mb.mapRHr", "mb.mapDi"):
                        s.cfg[x] = -1
                    img.mapVer += 1
                    return ["OK"]
                if spec.upper() == "SHOW":
                    return ["MAP IN COIL Z%d %d | OUT COIL Z%d %d | EXT IR Z%d %d" % (
                        s.cfg["mb.mapInCoil"], MBits, s.cfg["mb.mapOutCoil"], MBits, s.cfg["mb.mapExtIr"], WORDS),
                        "MAP W HR Z%d %d | R HR Z%d %d | DI DISC Z%d 8" % (
                            s.cfg["mb.mapWHr"], WORDS, s.cfg["mb.mapRHr"], WORDS, s.cfg["mb.mapDi"]), "OK"]
                m = re.match(r"^(COIL|HR|IR|DISC)Z?(-?\d+)\.\.(-?\d+)>(\w+)$", spec.replace(" ", ""), re.I)
                if not m:
                    return ["ERR 90 MAP 写法: MBCFG MAP COIL Z0..15>IN"]
                area, a0, a1, zn = m.group(1).upper(), int(m.group(2)), int(m.group(3)), m.group(4).upper()
                zn = "EXT" if zn in ("EXT", "PULSE") else zn
                if zn not in ("IN", "OUT", "W", "R", "EXT"):
                    return ["ERR 90 未知目标区"]
                width = MBits if zn in ("IN", "OUT") else WORDS
                if a1 - a0 + 1 > width:
                    return ["ERR 90 段太宽(最大 %d)" % width]
                s.cfg[{"IN": "mb.mapInCoil", "OUT": "mb.mapOutCoil", "EXT": "mb.mapExtIr",
                       "W": "mb.mapWHr", "R": "mb.mapRHr"}[zn]] = a0
                img.mapVer += 1
                return ["OK"]
            return ["ERR 90 MBCFG MODE|PLC|PERIOD|TIMEOUT|RETRY|UNIT|MAP"]
        if c0 in ("MBRD", "MBREAD", "MBWR", "MBWRITE"):
            area = P(1).upper()
            areamap = {"COIL": 1, "0X": 1, "DISC": 2, "1X": 2, "HR": 3, "4X": 3, "IR": 4, "INPUT": 4, "3X": 4}
            if area not in areamap:
                return ["ERR 90 区名 COIL|DISC|HR|IR"]
            fc = areamap[area]
            try:
                addr = s._zero(area, P(2))
                qty = N(3, 1)
            except ValueError:
                return ["ERR 90 地址非法"]
            if c0 in ("MBRD", "MBREAD"):
                try:
                    vals = s.mbProgramReadByFc(fc, addr, qty)
                except ValueError as e:
                    return ["ERR 40 %s" % e]
                return ["MBRD area=%s addr=%s qty=%d vals=%s" % (area, P(2), qty, ",".join(str(v) for v in vals)), "OK"]
            vals = [int(x) for x in P(3).split(",")] if P(3) else []
            if not vals:
                return ["ERR 90 要给值"]
            try:
                s.mbProgramWriteByFc(5 if (fc == 1 and len(vals) == 1) else (15 if fc == 1 else (6 if len(vals) == 1 else 16)),
                                     addr, vals)
            except ValueError as e:
                return ["ERR 40 %s" % e]
            return ["OK"]
        if c0 == "PLC":
            sub = P(1).upper()
            if sub == "NEED":
                return self.needLines() + ["OK"]
            if sub == "PUSH":
                zn = P(2).upper()
                arr = getattr(img, {"IN": "IN", "OUT": "OUT", "W": "W", "R": "R", "U": "U", "EXT": "EXT"}.get(zn, ""), None)
                if arr is None:
                    return ["ERR 90 zone IN|OUT|W|R|U|EXT"]
                st = N(3)
                vs = [int(x) for x in P(4).split(",")] if P(4) else []
                n = 0
                for i, v in enumerate(vs):
                    if st + i >= len(arr):
                        break
                    arr[st + i] = (1 if v else 0) if zn in ("IN", "OUT") else v
                    n += 1
                img.tSync = time.time()
                return ["OK n=%d" % n]
            if sub == "PULL":
                zn = P(2).upper()
                arr = getattr(img, zn, None)
                if arr is None:
                    return ["ERR 90 zone"]
                st, qty = N(3), N(4, 16)
                return ["PULL zone=%s start=%d vals=%s" % (zn, st, ",".join(str(x) for x in arr[st:st + qty])), "OK"]
            if sub in ("STAT",):
                return ["PLCSTAT age=%d werr=%d rerr=%d pend=%d mode=%s mapVer=%d" % (
                    img.ageMs(), 0, 0, len(img.wq), s.cfg["mb.mode"], img.mapVer), "OK"]
            if sub in ("RESET",):
                img.wq = []
                img.tSync = 0
                return ["OK"]
            return ["ERR 90 PLC NEED|PUSH|PULL|STAT|RESET"]
        if c0 == "PLCWQ":
            if P(1).upper() == "CLR":
                img.wq = []
                return ["OK"]
            segs = "".join("|%s Z%d %s" % ("COIL" if q["fc"] in (5, 15) else "HR", q["addr"], ",".join(str(v) for v in q["vals"])) for q in img.wq)
            return ["PLCWQ n=%d %s" % (len(img.wq), segs), "OK"]
        if c0 == "SIG":
            if P(1).upper() == "GET":
                def hx(bits):
                    v = 0
                    for i, b in enumerate(bits):
                        v |= (b & 1) << i
                    return "0x%08X" % v
                return ["SIGS di=%s do=%s w=%s r=%s u=%s ext=%s" % (
                    hx(img.IN), hx(img.OUT), ",".join(map(str, img.W)), ",".join(map(str, img.R)),
                    ",".join(map(str, img.U)), ",".join(map(str, img.EXT))), "OK"]
            m = re.match(r"^(\w+)=(-?\d+)$", P(1))
            if not m:
                return ["ERR 90 SIG IN3=1"]
            tok, val = m.group(1).upper(), int(m.group(2))
            mm = VAR_RE.match(tok) or (ALIAS.get(tok) and re.match(r"^(%s)(%d)$" % ALIAS[tok]))
            if mm:
                z, i = mm.group(1).upper(), int(mm.group(2))
                arr = getattr(img, z, None)
                if arr is None or i >= len(arr):
                    return ["ERR 90 信号越界"]
                arr[i] = (1 if val else 0) if z in ("IN", "OUT") else val
                img.tSync = time.time()
                return ["OK"]
            return ["ERR 90 未知信号"]

        # ---------------- 配置 ----------------
        if c0 == "CFG":
            if not P(1):
                return self.cfgLines() + ["OK"]
            if not P(2):
                if P(1) not in s.cfg:
                    return ["ERR 90 未知配置项 %s" % P(1)]
                return self.cfgLines(P(1)) + ["OK"]
            k, raw = P(1), P(2)
            if k not in s.cfg:
                return ["ERR 90 未知配置项 %s" % k]
            cur = s.cfg[k]
            try:
                s.cfg[k] = type(cur)(raw) if not isinstance(cur, bool) else (raw not in ("0", "false"))
            except (TypeError, ValueError):
                return ["ERR 90 值类型不对 %s" % raw]
            s.syncCfg()
            return ["OK"]
        if c0 == "SAVE":
            return ["OK"]
        if c0 == "FACTORY":
            return ["OK"]
        if c0 == "CALIB":
            ax = N(1)
            if not 1 <= ax <= N_AXIS:
                return ["ERR 90 轴号 1..5"]
            end = P(2).upper()
            us = N(3, 0) or a.us[ax - 1]
            key = {"MIN": "ax%d.usMin", "MAX": "ax%d.usMax"}.get(end)
            if not key:
                return ["ERR 90 CALIB n MIN|MAX|MID [us]"]
            s.cfg[key % ax] = us
            if s.cfg["ax%d.usMax" % ax] - s.cfg["ax%d.usMin" % ax] < 100:
                return ["ERR 90 行程太小"]
            s.syncCfg()
            return ["OK ax=%d us=%d" % (ax, us)]
        if c0 == "AXIS":
            ax = N(1)
            f = P(2).upper()
            if not 1 <= ax <= N_AXIS:
                return ["ERR 90 轴号 1..5"]
            if f == "DIR":
                s.cfg["ax%d.dir" % ax] = -1 if N(3, 1) < 0 else 1
            elif f == "RANGE":
                mid = (s.cfg["ax%d.angMin" % ax] + s.cfg["ax%d.angMax" % ax]) / 2.0
                s.cfg["ax%d.angMin" % ax] = mid - F(3) / 2.0
                s.cfg["ax%d.angMax" % ax] = mid + F(3) / 2.0
            elif f == "SPEED":
                s.cfg["ax%d.speed" % ax] = F(3)
            else:
                return ["ERR 90 AXIS n DIR|RANGE|SPEED v"]
            s.syncCfg()
            return ["OK"]
        if c0 == "DH":
            for k, i in (("kin.L1", 1), ("kin.L2", 2), ("kin.L3", 3), ("kin.H", 4), ("kin.R", 5)):
                s.cfg[k] = F(i, s.cfg[k])
            s.syncCfg()
            return ["OK"]
        if c0 == "SIGSET":
            return ["ERR 90 未知命令（发 HELP 看列表）"]
        return ["ERR 90 未知命令 %s（发 HELP 看列表）" % c0]


CFG_HELP = {"net.ip": "静态 IP", "mb.mode": "SLAVE/ARM/HOST/OFF", "mb.period": "主站轮询 ms",
            "mb.timeout": "应答超时 ms", "mb.comTimeout": "通讯看门狗 ms(0=关)",
            "mov.speed": "全局速度 %", "mov.accel": "加减速档 1..10", "mov.settle": "到位附加延时 ms",
            "mov.arrivalBit": "驱动器 ARR 的 IN 位, 255=不用", "mov.interlockBit": "允许运行的 IN 位, 255=不启用",
            "mov.ctrlMode": "0=ACP 1=角度 2=µs 3=count 4=笛卡尔 5=EXT跟随",
            "tch.waitbAction": "0=报警 1=忽略 2=跳E 3=重试", "ext.base": "EXTFOLLOW 中位 µs",
            "ext.scale": "EXTFOLLOW 增益(千分)"}


# ============================================================== 服务端 ========
class AcpServer(threading.Thread):
    LIVE = []          # [(socket, chan_id)]，给 MON/EVT 主动推送用

    def __init__(self, sim, disp, host="0.0.0.0", port=5000):
        self.disp_ref = disp
        threading.Thread.__init__(self, name="acp-sim", daemon=True)
        self.sim, self.disp, self.host, self.port = sim, disp, host, port
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, port))
        self.srv.listen(8)
        self.conns = []
        self.ingest = {"owner": None, "buf": "", "name": ""}

    def run(self):
        while True:
            c, addr = self.srv.accept()
            th = threading.Thread(target=self.handle, args=(c, addr), daemon=True)
            th.start()
            self.conns.append(th)

    def handle(self, c, addr):
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        buf = b""
        chan = len(self.LIVE) + 1
        self.LIVE.append((c, chan))
        self.sim.chans[chan] = c
        self.sim.emit(250, "上位机接入 %s:%d" % addr[:2])
        try:
            while True:
                data = c.recv(4096)
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    ln, buf = buf.split(b"\n", 1)
                    line = ln.rstrip(b"\r").decode("utf-8", "replace").strip()
                    ing = self.ingest
                    if ing["owner"] is c and line:
                        if line.upper() == "END.":
                            out = ["OK bytes=%d lines=%d" % (len(ing["buf"]), ing["buf"].count("\n"))]
                            self.sim.ingest, self.sim.ingestName = ing["buf"], ing["name"]
                            ing.update({"owner": None, "buf": "", "name": ""})
                        elif line.upper().split()[:2] == ["PRG", "ABORT"]:
                            ing.update({"owner": None, "buf": "", "name": ""})
                            out = ["OK"]
                        else:
                            ing["buf"] += line + "\n"
                            out = []                          # 源码行静默收下（docs/02）
                        if out:
                            c.sendall(("\r\n".join(out) + "\r\n").encode())
                        continue
                    if not line:
                        continue
                    u = line.upper().split()
                    if len(u) >= 2 and u[0] == "PRG" and u[1] == "BEGIN":
                        self.ingest = {"owner": c, "buf": "", "name": (u[2] if len(u) > 2 else "demo")}
                        c.sendall(b"OK\r\n")
                        continue
                    out = self.disp.run(line, chan=chan)
                    if out:
                        c.sendall(("\r\n".join(out) + "\r\n").encode())
        except OSError:
            pass
        finally:
            self.LIVE = [(x, n) for x, n in self.LIVE if x is not c]
            self.sim.chans.pop(chan, None)
            s = self.sim
            for k in list(s.monSubs):
                if k == chan:
                    s.monSubs.discard(k)
            for k in list(s.evSubs):
                if k == chan:
                    s.evSubs.discard(k)
            if self.ingest["owner"] is c:
                self.ingest = {"owner": None, "buf": "", "name": ""}
            try:
                c.close()
            except OSError:
                pass


class ModbusSlaveServer(threading.Thread):
    """臂=从站（docs/03 A 表）。真 PLC 或 tools/plc_sim 都能连它。"""
    def __init__(self, sim, host="0.0.0.0", port=502):
        threading.Thread.__init__(self, name="mb-sim", daemon=True)
        self.sim, self.host, self.port = sim, host, port
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, port))
        self.srv.listen(4)

    def run(self):
        while True:
            c, a = self.srv.accept()
            threading.Thread(target=self.handle, args=(c,), daemon=True).start()

    def coil_get(self, bit):
        s = self.sim
        if 100 <= bit < 132:
            return s.img.IN[bit - 100] & 1
        if 200 <= bit < 232:
            return s.img.OUT[bit - 200] & 1
        return s.coils[bit] & 1 if bit < 256 else 0

    def coil_set(self, bit, val):
        s = self.sim
        if 100 <= bit < 132:
            s.img.IN[bit - 100] = 1 if val else 0
            return
        if 200 <= bit < 232:
            s.img.OUT[bit - 200] = 1 if val else 0
            return
        if bit < 256:
            s.coils[bit] = 1 if val else 0
            if val:
                s.onCoilWrite(bit, True)
            elif 10 <= bit < 20:
                s.onCoilWrite(bit, False)

    def hr_get(self, i):
        s = self.sim
        if 39 <= i < 55:
            return s.img.W[i - 39] & 0xFFFF
        if 55 <= i < 71:
            return s.img.R[i - 55] & 0xFFFF
        if 71 <= i < 87:
            return s.img.U[i - 71] & 0xFFFF
        if i >= 99:
            return s.ir[i - 99] & 0xFFFF if i - 99 < 64 else 0
        return s.hr[i] & 0xFFFF if i < 256 else 0

    def hr_set(self, i, v):
        s = self.sim
        if 39 <= i < 55:
            s.img.W[i - 39] = s._s16(v); return True
        if 55 <= i < 71:
            s.img.R[i - 55] = s._s16(v); return True
        if 71 <= i < 87:
            s.img.U[i - 71] = s._s16(v); return True
        if i >= 99:
            return False                       # 状态区只读
        if i < 256:
            s.hr[i] = v
            s.onHrWrite(i, v)
            return True
        return False

    def handle(self, c):
        c.settimeout(None)
        buf = b""
        s = self.sim
        try:
            while True:
                d = c.recv(1024)
                if not d:
                    break
                buf += d
                while len(buf) >= 8:
                    ln = struct.unpack(">H", buf[4:6])[0]
                    if ln < 2 or 6 + ln > len(buf):
                        break
                    adu, buf = buf[:6 + ln], buf[6 + ln:]
                    tid, pid, _, unit, fc = struct.unpack(">HHHBB", adu[:8])
                    if pid != 0:
                        continue
                    body = adu[8:]
                    try:
                        p = self.pdu(fc, body)
                    except Exception as e:
                        p = (fc, 4)
                        print("  [SIM Modbus 异常] %r" % (e,))
                    if isinstance(p, tuple):
                        rsp = struct.pack(">BB", fc | 0x80, p[1])
                    else:
                        rsp = struct.pack(">B", fc) + p
                    hdr = struct.pack(">HHHB", tid, 0, len(rsp) + 1, unit)
                    c.sendall(hdr + rsp)
        except OSError:
            pass
        finally:
            try:
                c.close()
            except OSError:
                pass

    def pdu(self, fc, b):
        s = self.sim
        if fc in (1, 2):
            addr, qty = struct.unpack(">HH", b[:4])
            if not 1 <= qty <= 2000:
                return (fc, 3)
            nb = (qty + 7) // 8
            data = bytearray(nb)
            for i in range(qty):
                v = self.coil_get(addr + i) if fc == 1 else (s.discrete[addr + i] if addr + i < 64 else 0)
                if v:
                    data[i >> 3] |= 1 << (i & 7)
            return struct.pack(">B", nb) + bytes(data)
        if fc in (3, 4):
            addr, qty = struct.unpack(">HH", b[:4])
            if not 1 <= qty <= 125:
                return (fc, 3)
            out = b""
            for i in range(qty):
                v = self.hr_get(addr + i) if fc == 3 else (s.ir[addr + i] if addr + i < 256 else 0)
                out += struct.pack(">H", v & 0xFFFF)
            return struct.pack(">B", len(out)) + out
        if fc == 5:
            addr, val = struct.unpack(">HH", b[:4])
            if val not in (0, 0xFF00):
                return (fc, 3)
            self.coil_set(addr, val == 0xFF00)
            return b""
        if fc == 6:
            addr, val = struct.unpack(">HH", b[:4])
            if not self.hr_set(addr, val):
                return (fc, 2)
            return b""
        if fc == 15:
            addr, qty, nb = struct.unpack(">HHB", b[:5])
            data = b[5:5 + nb]
            for i in range(qty):
                self.coil_set(addr + i, bool((data[i >> 3] >> (i & 7)) & 1))
            return b""
        if fc == 16:
            addr, qty, nb = struct.unpack(">HHB", b[:5])
            data = b[5:5 + nb]
            for i in range(qty):
                v = struct.unpack(">H", data[2 * i:2 * i + 2])[0]
                if not self.hr_set(addr + i, v):
                    return (fc, 2)
            return b""
        return (fc, 1)


class DiscoveryUdp(threading.Thread):
    def __init__(self, sim, port=48898):
        threading.Thread.__init__(self, name="udp-sim", daemon=True)
        self.sim = sim
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("0.0.0.0", port))

    def run(self):
        while True:
            try:
                d, a = self.s.recvfrom(2048)
            except OSError:
                return
            txt = d.decode("utf-8", "replace")
            if "ARP Discover" in txt or "DISCOVER" in txt.upper():
                s = self.sim
                line = ("ARP ABB5S3 ip=%s sn=%s port=5000 ver=%s mode=%s mbport=502\r\n" % (
                    s.cfg["net.ip"], s.sn, VER, str(s.cfg["mb.mode"]).upper()))
                self.s.sendto(line.encode(), a)


# ============================================================== 主循环 ========
def main():
    ap = argparse.ArgumentParser(description="假机械臂（ACP + Modbus 从站 + PLC 主站）")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--mb-port", type=int, default=502)
    ap.add_argument("--no-modbus", action="store_true")
    ap.add_argument("--mb-mode", default="SLAVE", choices=["SLAVE", "ARM", "HOST", "OFF"])
    ap.add_argument("--plc", default="127.0.0.1")
    ap.add_argument("--plc-port", type=int, default=502)
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--demo-prg", action="store_true", help="预装 docs/04 §6.1 的握手示例")
    a = ap.parse_args()
    if os.geteuid() != 0 and a.mb_port < 1024:
        a.mb_port = 5020
        print("(非 root，Modbus 端口改用 %d)" % a.mb_port)

    sim = SimArm(a.mb_mode, a.plc, a.plc_port, a.quiet)
    sim.syncCfg()
    disp = Dispatcher(sim)
    AcpServer(sim, disp, a.host, a.port).start()
    if not a.no_modbus:
        try:
            ModbusSlaveServer(sim, a.host, a.mb_port).start()
        except OSError as e:
            print("(Modbus 从站起不来: %s)" % e)
    try:
        DiscoveryUdp(sim).start()
    except OSError as e:
        print("(UDP 起不来: %s)" % e)
    if a.demo_prg:
        sim.prgs["handshake"] = DEMO_PRG
        sim.teach.compile(DEMO_PRG)
    if not a.quiet:
        print("假机械臂已启动: ACP=tcp://%s:%d  Modbus=tcp://%s:%d  MB_MODE=%s" % (a.host, a.port, a.host, a.mb_port, a.mb_mode))
        print("  试:  python3 -I host/gui_app.py --host 127.0.0.1 --port %d" % a.port)
    tick = 0.02
    while True:
        t0 = time.time()
        sim.arm.tick(tick)
        sim.applyDirect()
        sim.teach.tick()
        sim.refreshStatus()
        if sim.arm.comTimeout and time.time() - sim.arm.lastAct > sim.arm.comTimeout / 1000.0:
            if sim.arm.moving:
                sim.arm.moving = False
                sim.arm.idleSince = time.time()
                sim.emit(260, "通讯看门狗超时：已冻结运动")
        sim.step_plc_master()
        pushPending(sim)
        time.sleep(max(0.0, tick - (time.time() - t0)))


DEMO_PRG = """!NAME=handshake
10 SERVO ON
20 MOVEJ P1 V30
30 OUT OUT0=1
40 WAITB IN1=1 T10000 E=TMO
50 MBREAD HR 40011 2 TO R0
60 MOVEJ P2 V20
70 GRIP 0 T300
80 MBPULSE COIL 21 T200
90 LET R5 = R5 + 1
100 OUT W0=R5
110 JMP 20
120 LBL TMO
130 OUT OUT3=1
140 LOG PLC 没给工件到位信号
150 END
"""


if __name__ == "__main__":
    main()
