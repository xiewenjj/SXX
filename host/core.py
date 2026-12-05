#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
host/core.py — 机械臂上位机协议核（**只用标准库**，GUI/CLI/测试共用）

提供：
  ArmLink        ACP 文本协议客户端（docs/02）
  ModbusMaster   Modbus TCP 主站（自己连 PLC 或连臂的 502 端口）
  PlcBridge      MBCFG MODE HOST 时的 PLC↔臂 搬运线程（docs/03）
  discover()     UDP 48898 广播找设备
  mb_addr()/habitual()  习惯地址 ↔ 0 基地址换算

对应契约文档：docs/07_上位机API.md（方法名/返回值一字不差，GUI 只认这些）
Python 3.8+，无第三方依赖。
"""
import errno
import queue
import socket
import struct
import threading
import time
from collections import namedtuple

__all__ = [
    "ArmLink", "Status", "CmdResult", "ArmError", "MbError", "LinkClosed",
    "ModbusMaster", "ModbusException", "ModbusTimeout",
    "PlcBridge", "Need", "discover", "mb_addr", "habitual", "parse_kv",
    "ACP_ERROR_TEXT",
]

# ---------------------------------------------------------------- 错误码表 ----
ACP_ERROR_TEXT = {
    10: "未就绪（网络/初始化未完成）",
    20: "急停有效，先 ESTOP CLR",
    21: "逆解失败（目标不可达或奇异）",
    22: "超出软限位/工作空间",
    30: "示教程序语法错误",
    31: "程序未装载",
    32: "点位不存在",
    40: "Modbus 超时（PLC 无应答）",
    41: "Modbus 异常应答",
    42: "当前 Modbus 模式不支持该命令",
    50: "运行中禁止修改配置",
    60: "舵机未使能",
    90: "内部错误/参数非法",
}


class ArmError(Exception):
    def __init__(self, code, text=""):
        self.code = int(code) if code else 90
        self.text = text or ACP_ERROR_TEXT.get(self.code, "错误")
        super().__init__("ERR %d %s" % (self.code, self.text))

    def __str__(self):
        return "%d: %s" % (self.code, self.text)


class MbError(Exception):
    """Modbus 层的失败（含 ACP 转发的 40/41）"""
    def __init__(self, text, ex=0):
        self.text, self.ex = text, ex
        super().__init__(text)


class LinkClosed(Exception):
    pass


class ModbusException(Exception):
    NAMES = {1: "非法功能码", 2: "非法数据地址", 3: "非法数据值", 4: "从站故障", 5: "忙", 6: "确认超时"}

    def __init__(self, fc, code):
        self.fc, self.code = fc, code
        super().__init__("Modbus 异常 fc=0x%02X code=%d (%s)" % (fc, code, self.NAMES.get(code, "?")))


class ModbusTimeout(Exception):
    pass


CmdResult = namedtuple("CmdResult", "ok lines code text")
Need = namedtuple("Need", "dir zone start qty fc plc_area plc_addr0")

# ------------------------------------------------------------ 地址换算 --------
_AREAS = {
    "COIL":  ("C", 1), "0X": ("C", 1), "00000": ("C", 1), "0": ("C", 1),
    "DISC":  ("D", 10001), "1X": ("D", 10001),
    "IR":    ("I", 30001), "INPUT": ("I", 30001), "3X": ("I", 30001),
    "HR":    ("H", 40001), "HOLD": ("H", 40001), "4X": ("H", 40001),
}


def mb_addr(area, addr):
    """习惯地址（40011/00021/30005）或 'Z10'/0 基 → 线上 0 基地址"""
    a = str(addr).strip()
    if a.upper().startswith("Z"):
        return int(a[1:], 0)
    v = int(a, 0)
    kind, base = _AREAS[area.upper()]
    if v >= base:
        return v - base
    if base == 1 and v >= 1:
        return v - 1
    return v


def habitual(area, zero_based):
    """0 基地址 → 习惯地址字符串"""
    kind, base = _AREAS[area.upper()]
    if base == 1:
        return "%05d" % (zero_based + 1)
    return str(base + zero_based)


def parse_kv(line):
    """'k=v k2="带空格的值" k3=v4' → dict（键小写，值一律字符串）。

    引号内的空格被保留 —— PRG STATE 的 instr="10 MOVEJ P1 V40"、PT 的 note=、
    ERR 的自由文本都靠它；行首的裸前缀（STA/RUN/PT/NEED）会被跳过。
    """
    out = {}
    i, n = 0, len(line)
    while i < n:
        while i < n and line[i].isspace():
            i += 1
        if i >= n:
            break
        k0 = i
        while i < n and not line[i].isspace() and line[i] != "=":
            i += 1
        if i >= n or line[i] != "=":
            continue                                   # 没有 '=' 的前缀 token
        key = line[k0:i].lower()
        i += 1
        if i < n and line[i] == '"':
            i += 1
            v0 = i
            while i < n and line[i] != '"':
                i += 1
            val = line[v0:i]
            i += 1
        else:
            v0 = i
            while i < n and not line[i].isspace():
                i += 1
            val = line[v0:i]
        if key:
            out[key] = val
    return out


def _to_f(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return 0.0


def _to_i(s):
    try:
        return int(float(s))
    except (TypeError, ValueError):
        return 0


def _bits32(s):
    """'000101...' 或 '0x1234' → 长度 32 的 [0/1] 列表，下标 0 = IN0/OUT0"""
    s = (s or "").strip()
    if s.lower().startswith("0x"):
        v = int(s, 16)
        return [(v >> i) & 1 for i in range(32)]
    v = [0] * 32
    for i, ch in enumerate(s[:32]):
        v[i] = 1 if ch == "1" else 0
    return v


# ================================================================ Status =====
class Status(object):
    __slots__ = ("run", "servo", "mode", "alarm", "line", "total", "prg", "pct",
                 "j", "cart", "us", "t_ms", "wdog_ms", "plc_age_ms", "di", "do", "raw")

    @staticmethod
    def from_line(line):
        s = Status()
        d = parse_kv(line)
        s.raw = d
        lt = (d.get("line", "0/0") or "0/0").split("/")
        s.run = d.get("run", "IDLE")
        s.servo = _to_i(d.get("servo"))
        s.mode = d.get("mode", "MANUAL")
        s.alarm = _to_i(d.get("alarm"))
        s.line = _to_i(lt[0])
        s.total = _to_i(lt[1]) if len(lt) > 1 else 0
        s.prg = d.get("prg", "-")
        s.pct = _to_i(d.get("pct"))
        s.j = [_to_f(x) for x in (d.get("j", "") or "").split(",") if x != ""]
        s.cart = [_to_f(x) for x in (d.get("cart", "") or "").split(",") if x != ""]
        s.us = [_to_i(x) for x in (d.get("us", "") or "").split(",") if x != ""]
        s.t_ms = _to_i(d.get("t"))
        s.wdog_ms = _to_i(d.get("wdog", "-1"))
        s.plc_age_ms = _to_i(d.get("plcAge", d.get("plcage", "-1")))
        s.di = _bits32(d.get("di"))
        s.do = _bits32(d.get("do"))
        return s

    def __repr__(self):
        return "Status(run=%s servo=%d j=%s)" % (self.run, self.servo, self.j)


# ================================================================ ArmLink =====
class ArmLink(object):
    """ACP 客户端：一条 TCP 连接，命令串行（同一时刻只允许一条在途）"""

    def __init__(self, host=None, port=5000, timeout=2.0, on_event=None, on_state=None,
                 auto_reconnect=True):
        self.auto_reconnect = auto_reconnect   # False 时 close() 后不再自动连（脚本/测试用）
        self._closedByUser = False
        self.host = host
        self.port = int(port)
        self.timeout = float(timeout)
        self.on_event = on_event
        self.on_state = on_state
        self._sock = None
        self._lock = threading.RLock()          # 保护"请求-应答"配对
        self._rx = queue.Queue()                # 待配对的数据行
        self._alive = False
        self._stop = threading.Event()
        self._thr = None
        self._last_err = None
        self._tx = 0
        self._rtt = 0.0
        self._ingest = False                    # PRG BEGIN 之后的静默收行模式

    # ------------------------------------------------------------ 连接 -------
    def connect(self, timeout=None):
        if self._alive and self._sock:
            return True
        self._closedByUser = False
        try:
            self._connect_nolock(timeout)
        except OSError as e:
            raise ArmError(10, "连不上 %s:%d — %s" % (self.host, self.port, e.strerror or e))
        return True

    def reconnect(self, timeout=None):
        self.close()
        return self.connect(timeout)

    def _connect_nolock(self, timeout=None):
        if not self.host:
            raise ArmError(10, "没给 IP（先 discover() 或填地址）")
        with self._lock:
            if self._alive and self._sock:
                return True
            self._stop.clear()
            s = socket.create_connection((self.host, self.port), timeout or self.timeout + 2)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.settimeout(None)
            self._sock = s
            self._alive = True
            self._stop.clear()
            self._thr = threading.Thread(target=self._reader, name="acp-rx", daemon=True)
            self._thr.start()
            self._notify(True, "已连接 %s:%d" % (self.host, self.port))
            return True
        return True

    def close(self):
        self._closedByUser = True
        with self._lock:
            self._stop.set()
            self._alive = False
            if self._sock:
                try:
                    self._sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    self._sock.close()
                except OSError:
                    pass
            self._sock = None
        try:
            self._rx.put_nowait(("__dead__", None))
        except Exception:
            pass
        self._notify(False, "已断开")

    @property
    def connected(self):
        return bool(self._alive)

    def _notify(self, up, why):
        cb = self.on_state
        if cb:
            try:
                cb(up, why)
            except Exception:
                pass

    # ------------------------------------------------------------ 后台读 -----
    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                data = self._sock.recv(4096) if self._sock else b""
            except OSError as e:
                if e.errno in (errno.EBADF, errno.ECONNRESET, errno.ENOTCONN, errno.EPIPE):
                    data = b""
                elif e.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                else:
                    data = b""
            if not data:
                if self._stop.is_set():
                    break
                self._alive = False
                self._notify(False, "连接被对端关闭")
                try:
                    self._rx.put_nowait(("__dead__", ""))
                except Exception:
                    pass
                time.sleep(0.2)
                if self._sock is None:
                    break
                continue
            buf += data
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                ln = ln.rstrip(b"\r").decode("utf-8", "replace").strip()
                if not ln:
                    continue
                low = ln.lower()
                if low.startswith("tst ") or low.startswith("evt "):
                    cb = self.on_event
                    if cb:
                        try:
                            cb(ln)
                        except Exception:
                            pass
                    continue
                self._rx.put(("line", ln))

    # ------------------------------------------------------------ 收发 -------
    def send(self, line):
        with self._lock:
            if (not self._alive or not self._sock):
                if self.auto_reconnect and self.host and not self._closedByUser:
                    try:
                        self._connect_nolock()
                    except OSError as e:
                        raise LinkClosed("重连失败: %s" % e)
                else:
                    raise LinkClosed("未连接")
            self._sock.sendall((line.rstrip("\r\n") + "\r\n").encode("utf-8"))
            self._tx += 1

    def _wait_resp(self, timeout):
        lines, code, text = [], 0, ""
        t0 = time.time()
        while True:
            left = timeout - (time.time() - t0)
            if left <= 0:
                raise ArmError(40, "应答超时（%.1fs）" % timeout)
            try:
                tag, ln = self._rx.get(timeout=min(left, 0.2))
            except queue.Empty:
                if not self._alive:
                    raise LinkClosed("连接已断开")
                continue
            if tag == "__dead__":
                raise LinkClosed("连接已断开")
            if ln.startswith("OK"):
                rest = ln[2:].strip()
                if rest:
                    lines.append(ln)
                return CmdResult(True, lines, 0, "")
            if ln.startswith("ERR"):
                p = ln.split(None, 2)
                code = _to_i(p[1]) if len(p) > 1 else 90
                text = p[2] if len(p) > 2 else ACP_ERROR_TEXT.get(code, "")
                return CmdResult(False, lines, code, text)
            lines.append(ln)
            if len(lines) > 500:
                raise ArmError(90, "应答行过多（协议不同步?）")

    def cmd(self, line, timeout=None):
        """发一条命令，返回 CmdResult（数据行在 lines 里，顺序保持）"""
        to = float(timeout or max(self.timeout, 2.0))
        with self._lock:
            if not self._alive:
                if self._closedByUser or not self.auto_reconnect:
                    raise LinkClosed("未连接（close() 之后需显式 connect()/reconnect()）")
                self.connect()
            while True:
                try:
                    self._rx.get_nowait()
                except queue.Empty:
                    break
            t0 = time.time()
            self.send(line)
            r = self._wait_resp(to)
            self._rtt = (time.time() - t0) * 1000.0
            if not r.ok:
                self._last_err = ArmError(r.code, r.text)
            return r

    def must(self, line, timeout=None):
        r = self.cmd(line, timeout)
        if not r.ok:
            raise ArmError(r.code, r.text)
        return r

    def kv(self, line, key=None, timeout=None):
        r = self.must(line, timeout)
        if not r.lines:
            return {}
        d = parse_kv(r.lines[0])
        if key is not None:
            for ln in r.lines:
                if key.lower() in ln.lower().split():
                    d = parse_kv(ln)
                    break
            return d
        return d

    # ------------------------------------------------------- 身份 / 状态 -----
    def hello(self):
        return self.kv("HELLO")

    def status(self):
        r = self.must("STA")
        return Status.from_line(r.lines[0] if r.lines else "STA")

    def net(self):
        return self.kv("NET")

    def rtt_ms(self):
        return self._rtt

    # ------------------------------------------------------------ 运动 -------
    def servo(self, on):
        self.must("SERVO %d" % (1 if on else 0))
        return bool(on)

    def estop(self):
        self.must("ESTOP")

    def estopClear(self):
        self.must("ESTOP CLR")

    def home(self):
        self.must("HOME")

    def setSpeed(self, pct):
        self.must("SPEED %d" % int(pct))

    def setAccel(self, a):
        self.must("ACCEL %d" % int(a))

    def setMode(self, m):
        self.must("MODE %s" % str(m))

    def jog(self, axis, direction, speed=None, accel=None):
        line = "JOG %d %d" % (int(axis), int(direction))
        if speed is not None:
            line += " %d" % int(speed)
            if accel is not None:
                line += " %d" % int(accel)
        self.must(line)

    def moveJ(self, angles, v=None):
        s = ",".join("-" if a is None else ("%.1f" % float(a)) for a in list(angles)[:5])
        while s.count(",") < 4:
            s += ",-"
        self.must("JNT %s%s" % (s, (" %d" % int(v)) if v else ""))

    def moveL(self, x, y, z, a, v=None):
        self.must("POS %.1f %.1f %.1f %.1f%s" % (x, y, z, a, (" %d" % int(v)) if v else ""))

    def grip(self, pct):
        self.must("GRIP %d" % int(pct))

    def gripClear(self):
        d = self.kv("GRIP CLR")
        return d

    def alarm(self):
        return self.kv("ALARM")

    def alarmClear(self):
        self.must("ALARM CLR")

    def logs(self, n=20):
        r = self.must("LOG %d" % int(n))
        out = []
        for ln in r.lines:
            p = ln.split(None, 4)
            if len(p) >= 4 and p[0].lower() == "logt":
                out.append({"seq": _to_i(p[1]), "ms": _to_i(p[2]), "level": _to_i(p[3]), "text": p[4] if len(p) > 4 else ""})
        return out

    # ------------------------------------------------------------ 点位 -------
    def ptSave(self, name=None, angles=None):
        if angles is None:
            r = self.must("PT SAVE %s" % (name or ""))
        else:
            s = ",".join("%.1f" % float(a) for a in angles)
            r = self.must("PT SET %s %s" % (name or "", s))
        d = parse_kv(r.lines[0] if r.lines else "")
        return d.get("name", name or "")

    def ptGet(self, name):
        r = self.must("PT GET %s" % name)
        if not r.lines:
            raise ArmError(32, "点位不存在")
        ln = r.lines[0]
        body = ln.split(None, 1)[1] if ln.upper().startswith("PT ") else ln
        if "=" not in body:
            return {"name": name, "j": [], "us": [], "v": 0, "note": ""}
        k, v = body.split("=", 1)
        sp = v.find(" ")
        jtxt = v if sp < 0 else v[:sp]
        rest = parse_kv(v[sp + 1:]) if sp > 0 else {}
        return {"name": k.strip(),
                "j": [_to_f(x) for x in jtxt.split(",")],
                "us": [_to_i(x) for x in (rest.get("us", "") or "").split(",")],
                "v": _to_i(rest.get("v")),
                "note": rest.get("note", "")}

    def ptList(self):
        d = self.kv("PT LIST")
        n = (d.get("names") or "").strip()
        return [x for x in n.split(",") if x and x != "-"]

    def ptDelete(self, name):
        self.must("PT DEL %s" % name)
        return True

    def ptNote(self, name, text):
        self.must("PT NOTE %s %s" % (name, text))
        return True

    # ------------------------------------------------------------ 程序 -------
    def prgList(self):
        d = self.kv("PRG LIST")
        return [x for x in (d.get("names") or "").split(",") if x and x != "-"]

    def prgGet(self, name):
        r = self.must("PRG GET %s" % name, timeout=max(self.timeout, 5.0))
        out = []
        for ln in r.lines:
            if ln.upper().startswith("L") and " " in ln:
                out.append(ln.split(None, 1)[1])
            elif ln.upper().startswith("OK"):
                continue
            else:
                out.append(ln)
        return "\n".join(out)

    def prgPut(self, name, text):
        """上传源码。返回 (ok, errLine, errText)。"""
        lines = [x for x in (text or "").replace("\r\n", "\n").split("\n")]
        try:
            self.must("PRG BEGIN %s" % name, timeout=self.timeout + 2)
        except ArmError as e:
            return (False, 0, str(e))
        chunk = []
        for ln in lines:
            chunk.append(ln)
            if len(chunk) >= 12:
                self.send("\r\n".join(chunk) + "\r\n")
                chunk = []
        if chunk:
            self.send("\r\n".join(chunk) + "\r\n")
        self.send("END.\r\n")
        # 等 END. 的确认
        try:
            got = self._wait_resp(max(self.timeout + 2, 5.0))
            if not got.ok:
                return (False, got.code, got.text)
        except (ArmError, LinkClosed) as e:
            return (False, 0, str(e))
        r = self.cmd("PRG COMMIT", timeout=max(self.timeout + 3, 6.0))
        if r.ok:
            return (True, 0, "")
        el = 0
        for tok in (r.text or "").split():
            if tok.startswith("line="):
                el = _to_i(tok[5:])
        return (False, el or r.code, r.text)

    def prgLoad(self, name):
        self.must("PRG LOAD %s" % name)
        return True

    def prgRun(self, name=None):
        self.must("PRG RUN %s" % (name or ""), timeout=max(self.timeout, 3.0))
        return True

    def prgPause(self):
        self.must("PRG PAUSE"); return True

    def prgResume(self):
        self.must("PRG RESUME"); return True

    def prgStop(self):
        self.must("PRG STOP"); return True

    def prgStep(self, n=1):
        self.must("PRG STEP %d" % int(n)); return True

    def prgState(self):
        d = self.kv("PRG STATE")
        out = {"st": d.get("st", "IDLE"), "line": _to_i(d.get("line")), "total": _to_i(d.get("total")),
               "instr": d.get("instr", ""), "waiting": d.get("wait", "-"), "err": d.get("err", "")}
        out["wait"] = out["waiting"]                     # 两个名字都给，兼容不同写法
        return out

    def prgNew(self, name):
        self.must("PRG NEW %s" % name); return True

    def prgDelete(self, name):
        self.must("PRG DEL %s" % name); return True

    # ------------------------------------------------- Modbus / PLC ---------
    def mbCfg(self, mode=None, plc=None, port=None, period=None, timeout_ms=None, unit=None):
        if mode is None and plc is None and period is None and timeout_ms is None and unit is None:
            r = self.must("MBCFG")
            d = {}
            for ln in r.lines:
                d.update(parse_kv(ln))
            return d
        if mode is not None:
            self.must("MBCFG MODE %s" % mode)
        if plc is not None:
            self.must("MBCFG PLC %s%s" % (plc, (" %d" % int(port)) if port else ""))
        if period is not None:
            self.must("MBCFG PERIOD %d" % int(period))
        if timeout_ms is not None:
            self.must("MBCFG TIMEOUT %d" % int(timeout_ms))
        if unit is not None:
            self.must("MBCFG UNIT %d" % int(unit))
        return self.mbCfg()

    def mbMap(self, spec=None):
        if spec is None:
            r = self.must("MBCFG MAP SHOW")
            return [ln for ln in r.lines if ln.upper().startswith("MAP")]
        self.must("MBCFG MAP %s" % spec)
        return True

    def mbMapClear(self):
        self.must("MBCFG MAP CLEAR"); return True

    def mbRead(self, area, addr, qty):
        r = self.must("MBRD %s %s %d" % (area, addr, int(qty)), timeout=max(self.timeout, 3.0))
        if not r.lines:
            raise MbError("无应答数据")
        d = parse_kv(r.lines[0])
        vs = (d.get("vals") or "").split(",")
        out = [_to_i(v) for v in vs if v != ""]
        if not out:
            raise MbError("解析失败: %s" % r.lines[0])
        return out

    def mbWrite(self, area, addr, vals):
        if isinstance(vals, (list, tuple)):
            s = ",".join(str(int(v)) for v in vals)
        else:
            s = str(int(vals))
        self.must("MBWR %s %s %s" % (area, addr, s))
        return True

    def plcNeed(self):
        r = self.must("PLC NEED")
        out = []
        for ln in r.lines:
            if not ln.upper().startswith("NEED"):
                continue
            for seg in ln.split("|"):
                p = seg.split()
                if len(p) >= 6 and p[0].upper() in ("PUSH", "PULL"):
                    fc = p[4] if len(p) > 4 else ""
                    area = p[5] if len(p) > 5 else ""
                    za = p[6] if len(p) > 6 else "Z0"
                    out.append(Need(p[0].upper(), p[1].upper(), _to_i(p[2]), _to_i(p[3]),
                                    _to_i(fc[2:]) if fc.upper().startswith("FC") else 0,
                                    area.upper(), _to_i(za[1:]) if str(za).upper().startswith("Z") else _to_i(za)))
        return out

    def plcPush(self, zone, start, vals):
        s = ",".join(str(int(v)) for v in vals)
        self.must("PLC PUSH %s %d %s" % (zone, int(start), s))
        return True

    def plcPull(self, zone, start, qty):
        r = self.must("PLC PULL %s %d %d" % (zone, int(start), int(qty)))
        for ln in r.lines:
            d = parse_kv(ln)
            if "vals" in d:
                return [_to_i(x) for x in d["vals"].split(",") if x != ""]
        return []

    def plcWantWrite(self):
        r = self.must("PLCWQ")
        out = []
        for ln in r.lines:
            if not ln.upper().startswith("PLCWQ"):
                continue
            for seg in ln.split("|"):
                p = seg.split()
                if len(p) >= 3 and p[0].upper() in ("HR", "COIL", "IR", "DISC"):
                    addr = p[1]
                    vals = [_to_i(x) for x in p[2].split(",") if x != ""]
                    out.append((p[0].upper(), _to_i(addr[1:]) if addr.upper().startswith("Z") else _to_i(addr), vals))
        return out

    def plcWriteDone(self):
        self.must("PLCWQ CLR"); return True

    def plcStat(self):
        d = self.kv("PLC STAT")
        for k in ("age", "werr", "rerr", "pend", "mapVer", "mapver"):
            if k in d:
                d[k] = _to_i(d[k])
        if "mapver" in d:
            d["mapVer"] = d["mapver"]
        return d

    def plcReset(self):
        self.must("PLC RESET"); return True

    def sigSet(self, name, val):
        self.must("SIG %s=%d" % (name, 1 if val else 0)); return True

    def sigGet(self):
        d = self.kv("SIG GET")
        return {"di": _bits32(d.get("di", "0")), "do": _bits32(d.get("do", "0")),
                "w": [_to_i(x) for x in (d.get("w", "") or "").split(",")],
                "r": [_to_i(x) for x in (d.get("r", "") or "").split(",")],
                "ext": [_to_i(x) for x in (d.get("ext", "") or "").split(",")]}

    # ------------------------------------------------------------ 配置 -------
    def cfgGet(self, key=None):
        if key is None:
            r = self.must("CFG", timeout=max(self.timeout + 3, 8.0))
            out = {}
            for ln in r.lines:
                if not ln.upper().startswith("CFGK"):
                    continue
                body = ln.split(None, 1)[1]
                head, _, help_ = body.partition("|")
                p = head.split(None, 1)
                if not p:
                    continue
                out[p[0]] = {"value": p[1] if len(p) > 1 else "", "help": help_.strip()}
            return out
        r = self.must("CFG %s" % key)
        for ln in r.lines:
            if not ln.upper().startswith("CFGK"):
                continue
            body = ln.split(None, 1)[1]
            head, _, help_ = body.partition("|")
            p = head.split(None, 1)
            if p and p[0].lower() == str(key).lower():
                return {p[0]: {"value": p[1].strip() if len(p) > 1 else "", "help": help_.strip()}}
        raise ArmError(90, "配置项 %s 不存在" % key)

    def cfgSet(self, key, value):
        self.must("CFG %s %s" % (key, value)); return True

    def save(self, what="ALL"):
        self.must("SAVE %s" % what, timeout=max(self.timeout, 4.0)); return True

    def reboot(self):
        try:
            self.must("REBOOT", timeout=2.0)
        except (ArmError, LinkClosed):
            pass
        return True

    def factory(self):
        try:
            self.must("FACTORY", timeout=2.0)
        except (ArmError, LinkClosed):
            pass
        return True

    def calib(self, axis, end, us=None):
        self.must("CALIB %d %s%s" % (int(axis), end, (" %d" % int(us)) if us is not None else "")); return True

    def axisDir(self, axis, d):
        self.must("AXIS %d DIR %d" % (int(axis), 1 if d >= 0 else -1)); return True

    def axisRange(self, axis, ang_deg):
        self.must("AXIS %d RANGE %.1f" % (int(axis), float(ang_deg))); return True

    def axisSpeed(self, axis, deg_per_s):
        self.must("AXIS %d SPEED %.1f" % (int(axis), float(deg_per_s))); return True

    def links(self, L1, L2, L3, shoulderH, baseR):
        self.must("DH %.1f %.1f %.1f %.1f %.1f" % (L1, L2, L3, shoulderH, baseR)); return True

    def monitor(self, hz=10, on=True):
        self.must("MON %s" % ("START %d" % int(hz) if on else "STOP")); return True

    def eventsOn(self, on=True):
        self.must("EVT %s" % ("ON" if on else "OFF")); return True

    def raw(self, line):
        return self.cmd(line)


# ============================================================ ModbusMaster ====
class ModbusMaster(object):
    """标准 Modbus TCP 主站。地址一律 **0 基**（用 mb_addr() 换算习惯地址）。"""
    _tid = 0
    _tidLock = threading.Lock()

    def __init__(self, host, port=502, unit=1, timeout=1.0, connect_timeout=None):
        self.host, self.port, self.unit = host, int(port), int(unit)
        self.timeout = float(timeout)
        self.connect_timeout = connect_timeout or (self.timeout + 2.0)
        self._sock = None
        self._lock = threading.RLock()
        self.rx_bytes = 0
        self.tx_bytes = 0

    # ------------------------------------------------------------ 连接 -------
    def _ensure(self):
        if self._sock is not None:
            return
        s = socket.create_connection((self.host, self.port), self.connect_timeout)
        s.settimeout(self.timeout)
        self._sock = s

    def close(self):
        with self._lock:
            if self._sock:
                try:
                    self._sock.close()
                except OSError:
                    pass
            self._sock = None

    def _nextTid(self):
        with ModbusMaster._tidLock:
            ModbusMaster._tid = (ModbusMaster._tid + 1) & 0xFFFF
            return ModbusMaster._tid

    def _txn(self, pdu):
        tid = self._nextTid()
        adu = struct.pack(">HHHB", tid, 0, len(pdu) + 1, self.unit) + pdu
        with self._lock:
            for attempt in range(2):
                try:
                    self._ensure()
                    self._sock.sendall(adu)
                    self.tx_bytes += len(adu)
                    head = self._recvExact(8)
                    self.rx_bytes += 8
                    rtid, pid, ln = struct.unpack(">HHH", head[:6])
                    unit, fc = head[6], head[7]
                    body = self._recvExact(max(0, ln - 2))
                    self.rx_bytes += len(body)
                    if fc & 0x80:
                        code = body[0] if body else 0
                        raise ModbusException(fc & 0x7F, code)
                    return fc, body
                except (ModbusException,):
                    raise
                except (OSError, socket.timeout) as e:
                    self.close()
                    if attempt == 1:
                        raise ModbusTimeout("%s:%d 无应答（%s）" % (self.host, self.port, e))
                    time.sleep(0.05)
        raise ModbusTimeout("unreachable")

    def _recvExact(self, n):
        buf = b""
        while len(buf) < n:
            chunk = self._sock.recv(n - len(buf))
            if not chunk:
                raise ModbusTimeout("连接被对端关闭")
            buf += chunk
        return buf

    # ------------------------------------------------------------ 读 ---------
    def _readBits(self, fc, addr, qty):
        fc2, body = self._txn(struct.pack(">BHH", fc, addr, qty))
        nb = body[0] if body else 0
        data = body[1:1 + nb]
        return [(data[i >> 3] >> (i & 7)) & 1 for i in range(qty)]

    def _readRegs(self, fc, addr, qty):
        fc2, body = self._txn(struct.pack(">BHH", fc, addr, qty))
        data = body[1:1 + (body[0] if body else 0)]
        return [struct.unpack(">H", data[i * 2:i * 2 + 2])[0] for i in range(qty)]

    def read_coils(self, addr, qty):            return self._readBits(1, addr, qty)
    def read_discrete_inputs(self, addr, qty):  return self._readBits(2, addr, qty)
    def read_input_registers(self, addr, qty):  return self._readRegs(4, addr, qty)
    def read_holding_registers(self, addr, qty):return self._readRegs(3, addr, qty)

    # ------------------------------------------------------------ 写 ---------
    def write_coil(self, addr, value):
        self._txn(struct.pack(">BHH", 5, addr, 0xFF00 if value else 0x0000))
        return True

    def write_register(self, addr, value):
        self._txn(struct.pack(">BHH", 6, addr, int(value) & 0xFFFF))
        return True

    def write_coils(self, addr, values):
        vals = [1 if v else 0 for v in values]
        nb = (len(vals) + 7) // 8
        packed = bytearray(nb)
        for i, v in enumerate(vals):
            if v:
                packed[i >> 3] |= 1 << (i & 7)
        self._txn(struct.pack(">BHHB", 15, addr, len(vals), nb) + bytes(packed))
        return True

    def write_registers(self, addr, values):
        vals = [int(v) & 0xFFFF for v in values]
        self._txn(struct.pack(">BHHB", 16, addr, len(vals), len(vals) * 2) +
                  b"".join(struct.pack(">H", v) for v in vals))
        return True

    def raw(self, fc, payload=b""):
        fc2, body = self._txn(struct.pack(">B", fc) + bytes(payload))
        return struct.pack(">B", fc2) + body


# =============================================================== PlcBridge ====
class PlcBridge(object):
    """MBCFG MODE HOST 时的搬运工：上位机当 Modbus 主站，替臂读写 PLC。"""
    N_ERR_BLINK = 5

    def __init__(self, arm, plc=None, period=0.05, on_log=None):
        self.arm = arm
        self.plc = plc
        self.period = float(period)
        self.on_log = on_log
        self._run = False
        self._thr = None
        self._lock = threading.Lock()
        self._need = []
        self._snap = {"plcAgeMs": -1, "reads": 0, "writes": 0, "errors": 0, "mode": "-",
                      "skips": 0, "lastMs": 0.0, "errText": ""}
        self._filter = None
        self._mapVer = None
        self._fails = 0

    def start(self):
        with self._lock:
            if self._run:
                return True
            self._run = True
        self._thr = threading.Thread(target=self._loop, name="plc-bridge", daemon=True)
        self._thr.start()
        self._log("PLC 桥已启动（周期 %.0f ms）" % (self.period * 1000))
        return True

    def stop(self):
        with self._lock:
            self._run = False
        t = self._thr
        self._thr = None
        if t and t.is_alive():
            t.join(timeout=2.0)
        self._log("PLC 桥已停止")

    @property
    def running(self):
        return self._run

    def setFilter(self, fn):
        """fn(kind, area, addr, vals) -> vals | None（None = 本条不搬运）"""
        self._filter = fn

    def snapshot(self):
        with self._lock:
            return dict(self._snap)

    def _log(self, t):
        cb = self.on_log
        if cb:
            try:
                cb(t)
            except Exception:
                pass

    def _bump(self, key, n=1):
        with self._lock:
            self._snap[key] = self._snap.get(key, 0) + n

    def _refreshNeed(self):
        try:
            self._need = self.arm.plcNeed()
        except (ArmError, LinkClosed, MbError) as e:
            self._log("PLC NEED 失败: %s" % e)
            self._need = []

    def _loop(self):
        while self._run:
            t0 = time.time()
            try:
                self.step()
                self._fails = 0
            except (ModbusTimeout, ModbusException, ArmError, LinkClosed, MbError) as e:
                self._fails += 1
                with self._lock:
                    self._snap["errors"] = self._snap.get("errors", 0) + 1
                    self._snap["errText"] = str(e)
                if self._fails == 1 or self._fails % 20 == 0:
                    self._log("搬运失败(%d): %s" % (self._fails, e))
                if self.plc is not None:
                    try:
                        self.plc.close()
                    except Exception:
                        pass
                if self._fails >= self.N_ERR_BLINK and isinstance(e, (ModbusTimeout, LinkClosed)):
                    self._log("连续 %d 次失败 → PLC 桥停止" % self._fails)
                    self._run = False
                    break
            except Exception as e:                                  # 不静默吞
                self._log("PLC 桥异常: %r" % (e,))
                with self._lock:
                    self._snap["errors"] = self._snap.get("errors", 0) + 1
                    self._snap["errText"] = repr(e)
            left = self.period - (time.time() - t0)
            if left > 0:
                time.sleep(left)

    FC_OF = {"COIL": 1, "DISC": 2, "HR": 3, "IR": 4}
    WFC_OF = {"COIL": 15, "HR": 16}

    def step(self):
        t_start = time.time()
        st = self.arm.plcStat()
        with self._lock:
            self._snap["mode"] = st.get("mode", "-")
            self._snap["plcAgeMs"] = _to_i(st.get("age", -1))
        mv = _to_i(st.get("mapVer", -1))
        if not self._need or mv != self._mapVer:
            self._mapVer = mv
            self._refreshNeed()
        if self.plc is None:
            return
        # 1) PUSH：从 PLC 读 → 推给臂
        for nd in self._need:
            if nd.dir != "PUSH":
                continue
            vals = self._plcRead(nd.fc or self.FC_OF.get(nd.plc_area, 3), nd.plc_addr0, nd.qty)
            if vals is None:
                continue
            if self._filter:
                r = self._filter("PUSH", nd.plc_area, nd.plc_addr0, vals)
                if r is None:
                    with self._lock:
                        self._snap["skips"] = self._snap.get("skips", 0) + 1
                    continue
                vals = list(r)
            self.arm.plcPush(nd.zone, nd.start, vals)
            self._bump("reads", len(vals))
        # 2) PULL：取臂映像 → 写 PLC
        for nd in self._need:
            if nd.dir != "PULL":
                continue
            vals = self.arm.plcPull(nd.zone, nd.start, nd.qty)
            if not vals:
                continue
            if self._filter:
                r = self._filter("PULL", nd.plc_area, nd.plc_addr0, vals)
                if r is None:
                    with self._lock:
                        self._snap["skips"] = self._snap.get("skips", 0) + 1
                    continue
                vals = list(r)
            self._plcWrite(nd.fc, nd.plc_addr0, vals)
            self._bump("writes", len(vals))
        # 3) 原始待办
        wq = self.arm.plcWantWrite()
        if wq:
            for area, addr, vals in wq:
                if area == "COIL":
                    if len(vals) == 1:
                        self.plc.write_coil(addr, vals[0])
                    else:
                        self.plc.write_coils(addr, vals)
                else:
                    if len(vals) == 1:
                        self.plc.write_register(addr, vals[0])
                    else:
                        self.plc.write_registers(addr, vals)
                self._bump("writes", len(vals))
            self.arm.plcWriteDone()
        with self._lock:
            self._snap["lastMs"] = round((time.time() - t_start) * 1000.0, 1)

    def _plcRead(self, fc, addr, qty):
        try:
            if fc == 1:
                return self.plc.read_coils(addr, qty)
            if fc == 2:
                return self.plc.read_discrete_inputs(addr, qty)
            if fc == 4:
                return [v & 0xFFFF for v in self.plc.read_input_registers(addr, qty)]
            return [v & 0xFFFF for v in self.plc.read_holding_registers(addr, qty)]
        except ModbusException as e:
            self._log("PLC 读异常: %s" % e)
            return None

    def _plcWrite(self, fc, addr, vals):
        bit_area = fc in (5, 15) or (fc == 0 and len(vals) and max(vals) <= 1)
        if bit_area:
            if len(vals) == 1:
                self.plc.write_coil(addr, vals[0])
            else:
                self.plc.write_coils(addr, vals)
        else:
            if len(vals) == 1:
                self.plc.write_register(addr, vals[0])
            else:
                self.plc.write_registers(addr, vals)


# ================================================================ discover ====
def discover(timeout=1.2, port=48898):
    """广播找设备，返回 [{ip, sn, name, port, ver, mode}, ...]"""
    out = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    except OSError:
        return out
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.settimeout(0.25)
    payload = b"ARP Discover\r\n"
    for target in ("255.255.255.255", "<broadcast>"):
        try:
            s.sendto(payload, (target, port))
        except OSError:
            continue
    t0 = time.time()
    seen = set()
    while time.time() - t0 < timeout:
        try:
            data, addr = s.recvfrom(2048)
        except (socket.timeout, OSError):
            continue
        txt = data.decode("utf-8", "replace").strip()
        if not txt.upper().startswith("ARP"):
            continue
        d = parse_kv(txt)
        ip = d.get("ip") or addr[0]
        if ip in seen:
            continue
        seen.add(ip)
        out.append({"ip": ip, "sn": d.get("sn", ""), "name": txt.split()[1] if len(txt.split()) > 1 else "ABB5S3",
                    "port": _to_i(d.get("port", 5000)) or 5000, "ver": d.get("ver", ""),
                    "mode": d.get("mode", ""), "mbport": _to_i(d.get("mbport", 502)) or 502})
    s.close()
    return out
