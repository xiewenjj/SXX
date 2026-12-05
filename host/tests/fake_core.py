# -*- coding: utf-8 -*-
"""假协议核 —— 实现 docs/07_上位机API.md 里的全部签名，供 GUI 在无 core / 无硬件时验证界面。

  * FakeArmLink      对应 class ArmLink
  * FakeModbusMaster 对应 class ModbusMaster
  * FakePlcBridge    对应 class PlcBridge
  * discover() / mb_addr() 以及 CmdResult / Status / Need / 各类异常

特点
  * 每个方法都把调用记进 self.calls，测试可以断言"按钮确实调了 core 的哪个方法"；
  * status() 会按 jog / moveJ 的指令让角度朝目标走，界面看起来在动；
  * 完全不用 socket / threading，__call__ 式的后台推送由调用方手动 pump()。
本文件不属于 gui 包，只是测试与 --demo 的替身。
"""

import time
from dataclasses import dataclass, field


# ===========================================================================
# 异常与数据类（与 core 一致）
# ===========================================================================
class ArmError(Exception):
    def __init__(self, code, text=""):
        Exception.__init__(self, "ERR %s %s" % (code, text))
        self.code = int(code)
        self.text = str(text)


class MbError(ArmError):
    pass


class LinkClosed(Exception):
    pass


class ModbusException(Exception):
    def __init__(self, fc, code):
        Exception.__init__(self, "Modbus 异常 fc=%s code=%s" % (fc, code))
        self.fc = int(fc)
        self.code = int(code)


class ModbusTimeout(Exception):
    pass


@dataclass
class CmdResult:
    ok: bool = True
    lines: list = field(default_factory=list)
    code: int = 0
    text: str = ""


@dataclass
class Status:
    run: str = "IDLE"
    servo: int = 0
    mode: str = "MANUAL"
    alarm: int = 0
    line: int = 0
    total: int = 0
    prg: str = "-"
    pct: int = 0
    j: list = field(default_factory=lambda: [150.0, 120.3, -45.2, 10.5, 90.0])
    cart: list = field(default_factory=lambda: [123.4, 56.7, -89.0, 12.3])
    us: list = field(default_factory=lambda: [1500, 1500, 1500, 1500, 1500])
    t_ms: int = 0
    wdog_ms: int = 2900
    plc_age_ms: int = 12
    di: list = field(default_factory=lambda: [0] * 32)
    do: list = field(default_factory=lambda: [0] * 32)


@dataclass
class Need:
    dir: str = "PUSH"
    zone: str = "IN"
    start: int = 0
    qty: int = 16
    fc: str = "FC01"
    plcArea: str = "COIL"
    plcAddr0: int = 0


#: 区基址（docs/03）：线圈 00001、离散 10001、输入 30001、保持 40001
AREA_BASE = {"COIL": 1, "DISC": 10001, "INPUT": 30001, "HR": 40001,
             "INP": 30001, "HOLD": 40001}


def mb_addr(area, shown):
    """习惯地址 -> 0 基地址。mb_addr("HR", 40011) == 10。

    接受 "40011" / "00021"（带前导零的 5 位习惯地址）/ "Z10" / "0x9C4A"。
    """
    key = (area or "HR").upper()
    base = AREA_BASE.get(key, 40001)
    s = str(shown).strip()
    if s[:1] in ("Z", "z"):
        s = s[1:]
    try:
        n = int(s, 10)
    except ValueError:
        n = int(s, 0)
    if n >= base:
        return n - base
    return n


# ===========================================================================
# FakeArmLink
# ===========================================================================
KNOWN_PRG = {
    "demo": "!NAME=demo\n10 SERVO ON\n20 MOVEJ P_HOME V40\n30 GRIP 0 T500\n"
            "40 MOVEJ P_PLACE V50\n50 GRIP 100 T500\n60 JMP 20\n99 END\n",
    "pick01": "!NAME=pick01\n10 HOME\n20 WAITB IN1=1 T5000\n30 MBREAD HR 40011 2 TO R0\n"
              "40 OUT OUT2=1\n50 END\n",
}
VALID_HEADS = (
    "MOVEJ", "MOVL", "MOVC", "PULSEJ", "EXTFOLLOW", "SPEED", "ACCEL", "GRIP", "HOME",
    "SERVO", "WAITIN", "DLY", "WAITB", "WAITBANY", "WAITW", "HSO", "HSI", "OUT", "SET",
    "CLR", "PULSEB", "SIGNAL", "MBREAD", "MBWRITE", "MBPULSE", "MBSWAP", "MBRAW",
    "MBWAIT", "LBL", "END", "STOPP", "JMP", "JMPIF", "IF", "ELSE", "ENDIF", "LOOP",
    "ENDLOOP", "WHILE", "ENDWHILE", "CALL", "RET", "STEP", "LET", "CLRVAR", "INC",
    "DEC", "LOG", "EVT", "PAUSE",
)


class FakeArmLink(object):
    """ArmLink 的替身。方法名与签名严格照 docs/07。"""

    def __init__(self, host="192.168.1.66", port=5000, timeout=2.0,
                 on_event=None, on_state=None):
        self.host = host
        self.port = int(port)
        self.timeout = float(timeout)
        self.on_event = on_event
        self.on_state = on_state
        self._connected = False
        self.calls = []                                   # [(方法, args, kwargs)]
        self.status_calls = 0
        self.st = Status()
        self.target = [150.0, 120.3, -45.2, 10.5, 90.0]
        self.jog_dir = [0] * 5
        self.points = {
            "P_HOME": {"j": [150.0, 120.3, -45.2, 10.5, 90.0], "us": [1500] * 5,
                       "v": 40, "note": "原位"},
            "P_PICK": {"j": [60.0, 95.0, -70.0, 0.0, 20.0], "us": [1200, 1800, 1300,
                                                                   1500, 900],
                       "v": 30, "note": "取料"},
            "P_PLACE": {"j": [210.0, 80.0, -60.0, 15.0, 30.0], "us": [1900, 1700, 1400,
                                                                     1550, 1000],
                        "v": 45, "note": "放料"},
        }
        self.programs = dict(KNOWN_PRG)
        self.cfg = {
            "ip_addr": ("192.168.1.66", "静态 IP"),
            "ip_gw": ("192.168.1.1", "网关"),
            "ip_mask": ("255.255.255.0", "子网掩码"),
            "ip_dns": ("192.168.1.1", "DNS"),
            "ip_static": ("1", "1=静态 0=DHCP"),
            "hostname": ("abb5s3", "主机名"),
            "w5500_spi_hz": ("20000000", "SPI 频率"),
            "pca_freq_hz": ("50", "PWM 频率 Hz"),
            "servo_on_boot": ("0", "上电自动使能"),
            "axis1_min_us": ("500", "J1 下限脉宽"),
            "axis1_max_us": ("2500", "J1 上限脉宽"),
            "axis1_range": ("1500", "J1 软限位 0.1°"),
            "axis1_dir": ("1", "J1 方向"),
            "axis1_speed": ("300", "J1 最大速度"),
            "link_l1": ("150.0", "L1"),
            "link_l2": ("140.0", "L2"),
            "link_l3": ("45.0", "L3"),
            "shoulder_h": ("95.0", "肩高 Z0"),
            "base_r": ("45.0", "底座偏移"),
            "mb_mode": ("HOST", "Modbus 模式"),
            "mb_unit": ("1", "从站单元号"),
            "mb_period_ms": ("50", "轮询周期"),
            "mb_timeout_ms": ("300", "Modbus 超时"),
            "mb_retry": ("2", "重试次数"),
            "com_timeout_ms": ("3000", "通讯看门狗"),
            "waitb_action": ("0", "0=报警 1=忽略 2=跳E 3=重试"),
            "hso_autoclr": ("1", "HSO 自动复位"),
            "max_while": ("100000", "WHILE 上限"),
            "allow_mbraw": ("1", "允许 MBRAW"),
            "monitor_hz": ("10", "监视推送 Hz"),
        }
        self.mb_rows = ["COIL Z0..15>IN", "COIL Z16..31>OUT", "IR Z0..15>EXT",
                        "HR Z0..15>W", "HR Z16..31>R"]
        self.log_seq = 100
        self.logs_buf = [
            {"seq": 1, "ms": int(time.time() * 1000) - 8000, "level": "INFO",
             "text": "boot ok, W5500 link UP"},
            {"seq": 2, "ms": int(time.time() * 1000) - 5000, "level": "WARN",
             "text": "servo disabled by watchdog"},
            {"seq": 3, "ms": int(time.time() * 1000) - 1200, "level": "ERROR",
             "text": "MB_TIMEOUT plc 192.168.1.10:502"},
        ]
        self.prg_state = {"st": "IDLE", "line": 0, "total": 0, "instr": "", "waiting": ""}
        self.plc_image = {"IN": [0] * 32, "OUT": [0] * 32, "W": [0] * 16, "R": [0] * 16,
                          "U": [0] * 16, "EXT": [0] * 16}
        self.want_write_q = [("HR", 10, [1234]), ("COIL", 20, [1])]
        self.plc_stat = {"mode": "HOST", "age": 12, "werr": 0, "rerr": 0, "pend": 0,
                         "mapVer": 7}

    # ---------------------------------------------------------------- 基础
    def _rec(self, name, *args, **kwargs):
        self.calls.append((name, args, kwargs))

    def calls_of(self, name):
        return [c for c in self.calls if c[0] == name]

    def last_call(self):
        return self.calls[-1] if self.calls else None

    @property
    def connected(self):
        return self._connected

    def connect(self):
        self._rec("connect")
        self._connected = True
        if self.on_state:
            self.on_state(True, "connected %s" % self.host)
        self._evt("EVT code=1 text=HOST connected")
        return True

    def close(self):
        self._rec("close")
        if self._connected and self.on_state:
            self.on_state(False, "closed")
        self._connected = False
        return True

    def _need(self, name, *args, **kwargs):
        self._rec(name, *args, **kwargs)
        if not self._connected:
            raise LinkClosed("连接已关闭（%s）" % name)

    def _evt(self, line):
        if self.on_event:
            self.on_event(line)

    def pump(self, n=1):
        """测试用：模拟臂主动推 n 行事件。"""
        for i in range(n):
            self._evt("EVT code=%d text=假事件 %d servo=%d" % (100 + i, i, self.st.servo))

    # ---------------------------------------------------------------- 通用
    def cmd(self, line, timeout=None):
        self._rec("cmd", line, timeout)
        return CmdResult(ok=True, lines=["INFO fake=1"], code=0, text="")

    def kv(self, line, key=None):
        self._rec("kv", line, key)
        return {"arm": "ABB5S3", "ver": "1.0.0", "sn": "DEMO00000001"}

    def hello(self):
        self._rec("hello")
        return {"arm": "ABB5S3", "ver": "1.0.0", "sn": "AABBCCDDEEFF",
                "mac": "02:11:22:33:44:01", "build": "demo"}

    def status(self):
        self._rec("status")
        self.status_calls += 1
        st = self.st
        st.j = [round(v, 1) for v in self._simulate()]
        st.us = [int(1500 + v * 5) for v in st.j]
        st.cart = [round(120.0 + st.j[1] * 0.3, 1), round(50.0 + st.j[2] * 0.2, 1),
                   round(-90.0 - st.j[3] * 0.1, 1), round(st.j[3] * 0.5, 1)]
        st.t_ms = int(time.time() * 1000) % 10000000
        if self.status_calls % 10 == 0:
            self._evt("EVT code=0 text=心跳 run=%s" % st.run)
        return Status(**{k: getattr(st, k) for k in st.__dataclass_fields__})

    def _simulate(self):
        out = []
        for i in range(5):
            cur = self.st.j[i] if i < len(self.st.j) else 0.0
            if self.jog_dir[i]:
                cur += self.jog_dir[i] * 1.5
            else:
                tgt = self.target[i]
                cur += (tgt - cur) * 0.25
            out.append(max(-360.0, min(360.0, cur)))
        self.st.j = out
        return out

    def net(self):
        self._rec("net")
        return {"ip": self.host, "gw": "192.168.1.1", "mask": "255.255.255.0",
                "dhcp": "OFF", "link": "UP", "spi": 20000, "rssi": 0,
                "mbm": self.plc_stat["mode"], "plc": "192.168.1.10:502"}

    # ---------------------------------------------------------------- 运动
    def servo(self, on):
        self._need("servo", on)
        self.st.servo = 1 if on else 0
        self._evt("EVT code=%d text=servo" % (0 if on else 60))
        return True

    def estop(self):
        self._need("estop")
        self.st.run = "ESTOP"
        self.st.servo = 0
        self.st.alarm = 1
        return True

    def estopClear(self):
        self._need("estopClear")
        if self.st.run == "ESTOP":
            self.st.run = "IDLE"
            self.st.alarm = 0
        return True

    def home(self):
        self._need("home")
        self.st.run = "HOMING"
        self.target = [150.0, 120.3, -45.2, 10.5, 90.0]
        self.st.prg = "-"
        return True

    def setSpeed(self, pct):
        self._need("setSpeed", pct)
        return True

    def setAccel(self, a):
        self._need("setAccel", a)
        return True

    def setMode(self, m):
        self._need("setMode", m)
        self.st.mode = str(m)
        return True

    def jog(self, axis, direction, speed=None, accel=None):
        self._need("jog", axis, direction, speed, accel)
        ax = int(axis) - 1
        if 0 <= ax < 5:
            self.jog_dir[ax] = int(direction)
            if direction:
                self.st.run = "RUN"
            elif not any(self.jog_dir):
                self.st.run = "IDLE"
        return True

    def moveJ(self, angles, v=None):
        self._need("moveJ", angles, v)
        for i, a in enumerate(list(angles or [])[:5]):
            if a is None:
                continue
            if abs(float(a)) > 180:
                raise ArmError(22, "JOINT_LIMIT axis=%d" % (i + 1))
            self.target[i] = float(a)
        self.st.run = "RUN"
        return True

    def moveL(self, x, y, z, a, v=None):
        self._need("moveL", x, y, z, a, v)
        if abs(float(z)) > 500:
            raise ArmError(21, "IK_FAIL")
        self.target = [float(x) * 0.3, 90.0, -45.0, float(a), self.target[4]]
        self.st.run = "RUN"
        return True

    def grip(self, pct):
        self._need("grip", pct)
        self.target[4] = max(0.0, min(90.0, float(pct) * 0.9))
        return True

    def gripClear(self):
        self._need("gripClear")
        return True

    def alarm(self):
        self._need("alarm")
        if not self.st.alarm:
            return {"code": 0, "text": "none"}
        return {"code": int(self.st.alarm), "text": "ESTOP_ACTIVE（演示）"}

    def alarmClear(self):
        self._need("alarmClear")
        self.st.alarm = 0
        if self.st.run == "ALARM":
            self.st.run = "IDLE"
        return True

    def logs(self, n=20):
        self._need("logs", n)
        return list(self.logs_buf[-int(n):])

    # ---------------------------------------------------------------- 点位
    def ptSave(self, name=None, angles=None):
        self._need("ptSave", name, angles)
        nm = str(name or ("P%d" % (len(self.points) + 1)))[:12]
        j = list(angles if angles is not None else self.st.j)
        while len(j) < 5:
            j.append(0.0)
        self.points[nm] = {"j": [None if v is None else float(v) for v in j],
                           "us": list(self.st.us), "v": 50, "note": ""}
        return nm

    def ptGet(self, name):
        self._need("ptGet", name)
        d = self.points.get(str(name))
        if not d:
            raise ArmError(32, "PT_NOT_FOUND %s" % name)
        return {"name": name, "j": list(d["j"]), "us": list(d["us"]),
                "v": d["v"], "note": d["note"]}

    def ptList(self):
        self._need("ptList")
        return list(self.points.keys())

    def ptDelete(self, name):
        self._need("ptDelete", name)
        self.points.pop(str(name), None)
        return True

    def ptNote(self, name, text):
        self._need("ptNote", name, text)
        d = self.points.get(str(name))
        if d is not None:
            d["note"] = str(text)
            return True
        return False

    # ---------------------------------------------------------------- 程序
    def prgList(self):
        self._need("prgList")
        return list(self.programs.keys())

    def prgGet(self, name):
        self._need("prgGet", name)
        src = self.programs.get(str(name))
        if src is None:
            raise ArmError(31, "PRG_NOT_LOADED %s" % name)
        return src

    def prgPut(self, name, text):
        self._need("prgPut", name, text)
        lines = [ln for ln in str(text).splitlines()]
        for i, ln in enumerate(lines, start=1):
            s = ln.strip()
            if not s or s[0] in ";#!":
                continue
            parts = s.split()
            if parts[0].isdigit():
                parts = parts[1:]
            if not parts:
                continue
            head = parts[0].upper().rstrip(":")
            if head not in VALID_HEADS and not s.endswith(":"):
                return (False, i, "未知指令 %s" % parts[0])
        self.programs[str(name)] = str(text)
        self.st.total = len([ln for ln in lines if ln.strip()
                             and not ln.strip()[0] in ";#!"])
        return (True, 0, "")

    def prgRun(self, name=None):
        self._need("prgRun", name)
        if name is not None and str(name) not in self.programs:
            raise ArmError(31, "PRG_NOT_LOADED")
        self.st.run = "RUN"
        self.st.prg = str(name or self.st.prg or "demo")
        self.prg_state = {"st": "RUN", "line": 1, "total": max(3, self.st.total),
                          "instr": "10 SERVO ON", "waiting": ""}
        return True

    def prgPause(self):
        self._need("prgPause")
        self.st.run = "HOLD"
        self.prg_state["st"] = "HOLD"
        return True

    def prgResume(self):
        self._need("prgResume")
        self.st.run = "RUN"
        self.prg_state["st"] = "RUN"
        return True

    def prgStop(self):
        self._need("prgStop")
        self.st.run = "IDLE"
        self.jog_dir = [0] * 5
        self.prg_state = {"st": "IDLE", "line": 0, "total": self.prg_state.get("total", 0),
                          "instr": "", "waiting": ""}
        return True

    def prgStep(self, n=1):
        self._need("prgStep", n)
        self.st.run = "STEP"
        self.prg_state["st"] = "STEP"
        self.prg_state["line"] = int(self.prg_state.get("line", 0)) + int(n)
        return True

    def prgLoad(self, name):
        self._need("prgLoad", name)
        self.st.prg = str(name)
        return True

    def prgNew(self, name):
        self._need("prgNew", name)
        self.programs.setdefault(str(name),
                                 "!NAME=%s\n10 SERVO ON\n20 MOVEJ P_HOME V30\n99 END\n" % name)
        return True

    def prgDelete(self, name):
        self._need("prgDelete", name)
        self.programs.pop(str(name), None)
        return True

    def prgState(self):
        self._need("prgState")
        d = dict(self.prg_state)
        if d.get("st") == "RUN":
            d["line"] = (int(d.get("line", 0)) % max(1, int(d.get("total", 1) or 1))) + 1
            self.st.line = d["line"]
            self.st.total = d.get("total", 0)
            self.st.pct = int(100.0 * d["line"] / max(1, int(d.get("total", 1) or 1)))
        return d

    # ---------------------------------------------------------------- Modbus / PLC
    def mbCfg(self, **kw):
        self._need("mbCfg", **kw)
        out = {"mode": self.plc_stat["mode"], "plc": "192.168.1.10", "port": 502,
               "period": 50, "timeout": 300, "unit": 1, "conn": "UP", "err": 0,
               "lastOK": 1234, "age": 12, "map": ";".join(self.mb_rows)}
        for k, v in kw.items():
            out[k] = v
        if "mode" in kw:
            self.plc_stat["mode"] = str(kw["mode"])
            self.cfg["mb_mode"] = (str(kw["mode"]), "Modbus 模式")
        return out

    def mbMap(self, spec=None):
        self._need("mbMap", spec)
        if spec is None:
            return list(self.mb_rows)
        if str(spec).upper() == "CLEAR":
            self.mb_rows = []
        else:
            self.mb_rows.append(str(spec))
        return list(self.mb_rows)

    def mbRead(self, area, addr, qty):
        self._need("mbRead", area, addr, qty)
        vals = []
        for i in range(int(qty)):
            a = int(addr) + i
            if a < 0 or a > 65535:
                raise MbError(41, "MB_EXCEPTION ex=2 addr=%d" % a)
            vals.append((a * 7 + 11) % 65536)
        return vals

    def mbWrite(self, area, addr, vals):
        self._need("mbWrite", area, addr, vals)
        return True

    def plcNeed(self):
        self._need("plcNeed")
        return [Need("PUSH", "IN", 0, 16, "FC01", "COIL", 0),
                Need("PUSH", "EXT", 0, 16, "FC04", "IR", 0),
                Need("PULL", "OUT", 0, 16, "FC15", "COIL", 16),
                Need("PULL", "R", 0, 16, "FC16", "HR", 16)]

    def plcPush(self, zone, start, vals):
        self._need("plcPush", zone, start, vals)
        key = str(zone).upper()
        buf = self.plc_image.setdefault(key, [0] * 16)
        for i, v in enumerate(list(vals or [])):
            idx = int(start) + i
            if 0 <= idx < len(buf):
                buf[idx] = int(v)
        if key in ("IN", "OUT"):
            setattr(self.st, "di" if key == "IN" else "do", list(buf))
        self.st.plc_age_ms = 0
        return True

    def plcPull(self, zone, start, qty):
        self._need("plcPull", zone, start, qty)
        buf = self.plc_image.get(str(zone).upper(), [0] * 16)
        out = []
        for i in range(int(qty)):
            idx = int(start) + i
            out.append(buf[idx] if 0 <= idx < len(buf) else 0)
        return out

    def plcWantWrite(self):
        self._need("plcWantWrite")
        return list(self.want_write_q)

    def plcWriteDone(self):
        self._need("plcWriteDone")
        self.want_write_q = []
        return True

    def plcStat(self):
        self._need("plcStat")
        d = dict(self.plc_stat)
        d["age"] = self.st.plc_age_ms
        return d

    def plcReset(self):
        self._need("plcReset")
        self.plc_stat.update({"werr": 0, "rerr": 0, "pend": 0})
        return True

    def sigSet(self, name, val):
        self._need("sigSet", name, val)
        nm = str(name).upper().strip()
        v = int(val)
        for zone in ("IN", "OUT", "W", "R", "U", "EXT"):
            if nm.startswith(zone):
                rest = nm[len(zone):]
                if rest.isdigit():
                    idx = int(rest)
                    buf = self.plc_image.setdefault(zone, [0] * 16)
                    if 0 <= idx < len(buf):
                        buf[idx] = 1 if (zone in ("IN", "OUT") and v) else (v if v else 0)
                        if zone == "IN":
                            self.st.di = list(buf)
                        elif zone == "OUT":
                            self.st.do = list(buf)
                    return True
        return False

    def sigGet(self):
        self._need("sigGet")
        return {"di": list(self.plc_image["IN"]), "do": list(self.plc_image["OUT"]),
                "hr": list(self.plc_image["W"])}

    # ---------------------------------------------------------------- 配置
    def cfgGet(self, key=None):
        self._need("cfgGet", key)
        if key is None:
            return dict((k, v[0]) for k, v in self.cfg.items())
        ent = self.cfg.get(str(key))
        if ent is None:
            raise ArmError(90, "unknown key %s" % key)
        return {str(key): ent[0]}

    def cfgSet(self, key, value):
        self._need("cfgSet", key, value)
        self.cfg[str(key)] = (str(value), self.cfg.get(str(key), ("", ""))[1])
        return True

    def save(self, what="ALL"):
        self._need("save", what)
        return True

    def reboot(self):
        self._need("reboot")
        return True

    def factory(self):
        self._need("factory")
        return True

    def calib(self, axis, end, us=None):
        self._need("calib", axis, end, us)
        return True

    def axisDir(self, a, d):
        self._need("axisDir", a, d)
        return True

    def axisRange(self, a, ang10):
        self._need("axisRange", a, ang10)
        self.cfg["axis%d_range" % int(a)] = (str(ang10), "软限位")
        return True

    def axisSpeed(self, a, v):
        self._need("axisSpeed", a, v)
        return True

    def links(self, L1, L2, L3, shoulderH, baseR):
        self._need("links", L1, L2, L3, shoulderH, baseR)
        return True

    def monitor(self, hz=10, on=True):
        self._need("monitor", hz, on)
        return True

    def eventsOn(self, on=True):
        self._need("eventsOn", on)
        return True


# ===========================================================================
# FakeModbusMaster
# ===========================================================================
class FakeModbusMaster(object):
    """ModbusMaster 的替身：内存里 4 个区，每个 8192 点。"""

    SIZE = 8192

    def __init__(self, host, port=502, unit=1, timeout=1.0, mbap_auto=True):
        self.host = host
        self.port = int(port)
        self.unit = int(unit)
        self.timeout = float(timeout)
        self.mbap_auto = bool(mbap_auto)
        self.opened = True
        self.calls = []
        self.mem = {"COIL": [0] * self.SIZE, "DISC": [0] * self.SIZE,
                    "HR": [0] * self.SIZE, "INPUT": [0] * self.SIZE}
        for i in range(16):
            self.mem["COIL"][i] = i % 2
            self.mem["HR"][10 + i] = 1000 + i * 111
            self.mem["INPUT"][i] = 500 + i
            self.mem["DISC"][i] = (i // 2) % 2

    def _rec(self, name, *a, **kw):
        self.calls.append((name, a, kw))

    def calls_of(self, name):
        return [c for c in self.calls if c[0] == name]

    def _read(self, area, a, n):
        self._rec("read_" + area.lower(), a, n)
        if not self.opened:
            raise ModbusTimeout("主站已关闭")
        if a < 0 or a + n > self.SIZE:
            raise ModbusException(3, 2)
        return list(self.mem[area][a:a + n])

    def _write(self, area, a, vals):
        self._rec("write_" + area.lower(), a, list(vals))
        if not self.opened:
            raise ModbusTimeout("主站已关闭")
        if a < 0 or a + len(vals) > self.SIZE:
            raise ModbusException(16, 2)
        self.mem[area][a:a + len(vals)] = [int(v) & 0xFFFF for v in vals]
        return True

    def read_coils(self, a, n):
        return [1 if v else 0 for v in self._read("COIL", a, n)]

    def read_discrete_inputs(self, a, n):
        return [1 if v else 0 for v in self._read("DISC", a, n)]

    def read_input_registers(self, a, n):
        return self._read("INPUT", a, n)

    def read_holding_registers(self, a, n):
        return self._read("HR", a, n)

    def write_coil(self, a, v):
        return bool(self._write("COIL", a, [1 if v else 0]))

    def write_register(self, a, v):
        return bool(self._write("HR", a, [v]))

    def write_coils(self, a, vals):
        return bool(self._write("COIL", a, [1 if v else 0 for v in vals]))

    def write_registers(self, a, vals):
        return bool(self._write("HR", a, vals))

    def raw(self, fc, payload):
        self._rec("raw", fc, payload)
        return b"\x00\x01\x00\x00\x00\x05\x01\x03\x02"

    def close(self):
        self._rec("close")
        self.opened = False
        return True


# ===========================================================================
# FakePlcBridge
# ===========================================================================
class FakePlcBridge(object):
    """PlcBridge 的替身：不建线程，pump() 手动走一个周期。"""

    def __init__(self, arm, plc=None, period=0.05, on_log=None):
        self.arm = arm
        self.plc = plc
        self.period = float(period)
        self.on_log = on_log
        self.running = False
        self._snap = {"plcAgeMs": -1, "reads": 0, "writes": 0, "errors": 0, "mode": "HOST"}
        self.filter = None
        self.calls = []

    def start(self):
        self.calls.append(("start", (), {}))
        if self.plc is None:
            if self.on_log:
                self.on_log("PLC 桥启动失败：没有主站连接")
            return False
        self.running = True
        self._snap["mode"] = "HOST"
        if self.on_log:
            self.on_log("PLC 桥已启动，周期 %.0f ms" % (self.period * 1000))
        return True

    def stop(self):
        self.calls.append(("stop", (), {}))
        self.running = False
        if self.on_log:
            self.on_log("PLC 桥已停止")
        return True

    def snapshot(self):
        self.calls.append(("snapshot", (), {}))
        return dict(self._snap)

    def setFilter(self, fn):
        self.calls.append(("setFilter", (fn,), {}))
        self.filter = fn
        return True

    def pump(self, n=1):
        """测试用：模拟 n 个搬运周期。"""
        for _ in range(n):
            self._snap["reads"] += 4
            self._snap["writes"] += 2
            self._snap["plcAgeMs"] = int(self.period * 1000)
        return self._snap


# ===========================================================================
# discover
# ===========================================================================
def discover(timeout=1.2):
    return [
        {"name": "arm-demo", "ip": "192.168.1.66", "sn": "AABBCCDDEEFF", "port": 5000,
         "ver": "1.0.0", "mode": "HOST"},
        {"name": "arm-2", "ip": "192.168.1.77", "sn": "001122334455", "port": 5000,
         "ver": "1.0.2", "mode": "ARM"},
    ]
