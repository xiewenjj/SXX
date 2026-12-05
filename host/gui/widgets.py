# -*- coding: utf-8 -*-
"""通用控件 + 线程安全 UI 派发器 + 页面基类（gui 包的公共底座）。

包含
  * UiBridge     —— core 的后台线程回调 → Tk 主线程 的唯一通道（硬性要求 2）
  * AppContext   —— 把 arm / modbus 主站 / plc 桥 / 主题 / 提示通道打包传给各页
  * BaseTab      —— 每个 Notebook 页的基类（on_status / on_event / refresh / 安全调用）
  * JogButton    —— "按下点动、松开停止"的示教盒按钮（硬性要求 3）
  * Lamp/LampRow —— 在线灯、使能灯、报警灯
  * LimitBar     —— 软限位条（超限段标红）
  * BitGrid      —— IN/OUT 32 位位灯阵列（Canvas 自绘）
  * ErrorBar     —— 顶部红色错误条
  * ScrollableFrame / Section / form_dialog —— 表单与分组
  * 地址换算 —— 40011(习惯) <-> Z10(0 基) <-> 0x000A

本文件不碰网络与并发原语（连接、字节打包、线程都在 core），也不出现任何发往臂的命令串。
Python 3.8 兼容。
"""

import csv
from collections import deque

import tkinter as tk
from tkinter import ttk, messagebox, filedialog


# ===========================================================================
# 常量（轴定义来自 docs/01，区/功能码来自 docs/03、docs/04）
# ===========================================================================
AXIS_NAMES = ("J1", "J2", "J3", "J4", "J5")
AXIS_LABELS = ("底座", "大臂", "小臂", "俯仰", "夹具轴")
AXIS_COUNT = 5

#: PLC 映像区（core API plcPush/plcPull 的 zone 取值，见 docs/07）
ZONE_BITS = ("IN", "OUT")
ZONE_WORDS = ("W", "R", "U", "EXT")
ZONE_QTY = {"IN": 32, "OUT": 32, "W": 16, "R": 16, "U": 16, "EXT": 16}
ZONE_KIND = {"IN": "bit", "OUT": "bit", "W": "word", "R": "word", "U": "word", "EXT": "word"}

#: Modbus 区名 -> (习惯地址基址, 读功能码, 写功能码, 中文区名)
MB_AREAS = (
    ("COIL", 1, "FC01", "FC05/15", "线圈 0x"),
    ("DISC", 10001, "FC02", "-", "离散输入 1x"),
    ("INPUT", 30001, "FC04", "-", "输入寄存器 3x"),
    ("HR", 40001, "FC03", "FC06/16", "保持寄存器 4x"),
)
MB_AREA_NAMES = dict((a[0], a[3]) for a in MB_AREAS)
MB_AREA_BASE = dict((a[0], a[1]) for a in MB_AREAS)
MB_AREA_READ_FC = {"COIL": "FC01", "DISC": "FC02", "HR": "FC03", "INPUT": "FC04"}
MB_AREA_WRITE_FC = {"COIL": "FC05/FC15", "HR": "FC06/FC16", "DISC": "只读", "INPUT": "只读"}

#: 功能码下拉（docs/07 的 ModbusMaster 能力）
MB_FUNCTIONS = (
    ("FC01", "read_coils", "COIL", "读线圈", "r"),
    ("FC02", "read_discrete_inputs", "DISC", "读离散输入", "r"),
    ("FC03", "read_holding_registers", "HR", "读保持寄存器", "r"),
    ("FC04", "read_input_registers", "INPUT", "读输入寄存器", "r"),
    ("FC05", "write_coil", "COIL", "写单线圈", "w"),
    ("FC06", "write_register", "HR", "写单寄存器", "w"),
    ("FC15", "write_coils", "COIL", "写多线圈", "w"),
    ("FC16", "write_registers", "HR", "写多寄存器", "w"),
)
MB_FC_MAP = dict((f[0], f) for f in MB_FUNCTIONS)

#: 运行状态（Status.run 的取值，是 dataclass 字段值而不是发往臂的命令）
RUN_STATES = ("IDLE", "RUN", "HOLD", "STEP", "ESTOP", "ALARM", "HOMING")
RUN_BLOCKING = ("ESTOP", "ALARM")
#: 运行模式（Status.mode / setMode 的参数取值）
MODES = ("AUTO", "MANUAL", "TEACH")
#: Modbus 主从模式（mbCfg(mode=...) 的参数取值）
MB_MODES = ("ARM", "HOST", "SLAVE", "OFF")

MAX_POINTS = 32


# ===========================================================================
# 小工具
# ===========================================================================
def fnum(v, nd=1, dash="-"):
    """安全的数字格式化（None / 非数字返回 dash）。"""
    try:
        return "%.*f" % (int(nd), float(v))
    except (TypeError, ValueError):
        return dash


def fsigned(v, nd=1, dash="-"):
    try:
        return "%+.*f" % (int(nd), float(v))
    except (TypeError, ValueError):
        return dash


def hex16(v):
    """0..65535 -> 0xXXXX；负数按补码显示。"""
    try:
        n = int(v)
    except (TypeError, ValueError):
        return "-"
    if n < 0:
        n &= 0xFFFF
    return "0x%04X" % (n & 0xFFFF)


def habit_addr(area, zero_based):
    """0 基地址 -> PLC 习惯地址（COIL 写 5 位 00001，HR 写 40001…）。"""
    base = MB_AREA_BASE.get(area, 1)
    return int(zero_based) + base


def habit_text(area, zero_based):
    """0 基 -> 5 位习惯地址文本（线圈 00021 / 保持 40011 / 输入 30005）。"""
    return "%05d" % (int(zero_based) + MB_AREA_BASE.get(area, 1))


def addr_from_text(area, text):
    """把用户输入解析成 0 基地址。

    接受：习惯地址(40011 / 00021 / 30005)、带 Z 前缀的 0 基(Z10)、纯 0 基(区基址以下)。
    返回 (zero_based, 说明) —— 出错时 zero_based 为 None。
    """
    raw = ("" if text is None else str(text)).strip()
    if not raw:
        return None, "地址不能为空"
    base = MB_AREA_BASE.get(area, 1)
    neg = raw.startswith("-")
    body = raw[1:] if neg else raw
    if body[:1] in ("Z", "z"):
        try:
            z = int(body[1:], 10)
        except ValueError:
            try:
                z = int(body[1:], 0)
            except ValueError:
                return None, "Z 前缀后面必须是十进制或 0x 十六进制"
        return (z if not neg else -z), "0 基(Z) %d" % z
    try:
        n = int(body, 10)                 # 先按十进制，"00021" 这种带前导零才不会被当成八进制
    except ValueError:
        try:
            n = int(body, 0)              # 允许 0x9C4A 这种写法
        except ValueError:
            return None, "地址不是数字：%s" % raw
    if neg:
        n = -n
    if n >= base:                        # 习惯地址写法：40011 / 00021 / 30005
        return n - base, "习惯地址 %05d -> 0 基 %d" % (n, n - base)
    return n, "小于区基址 %d，按 0 基地址 %d 处理（要写习惯地址请补基址，或在前面加 Z 明确表示 0 基）" % (
        base, n)


def parse_float_list(text, count=None):
    """把 "1,2,3" / "1 2 3" 解析成 float 列表。"""
    if text is None:
        return []
    t = str(text).replace("，", ",").replace(";", ",")
    parts = [p for p in t.replace("\t", " ").replace(",", " ").split() if p != ""]
    out = []
    for p in parts:
        try:
            out.append(float(p))
        except ValueError:
            raise ValueError("无法解析的数字：%s" % p)
    if count is not None and len(out) != count:
        raise ValueError("需要 %d 个值，实际 %d 个" % (count, len(out)))
    return out


def parse_int_list(text):
    out = []
    for v in parse_float_list(text):
        out.append(int(round(v)))
    return out


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def now_text():
    import time
    return time.strftime("%H:%M:%S")


def stamp_text():
    import time
    return time.strftime("%Y-%m-%d %H:%M:%S")


# ===========================================================================
# UiBridge —— 线程安全 UI 派发器
# ===========================================================================
class UiBridge(object):
    """core 的回调在后台线程里触发，控件只能在主线程操作 —— 本类是两者之间唯一通道。

    工作方式：
      * 后台线程只调用 post()/on_event()/on_state()，把 (函数, 参数) 塞进 deque
        （CPython 里 deque 两端 append/popleft 是原子的，不需要加锁，也就不必引入任何并发模块）；
      * 主窗口 attach() 之后，用 widget.after() 定时把队列里的东西在主线程执行；
      * 还没 attach 时先缓存在同一个 deque 里，attach 后立刻补发（连接往往发生在建窗之前）。

    用法（gui_app.py 里）：
        ui = UiBridge()
        arm = ArmLink(ip, port, on_event=ui.on_event, on_state=ui.on_state)
        win = MainWindow(ctx, ui)          # 内部调用 ui.attach(win)
    """

    MAX_PENDING = 4000        # 超过就丢最老的，防止臂狂发事件把界面压死
    BURST = 128               # 每轮最多处理多少条

    def __init__(self, poll_ms=16):
        self._q = deque()
        self._latest = {}
        self._subs = {}
        self._widget = None
        self._job = None
        self._poll = max(5, int(poll_ms))
        self._dropped = 0
        self._handled = 0
        self._paused = False

    # -- 主线程 ------------------------------------------------------------
    def attach(self, widget):
        """主窗口建好后调用，开始用 after 排空队列。"""
        self._widget = widget
        if self._job is not None:
            try:
                widget.after_cancel(self._job)
            except Exception:
                pass
            self._job = None
        self._schedule()

    def detach(self):
        w = self._widget
        self._widget = None
        if self._job is not None and w is not None:
            try:
                w.after_cancel(self._job)
            except Exception:
                pass
        self._job = None

    def _schedule(self):
        w = self._widget
        if w is None:
            return
        try:
            self._job = w.after(self._poll, self._tick)
        except Exception:
            self._job = None

    def _tick(self):
        self._job = None
        n = 0
        while n < self.BURST:
            if self._paused:
                break
            try:
                item = self._q.popleft()
            except IndexError:
                break
            n += 1
            self._handled += 1
            kind = item[0]
            try:
                if kind == "call":
                    _, fn, args, kw = item
                    fn(*args, **kw)
                else:
                    _, name, args = item
                    for fn in list(self._subs.get(name, ())):
                        fn(*args)
            except Exception as exc:            # 单个回调炸了不能带崩主循环
                self._report(exc)
        for key in list(self._latest.keys()):
            if key in self._latest:
                fn, args, kw = self._latest.pop(key)
                try:
                    fn(*args, **kw)
                except Exception as exc:
                    self._report(exc)
        self._schedule()

    def _report(self, exc):
        try:
            import traceback
            traceback.print_exc()
        except Exception:
            pass

    # -- 任意线程 ----------------------------------------------------------
    def post(self, fn, *args, **kwargs):
        """在后台线程里安全地安排一次主线程调用。"""
        if len(self._q) >= self.MAX_PENDING:
            try:
                self._q.popleft()
                self._dropped += 1
            except IndexError:
                pass
        self._q.append(("call", fn, args, kwargs))

    def post_latest(self, key, fn, *args, **kwargs):
        """同一个 key 只保留最后一次（用于高频的状态刷写）。"""
        self._latest[key] = (fn, args, kwargs)
        if len(self._q) >= self.MAX_PENDING:
            self.post(lambda: None)

    def emit(self, name, *args):
        """按订阅名派发（线程安全）。"""
        if len(self._q) >= self.MAX_PENDING:
            try:
                self._q.popleft()
                self._dropped += 1
            except IndexError:
                pass
        self._q.append(("evt", name, args))

    def subscribe(self, name, fn):
        self._subs.setdefault(name, []).append(fn)

    def unsubscribe(self, name, fn):
        lst = self._subs.get(name, [])
        if fn in lst:
            lst.remove(fn)

    def wrap(self, fn):
        """把一个主线程函数包成可交给 core 的任意回调。"""
        def _wrapper(*args, **kwargs):
            self.post(fn, *args, **kwargs)
        return _wrapper

    # 直接给 ArmLink 构造函数用的两个入口 ---------------------------------
    def on_event(self, line):
        self.emit("arm_event", line)

    def on_state(self, connected, why=""):
        self.emit("arm_state", connected, why)

    @property
    def dropped(self):
        return self._dropped

    @property
    def handled(self):
        return self._handled

    def set_paused(self, flag):
        self._paused = bool(flag)

    @property
    def pending(self):
        return len(self._q)


# ===========================================================================
# AppContext
# ===========================================================================
class AppContext(object):
    """各页共用的环境（对象 + 回调通道），避免任何 gui 文件 import core。

    arm        —— core.ArmLink 实例（或 tests.fake_core 的假对象）
    plc        —— core.ModbusMaster 实例（已连 PLC 的），可为 None
    plc_bridge —— core.PlcBridge 实例，可为 None
    mb_factory / plc_factory / discover_fn —— 由 gui_app 注入的 core 工厂函数
    ui         —— UiBridge
    theme      —— Theme
    """

    def __init__(self, arm=None, plc=None, plc_bridge=None, theme=None, ui=None,
                 mb_factory=None, plc_factory=None, discover_fn=None, mb_addr_fn=None,
                 periodic_ms=100, demo=False):
        self.arm = arm
        self.plc = plc
        self.plc_bridge = plc_bridge
        self.theme = theme
        self.ui = ui
        self.mb_factory = mb_factory
        self.plc_factory = plc_factory
        self.discover_fn = discover_fn
        self.mb_addr_fn = mb_addr_fn
        self.periodic_ms = periodic_ms
        self.demo = demo
        self.status = None            # 最近一次 Status
        self.last_error = ""
        self.motion_allowed = False
        self.firmware = ""            # HELLO 里的 ver
        self.mb_mode = ""             # 当前 Modbus 主从模式
        self.arm_name = ""
        # 软限位 / 单轴速度：配置页读到后写进来，手动页据此画限位条
        self.axis_limits = [(-150.0, 150.0), (-100.0, 100.0), (-135.0, 135.0),
                            (-90.0, 90.0), (0.0, 90.0)]
        self.axis_speeds = [30, 30, 30, 30, 30]
        self.limits_loaded = False
        self._error_hook = None
        self._info_hook = None
        self._log_hook = None
        self._alert_hook = None

    # 由主窗口注入的提示通道 ------------------------------------------------
    def set_hooks(self, on_error=None, on_info=None, on_log=None, on_alert=None):
        self._error_hook = on_error
        self._info_hook = on_info
        self._log_hook = on_log
        self._alert_hook = on_alert

    def error(self, text):
        self.last_error = str(text)
        if self._error_hook:
            self._error_hook(str(text))

    def info(self, text):
        if self._info_hook:
            self._info_hook(str(text))

    def log(self, level, text):
        if self._log_hook:
            self._log_hook(str(level), str(text))

    def alert(self, text):
        if self._alert_hook:
            self._alert_hook(str(text))

    # 便捷判断 --------------------------------------------------------------
    def connected(self):
        try:
            return bool(self.arm is not None and self.arm.connected)
        except Exception:
            return False

    def bridge_running(self):
        try:
            return bool(self.plc_bridge is not None and self.plc_bridge.running)
        except Exception:
            return False

    def convert(self, area, text):
        """优先用 core.mb_addr，退化到本文件的换算。

        Z 前缀（Z10）本来就是 0 基，直接取数，不再交给换算函数。
        """
        raw = ("" if text is None else str(text)).strip()
        if raw[:1] in ("Z", "z"):
            return addr_from_text(area, raw)
        if self.mb_addr_fn is not None:
            try:
                return int(str(self.mb_addr_fn(area, raw))), "core.mb_addr 换算"
            except Exception:
                pass
        return addr_from_text(area, raw)


# ===========================================================================
# 控件
# ===========================================================================
class Lamp(tk.Canvas):
    """圆点状态灯。"""

    def __init__(self, master, theme, size=16, label="", on_color=None, **kw):
        tk.Canvas.__init__(self, master, width=size + 2, height=size + 2,
                           highlightthickness=0, bd=0,
                           bg=kw.pop("bg", theme.c("panel")), **kw)
        self.theme = theme
        self.size = size
        self._color = theme.c("lamp_off")
        self._oid = self.create_oval(1, 1, size + 1, size + 1, fill=self._color,
                                     outline=theme.c("border_strong"))
        self.label = label

    def set(self, color, ring=None):
        if color == self._color:
            return
        self._color = color
        try:
            self.itemconfig(self._oid, fill=color,
                            outline=ring or self.theme.c("border_strong"))
        except Exception:
            pass

    def set_bool(self, flag, on_color=None, off_color=None):
        self.set(on_color or self.theme.c("lamp_on") if flag
                 else (off_color or self.theme.c("lamp_off")))

    def set_state(self, state):
        """state: 'ok' / 'warn' / 'err' / 'off' / 'idle'。"""
        th = self.theme
        table = {"ok": th.c("lamp_on"), "on": th.c("lamp_on"),
                 "warn": th.c("warn"), "err": th.c("err"),
                 "off": th.c("lamp_off"), "idle": th.c("lamp_set"),
                 "set": th.c("lamp_set")}
        self.set(table.get(state, th.c("lamp_off")))


class JogButton(ttk.Button):
    """按下 = 启动点动，松开 = 停止（示教盒基本要求）。

    只在 <ButtonPress-1>/<ButtonRelease-1> 上挂回调；另外在顶层窗口再兜一次
    <ButtonRelease-1>，防止鼠标移出按钮后松开导致轴一直转。
    """

    def __init__(self, master, text, on_press, on_release=None, theme=None,
                 style="Jog.TButton", tip="", repeat_guard=True, **kw):
        ttk.Button.__init__(self, master, text=text, style=style, takefocus=0, **kw)
        self._on_press = on_press
        self._on_release = on_release
        self._active = False
        self._repeat_guard = repeat_guard
        self.tip = tip
        self.bind("<ButtonPress-1>", self._press, add="+")
        self.bind("<ButtonRelease-1>", self._release, add="+")
        try:
            self.winfo_toplevel().bind("<ButtonRelease-1>", self._release, add="+")
        except Exception:
            pass

    def _press(self, _event=None):
        if self._active and self._repeat_guard:
            return
        if str(self.cget("state")) == "disabled":
            return
        self._active = True
        if self._on_press:
            try:
                self._on_press()
            except Exception as exc:
                self._active = False
                raise

    def _release(self, _event=None):
        if not self._active:
            return
        self._active = False
        if self._on_release:
            self._on_release()

    @property
    def active(self):
        return self._active

    def force_stop(self):
        """安全路径（急停、切页、失去焦点）统一调用。"""
        self._release()


class TogglePill(ttk.Frame):
    """一个带状态灯的开关按钮（使能 ON/OFF 之类）。"""

    def __init__(self, master, theme, text, getter, setter, width=10, **kw):
        ttk.Frame.__init__(self, master)
        self.theme = theme
        self.getter = getter
        self.setter = setter
        self._syncing = False
        style_on = "On.TButton"
        style_off = "Off.TButton"
        self.btn = ttk.Button(self, text=text, width=width, style=style_on,
                              command=self._clicked)
        self.lamp = Lamp(self, theme, size=12)
        self.btn.pack(side="left", padx=(0, 4))
        self.lamp.pack(side="left")
        self._style_on, self._style_off = style_on, style_off
        self.sync()

    def _clicked(self):
        if self._syncing:
            return
        try:
            cur = bool(self.getter())
        except Exception:
            cur = False
        try:
            self.setter(not cur)
        finally:
            self.sync()

    def sync(self):
        try:
            cur = bool(self.getter())
        except Exception:
            cur = False
        self.btn.configure(style=self._style_on if cur else self._style_off)
        self.lamp.set_bool(cur)
        return cur


class ErrorBar(tk.Frame):
    """顶部红色错误条。始终占位（空闲时与背景同色），避免 pack/forget 造成的次序问题。"""

    def __init__(self, master, theme, timeout_ms=6000):
        tk.Frame.__init__(self, master, bg=theme.c("panel"), height=24)
        self.theme = theme
        self.timeout_ms = timeout_ms
        self._job = None
        self._shown = False
        self.var = tk.StringVar(master=self, value="")
        self.lbl = tk.Label(self, textvariable=self.var, bg=theme.c("panel"),
                            fg=theme.c("danger_fg"), font=theme.font("bold"), anchor="w")
        self.lbl.pack(side="left", fill="x", expand=True, padx=6, pady=1)
        self.btn = tk.Button(self, text="知道了", command=self.clear, bd=1,
                             bg=theme.c("panel"), fg=theme.c("danger_fg"),
                             activebackground=theme.c("danger"),
                             activeforeground=theme.c("danger_fg"),
                             font=theme.font("small"))
        self.btn.pack_forget()
        self._paint(False)

    def _paint(self, active):
        bg = self.theme.c("danger") if active else self.theme.c("panel")
        for w in (self, self.lbl, self.btn):
            try:
                w.configure(bg=bg)
            except Exception:
                pass
        if active:
            if not self._shown:
                try:
                    self.btn.pack(side="right", padx=3)
                except Exception:
                    pass
        else:
            try:
                self.btn.pack_forget()
            except Exception:
                pass
        self._shown = active

    def show(self, text, keep=False):
        if not text:
            return
        self.var.set(str(text))
        self._paint(True)
        if self._job:
            try:
                self.after_cancel(self._job)
            except Exception:
                pass
        if not keep and self.timeout_ms > 0:
            self._job = self.after(self.timeout_ms, self.clear)

    def clear(self, _e=None):
        self.var.set("")
        self._paint(False)
        if self._job:
            try:
                self.after_cancel(self._job)
            except Exception:
                pass
            self._job = None

    @property
    def visible(self):
        return self._shown


class LimitBar(tk.Canvas):
    """软限位条：灰=允许区间，红=超限，蓝线=目标，白线=当前。"""

    def __init__(self, master, theme, width=210, height=16, lo=-180.0, hi=180.0):
        tk.Canvas.__init__(self, master, width=width, height=height, bd=0,
                           highlightthickness=0, bg=theme.c("panel"))
        self.theme = theme
        self.w = width
        self.h = height
        self.lo = float(lo)
        self.hi = float(hi)
        self._cur = None
        self._tgt = None
        self.draw()

    def set_range(self, lo, hi):
        self.lo = float(lo)
        self.hi = float(hi)

    def set(self, cur=None, tgt=None):
        if cur is None and tgt is None:
            return
        if cur is not None:
            self._cur = float(cur)
        if tgt is not None:
            self._tgt = float(tgt)
        self.draw()

    def _x(self, v):
        span = self.hi - self.lo
        if span <= 0:
            return 1.0
        return clamp((v - self.lo) / span, -0.02, 1.02)

    def draw(self):
        th = self.theme
        self.delete("all")
        w, h = self.w, self.h
        self.create_rectangle(0, 0, w, h, fill=th.c("bar_bg"), outline=th.c("border"))
        if self._cur is None:
            return
        over = self._cur < self.lo - 1e-9 or self._cur > self.hi + 1e-9
        # 超限部分画红
        if over:
            if self._cur > self.hi:
                x0 = self._x(self.hi) * w
                self.create_rectangle(x0, 0, w, h, fill=th.c("bar_over"), outline="")
            else:
                x1 = self._x(self.lo) * w
                self.create_rectangle(0, 0, x1, h, fill=th.c("bar_over"), outline="")
        else:
            x0 = self._x(self.lo) * w
            x1 = self._x(self.hi) * w
            self.create_rectangle(x0, 0, x1, h, fill=th.c("bar_fill"), outline="")
        if self._tgt is not None:
            xt = self._x(self._tgt) * w
            self.create_line(xt, 0, xt, h, fill=th.c("fg"), width=2)
        xc = self._x(self._cur) * w
        self.create_line(xc, 0, xc, h, fill="#ffffff", width=2)
        self.create_oval(xc - 3, h / 2 - 3, xc + 3, h / 2 + 3,
                         fill=th.c("danger") if over else th.c("panel"),
                         outline=th.c("fg"))


class BitGrid(tk.Canvas):
    """位灯阵列（IN0..31 / OUT0..31）。点击可回调 on_toggle(idx)。"""

    def __init__(self, master, theme, count=32, per_row=16, cell=22, prefix="IN",
                 on_toggle=None):
        self.theme = theme
        self.count = int(count)
        self.per_row = max(1, int(per_row))
        self.cell = int(cell)
        self.prefix = prefix
        self.on_toggle = on_toggle
        rows = (self.count + self.per_row - 1) // self.per_row
        w = self.per_row * (self.cell + 4) + 8
        h = rows * (self.cell + 14) + 6
        tk.Canvas.__init__(self, master, width=w, height=h, bd=0,
                           highlightthickness=0, bg=theme.c("panel"))
        self._items = []
        self._vals = [0] * self.count
        self._build()
        if on_toggle:
            self.bind("<ButtonRelease-1>", self._clicked)

    def _build(self):
        th = self.theme
        c = self.cell
        for i in range(self.count):
            r, col = divmod(i, self.per_row)
            x = 6 + col * (c + 4)
            y = 4 + r * (c + 14)
            rect = self.create_rectangle(x, y, x + c, y + c, fill=th.c("bit_off"),
                                         outline=th.c("bit_edge"))
            num = self.create_text(x + c / 2, y + c + 6, text="%d" % i,
                                   fill=th.c("muted"), font=th.font("small"))
            self._items.append((rect, num))

    def _clicked(self, event):
        c = self.cell
        col = int((event.x - 6) // (c + 4))
        row = int((event.y - 4) // (c + 14))
        if col < 0 or col >= self.per_row or row < 0:
            return
        idx = row * self.per_row + col
        if 0 <= idx < self.count:
            try:
                self.on_toggle(idx)
            except Exception as exc:
                raise

    def update(self, values):
        if not values:
            return
        th = self.theme
        changed = False
        for i in range(min(self.count, len(values))):
            try:
                v = 1 if int(values[i]) else 0
            except (TypeError, ValueError):
                v = 0
            if v == self._vals[i]:
                continue
            self._vals[i] = v
            rect, _num = self._items[i]
            try:
                self.itemconfig(rect, fill=th.c("bit_on") if v else th.c("bit_off"))
                changed = True
            except Exception:
                pass
        return changed

    def set_label(self, prefix):
        self.prefix = prefix


class ScrollableFrame(ttk.Frame):
    """竖向滚动容器（配置页/手动页都要用）。"""

    def __init__(self, master, theme=None, canvas_height=400, **kw):
        ttk.Frame.__init__(self, master)
        self.canvas = tk.Canvas(self, height=canvas_height, bd=0, highlightthickness=0,
                                bg=(theme or _fallback_theme()).c("bg"))
        self.vbar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self)
        self._win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.vbar.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.vbar.pack(side="right", fill="y")
        self.inner.bind("<Configure>", self._on_inner)
        self.canvas.bind("<Configure>", self._on_canvas)
        for seq in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.canvas.bind_all(seq, self._on_wheel, add="+")

    def _on_inner(self, _e=None):
        self.canvas.configure(scrollregion=self.canvas.bbox("all") or (0, 0, 0, 0))

    def _on_canvas(self, e):
        try:
            self.canvas.itemconfigure(self._win, width=e.width)
        except Exception:
            pass

    def _on_wheel(self, event):
        owner = event.widget
        try:
            if owner is not self.canvas and not _is_child(owner, self):
                return
        except Exception:
            pass
        delta = getattr(event, "delta", 0)
        if getattr(event, "num", None) == 4:
            delta = 120
        elif getattr(event, "num", None) == 5:
            delta = -120
        if delta:
            try:
                self.canvas.yview_scroll(int(-delta / 120), "units")
            except Exception:
                pass

    def scroll_to(self, widget):
        try:
            self.canvas.update_idletasks()
            y = widget.winfo_y()
            self.canvas.yview_moveto(max(0.0, y / max(1.0, self.inner.winfo_height())))
        except Exception:
            pass


def _is_child(widget, parent):
    try:
        w = widget
        for _ in range(24):
            if w is parent:
                return True
            w = w.master
            if w is None:
                return False
        return False
    except Exception:
        return False


_FALLBACK = None


def _fallback_theme():
    global _FALLBACK
    if _FALLBACK is None:
        from .theme import Theme
        _FALLBACK = Theme("light")
    return _FALLBACK


def section(parent, theme, title):
    """带标题的分组框，返回 (frame, content_frame)。"""
    fs = ttk.LabelFrame(parent, text=" %s " % title)
    body = ttk.Frame(fs)
    body.pack(fill="both", expand=True, padx=6, pady=4)
    return fs, body


# ===========================================================================
# 表单对话框
# ===========================================================================
def form_dialog(parent, theme, title, fields, message=None):
    """简单输入表单。

    fields: [(key, 标签, 默认值, kind)]，kind ∈ text/int/float/choice
            choice 时第 4 个元素写成 "choice:a|b|c"
    返回 dict（取消返回 None）。
    """
    dlg = tk.Toplevel(parent)
    dlg.title(title)
    dlg.configure(bg=theme.c("bg"))
    dlg.transient(parent)
    dlg.resizable(False, False)
    result = {}
    row = 0
    if message:
        ttk.Label(dlg, text=message, background=theme.c("bg"), foreground=theme.c("muted"),
                  justify="left").grid(row=row, column=0, columnspan=2, sticky="w",
                                       padx=8, pady=(8, 2))
        row += 1
    widgets = []
    for f in fields:
        key, label, default, kind = f[0], f[1], f[2], f[3]
        ttk.Label(dlg, text=label, background=theme.c("bg")).grid(
            row=row, column=0, sticky="w", padx=8, pady=3)
        if kind.startswith("choice:"):
            opts = kind.split(":", 1)[1].split("|")
            var = tk.StringVar(dlg, value=str(default if default is not None else opts[0]))
            w = ttk.Combobox(dlg, textvariable=var, values=opts, width=18, state="readonly")
        else:
            var = tk.StringVar(dlg, value="" if default is None else str(default))
            w = ttk.Entry(dlg, textvariable=var, width=20)
        w.grid(row=row, column=1, sticky="w", padx=8, pady=3)
        widgets.append((key, kind, var, w))
        row += 1

    box = ttk.Frame(dlg, background=theme.c("bg"))
    box.grid(row=row, column=0, columnspan=2, sticky="ew", pady=10)
    ok = [False]

    def _submit(_e=None):
        for key, kind, var, w in widgets:
            txt = var.get().strip()
            if kind in ("int", "float"):
                if txt == "":
                    messagebox.showwarning(title, "%s 不能为空" % key, parent=dlg)
                    return
                try:
                    val = int(txt, 0) if kind == "int" else float(txt)
                except ValueError:
                    messagebox.showwarning(title, "%s 需要填%s" % (key, "整数" if kind == "int" else "小数"),
                                           parent=dlg)
                    return
            else:
                val = txt
            if kind == "name" and not val:
                messagebox.showwarning(title, "%s 不能为空" % key, parent=dlg)
                return
            result[key] = val
        ok[0] = True
        dlg.destroy()

    def _cancel():
        ok[0] = False
        dlg.destroy()

    ttk.Button(box, text="确定", style="Primary.TButton", command=_submit).pack(side="left", padx=6)
    ttk.Button(box, text="取消", command=_cancel).pack(side="left")
    dlg.bind("<Return>", _submit)
    dlg.bind("<Escape>", lambda e: _cancel())
    try:
        x = parent.winfo_rootx() + max(0, (parent.winfo_width() - 340) // 2)
        y = parent.winfo_rooty() + max(0, (parent.winfo_height() - 60 * len(fields)) // 2)
        dlg.geometry("+%d+%d" % (x, y))
    except Exception:
        pass
    if widgets:
        widgets[0][3].focus_set()
    dlg.grab_set()
    parent.wait_window(dlg)
    return result if ok[0] else None


def confirm_danger(parent, theme, title, lines, keyword=None):
    """危险操作二次确认。keyword 不为空时必须一字不差输入才放行。"""
    dlg = tk.Toplevel(parent)
    dlg.title(title)
    dlg.configure(bg=theme.c("danger_soft"))
    dlg.transient(parent)
    dlg.resizable(False, False)
    ans = [False]
    frm = ttk.Frame(dlg, style="Panel.TFrame")
    frm.pack(fill="both", expand=True, padx=10, pady=10)
    ttk.Label(frm, text="⚠ " + title, foreground=theme.c("err"),
              font=theme.font("h2"), background=theme.c("panel")).pack(anchor="w")
    for ln in lines:
        ttk.Label(frm, text=ln, justify="left", wraplength=380,
                  background=theme.c("panel")).pack(anchor="w", pady=(3, 0))
    var = tk.StringVar(dlg)
    inp = None
    if keyword:
        ttk.Label(frm, text="请输入 %s 以确认：" % keyword, background=theme.c("panel")).pack(
            anchor="w", pady=(8, 2))
        inp = ttk.Entry(frm, textvariable=var, width=16)
        inp.pack(anchor="w")

    def _yes(_e=None):
        if keyword and var.get().strip() != keyword:
            messagebox.showwarning(title, "输入不匹配，已取消", parent=dlg)
            return
        ans[0] = True
        dlg.destroy()

    def _no(_e=None):
        ans[0] = False
        dlg.destroy()

    box = ttk.Frame(frm, background=theme.c("panel"))
    box.pack(anchor="e", pady=(12, 0))
    ttk.Button(box, text="确认执行", style="Danger.TButton", command=_yes).pack(side="left", padx=4)
    ttk.Button(box, text="取消", command=_no).pack(side="left")
    dlg.bind("<Escape>", lambda e: _no())
    if inp is not None:
        inp.focus_set()
    dlg.grab_set()
    parent.wait_window(dlg)
    return ans[0]


# ===========================================================================
# CSV 读写（标准库 csv）
# ===========================================================================
def read_csv_rows(path):
    rows = []
    with open(path, "r", newline="", encoding="utf-8-sig") as fh:
        reader = csv.reader(fh)
        for r in reader:
            if r is None:
                continue
            cells = [("" if c is None else str(c).strip()) for c in r]
            if any(cells):
                rows.append(cells)
    return rows


def write_csv_rows(path, rows, header=None):
    with open(path, "w", newline="", encoding="utf-8-sig") as fh:
        writer = csv.writer(fh)
        if header:
            writer.writerow(header)
        for r in rows:
            writer.writerow(["" if v is None else v for v in r])


def ask_open_csv(parent, title="打开 CSV"):
    return filedialog.askopenfilename(parent=parent, title=title,
                                      filetypes=[("CSV 文件", "*.csv"), ("文本", "*.txt"),
                                                 ("所有文件", "*.*")])


def ask_save_csv(parent, title="保存 CSV", default="", ext=".csv"):
    return filedialog.asksaveasfilename(parent=parent, title=title,
                                        defaultextension=ext,
                                        initialfile=default,
                                        filetypes=[("CSV 文件", "*.csv"), ("文本", "*.txt"),
                                                   ("所有文件", "*.*")])


# ===========================================================================
# BaseTab
# ===========================================================================
class BaseTab(ttk.Frame):
    """所有 Notebook 页的基类。

    子类约定：
      * __init__(self, master, ctx) —— 先建控件，再注册回调
      * on_status(st)   —— 主循环 10 Hz 推 Status
      * on_event(line)  —— 臂推来的事件行（已在主线程）
      * on_state(ok,why)—— 连接状态变化
      * refresh()       —— 只在"本页可见"时被主循环按 poll_ms 节奏调用
      * set_motion_allowed(flag) —— 急停/报警时统一禁用运动控件
    """

    title = "页"
    poll_ms = 0            # 0 表示不做周期刷新

    def __init__(self, master, ctx, **kw):
        ttk.Frame.__init__(self, master, **kw)
        self.ctx = ctx
        self.theme = ctx.theme or _fallback_theme()
        self._alive = True
        self._jobs = []

    # -- 生命周期 ----------------------------------------------------------
    def on_shown(self):
        pass

    def on_hidden(self):
        pass

    def on_status(self, st):
        pass

    def on_event(self, line):
        pass

    def on_state(self, connected, why=""):
        pass

    def refresh(self):
        pass

    def set_motion_allowed(self, allowed):
        pass

    def destroy(self):
        self._alive = False
        for job in self._jobs:
            try:
                self.after_cancel(job)
            except Exception:
                pass
        self._jobs = []
        ttk.Frame.destroy(self)

    # -- 帮助方法 ----------------------------------------------------------
    def after_ms(self, ms, fn):
        try:
            self._jobs.append(self.after(int(ms), fn))
        except Exception:
            pass

    def call(self, fn, *args, **kwargs):
        """调用 core 方法并把异常转成红条 + 日志，绝不让界面崩。"""
        name = getattr(fn, "__name__", "操作")
        try:
            return fn(*args, **kwargs)
        except Exception as exc:
            text = "%s 失败：%s" % (name, exc)
            self.ctx.error(text)
            self.ctx.log("ERROR", text)
            return None

    def safe(self, fn, *args, **kwargs):
        """静默版 call（用于高频刷新，出错只记一次）。"""
        try:
            return fn(*args, **kwargs)
        except Exception:
            return None

    def busy(self, fn, *args, **kwargs):
        """带忙碌光标的调用（用于上传下载这类慢操作）。"""
        try:
            self.winfo_toplevel().configure(cursor="watch")
            self.winfo_toplevel().update_idletasks()
        except Exception:
            pass
        try:
            return self.call(fn, *args, **kwargs)
        finally:
            try:
                self.winfo_toplevel().configure(cursor="")
            except Exception:
                pass

    def label(self, parent, text, **kw):
        kw.setdefault("background", self.theme.c("panel"))
        return ttk.Label(parent, text=text, **kw)

    def kv_line(self, parent, col, key, value):
        ttk.Label(parent, text=key, background=self.theme.c("panel"),
                  foreground=self.theme.c("muted"), font=self.theme.font("small")).grid(
            row=col, column=0, sticky="w", pady=1)
        v = ttk.Label(parent, text=value, background=self.theme.c("panel"),
                      font=self.theme.font("mono"))
        v.grid(row=col, column=1, sticky="w", pady=1)
        return v
