# -*- coding: utf-8 -*-
"""主窗口：连接面板 + 顶部固定急停条 + Notebook 各页 + 状态刷新循环。

硬性要求落点
  * core 回调一律经 UiBridge（主线程）；本文件里 on_event/on_state 只做转发
  * self.after(periodic_ms) 循环刷新 status()，默认 100 ms
  * 顶部条常驻：IP / 搜索 / 连接 / 状态灯 / 固件版本 / MB 模式 / 重连倒计时 / 速度倍率 / 急停
  * run=ESTOP|ALARM 时禁用所有运动控件，松开仍按着的点动按钮
  * 退出时若程序在运行 → 询问并 prgStop()
"""

import time
import tkinter as tk
from tkinter import ttk, messagebox

from .theme import Theme
from .widgets import (BaseTab, ErrorBar, Lamp, RUN_BLOCKING, _fallback_theme,
                      confirm_danger, fnum)
from .tab_manual import ManualTab
from .tab_points import PointsTab
from .tab_program import ProgramTab
from .tab_plc import PlcTab
from .tab_modbus import ModbusTab
from .tab_config import ConfigTab
from .tab_scope import ScopeTab
from .tab_log import LogTab


TAB_ORDER = ("手动示教", "点位", "示教程序", "PLC 桥", "Modbus", "配置", "示波", "日志")


class MainWindow(tk.Tk):
    """上位机主窗口。"""

    def __init__(self, ctx, ui, host="", port=5000):
        tk.Tk.__init__(self)
        self.ctx = ctx
        self.ui = ui
        ctx.window = self
        self._period = max(40, int(ctx.periodic_ms or 100))
        self._tick_job = None
        self._cycle = 0
        self._connected = False
        self._why = ""
        self._reconnect_at = 0.0
        self._reconnect_left = 0
        self._closing = False
        self._syncing = False
        self._status_errors = 0
        self._last_alarm = -1
        self._last_run = ""
        self._tab_poll = {}
        self.default_host = host or ""
        self.default_port = int(port or 5000)

        self.title("ABB5S3 机械臂上位机 — ACP + Modbus TCP")
        self.geometry("1280x820")
        self.minsize(1080, 660)
        try:
            self.option_add("*Dialog.msg.wrapLength", "6i")
        except Exception:
            pass
        self.style = ttk.Style(self)
        if ctx.theme is None:
            ctx.theme = Theme("light")
        ctx.theme.install(self, self.style)
        ctx.ui = ui
        ui.attach(self)
        ui.subscribe("arm_event", self._ev_event)
        ui.subscribe("arm_state", self._ev_state)

        ctx.set_hooks(on_error=self._hook_error, on_info=self._hook_info,
                      on_log=self._hook_log, on_alert=self._hook_alert)

        self._build_menu()
        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.bind("<Escape>", lambda e: self._stop_jogs())
        self._start_loop()

    # ------------------------------------------------------------------ UI
    @property
    def theme(self):
        return self.ctx.theme or _fallback_theme()

    def _build_menu(self):
        m = tk.Menu(self)
        self.configure(menu=m)
        f = tk.Menu(m, tearoff=False)
        f.add_command(label="连接", command=self._connect)
        f.add_command(label="断开", command=self._disconnect)
        f.add_command(label="搜索设备", command=self._discover)
        f.add_separator()
        f.add_command(label="保存当前页数据…", command=self._export_current)
        f.add_separator()
        f.add_command(label="退出", command=self.on_close)
        m.add_cascade(label="文件", menu=f)

        v = tk.Menu(m, tearoff=False)
        v.add_command(label="切换深色/浅色主题", command=self._toggle_theme)
        v.add_command(label="刷新现在这页", command=self._refresh_visible)
        m.add_cascade(label="视图", menu=v)

        t = tk.Menu(m, tearoff=False)
        t.add_command(label="急停", command=self._estop)
        t.add_command(label="清除急停", command=self._estop_clear)
        t.add_command(label="全部停止点动", command=self._stop_jogs)
        t.add_command(label="回零", command=self._home)
        t.add_separator()
        t.add_command(label="重启机械臂", command=self._reboot)
        m.add_cascade(label="工具", menu=t)

        h = tk.Menu(m, tearoff=False)
        h.add_command(label="使用说明", command=self._show_help)
        h.add_command(label="关于", command=self._about)
        m.add_cascade(label="帮助", menu=h)

    def _build_ui(self):
        th = self.theme
        for w in self.winfo_children():
            if isinstance(w, tk.Menu):        # 菜单条不属于要重建的内容
                continue
            try:
                w.destroy()
            except Exception:
                pass
        self.tabs = {}
        self.tab_frames = {}

        # ---------------- 顶部固定条 ----------------
        top = tk.Frame(self, bg=th.c("panel"), highlightthickness=1,
                       highlightbackground=th.c("border"))
        top.pack(fill="x", side="top")

        r1 = tk.Frame(top, bg=th.c("panel"))
        r1.pack(fill="x", padx=6, pady=4)
        tk.Label(r1, text="设备 IP", bg=th.c("panel"), fg=th.c("fg"),
                 font=th.font("bold")).pack(side="left")
        self.host_var = tk.StringVar(r1, value=self.default_host or "192.168.1.66")
        self.host_entry = ttk.Entry(r1, textvariable=self.host_var, width=16)
        self.host_entry.pack(side="left", padx=4)
        self.host_entry.bind("<Return>", lambda e: self._connect())
        ttk.Button(r1, text="搜索设备", width=9, command=self._discover).pack(side="left",
                                                                             padx=2)
        self.conn_btn = ttk.Button(r1, text="连接", width=8, style="Primary.TButton",
                                   command=self._connect)
        self.conn_btn.pack(side="left", padx=2)
        self.disc_btn = ttk.Button(r1, text="断开", width=8, command=self._disconnect)
        self.disc_btn.pack(side="left", padx=2)
        self.auto_rc = tk.BooleanVar(r1, value=False)
        ttk.Checkbutton(r1, text="自动重连", variable=self.auto_rc,
                        style="Panel.TCheckbutton").pack(side="left", padx=6)
        self.rc_lbl = ttk.Label(r1, text="", width=10, background=th.c("panel"),
                                foreground=th.c("warn"), font=th.font("mono"))
        self.rc_lbl.pack(side="left")

        self.lamp = Lamp(r1, th, size=16)
        self.lamp.pack(side="left", padx=(10, 3))
        self.conn_lbl = ttk.Label(r1, text="离线", background=th.c("panel"),
                                 foreground=th.c("muted"), font=th.font("bold"), width=10)
        self.conn_lbl.pack(side="left")
        self.ver_lbl = ttk.Label(r1, text="固件 -", background=th.c("panel"),
                                 foreground=th.c("muted"), font=th.font("mono"))
        self.ver_lbl.pack(side="left", padx=8)
        self.mbmode_lbl = ttk.Label(r1, text="MB -", background=th.c("panel"),
                                    foreground=th.c("accent"), font=th.font("mono"))
        self.mbmode_lbl.pack(side="left", padx=4)
        self.run_lbl = ttk.Label(r1, text="run=-", background=th.c("panel"),
                                 foreground=th.c("muted"), font=th.font("mono_b"), width=12)
        self.run_lbl.pack(side="left", padx=4)
        self.alarm_lbl = ttk.Label(r1, text="", background=th.c("panel"),
                                   foreground=th.c("err"), font=th.font("bold"))
        self.alarm_lbl.pack(side="left", padx=4)

        # 速度倍率（全局）
        tk.Label(r1, text="总速度", bg=th.c("panel"), fg=th.c("fg"),
                 font=th.font("bold")).pack(side="left", padx=(14, 2))
        self._syncing = True
        self.speed_scale = tk.Scale(r1, from_=1, to=100, resolution=1, orient="horizontal",
                                    showvalue=0, length=120, width=10, sliderlength=12,
                                    command=self._set_speed, bg=th.c("panel"),
                                    troughcolor=th.c("bar_bg"), highlightthickness=0,
                                    font=th.font("small"))
        self.speed_scale.set(100)
        self.speed_scale.pack(side="left")
        self.speed_lbl = ttk.Label(r1, text="100%", width=5, background=th.c("panel"),
                                   foreground=th.c("accent"), font=th.font("mono_b"))
        self.speed_lbl.pack(side="left", padx=2)
        self._syncing = False

        # 急停（永远可见）
        self.estop_chk = tk.BooleanVar(r1, value=False)
        ttk.Checkbutton(r1, text="免确认", variable=self.estop_chk,
                        style="Panel.TCheckbutton").pack(side="right", padx=(0, 4))
        self.estop_btn = tk.Button(r1, text="急 停", bg=th.c("danger"), fg=th.c("danger_fg"),
                                   activebackground="#7f1414",
                                   activeforeground=th.c("danger_fg"),
                                   font=th.font("huge"), bd=3, relief="raised",
                                   takefocus=0, command=self._estop)
        self.estop_btn.pack(side="right", padx=6, pady=1)
        self.estop_clr_btn = ttk.Button(r1, text="清除急停", style="Warn.TButton", width=10,
                                        command=self._estop_clear)
        self.estop_clr_btn.pack(side="right", padx=4)

        r2 = tk.Frame(top, bg=th.c("panel"))
        r2.pack(fill="x", padx=6, pady=(0, 4))
        self.badges = {}
        for key, label in (("servo", "使能"), ("mode", "模式"), ("pos", "J1..J5"),
                           ("cart", "X/Y/Z/A"), ("prg", "程序"), ("wdog", "看门狗"),
                           ("plc", "PLC age"), ("io", "IN/OUT")):
            tk.Label(r2, text=label + " ", bg=th.c("panel"), fg=th.c("muted"),
                     font=th.font("small")).pack(side="left")
            v = tk.Label(r2, text="-", bg=th.c("panel"), fg=th.c("fg"), width=22,
                         anchor="w", font=th.font("mono"))
            v.pack(side="left", padx=(0, 8))
            self.badges[key] = v
        self.badges["servo"].configure(width=6)
        self.badges["mode"].configure(width=7)
        self.badges["wdog"].configure(width=8)
        self.badges["plc"].configure(width=8)

        # 错误条
        self.errbar = ErrorBar(self, th)
        self.errbar.pack(fill="x", side="top")

        # ---------------- Notebook ----------------
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill="both", expand=True, padx=4, pady=4)
        self.nb.bind("<<NotebookTabChanged>>", lambda e: self._tab_changed())

        builders = (
            (ManualTab, "手动示教"),
            (PointsTab, "点位"),
            (ProgramTab, "示教程序"),
            (PlcTab, "PLC 桥"),
            (ModbusTab, "Modbus"),
            (ConfigTab, "配置"),
            (ScopeTab, "示波"),
            (LogTab, "日志"),
        )
        for cls, label in builders:
            try:
                tab = cls(self.nb, self.ctx)
            except Exception as exc:
                tab = ErrorTab(self.nb, self.ctx, "%s 页构建失败：%s" % (label, exc))
            self.nb.add(tab, text=" %s " % label)
            self.tabs[label] = tab
            self._tab_poll[label] = 0
        try:
            self.nb.select(0)
        except Exception:
            pass

        # ---------------- 底部 ----------------
        bottom = tk.Frame(self, bg=th.c("bg"))
        bottom.pack(fill="x", side="bottom")
        tk.Frame(bottom, bg=th.c("border"), height=1).pack(fill="x")
        self.stat_lbl = tk.Label(bottom, text="就绪", bg=th.c("bg"), fg=th.c("muted"),
                                 font=th.font("small"), anchor="w")
        self.stat_lbl.pack(side="left", fill="x", expand=True, padx=6, pady=2)
        self.queue_lbl = tk.Label(bottom, text="", bg=th.c("bg"), fg=th.c("muted"),
                                  font=th.font("small"))
        self.queue_lbl.pack(side="right", padx=6)
        self._apply_motion_state()

    # ------------------------------------------------------------------ 刷新循环
    def _start_loop(self):
        if self._tick_job is not None:
            try:
                self.after_cancel(self._tick_job)
            except Exception:
                pass
        self._tick_job = self.after(self._period, self._tick)

    def set_period(self, ms):
        self._period = max(40, int(ms))
        self.ctx.periodic_ms = self._period
        self._start_loop()

    def _tick(self):
        self._tick_job = self.after(self._period, self._tick)
        if self._closing:
            return
        self._cycle += 1
        try:
            self._poll_once()
        except Exception as exc:
            self._status_errors += 1
            if self._status_errors % 20 == 1:
                self._safe_status("状态轮询异常：%s" % exc)
        if self._cycle % 20 == 0:
            try:
                self.queue_lbl.configure(
                    text="刷新 %d ms  队列 %d  丢弃 %d  已派发 %d" % (
                        self._period, self.ui.pending, self.ui.dropped, self.ui.handled))
            except Exception:
                pass
        self._reconnect_tick()

    def _poll_once(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if self._connected:
            try:
                st = arm.status()
                self._status_errors = 0
            except Exception as exc:
                self._status_errors += 1
                if self._status_errors >= 3:
                    self._ev_state(False, "状态读取失败 %s" % exc)
                return
            self.ctx.status = st
            self._update_top(st)
            for tab in self.tabs.values():
                try:
                    tab.on_status(st)
                except Exception:
                    pass
            self._sync_motion(st)
        else:
            self._safe_status("未连接")

        if not self._connected:
            return
        vis = self._visible_tab()
        if vis is None:
            return
        label, tab = vis
        poll = getattr(tab, "poll_ms", 0) or 0
        if poll <= 0:
            return
        if self._cycle >= self._tab_poll.get(label, 0):
            steps = max(1, int(poll / float(self._period)))
            self._tab_poll[label] = self._cycle + steps
            try:
                tab.refresh()
            except Exception as exc:
                self._safe_status("%s 刷新异常：%s" % (label, exc))

    def _visible_tab(self):
        try:
            cur = self.nb.select()
            for label, tab in self.tabs.items():
                if str(tab) == cur:
                    return label, tab
        except Exception:
            pass
        return None

    def _refresh_visible(self):
        vis = self._visible_tab()
        if vis is None:
            return
        try:
            vis[1].refresh()
            vis[1].on_shown()
        except Exception as exc:
            self._safe_status("刷新失败：%s" % exc)

    # ------------------------------------------------------------------ 顶部显示
    def _update_top(self, st):
        if st is None:
            return
        th = self.theme
        run = str(getattr(st, "run", "") or "-")
        servo = bool(getattr(st, "servo", 0))
        mode = str(getattr(st, "mode", "") or "-")
        alarm = getattr(st, "alarm", 0)
        try:
            alarm = int(alarm)
        except (TypeError, ValueError):
            alarm = 0
        blocked = run in RUN_BLOCKING
        self.run_lbl.configure(text="run=" + run,
                               foreground=th.c("err") if blocked else th.c("ok"))
        self.badges["servo"].configure(text="ON" if servo else "OFF",
                                       foreground=th.c("ok") if servo else th.c("muted"))
        self.badges["mode"].configure(text=mode)
        j = list(getattr(st, "j", []) or [])
        self.badges["pos"].configure(text=" ".join(fnum(x, 1) for x in j[:5]) or "-")
        cart = list(getattr(st, "cart", []) or [])
        self.badges["cart"].configure(
            text=" ".join(fnum(x, 1) for x in cart[:4]) if cart else "-")
        prg = str(getattr(st, "prg", "") or "-")
        line = getattr(st, "line", 0)
        total = getattr(st, "total", 0)
        pct = getattr(st, "pct", 0)
        self.badges["prg"].configure(text="%s %s/%s (%s%%)" % (prg, line, total, pct))
        wd = getattr(st, "wdog_ms", None)
        self.badges["wdog"].configure(text="-" if wd is None else str(wd))
        age = getattr(st, "plc_age_ms", None)
        try:
            age_i = int(age) if age is not None else None
        except (TypeError, ValueError):
            age_i = None
        self.badges["plc"].configure(
            text="-" if age_i is None else ("%d ms" % age_i),
            foreground=th.c("err") if (age_i is not None and age_i > 1000) else th.c("fg"))
        di = list(getattr(st, "di", []) or [])
        do = list(getattr(st, "do", []) or [])
        self.badges["io"].configure(text="IN %s  OUT %s" % (_bitsum(di), _bitsum(do)))
        if alarm != self._last_alarm:
            self._last_alarm = alarm
            if alarm:
                info = self._safe_call(lambda: self.ctx.arm.alarm()) or {}
                text = "报警 %s %s" % (info.get("code", alarm), info.get("text", ""))
                self.alarm_lbl.configure(text=text[:40])
                self.ctx.log("ALARM", text.strip())
                self.errbar.show(text or "臂报警，先看『日志』页")
            else:
                self.alarm_lbl.configure(text="")
        if run != self._last_run:
            self._last_run = run
            if run in RUN_BLOCKING:
                self.errbar.show("运行状态 %s —— 运动控件已锁定，处理完点『清除急停』" % run,
                                 keep=True)
            elif self._last_alarm == 0:
                self.errbar.clear()

    def _safe_call(self, fn):
        try:
            return fn()
        except Exception:
            return None

    def _safe_status(self, text):
        try:
            self.stat_lbl.configure(text=text)
        except Exception:
            pass

    def _sync_motion(self, st):
        blocked = str(getattr(st, "run", "") or "") in RUN_BLOCKING
        allowed = bool(self._connected) and not blocked
        if allowed != self.ctx.motion_allowed:
            self.ctx.motion_allowed = allowed
            self._apply_motion_state()
            if blocked:
                self.ctx.log("WARN", "状态 %s，已禁用全部运动控件" % getattr(st, "run", "?"))

    def _apply_motion_state(self):
        allowed = self.ctx.motion_allowed
        for tab in self.tabs.values():
            try:
                tab.set_motion_allowed(allowed)
            except Exception:
                pass
        for w in (self.speed_scale,):
            try:
                w.configure(state="normal" if self._connected else "disabled")
            except Exception:
                pass

    # ------------------------------------------------------------------ 事件（主线程）
    def _ev_event(self, line):
        for tab in self.tabs.values():
            try:
                tab.on_event(line)
            except Exception:
                pass

    def _ev_state(self, connected, why=""):
        connected = bool(connected)
        self._connected = connected
        self._why = str(why or "")
        th = self.theme
        self.lamp.set_bool(connected)
        self.conn_lbl.configure(text="在线" if connected else "离线",
                                foreground=th.c("ok") if connected else th.c("err"))
        self.conn_btn.configure(state="disabled" if connected else "normal")
        self.disc_btn.configure(state="normal" if connected else "disabled")
        if connected:
            self._reconnect_at = 0.0
            self.rc_lbl.configure(text="")
            self._fetch_identity()
            if self.ctx.arm is not None:
                d = self._safe_call(lambda: self.ctx.arm.mbCfg()) or {}
                mbm = str(d.get("mode", "") or "")
                if mbm:
                    self.ctx.mb_mode = mbm
                    self.mbmode_lbl.configure(text="MB " + mbm)
        else:
            self.ctx.motion_allowed = False
            self._apply_motion_state()
            self.ver_lbl.configure(text="固件 -")
            if self.auto_rc.get() and not self._closing:
                self._reconnect_at = time.time() + 3.0
        for tab in self.tabs.values():
            try:
                tab.on_state(connected, why)
            except Exception:
                pass

    def _fetch_identity(self):
        arm = self.ctx.arm
        if arm is None:
            return
        d = self._safe_call(lambda: arm.hello()) or {}
        ver = str(d.get("ver", "") or "")
        sn = str(d.get("sn", "") or "")
        name = str(d.get("arm", "") or "")
        self.ctx.firmware = ver
        self.ctx.arm_name = name
        self.ver_lbl.configure(text="固件 %s  SN %s" % (ver or "-", (sn or "")[-6:]))
        self.ctx.log("INFO", "已连接 %s ver=%s sn=%s" % (name or "?", ver or "?", sn or "?"))
        self._syncing = True
        try:
            self.speed_scale.set(100)
            self.speed_lbl.configure(text="100%")
        finally:
            self._syncing = False

    # ------------------------------------------------------------------ 连接动作
    def _connect(self):
        arm = self.ctx.arm
        host = (self.host_var.get() or "").strip()
        if not host:
            self.errbar.show("先填设备 IP")
            return
        if arm is None:
            self.errbar.show("没有 ArmLink 对象（启动时 core 缺失？）")
            return
        try:
            if not bool(arm.connected):
                arm.host = host
        except Exception:
            pass
        self._safe_status("正在连接 %s …" % host)
        try:
            ok = bool(arm.connect())
        except Exception as exc:
            self._ev_state(False, str(exc))
            self.errbar.show("连接失败：%s" % exc)
            self.ctx.log("ERROR", "连接 %s 失败：%s" % (host, exc))
            if self.auto_rc.get():
                self._reconnect_at = time.time() + 3.0
            return
        self._ev_state(ok, "已连接" if ok else "连接被拒")
        if ok:
            self.ctx.log("INFO", "已连接 %s" % host)

    def _disconnect(self):
        arm = self.ctx.arm
        if arm is not None:
            self._safe_call(arm.close)
        self._ev_state(False, "用户断开")
        self.auto_rc.set(False)
        self._reconnect_at = 0.0
        self.ctx.log("INFO", "已断开连接")

    def _reconnect_tick(self):
        if self._connected or not self.auto_rc.get() or self._closing:
            return
        if self._reconnect_at <= 0:
            self._reconnect_at = time.time() + 3.0
        left = self._reconnect_at - time.time()
        if left > 0:
            self._reconnect_left = int(left) + 1
            try:
                self.rc_lbl.configure(text="重连 %ds" % self._reconnect_left)
            except Exception:
                pass
            return
        self.rc_lbl.configure(text="重连中…")
        self._reconnect_at = time.time() + 5.0
        self._safe_call(lambda: self.ctx.arm.connect())
        try:
            ok = bool(self.ctx.arm.connected)
        except Exception:
            ok = False
        if ok and not self._connected:
            self._ev_state(True, "自动重连成功")

    def _discover(self):
        fn = self.ctx.discover_fn
        if fn is None:
            self.errbar.show("core.discover() 不可用（没装 core 或 --demo）")
            return
        self._safe_status("正在 UDP 广播搜索设备…")
        try:
            self.configure(cursor="watch")
            self.update_idletasks()
            devs = fn(timeout=1.2) or []
        except Exception as exc:
            self.errbar.show("搜索失败：%s" % exc)
            self.configure(cursor="")
            return
        self.configure(cursor="")
        if not devs:
            self._safe_status("没搜到设备")
            messagebox.showinfo("搜索设备", "没发现机械臂。\n检查网线/同网段/防火墙，"
                                           "或直接在 IP 框里手填地址。",
                                parent=self)
            return
        lines = []
        for d in devs:
            lines.append("%s  ip=%s  port=%s  ver=%s  mode=%s" % (
                d.get("name", "?"), d.get("ip", "?"), d.get("port", 5000),
                d.get("ver", "?"), d.get("mode", "?")))
        picked = _pick_list(self, self.theme, "搜到 %d 台设备" % len(devs), lines)
        if picked is None:
            return
        idx = lines.index(picked)
        dev = devs[idx] if idx < len(devs) else {}
        ip = str(dev.get("ip", "") or "")
        if ip:
            self.host_var.set(ip)
        port = dev.get("port")
        if port:
            try:
                if self.ctx.arm is not None:
                    self.ctx.arm.port = int(port)
            except (TypeError, ValueError):
                pass
        self._safe_status("已选择 %s，点『连接』" % ip)
        self.ctx.log("INFO", "搜索结果：%s" % picked)

    # ------------------------------------------------------------------ 运动/急停
    def _set_speed(self, val):
        if self._syncing:
            return
        try:
            pct = int(round(float(val)))
        except (TypeError, ValueError):
            return
        self.speed_lbl.configure(text="%d%%" % pct)
        arm = self.ctx.arm
        if arm is not None and self._connected:
            self._safe_call(lambda: arm.setSpeed(pct))

    def _estop(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not self.estop_chk.get():
            if not confirm_danger(self, self.theme, "急停",
                                  ["立即断开舵机使能并冻结运动。",
                                   "工件若在空中，臂会停在当前位置（不会掉落）。"],
                                  keyword=""):
                return
        self._stop_jogs()
        try:
            arm.estop()
        except Exception as exc:
            self.errbar.show("急停指令失败：%s（请立即切断舵机电源）" % exc)
            return
        self.errbar.show("急停已触发 —— 排除原因后点『清除急停』", keep=True)
        self.ctx.log("ALARM", "上位机触发急停")

    def _estop_clear(self):
        arm = self.ctx.arm
        if arm is None:
            return
        self._safe_call(arm.estopClear)
        self._safe_call(arm.alarmClear)
        self.errbar.clear()
        self.ctx.log("INFO", "已请求清除急停/报警")

    def _stop_jogs(self):
        for tab in self.tabs.values():
            fn = getattr(tab, "stop_jogs", None)
            if callable(fn):
                try:
                    fn()
                except Exception:
                    pass
        arm = self.ctx.arm
        if arm is not None:
            for i in range(1, 6):
                self._safe_call(lambda i=i: arm.jog(i, 0))

    def _home(self):
        if not self.ctx.motion_allowed:
            self.errbar.show("当前状态不允许回零")
            return
        arm = self.ctx.arm
        if arm is not None:
            self._safe_call(arm.home)

    def _reboot(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not messagebox.askyesno("重启", "重启机械臂会断开连接，确定？", parent=self):
            return
        self._safe_call(arm.reboot)

    def _export_current(self):
        vis = self._visible_tab()
        if vis is None:
            return
        fn = getattr(vis[1], "export_current", None)
        if callable(fn):
            fn()
        else:
            messagebox.showinfo("保存", "这一页没有可导出的数据（点位页/示波页/日志页有）",
                                parent=self)

    # ------------------------------------------------------------------ 主题 / 帮助
    def _toggle_theme(self):
        name = self.theme.other()
        self.ctx.theme = Theme(name)
        self.ctx.theme.install(self, self.style)
        try:
            self.style.theme_use("clam")
        except Exception:
            pass
        self._build_ui()
        self._apply_motion_state()
        self._ev_state(self._connected, self._why)
        self._safe_status("已切换到 %s 主题（示波采样数据已清空）" %
                          ("深色" if name == "dark" else "浅色"))

    def _tab_changed(self):
        prev = getattr(self, "_cur_tab", None)
        vis = self._visible_tab()
        if prev is not None and prev != (vis[0] if vis else None):
            old = self.tabs.get(prev)
            if old is not None:
                try:
                    old.on_hidden()
                except Exception:
                    pass
        self._cur_tab = vis[0] if vis else None
        if vis is not None:
            try:
                vis[1].on_shown()
            except Exception:
                pass

    def _show_help(self):
        messagebox.showinfo("使用说明", HELP_TEXT, parent=self)

    def _about(self):
        messagebox.showinfo("关于",
                            "ABB5S3 机械臂 PC 上位机\n"
                            "界面：Python 标准库 Tkinter（无第三方依赖，可用 PyInstaller 打包）\n"
                            "协议：全部走 host/core.py 的 ArmLink / ModbusMaster / PlcBridge\n"
                            "文档：docs/02 ACP、docs/03 MODBUS 点表、docs/04 示教指令、docs/07 API",
                            parent=self)

    # ------------------------------------------------------------------ 钩子
    def _hook_error(self, text):
        self.errbar.show(text)
        self.ctx.log("ERROR", text)

    def _hook_info(self, text):
        self._safe_status(text)
        self.ctx.log("UI", text)

    def _hook_log(self, level, text):
        tab = self.tabs.get("日志")
        if isinstance(tab, LogTab):
            try:
                tab.add(level, text, src="上位机" if level in ("UI", "INFO") else level)
                return
            except Exception:
                pass

    def _hook_alert(self, text):
        self.errbar.show(text, keep=True)
        self.ctx.log("ALARM", text)

    # ------------------------------------------------------------------ 退出
    def on_close(self):
        if self._closing:
            return
        st = self.ctx.status
        running = False
        try:
            if st is not None and str(getattr(st, "run", "")) in ("RUN", "HOLD", "STEP"):
                running = True
        except Exception:
            pass
        if not running:
            prg = self._safe_call(lambda: self.ctx.arm.prgState()) if self._connected else None
            if isinstance(prg, dict) and str(prg.get("st", "")).upper() in \
                    ("RUN", "HOLD", "STEP"):
                running = True
        if running:
            if not messagebox.askyesno(
                    "程序正在运行",
                    "示教程序还在运行（%s）。退出前要先停止吗？\n\n"
                    "选『是』= 停止程序并退出\n选『否』= 不停止，直接退出\n"
                    "选『取消』= 留在界面" % getattr(st, "prg", "?"),
                    parent=self):
                if not messagebox.askyesno("确认退出", "确定不停止程序直接退出？", parent=self):
                    return
            else:
                self._stop_jogs()
                self._safe_call(lambda: self.ctx.arm.prgStop())
        if self.ctx.plc_bridge is not None and self.ctx.bridge_running():
            if not messagebox.askyesno("PLC 搬运桥还在运行", "退出前停止搬运桥？", parent=self):
                return
            self._safe_call(self.ctx.plc_bridge.stop)
        self._closing = True
        try:
            if self._tick_job is not None:
                self.after_cancel(self._tick_job)
        except Exception:
            pass
        self._tick_job = None
        self._safe_call(lambda: self.ctx.arm.close())
        try:
            self.ui.detach()
        except Exception:
            pass
        try:
            self.destroy()
        except Exception:
            pass


HELP_TEXT = (
    "连接：填 IP 后点『连接』；不知道 IP 就点『搜索设备』（UDP 广播）。\n"
    "手动示教：按住 ± 按钮点动，松开即停；滑条是目标角，点『定位』走关节运动。\n"
    "点位：站好位点『记录当前位置』；双击一行 = 运动到该点；可 CSV 导入导出。\n"
    "示教程序：写指令 -> 『上传』（语法错会跳标红行）-> 『运行』；行号高亮是正在执行的行。\n"
    "PLC 桥：MBCFG MODE HOST 时由本上位机搬运 PLC 信号，本页看描述符/计数/映像。\n"
    "Modbus：A 组自己当主站（可直连臂的 502 端口），B 组让臂当主站。\n"
    "配置：cfgGet 全字段，改完要『写入改动』+『保存 save(ALL)』。\n"
    "示波：Canvas 手绘 5 关节 + X/Y/Z 曲线，左键拖动平移，滚轮缩放。\n"
    "安全：顶部红色『急停』任何页面都能按；run=ESTOP/ALARM 时所有运动控件自动禁用。"
)


class ErrorTab(BaseTab):
    """某个页构建失败时的占位，避免整个程序起不来。"""

    title = "错误"

    def __init__(self, master, ctx, message):
        BaseTab.__init__(self, master, ctx)
        tk.Label(self, text=message, background=self.theme.c("bg"),
                 foreground=self.theme.c("err"), justify="left", wraplength=900,
                 font=self.theme.font("body")).pack(fill="both", expand=True, padx=12,
                                                    pady=12)

    def refresh(self):
        pass


def _bitsum(bits):
    """32 位 0/1 列表 -> 十六进制摘要（bit0 = IN0/OUT0）。"""
    vals = list(bits or [])
    if not vals:
        return "-"
    n = 0
    for i, b in enumerate(vals[:32]):
        try:
            if int(b):
                n |= (1 << i)
        except (TypeError, ValueError):
            continue
    return "0x%08X" % n


def _pick_list(parent, theme, title, values):
    dlg = tk.Toplevel(parent)
    dlg.title(title)
    dlg.configure(bg=theme.c("bg"))
    dlg.transient(parent)
    holder = {}
    lb = tk.Listbox(dlg, height=min(12, max(3, len(values))), width=76,
                    bg=theme.c("entry_bg"), fg=theme.c("entry_fg"),
                    selectbackground=theme.c("sel"), font=theme.font("mono"))
    for v in values:
        lb.insert("end", v)
    lb.selection_set(0)
    lb.pack(fill="both", expand=True, padx=8, pady=8)
    box = ttk.Frame(dlg, background=theme.c("bg"))
    box.pack(pady=(0, 8))

    def _ok(_e=None):
        sel = lb.curselection()
        holder["v"] = values[sel[0]] if sel else None
        dlg.destroy()

    ttk.Button(box, text="用这台", style="Primary.TButton", command=_ok).pack(side="left",
                                                                            padx=4)
    ttk.Button(box, text="取消", command=lambda: dlg.destroy()).pack(side="left")
    lb.bind("<Double-1>", _ok)
    lb.focus_set()
    dlg.grab_set()
    parent.wait_window(dlg)
    return holder.get("v")
