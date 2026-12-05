# -*- coding: utf-8 -*-
"""手动 / 示教页（示教盒主界面）。

内容
  * 5 个轴一行：轴名、当前角、目标角、滑条、± 点动按钮（按下走、松开停）、单轴速度、定位
  * 软限位条（超限段标红）—— 限位值来自配置页读到的 ctx.axis_limits
  * 总速度倍率 / 加速度档 / 运行模式 / 使能 ON-OFF / 回零 / 停止-暂停-恢复
  * 笛卡尔坐标 X Y Z A 显示 + 直线运动（逆解）
  * 夹具开度 %（J5 当夹爪用）
  * 映像位快速调试（点击直接改 IN/OUT，方便没有 PLC 时自测示教程序）

所有运动都只调用 ArmLink 的方法（jog / moveJ / moveL / grip / home / servo ...），
本文件不含任何协议字符串。
"""

import tkinter as tk
from tkinter import ttk

from .widgets import (BaseTab, JogButton, Lamp, LimitBar, TogglePill, clamp, fnum,
                      section, AXIS_NAMES, AXIS_LABELS, MODES, RUN_BLOCKING)


class ManualTab(BaseTab):
    """手动示教页。"""

    title = "手动示教"
    poll_ms = 0

    def __init__(self, master, ctx):
        BaseTab.__init__(self, master, ctx)
        th = self.theme
        arm = ctx.arm
        self._syncing = True          # 程序刷值时屏蔽滑条回调
        self._dragging = [False] * len(AXIS_NAMES)
        self.target = [0.0] * len(AXIS_NAMES)
        self.cur = [0.0] * len(AXIS_NAMES)
        self.motion_widgets = []

        # ---------------- 左：轴控 ----------------
        wrap = ttk.Frame(self)
        wrap.pack(side="left", fill="both", expand=True, padx=4, pady=4)
        axes_box, axes_body = section(wrap, th, "关节点动（按住走 / 松开停）")
        axes_box.pack(fill="both", expand=True)

        header = ("轴", "当前°", "目标°", "位置 / 软限位", "滑条（目标角）", "点动", "速度%", "动作")
        for col, text in enumerate(header):
            ttk.Label(axes_body, text=text, background=th.c("panel"),
                      font=th.font("bold")).grid(row=0, column=col, padx=4, pady=(2, 4),
                                                 sticky="w")

        self.cur_lbl = []
        self.tgt_lbl = []
        self.bars = []
        self.scales = []
        self.speed_vars = []
        for i, name in enumerate(AXIS_NAMES):
            r = i + 1
            lo, hi = ctx.axis_limits[i]
            ttk.Label(axes_body, text="%s %s" % (name, AXIS_LABELS[i]),
                      background=th.c("panel"), font=th.font("bold")).grid(
                row=r, column=0, padx=4, pady=3, sticky="w")

            cur = ttk.Label(axes_body, text="--.-", width=7, anchor="e",
                            background=th.c("panel"), foreground=th.c("accent"),
                            font=th.font("num"))
            cur.grid(row=r, column=1, padx=4, sticky="w")
            self.cur_lbl.append(cur)

            tgt = ttk.Label(axes_body, text="--.-", width=7, anchor="e",
                            background=th.c("panel"), foreground=th.c("muted"),
                            font=th.font("mono"))
            tgt.grid(row=r, column=2, padx=4, sticky="w")
            self.tgt_lbl.append(tgt)

            bar = LimitBar(axes_body, th, width=170, height=15, lo=lo, hi=hi)
            bar.grid(row=r, column=3, padx=4, sticky="w")
            self.bars.append(bar)

            var = tk.DoubleVar(self, value=0.0)
            scale = tk.Scale(axes_body, from_=lo, to=hi, resolution=0.1, orient="horizontal",
                             showvalue=0, length=150, sliderlength=14, width=12,
                             variable=var, command=self._mk_drag(i),
                             bg=th.c("panel"), troughcolor=th.c("bar_bg"),
                             highlightthickness=0, font=th.font("small"))
            scale.grid(row=r, column=4, padx=4, sticky="w")
            self.scales.append(scale)
            self.target[i] = 0.0

            plus = JogButton(axes_body, "%s +" % name,
                             lambda i=i: self._jog(i, 1),
                             lambda: self._jog_stop(), theme=th, tip="正向点动")
            minus = JogButton(axes_body, "%s -" % name,
                              lambda i=i: self._jog(i, -1),
                              lambda: self._jog_stop(), theme=th, tip="反向点动")
            btns = ttk.Frame(axes_body)
            btns.grid(row=r, column=5, padx=2, sticky="w")
            minus.pack(side="left", padx=1)
            plus.pack(side="left", padx=1)
            self.motion_widgets.extend([plus, minus, scale])

            sv = tk.IntVar(self, value=ctx.axis_speeds[i])
            spin = ttk.Spinbox(axes_body, from_=1, to=100, width=4, textvariable=sv)
            spin.grid(row=r, column=6, padx=4, sticky="w")
            self.speed_vars.append(sv)

            go = ttk.Button(axes_body, text="定位", style="Tool.TButton", width=5,
                            command=lambda i=i: self._move_axis(i))
            go.grid(row=r, column=7, padx=2, sticky="w")
            self.motion_widgets.append(go)

        # ---------------- 右：总控 ----------------
        side = ttk.Frame(self)
        side.pack(side="right", fill="y", padx=4, pady=4)

        cmd_box, cmd_body = section(side, th, "整机命令")
        cmd_box.pack(fill="x")
        row = ttk.Frame(cmd_body, style="Panel.TFrame")
        row.pack(fill="x", pady=2)
        self.servo_pill = TogglePill(row, th, "使能", self._servo_get, self._set_servo,
                                     width=8)
        self.servo_pill.pack(side="left")
        self.motion_widgets.append(self.servo_pill)

        row2 = ttk.Frame(cmd_body, style="Panel.TFrame")
        row2.pack(fill="x", pady=3)
        self.home_btn = ttk.Button(row2, text="回零 HOME", style="Warn.TButton", width=10,
                                   command=self._home)
        self.home_btn.pack(side="left", padx=(0, 4))
        self.motion_widgets.append(self.home_btn)
        ttk.Button(row2, text="全部停止", style="Halt.TButton", width=10,
                   command=self._stop_all).pack(side="left")

        row3 = ttk.Frame(cmd_body, style="Panel.TFrame")
        row3.pack(fill="x", pady=3)
        self.pause_btn = ttk.Button(row3, text="暂停", width=7, command=self._pause)
        self.pause_btn.pack(side="left", padx=(0, 3))
        self.resume_btn = ttk.Button(row3, text="恢复", width=7, command=self._resume)
        self.resume_btn.pack(side="left", padx=3)
        self.stop_btn = ttk.Button(row3, text="程序停止", width=9, command=self._prg_stop)
        self.stop_btn.pack(side="left", padx=3)
        self.motion_widgets.extend([self.pause_btn, self.resume_btn, self.stop_btn])

        # 速度倍率
        sp_box, sp_body = section(side, th, "全局倍率 / 模式")
        sp_box.pack(fill="x", pady=(6, 0))
        ttk.Label(sp_body, text="速度倍率", background=th.c("panel")).grid(row=0, column=0,
                                                                           sticky="w")
        self.speed_lbl = ttk.Label(sp_body, text="100%", width=5, anchor="e",
                                   background=th.c("panel"), foreground=th.c("accent"),
                                   font=th.font("mono_b"))
        self.speed_lbl.grid(row=0, column=1, sticky="e")
        self.speed_scale = tk.Scale(sp_body, from_=1, to=100, resolution=1,
                                    orient="horizontal", showvalue=0, length=180,
                                    command=self._set_speed, bg=th.c("panel"),
                                    troughcolor=th.c("bar_bg"), highlightthickness=0,
                                    font=th.font("small"))
        self.speed_scale.set(100)
        self.speed_scale.grid(row=1, column=0, columnspan=2, sticky="w")
        self.motion_widgets.append(self.speed_scale)

        ttk.Label(sp_body, text="加速度档", background=th.c("panel")).grid(row=2, column=0,
                                                                           sticky="w", pady=(6, 0))
        self.accel_var = tk.IntVar(self, value=5)
        ttk.Spinbox(sp_body, from_=1, to=10, width=5, textvariable=self.accel_var,
                    command=self._set_accel).grid(row=2, column=1, sticky="e", pady=(6, 0))
        self.accel_btn = ttk.Button(sp_body, text="应用", width=6, style="Tool.TButton",
                                    command=self._set_accel)
        self.accel_btn.grid(row=3, column=1, sticky="e", pady=2)

        ttk.Label(sp_body, text="运行模式", background=th.c("panel")).grid(row=3, column=0,
                                                                           sticky="w")
        self.mode_var = tk.StringVar(self, value=MODES[1])
        mode_cb = ttk.Combobox(sp_body, textvariable=self.mode_var, values=list(MODES),
                               width=8, state="readonly")
        mode_cb.bind("<<ComboboxSelected>>", lambda e: self._set_mode())
        mode_cb.grid(row=4, column=1, sticky="e")

        # 笛卡尔
        cart_box, cart_body = section(side, th, "笛卡尔坐标 (mm / °)")
        cart_box.pack(fill="x", pady=(6, 0))
        self.cart_lbl = {}
        for i, key in enumerate(("X", "Y", "Z", "A")):
            ttk.Label(cart_body, text=key, background=th.c("panel"),
                      font=th.font("bold")).grid(row=0, column=i, padx=5, sticky="w")
            lbl = ttk.Label(cart_body, text="--", width=8, anchor="e",
                            background=th.c("panel"), font=th.font("num"))
            lbl.grid(row=1, column=i, padx=5, sticky="w")
            self.cart_lbl[key] = lbl
        self.cart_entry = {}
        for i, key in enumerate(("X", "Y", "Z", "A")):
            v = tk.StringVar(self, value="0")
            ttk.Entry(cart_body, textvariable=v, width=8).grid(row=3, column=i, padx=3,
                                                               sticky="w")
            self.cart_entry[key] = v
        ttk.Label(cart_body, text="目标（直线运动）", background=th.c("panel"),
                  foreground=th.c("muted"), font=th.font("small")).grid(
            row=2, column=0, columnspan=4, sticky="w")
        movl = ttk.Button(cart_body, text="直线运动 MOVL", style="Primary.TButton",
                          command=self._move_l)
        movl.grid(row=4, column=0, columnspan=4, sticky="ew", pady=(6, 0))
        self.motion_widgets.append(movl)
        ttk.Button(cart_body, text="读当前值填入", command=self._fill_cart).grid(
            row=5, column=0, columnspan=4, sticky="ew", pady=2)

        # 夹具
        grip_box, grip_body = section(side, th, "夹具 (J5)")
        grip_box.pack(fill="x", pady=(6, 0))
        self.grip_lbl = ttk.Label(grip_body, text="--%", background=th.c("panel"),
                                  foreground=th.c("accent"), font=th.font("num"))
        self.grip_lbl.pack(anchor="w")
        self.grip_scale = tk.Scale(grip_body, from_=0, to=100, resolution=5,
                                   orient="horizontal", showvalue=1, length=180,
                                   command=self._set_grip, bg=th.c("panel"),
                                   troughcolor=th.c("bar_bg"), highlightthickness=0,
                                   font=th.font("small"))
        self.grip_scale.set(100)
        self.grip_scale.pack(fill="x")
        grow = ttk.Frame(grip_body, style="Panel.TFrame")
        grow.pack(fill="x", pady=2)
        self.grip_open = JogButton(grow, "开 +", lambda: self._jog(4, 1),
                                   lambda: self._jog_stop(), theme=th)
        self.grip_close = JogButton(grow, "关 -", lambda: self._jog(4, -1),
                                    lambda: self._jog_stop(), theme=th)
        self.grip_close.pack(side="left", padx=(0, 3))
        self.grip_open.pack(side="left", padx=3)
        ttk.Button(grow, text="松开限位", width=9, style="Tool.TButton",
                   command=self._grip_clear).pack(side="left", padx=3)
        self.motion_widgets.extend([self.grip_open, self.grip_close, self.grip_scale])

        # 映像位调试
        sig_box, sig_body = section(side, th, "映像位快速调试")
        sig_box.pack(fill="x", pady=(6, 0))
        grid = ttk.Frame(sig_body, style="Panel.TFrame")
        grid.pack(fill="x")
        self.di_lamps = []
        self.do_lamps = []
        for i in range(8):
            ttk.Label(grid, text="IN%d" % i, background=th.c("panel"),
                      font=th.font("small")).grid(row=0, column=i, padx=2)
            lam = Lamp(grid, th, size=13)
            lam.grid(row=1, column=i, padx=2)
            self.di_lamps.append(lam)
            b = ttk.Button(grid, text="1", width=3, style="Tool.TButton",
                           command=lambda i=i: self._toggle_in(i))
            b.grid(row=2, column=i, padx=2)
        for i in range(8):
            ttk.Label(grid, text="OUT%d" % i, background=th.c("panel"),
                      font=th.font("small")).grid(row=3, column=i, padx=2)
            lam = Lamp(grid, th, size=13)
            lam.grid(row=4, column=i, padx=2)
            self.do_lamps.append(lam)
            b = ttk.Button(grid, text="置1", width=3, style="Tool.TButton",
                           command=lambda i=i: self._toggle_out(i))
            b.grid(row=5, column=i, padx=2)

        self.state_lbl = ttk.Label(self, text="未连接", background=th.c("bg"),
                                   foreground=th.c("muted"), font=th.font("small"))
        self.state_lbl.pack(side="bottom", anchor="w", padx=6)

        self._syncing = False
        self.set_motion_allowed(False)

    # ---------------------------------------------------------------- 状态
    def on_status(self, st):
        if st is None:
            return
        th = self.theme
        self._syncing = True
        try:
            j = list(getattr(st, "j", []) or [])
            for i in range(len(AXIS_NAMES)):
                val = j[i] if i < len(j) else 0.0
                try:
                    val = float(val)
                except (TypeError, ValueError):
                    val = 0.0
                self.cur[i] = val
                self.cur_lbl[i].configure(text=fnum(val, 1))
                lo, hi = self.ctx.axis_limits[i]
                self.bars[i].set_range(lo, hi)
                self.bars[i].set(val, self.target[i])
                over = val < lo - 1e-6 or val > hi + 1e-6
                self.cur_lbl[i].configure(foreground=th.c("err") if over else th.c("accent"))
            cart = list(getattr(st, "cart", []) or [])
            for i, key in enumerate(("X", "Y", "Z", "A")):
                if i < len(cart):
                    self.cart_lbl[key].configure(text=fnum(cart[i], 1))
            run = str(getattr(st, "run", "") or "")
            mode = str(getattr(st, "mode", "") or "")
            servo = bool(getattr(st, "servo", 0))
            if mode and self.mode_var.get() != mode:
                self.mode_var.set(mode)
            prg = getattr(st, "prg", None)
            line = getattr(st, "line", 0)
            total = getattr(st, "total", 0)
            pct = getattr(st, "pct", 0)
            di = list(getattr(st, "di", []) or [])
            do = list(getattr(st, "do", []) or [])
            for i in range(8):
                self.di_lamps[i].set_bool(bool(di[i]) if i < len(di) else False)
                self.do_lamps[i].set_bool(bool(do[i]) if i < len(do) else False)
            blocked = run in RUN_BLOCKING
            self.state_lbl.configure(
                text="状态 %s   使能 %s   模式 %s   程序 %s   行 %s/%s (%s%%)   看门狗 %s ms   PLC age %s ms" % (
                    run or "-", "ON" if servo else "OFF", mode or "-",
                    prg or "-", line, total, pct,
                    getattr(st, "wdog_ms", "-"), getattr(st, "plc_age_ms", "-")),
                foreground=th.c("err") if blocked else th.c("muted"))
            self._grip_from_j5()
        finally:
            self._syncing = False

    def on_state(self, connected, why=""):
        if not connected:
            self.state_lbl.configure(text="离线 %s" % (why or ""),
                                     foreground=self.theme.c("err"))

    def set_motion_allowed(self, allowed):
        if not allowed:
            self.stop_jogs()
        state = "normal" if allowed else "disabled"
        for w in self.motion_widgets:
            try:
                w.configure(state=state)
            except Exception:
                try:
                    w.set_enabled(allowed)
                except Exception:
                    pass
        # 滑条任何时候都能拖（只是不会自己动），暂停/恢复按状态来
        try:
            st = self.ctx.status
            run = str(getattr(st, "run", "") or "") if st else ""
            self.pause_btn.configure(
                state="normal" if (allowed and run in ("RUN",)) else "disabled")
            self.resume_btn.configure(
                state="normal" if (allowed and run in ("HOLD", "STEP")) else "disabled")
            self.stop_btn.configure(state="normal" if allowed else "disabled")
        except Exception:
            pass

    # ---------------------------------------------------------------- 动作
    def stop_jogs(self):
        """安全兜底：松开仍按着的点动按钮，并通知臂停掉每一根轴。"""
        for w in self.motion_widgets:
            if isinstance(w, JogButton):
                try:
                    w.force_stop()
                except Exception:
                    pass
        arm = self.ctx.arm
        if arm is None:
            return
        for i in range(len(AXIS_NAMES)):
            self.safe(arm.jog, i + 1, 0)

    def _servo_get(self):
        st = self.ctx.status
        return bool(getattr(st, "servo", 0)) if st else False

    def _set_servo(self, on):
        if self.ctx.arm is None:
            return
        self.ctx.info("舵机使能 -> %s" % ("ON" if on else "OFF"))
        self.call(self.ctx.arm.servo, bool(on))

    def _mk_drag(self, i):
        def _cb(_val):
            if self._syncing:
                return
            try:
                self.target[i] = float(self.scales[i].get())
            except (TypeError, ValueError):
                return
            self.tgt_lbl[i].configure(text=fnum(self.target[i], 1))
            lo, hi = self.ctx.axis_limits[i]
            self.bars[i].set(self.cur[i], self.target[i])
        return _cb

    def _jog(self, i, direction):
        arm = self.ctx.arm
        if arm is None or not self.ctx.motion_allowed:
            return
        v = int(self.speed_vars[i].get() or 30)
        ax = i + 1                        # 轴号 1..5（docs/07 jog(axis, direction)）
        self.call(arm.jog, ax, int(direction), v)

    def _jog_stop(self):
        arm = self.ctx.arm
        if arm is None:
            return
        for i in range(len(AXIS_NAMES)):
            self.call(arm.jog, i + 1, 0)

    def _move_axis(self, i):
        arm = self.ctx.arm
        if arm is None or not self.ctx.motion_allowed:
            return
        angles = [None] * len(AXIS_NAMES)
        angles[i] = float(self.target[i])
        v = int(self.speed_vars[i].get() or 30)
        self.ctx.info("%s 运动到 %s°（%d%%）" % (AXIS_NAMES[i], fnum(self.target[i]), v))
        self.call(arm.moveJ, angles, v)

    def _move_l(self):
        arm = self.ctx.arm
        if arm is None or not self.ctx.motion_allowed:
            return
        try:
            x = float(self.cart_entry["X"].get())
            y = float(self.cart_entry["Y"].get())
            z = float(self.cart_entry["Z"].get())
            a = float(self.cart_entry["A"].get())
        except ValueError:
            self.ctx.error("X/Y/Z/A 要填数字（mm / 度）")
            return
        v = int(self.ctx.axis_speeds[0] or 30)
        self.ctx.info("直线运动 X=%s Y=%s Z=%s A=%s" % (fnum(x), fnum(y), fnum(z), fnum(a)))
        if not self.call(arm.moveL, x, y, z, a, v):
            self.ctx.error("直线运动被拒绝（逆解无解/奇异/超范围）")

    def _fill_cart(self):
        st = self.ctx.status
        cart = list(getattr(st, "cart", []) or []) if st else []
        for i, key in enumerate(("X", "Y", "Z", "A")):
            if i < len(cart):
                self.cart_entry[key].set(fnum(cart[i], 1))

    def _set_grip(self, _val):
        if self._syncing or self.ctx.arm is None or not self.ctx.motion_allowed:
            return
        try:
            pct = int(round(float(self.grip_scale.get())))
        except (TypeError, ValueError):
            return
        self.call(self.ctx.arm.grip, pct)

    def _grip_from_j5(self):
        # 夹具轴 0..90° 对应开度 0..100%（docs/01：J5 = 夹具轴）
        pct = clamp(self.cur[4] / 0.9, 0, 100) if len(self.cur) > 4 else 0
        self.grip_lbl.configure(text="%d%%" % int(round(pct)))

    def _grip_clear(self):
        if self.ctx.arm is not None:
            self.call(self.ctx.arm.gripClear)

    def _set_speed(self, val):
        if self._syncing:
            return
        try:
            pct = int(round(float(val)))
        except (TypeError, ValueError):
            return
        self.speed_lbl.configure(text="%d%%" % pct)
        if self.ctx.arm is not None:
            self.call(self.ctx.arm.setSpeed, pct)

    def _set_accel(self):
        if self.ctx.arm is None:
            return
        try:
            a = int(self.accel_var.get())
        except (TypeError, ValueError):
            return
        self.call(self.ctx.arm.setAccel, clamp(a, 1, 10))

    def _set_mode(self):
        if self.ctx.arm is None:
            return
        m = self.mode_var.get()
        if m:
            self.ctx.info("运行模式 -> %s" % m)
            self.call(self.ctx.arm.setMode, m)

    def _home(self):
        if self.ctx.arm is None:
            return
        if not self.ctx.motion_allowed:
            self.ctx.error("当前状态不允许回零（急停/报警/未使能）")
            return
        self.ctx.info("开始回零")
        self.call(self.ctx.arm.home)

    def _stop_all(self):
        arm = self.ctx.arm
        if arm is None:
            return
        for i in range(len(AXIS_NAMES)):
            self.call(arm.jog, i + 1, 0)
        self.call(arm.prgStop)
        self.ctx.info("已停止全部运动")

    def _pause(self):
        if self.ctx.arm is not None:
            self.call(self.ctx.arm.prgPause)

    def _resume(self):
        if self.ctx.arm is not None:
            self.call(self.ctx.arm.prgResume)

    def _prg_stop(self):
        if self.ctx.arm is not None:
            self.call(self.ctx.arm.prgStop)

    def _toggle_in(self, i):
        arm = self.ctx.arm
        if arm is None:
            return
        di = list(getattr(self.ctx.status, "di", []) or []) if self.ctx.status else []
        cur = bool(di[i]) if i < len(di) else False
        self.call(arm.sigSet, "IN%d" % i, 0 if cur else 1)

    def _toggle_out(self, i):
        arm = self.ctx.arm
        if arm is None:
            return
        do = list(getattr(self.ctx.status, "do", []) or []) if self.ctx.status else []
        cur = bool(do[i]) if i < len(do) else False
        self.call(arm.sigSet, "OUT%d" % i, 0 if cur else 1)
