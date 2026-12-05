# -*- coding: utf-8 -*-
"""Modbus 工作台页。

两条互不相干的通路，界面上分得很清楚：
  A. 上位机自己当主站 —— 用 core.ModbusMaster 直连目标（PLC 或**机械臂本身 :502**），
     功能码 FC01/02/03/04/05/06/15/16，地址一律 0 基（界面同时显示习惯地址）。
  B. 让臂当主站 —— 用 ArmLink.mbRead / mbWrite（对应 ACP 的读写命令），
     mode=ARM 时臂自己发帧；mode=HOST/SLAVE 时只动臂内部映像。

外加"地址换算器"：40011 <-> Z10 <-> 0x000A，并解释 docs/03 里 0x9C40 的来历。
"""

import tkinter as tk
from tkinter import ttk, messagebox

from .widgets import (BaseTab, section, habit_text, parse_int_list,
                      MB_AREAS, MB_AREA_BASE, MB_AREA_NAMES, MB_AREA_READ_FC,
                      MB_AREA_WRITE_FC, MB_FUNCTIONS, MB_FC_MAP)


TARGET_ARM = "机械臂本身 (TCP 502)"
TARGET_PLC = "PLC（PLC 桥页里的地址）"
TARGET_CUSTOM = "自定义 IP:端口"


class ModbusTab(BaseTab):
    """Modbus TCP 读写调试页。"""

    title = "Modbus"
    poll_ms = 0

    def __init__(self, master, ctx):
        BaseTab.__init__(self, master, ctx)
        th = self.theme

        # ================= A. 上位机当主站 =================
        a_box, a = section(self, th, "A. 上位机做 Modbus 主站（ModbusMaster，地址 0 基）")
        a_box.pack(fill="x", padx=4, pady=4)

        row = ttk.Frame(a, style="Panel.TFrame")
        row.pack(fill="x")
        ttk.Label(row, text="目标", background=th.c("panel")).pack(side="left")
        self.target_var = tk.StringVar(row, value=TARGET_PLC)
        cb = ttk.Combobox(row, textvariable=self.target_var, width=22, state="readonly",
                          values=[TARGET_PLC, TARGET_ARM, TARGET_CUSTOM])
        cb.pack(side="left", padx=4)
        cb.bind("<<ComboboxSelected>>", lambda e: self._target_changed())
        ttk.Label(row, text="地址", background=th.c("panel")).pack(side="left", padx=(10, 2))
        self.host_var = tk.StringVar(row)
        ttk.Entry(row, textvariable=self.host_var, width=16).pack(side="left")
        ttk.Label(row, text="端口", background=th.c("panel")).pack(side="left", padx=(8, 2))
        self.port_var = tk.StringVar(row, value="502")
        ttk.Entry(row, textvariable=self.port_var, width=6).pack(side="left")
        ttk.Label(row, text="单元", background=th.c("panel")).pack(side="left", padx=(8, 2))
        self.unit_var = tk.StringVar(row, value="1")
        ttk.Entry(row, textvariable=self.unit_var, width=5).pack(side="left")
        self.conn_btn = ttk.Button(row, text="连接", width=8, style="Primary.TButton",
                                   command=self._connect)
        self.conn_btn.pack(side="left", padx=10)
        self.link_lamp = ttk.Label(row, text="未连接", background=th.c("panel"),
                                   foreground=th.c("muted"), font=th.font("mono"))
        self.link_lamp.pack(side="left")

        row2 = ttk.Frame(a, style="Panel.TFrame")
        row2.pack(fill="x", pady=(8, 0))
        ttk.Label(row2, text="功能码", background=th.c("panel")).pack(side="left")
        self.fc_var = tk.StringVar(row2, value="FC03")
        fcb = ttk.Combobox(row2, textvariable=self.fc_var, width=7, state="readonly",
                           values=[f[0] for f in MB_FUNCTIONS])
        fcb.pack(side="left", padx=4)
        fcb.bind("<<ComboboxSelected>>", lambda e: self._fc_changed())
        ttk.Label(row2, text="区", background=th.c("panel")).pack(side="left", padx=(10, 2))
        self.area_var = tk.StringVar(row2, value="HR")
        acb = ttk.Combobox(row2, textvariable=self.area_var, width=8, state="readonly",
                           values=[x[0] for x in MB_AREAS])
        acb.pack(side="left")
        acb.bind("<<ComboboxSelected>>", lambda e: self._area_changed())
        self.area_lbl = ttk.Label(row2, text=MB_AREA_NAMES["HR"], background=th.c("panel"),
                                  foreground=th.c("muted"), font=th.font("small"))
        self.area_lbl.pack(side="left", padx=6)
        ttk.Label(row2, text="习惯地址", background=th.c("panel")).pack(side="left",
                                                                       padx=(10, 2))
        self.addr_var = tk.StringVar(row2, value="40011")
        ae = ttk.Entry(row2, textvariable=self.addr_var, width=10)
        ae.pack(side="left")
        ae.bind("<KeyRelease>", lambda e: self._sync_conv())
        self.zero_lbl = ttk.Label(row2, text="0基 -", background=th.c("panel"),
                                  font=th.font("mono"), foreground=th.c("accent"))
        self.zero_lbl.pack(side="left", padx=6)
        ttk.Label(row2, text="数量", background=th.c("panel")).pack(side="left", padx=(10, 2))
        self.qty_var = tk.StringVar(row2, value="2")
        ttk.Spinbox(row2, from_=1, to=125, width=5, textvariable=self.qty_var).pack(side="left")
        ttk.Label(row2, text="写入值", background=th.c("panel")).pack(side="left",
                                                                     padx=(10, 2))
        self.vals_var = tk.StringVar(row2, value="1234,5678")
        ttk.Entry(row2, textvariable=self.vals_var, width=24).pack(side="left")
        ttk.Button(row2, text="读", width=6, style="On.TButton",
                   command=self._do_read).pack(side="left", padx=6)
        ttk.Button(row2, text="写", width=6, style="Warn.TButton",
                   command=self._do_write).pack(side="left", padx=2)
        ttk.Button(row2, text="断开", width=6, command=self._disconnect).pack(side="left",
                                                                            padx=6)

        cols = ("idx", "habit", "zero", "hex", "dec", "bit")
        heads = {"idx": "#", "habit": "习惯地址", "zero": "0 基", "hex": "16 进制",
                 "dec": "十进制值", "bit": "位/说明"}
        self.res_tree = ttk.Treeview(a, columns=cols, show="headings", height=7)
        for c in cols:
            self.res_tree.heading(c, text=heads[c])
            self.res_tree.column(c, width=80 if c in ("dec", "bit", "habit") else 66,
                                 anchor="center")
        self.res_tree.pack(fill="x", pady=(8, 0))
        self.res_lbl = ttk.Label(a, text="结果：-", background=th.c("panel"),
                                 foreground=th.c("muted"), font=th.font("small"),
                                 justify="left", wraplength=760)
        self.res_lbl.pack(anchor="w", pady=2)

        # ================= B. 通过臂转发 =================
        b_box, b = section(self, th, "B. 让臂自己发（mbRead / mbWrite，走 ACP）")
        b_box.pack(fill="x", padx=4, pady=4)
        brow = ttk.Frame(b, style="Panel.TFrame")
        brow.pack(fill="x")
        ttk.Label(brow, text="区", background=th.c("panel")).pack(side="left")
        self.b_area_var = tk.StringVar(brow, value="HR")
        bcb = ttk.Combobox(brow, textvariable=self.b_area_var, width=8, state="readonly",
                           values=[x[0] for x in MB_AREAS])
        bcb.pack(side="left", padx=4)
        bcb.bind("<<ComboboxSelected>>", lambda e: self._b_area_changed())
        ttk.Label(brow, text="地址(习惯/Z)", background=th.c("panel")).pack(side="left",
                                                                          padx=(8, 2))
        self.b_addr_var = tk.StringVar(brow, value="40011")
        self.b_addr_var.trace_add("write", lambda *a: self._b_sync())
        ttk.Entry(brow, textvariable=self.b_addr_var, width=10).pack(side="left")
        self.b_zero_lbl = ttk.Label(brow, text="0基 -", background=th.c("panel"),
                                    font=th.font("mono"), foreground=th.c("accent"))
        self.b_zero_lbl.pack(side="left", padx=6)
        ttk.Label(brow, text="数量", background=th.c("panel")).pack(side="left", padx=(8, 2))
        self.b_qty_var = tk.StringVar(brow, value="2")
        ttk.Spinbox(brow, from_=1, to=16, width=5, textvariable=self.b_qty_var).pack(side="left")
        ttk.Label(brow, text="值", background=th.c("panel")).pack(side="left", padx=(8, 2))
        self.b_vals_var = tk.StringVar(brow, value="1200,-30")
        ttk.Entry(brow, textvariable=self.b_vals_var, width=20).pack(side="left")
        ttk.Button(brow, text="臂读", width=6, style="On.TButton",
                   command=self._arm_read).pack(side="left", padx=6)
        ttk.Button(brow, text="臂写", width=6, style="Warn.TButton",
                   command=self._arm_write).pack(side="left", padx=2)
        self.b_mode_lbl = ttk.Label(b, text="MB 模式 -（ARM 模式才会真的发帧）",
                                    background=th.c("panel"), foreground=th.c("muted"),
                                    font=th.font("small"))
        self.b_mode_lbl.pack(anchor="w", pady=(6, 0))

        # ================= 换算器 =================
        c_box, c = section(self, th, "地址换算器（docs/03：习惯地址 / 0 基 / 线上 PDU）")
        c_box.pack(fill="x", padx=4, pady=4)
        crow = ttk.Frame(c, style="Panel.TFrame")
        crow.pack(fill="x")
        ttk.Label(crow, text="区", background=th.c("panel")).pack(side="left")
        self.c_area_var = tk.StringVar(crow, value="HR")
        ccb = ttk.Combobox(crow, textvariable=self.c_area_var, width=8, state="readonly",
                           values=[x[0] for x in MB_AREAS])
        ccb.pack(side="left", padx=4)
        ccb.bind("<<ComboboxSelected>>", lambda e: self._sync_conv())
        for key, label in (("habit", "习惯地址"), ("zero", "0 基 (Z)"), ("hex", "线上 hex"),
                           ("base", "区基址"), ("fc", "读/写功能码")):
            ttk.Label(crow, text=label, background=th.c("panel")).pack(side="left",
                                                                      padx=(12, 2))
            v = tk.StringVar(crow, value="-")
            ttk.Label(crow, textvariable=v, background=th.c("panel"), width=12,
                      font=th.font("mono_b"), foreground=th.c("accent")).pack(side="left")
            setattr(self, "conv_" + key, v)
        self.conv_in = tk.StringVar(crow, value="40011")
        ttk.Label(crow, text="输入", background=th.c("panel")).pack(side="left", padx=(12, 2))
        e = ttk.Entry(crow, textvariable=self.conv_in, width=10)
        e.pack(side="left")
        e.bind("<KeyRelease>", lambda ev: self._sync_conv())
        ttk.Button(crow, text="换算", width=6, command=self._sync_conv).pack(side="left",
                                                                           padx=6)
        note = ("约定：线圈 00001→0，离散 10001→0，输入 30001→0，保持 40001→0。"
                "例：40011 -> Z10 -> 线上 0x000A。docs/03 里的 0x9C40 = 十进制 40000，"
                "是保持区习惯基址 40001 的前一个数（区偏移的十六进制写法），不是线上地址。")
        ttk.Label(c, text=note, background=th.c("panel"), foreground=th.c("muted"),
                  font=th.font("small"), wraplength=820,
                  justify="left").pack(anchor="w", pady=(6, 0))

        # 点表速查
        d_box, d = section(self, th, "A 表速查（臂作为从站 :502 的常用地址）")
        d_box.pack(fill="both", padx=4, pady=4)
        ref = [
            ("线圈 00001", "SERVO_EN", "1=使能 PCA9685 输出"),
            ("线圈 00004", "ESTOP", "写 1 急停"),
            ("线圈 00011..15", "JOG_J1+..J5+", "点动正向"),
            ("线圈 00101..132", "IN0..IN31", "PLC -> 臂 数字信号"),
            ("线圈 00201..232", "OUT0..OUT31", "臂 -> PLC 数字信号"),
            ("离散 10004", "IN_POSITION", "到位"),
            ("离散 10011", "WAITING_PLC", "正卡在 WAITB/WAITW"),
            ("输入 30007..11", "J1..J5 实际角", "0.1°，int16"),
            ("输入 30012..16", "J1..J5 目标角", "0.1°"),
            ("输入 30022..24", "X,Y,Z", "0.1 mm"),
            ("保持 40003", "CTRL_MODE", "0 示教盒 / 1 角度 / 2 脉宽 / 3 脉冲 / 4 笛卡尔"),
            ("保持 40010..14", "J1..J5 目标角", "CTRL_MODE=1 时生效"),
            ("保持 40015..19", "J1..J5 目标脉宽", "µs，CTRL_MODE=2"),
            ("保持 40040..55", "W0..W15", "与示教程序 W 同名"),
            ("保持 40056..71", "R0..R15", "程序变量"),
        ]
        tree = ttk.Treeview(d, columns=("addr", "name", "desc"), show="headings", height=8)
        tree.heading("addr", text="习惯地址")
        tree.heading("name", text="名称")
        tree.heading("desc", text="说明")
        tree.column("addr", width=130, anchor="w")
        tree.column("name", width=140, anchor="w")
        tree.column("desc", width=420, anchor="w")
        for r in ref:
            tree.insert("", "end", values=r)
        tree.pack(fill="both", expand=True)
        self._ref_tree = tree

        self._mb = None
        self._sync_conv()
        self._b_sync()
        self._target_changed()

    # ---------------------------------------------------------------- 目标
    def _target_changed(self):
        t = self.target_var.get()
        th = self.theme
        if t == TARGET_ARM:
            self.host_var.set(_arm_ip(self.ctx))
            self.port_var.set("502")
        elif t == TARGET_PLC:
            self.host_var.set(self.fields_plc_ip())
            self.port_var.set(self.fields_plc_port())
        self.link_lamp.configure(text="改目标后请重新连接", foreground=th.c("warn"))

    def fields_plc_ip(self):
        arm = self.ctx.arm
        if arm is None:
            return ""
        d = self.safe(arm.mbCfg) or {}
        return str(d.get("plc", "") or "")

    def fields_plc_port(self):
        arm = self.ctx.arm
        if arm is None:
            return "502"
        d = self.safe(arm.mbCfg) or {}
        return str(d.get("port", 502) or 502)

    def _connect(self):
        host = (self.host_var.get() or "").strip()
        if not host:
            self.ctx.error("先填目标 IP")
            return
        if self.ctx.mb_factory is None:
            self.ctx.error("启动时没带上 ModbusMaster（--no-plc 或 core 缺失），无法直连")
            return
        try:
            port = int(self.port_var.get() or 502)
            unit = int(self.unit_var.get() or 1)
        except ValueError:
            self.ctx.error("端口/单元号要填整数")
            return
        self._disconnect(quiet=True)
        try:
            self._mb = self.ctx.mb_factory(host, port, unit)
        except Exception as exc:
            self.ctx.error("连接失败：%s" % exc)
            self._mb = None
            return
        self.link_lamp.configure(text="已连接 %s:%d 单元%d" % (host, port, unit),
                                 foreground=self.theme.c("ok"))
        self.conn_btn.configure(text="重连")
        self.ctx.info("Modbus 主站已连接 %s:%d（单元 %d）" % (host, port, unit))

    def _disconnect(self, quiet=False):
        if self._mb is not None:
            try:
                self._mb.close()
            except Exception:
                pass
            self._mb = None
            if not quiet:
                self.ctx.info("Modbus 主站已断开")
        try:
            self.link_lamp.configure(text="未连接", foreground=self.theme.c("muted"))
            self.conn_btn.configure(text="连接")
        except Exception:
            pass

    # ---------------------------------------------------------------- 功能码
    def _fc_changed(self):
        info = MB_FC_MAP.get(self.fc_var.get())
        if not info:
            return
        area = info[2]
        self.area_var.set(area)
        self._area_changed()

    def _area_changed(self):
        area = self.area_var.get()
        self.area_lbl.configure(text="%s  读%s 写%s" % (MB_AREA_NAMES.get(area, area),
                                                       MB_AREA_READ_FC.get(area, "-"),
                                                       MB_AREA_WRITE_FC.get(area, "-")))
        self._sync_conv()

    def _resolve_addr(self, area, text):
        zero, note = self.ctx.convert(area, text)
        return zero, note

    # ---------------------------------------------------------------- 读
    def _do_read(self):
        if self._mb is None:
            self.ctx.error("请先连接目标")
            return
        area = self.area_var.get()
        zero, note = self._resolve_addr(area, self.addr_var.get())
        if zero is None:
            self.ctx.error(note)
            return
        try:
            qty = max(1, int(self.qty_var.get() or 1))
        except ValueError:
            self.ctx.error("数量要填整数")
            return
        info = MB_FC_MAP.get(self.fc_var.get())
        method_name = info[1] if info else "read_holding_registers"
        fn = getattr(self._mb, method_name, None)
        if fn is None:
            self.ctx.error("主站对象没有 %s 方法" % method_name)
            return
        try:
            vals = list(fn(zero, qty) or [])
        except Exception as exc:
            self._show_res([])
            self.ctx.error("%s 读失败：%s" % (self.fc_var.get(), exc))
            self.res_lbl.configure(text="%s %s -> 异常：%s" % (self.fc_var.get(), note, exc))
            return
        rows = []
        for i, v in enumerate(vals):
            a = zero + i
            rows.append((i + 1, habit_text(area, a), "Z%d" % a, "0x%04X" % (a & 0xFFFF),
                         _dec(v), _bits(v)))
        self._show_res(rows)
        self.res_lbl.configure(text="%s 区 %s 起，读回 %d 个：%s" % (
            MB_AREA_NAMES.get(area, area), note, len(vals),
            ", ".join(str(v) for v in vals[:24])))
        self.ctx.log("INFO", "Modbus %s %s Z%d n=%d -> %s" % (
            self.fc_var.get(), area, zero, qty, ",".join(str(v) for v in vals[:12])))

    def _do_write(self):
        if self._mb is None:
            self.ctx.error("请先连接目标")
            return
        area = self.area_var.get()
        zero, note = self._resolve_addr(area, self.addr_var.get())
        if zero is None:
            self.ctx.error(note)
            return
        try:
            vals = parse_int_list(self.vals_var.get())
        except ValueError as exc:
            self.ctx.error(str(exc))
            return
        if not vals:
            self.ctx.error("写入值不能为空")
            return
        fc = self.fc_var.get()
        multi = len(vals) > 1
        try:
            if fc in ("FC05", "FC15"):
                bits = [1 if int(v) else 0 for v in vals]
                ok = self._mb.write_coils(zero, bits) if multi else \
                    self._mb.write_coil(zero, bits[0])
            elif fc in ("FC06", "FC16"):
                ok = self._mb.write_registers(zero, vals) if multi else \
                    self._mb.write_register(zero, vals[0])
            else:
                messagebox.showinfo("写", "%s 是读功能码，改选 FC05/06/15/16" % fc,
                                    parent=self.winfo_toplevel())
                return
        except Exception as exc:
            self.ctx.error("写失败：%s" % exc)
            return
        self.res_lbl.configure(text="%s %s(%s) <- %s  结果 %s" % (
            fc, area, note, vals, "OK" if ok else "失败"))
        self.ctx.info("写入 %s：%s -> %s" % (habit_text(area, zero), vals,
                                            "成功" if ok else "失败"))

    def _show_res(self, rows):
        t = self.res_tree
        t.delete(*t.get_children())
        for r in rows:
            t.insert("", "end", values=r)

    # ---------------------------------------------------------------- 臂转发
    def _b_area_changed(self):
        self._b_sync()

    def _b_sync(self):
        area = self.b_area_var.get()
        zero, note = self._resolve_addr(area, self.b_addr_var.get())
        self.b_zero_lbl.configure(text="0基 %s" % ("-" if zero is None else "Z%d" % zero),
                                  foreground=self.theme.c("err") if zero is None
                                  else self.theme.c("accent"))

    def _arm_read(self):
        arm = self.ctx.arm
        if arm is None:
            return
        area = self.b_area_var.get()
        zero, note = self._resolve_addr(area, self.b_addr_var.get())
        if zero is None:
            self.ctx.error(note)
            return
        try:
            qty = max(1, int(self.b_qty_var.get() or 1))
        except ValueError:
            self.ctx.error("数量要填整数")
            return
        vals = self.call(arm.mbRead, area, zero, qty)
        if vals is None:
            self.b_mode_lbl.configure(text="臂读失败（MB 模式可能不是 ARM）",
                                      foreground=self.theme.c("err"))
            return
        rows = []
        for i, v in enumerate(list(vals)):
            a = zero + i
            rows.append((i + 1, habit_text(area, a), "Z%d" % a, "0x%04X" % (a & 0xFFFF),
                         _dec(v), _bits(v)))
        self._show_res(rows)
        self.b_mode_lbl.configure(text="臂读回 %d 个：%s" % (
            len(list(vals)), ", ".join(str(x) for x in list(vals)[:24])),
            foreground=self.theme.c("ok"))

    def _arm_write(self):
        arm = self.ctx.arm
        if arm is None:
            return
        area = self.b_area_var.get()
        zero, note = self._resolve_addr(area, self.b_addr_var.get())
        if zero is None:
            self.ctx.error(note)
            return
        try:
            vals = parse_int_list(self.b_vals_var.get())
        except ValueError as exc:
            self.ctx.error(str(exc))
            return
        if not vals:
            self.ctx.error("写入值不能为空")
            return
        if self.call(arm.mbWrite, area, zero, vals):
            self.b_mode_lbl.configure(text="臂写 OK：%s <- %s" % (note, vals),
                                      foreground=self.theme.c("ok"))

    # ---------------------------------------------------------------- 换算器
    def _sync_conv(self):
        area = self.c_area_var.get() or self.area_var.get()
        raw = (self.conv_in.get() or "").strip() or (self.addr_var.get() or "").strip()
        zero, note = self._resolve_addr(area, raw)
        base = MB_AREA_BASE.get(area, 1)
        if zero is None:
            self.conv_habit.set("?")
            self.conv_zero.set("?")
            self.conv_hex.set("?")
            self.conv_base.set("%05d" % base)
            self.conv_fc.set("%s / %s" % (MB_AREA_READ_FC.get(area, "-"),
                                          MB_AREA_WRITE_FC.get(area, "-")))
            self.zero_lbl.configure(text="0基 -", foreground=self.theme.c("err"))
            return
        self.conv_habit.set(habit_text(area, zero))
        self.conv_zero.set("Z%d" % zero)
        self.conv_hex.set("0x%04X" % (zero & 0xFFFF))
        self.conv_base.set("%05d" % base)
        self.conv_fc.set("%s / %s" % (MB_AREA_READ_FC.get(area, "-"),
                                      MB_AREA_WRITE_FC.get(area, "-")))
        self.zero_lbl.configure(text="0基 Z%d = 0x%04X" % (zero, zero & 0xFFFF),
                                foreground=self.theme.c("accent"))
        self.conv_in.set(raw)

    # ---------------------------------------------------------------- 其它
    def on_state(self, connected, why=""):
        if not connected:
            self._disconnect(quiet=True)

    def on_status(self, st):
        mbm = getattr(self.ctx, "mb_mode", "") or ""
        if mbm:
            self.b_mode_lbl.configure(text="当前 MB 模式 %s —— %s" % (
                mbm, "只有 ARM 模式臂才会真的对 PLC 发帧；HOST/SLAVE 只动本地映像"
                if mbm != "ARM" else "臂会直接对 PLC 发标准帧"))

    def destroy(self):
        try:
            self._disconnect(quiet=True)
        except Exception:
            pass
        BaseTab.destroy(self)


def _dec(v):
    try:
        n = int(v)
    except (TypeError, ValueError):
        return str(v)
    if n > 32767:
        return "%d (%d)" % (n, n - 65536)
    return str(n)


def _bits(v):
    try:
        n = int(v) & 0xFFFF
    except (TypeError, ValueError):
        return "-"
    return format(n, "016b")


def _arm_ip(ctx):
    """臂自己的 IP：先看对象属性，再问 NET 信息（都是 core 方法，不是命令串）。"""
    arm = ctx.arm
    if arm is None:
        return ""
    try:
        host = getattr(arm, "host", None)
        if host:
            return str(host)
    except Exception:
        pass
    try:
        d = arm.net() or {}
        return str(d.get("ip", "") or "")
    except Exception:
        return ""
