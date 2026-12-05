# -*- coding: utf-8 -*-
"""PLC 桥页（上位机做 Modbus 主站，替臂搬运 PLC 信号）。

内容
  * MBCFG 参数：PLC IP / 端口 / 单元号 / 周期 / 超时 / 模式 ARM|HOST|SLAVE|OFF
  * PlcBridge 启停 + 每周期计数（reads / writes / errors / plcAge）+ 连续错误红条
  * plcNeed() 搬运表（PUSH / PULL 描述符，含功能码与 PLC 侧习惯地址）
  * 映像监视：IN0..31 / OUT0..31 位灯（来自 Status，实时无额外轮询）
  * W / R / U / EXT 字表格（十进制 + 十六进制），可单点改写
  * plcWantWrite() 待办队列显示 + plcWriteDone() 清理 + plcReset()

只调用 ArmLink.mbCfg / plcNeed / plcPush / plcPull / plcWantWrite / plcWriteDone /
plcStat / plcReset / sigSet 与 PlcBridge.start / stop / running / snapshot / setFilter。
"""

import tkinter as tk
from tkinter import ttk

from .widgets import (BaseTab, BitGrid, Lamp, section, form_dialog, hex16, habit_text,
                      MB_AREA_BASE, MB_MODES, ZONE_QTY)


#: 字区（可直接改写的 4 个 16 字区）
WORD_ZONES = ("W", "R", "U", "EXT")


class PlcTab(BaseTab):
    """PLC 桥 / 映像监视页。"""

    title = "PLC 桥"
    poll_ms = 400

    def __init__(self, master, ctx):
        BaseTab.__init__(self, master, ctx)
        th = self.theme
        self._cycle = 0
        self._word_vars = {}

        top = ttk.Frame(self)
        top.pack(fill="x", padx=4, pady=4)

        # ---------------- 连接参数 ----------------
        cfg_box, cfg = section(top, th, "Modbus 主站参数 (mbCfg)")
        cfg_box.pack(side="left", fill="both", expand=True)
        self.fields = {}
        rows = (("plc", "PLC IP", 14), ("port", "端口", 6), ("unit", "单元号", 5),
                ("period", "周期 ms", 6), ("timeout", "超时 ms", 7))
        for r, (key, label, w) in enumerate(rows):
            ttk.Label(cfg, text=label, background=th.c("panel")).grid(row=r, column=0,
                                                                     sticky="w", padx=3, pady=2)
            var = tk.StringVar(cfg, value="")
            ttk.Entry(cfg, textvariable=var, width=w).grid(row=r, column=1, sticky="w",
                                                            padx=3, pady=2)
            self.fields[key] = var
        ttk.Label(cfg, text="模式", background=th.c("panel")).grid(row=0, column=2,
                                                                  sticky="e", padx=(10, 3))
        self.mode_var = tk.StringVar(cfg, value="HOST")
        ttk.Combobox(cfg, textvariable=self.mode_var, values=list(MB_MODES), width=7,
                     state="readonly").grid(row=0, column=3, sticky="w", padx=3)
        self.apply_btn = ttk.Button(cfg, text="写入臂 (mbCfg)", style="Primary.TButton",
                                    command=self._apply_cfg)
        self.apply_btn.grid(row=1, column=2, columnspan=2, sticky="ew", padx=3, pady=4)
        ttk.Button(cfg, text="重读", command=self._read_cfg).grid(
            row=2, column=2, columnspan=2, sticky="ew", padx=3)
        ttk.Button(cfg, text="PLC 复位", command=self._plc_reset).grid(
            row=3, column=2, columnspan=2, sticky="ew", padx=3)
        self.conn_lbl = ttk.Label(cfg, text="conn=-  err=-  lastOk=-",
                                  background=th.c("panel"), foreground=th.c("muted"),
                                  font=th.font("small"))
        self.conn_lbl.grid(row=4, column=0, columnspan=4, sticky="w", padx=3)

        # ---------------- 桥控制 ----------------
        br_box, br = section(top, th, "上位机搬运桥 (PlcBridge)")
        br_box.pack(side="left", fill="both", padx=6)
        self.bridge_lamp = Lamp(br, th, size=14)
        self.bridge_lamp.grid(row=0, column=0, sticky="w", padx=3)
        self.bridge_lbl = ttk.Label(br, text="桥未启用", background=th.c("panel"),
                                    font=th.font("bold"))
        self.bridge_lbl.grid(row=0, column=1, columnspan=2, sticky="w", padx=3)
        self.start_btn = ttk.Button(br, text="启动搬运", style="On.TButton", width=10,
                                    command=self._start_bridge)
        self.start_btn.grid(row=1, column=0, columnspan=3, sticky="ew", padx=3, pady=4)
        self.stop_btn = ttk.Button(br, text="停止搬运", style="Halt.TButton", width=10,
                                   command=self._stop_bridge)
        self.stop_btn.grid(row=2, column=0, columnspan=3, sticky="ew", padx=3)
        ttk.Button(br, text="连接 PLC 主站", width=12, style="Tool.TButton",
                   command=self._connect_plc).grid(row=12, column=0, columnspan=3,
                                                  sticky="ew", padx=3, pady=(4, 0))
        self.stat_lbls = {}
        for r, key in enumerate(("reads", "writes", "errors", "plcAgeMs", "werr", "rerr",
                                 "pend", "mapVer"), start=3):
            ttk.Label(br, text={"reads": "读帧", "writes": "写帧", "errors": "错误",
                                "plcAgeMs": "age ms", "werr": "写错", "rerr": "读错",
                                "pend": "待办", "mapVer": "映射版本"}[key],
                      background=th.c("panel"), font=th.font("small")).grid(
                row=r, column=0, sticky="w", padx=3)
            v = ttk.Label(br, text="-", width=10, anchor="e", background=th.c("panel"),
                          font=th.font("mono"))
            v.grid(row=r, column=1, columnspan=2, sticky="e", padx=3)
            self.stat_lbls[key] = v
        ttk.Checkbutton(br, text="搬运时筛选（演示 setFilter）", style="Panel.TCheckbutton",
                        command=self._toggle_filter).grid(row=11, column=0, columnspan=3,
                                                          sticky="w", padx=3, pady=(4, 0))
        self._filter_on = False

        # ---------------- NEED 表 ----------------
        need_box, need = section(self, th, "搬运描述符 plcNeed()（HOST 模式第一步）")
        need_box.pack(fill="x", padx=4, pady=4)
        cols = ("dir", "zone", "start", "qty", "fc", "area", "addr0", "habit")
        self.need_tree = ttk.Treeview(need, columns=cols, show="headings", height=6)
        heads = {"dir": "方向", "zone": "臂区", "start": "起始", "qty": "数量",
                 "fc": "功能码", "area": "PLC区", "addr0": "0基址", "habit": "习惯地址"}
        widths = {"dir": 62, "zone": 62, "start": 56, "qty": 56, "fc": 66, "area": 76,
                  "addr0": 66, "habit": 92}
        for c in cols:
            self.need_tree.heading(c, text=heads[c])
            self.need_tree.column(c, width=widths[c], anchor="center")
        self.need_tree.pack(fill="x")
        nbar = ttk.Frame(need_box, background=th.c("panel"))
        nbar.pack(fill="x")
        ttk.Button(nbar, text="刷新 NEED", command=self._read_need).pack(side="left", padx=3,
                                                                        pady=2)
        ttk.Button(nbar, text="立即搬运一次", command=self._pump_once).pack(side="left",
                                                                           padx=3)
        self.need_lbl = ttk.Label(nbar, text="-", background=th.c("panel"),
                                  foreground=th.c("muted"), font=th.font("small"))
        self.need_lbl.pack(side="left", padx=8)

        # ---------------- 映像监视 ----------------
        img_box, img = section(self, th, "PLC 映像监视（IN/OUT 来自状态帧，实时）")
        img_box.pack(fill="x", padx=4, pady=4)
        left = ttk.Frame(img, style="Panel.TFrame")
        left.pack(side="left", fill="both", expand=True)
        ttk.Label(left, text="IN0..31  (PLC -> 臂)", background=th.c("panel"),
                  font=th.font("bold")).pack(anchor="w")
        self.in_grid = BitGrid(left, th, count=32, per_row=16, cell=20, prefix="IN",
                               on_toggle=lambda i: self._flip("IN", i))
        self.in_grid.pack(anchor="w")
        right = ttk.Frame(img, style="Panel.TFrame")
        right.pack(side="left", fill="both", expand=True, padx=(10, 0))
        ttk.Label(right, text="OUT0..31 (臂 -> PLC)", background=th.c("panel"),
                  font=th.font("bold")).pack(anchor="w")
        self.out_grid = BitGrid(right, th, count=32, per_row=16, cell=20, prefix="OUT",
                                on_toggle=lambda i: self._flip("OUT", i))
        self.out_grid.pack(anchor="w")

        # ---------------- 字区 ----------------
        word_box, word = section(self, th, "字区 W / R / U / EXT（十进制 + 十六进制，双击改写）")
        word_box.pack(fill="both", padx=4, pady=4)
        grid = ttk.Frame(word, style="Panel.TFrame")
        grid.pack(fill="x")
        for ci, zone in enumerate(WORD_ZONES):
            ttk.Label(grid, text=zone, background=th.c("panel"), font=th.font("bold")).grid(
                row=0, column=ci * 2, padx=6, sticky="w")
            self._word_vars[zone] = []
            for ri in range(8):
                v = tk.StringVar(grid, value="-")
                lbl = ttk.Label(grid, textvariable=v, width=15, anchor="w",
                                background=th.c("panel"), font=th.font("small"))
                lbl.grid(row=ri + 1, column=ci * 2, sticky="w")
                lbl.bind("<Double-1>", lambda e, z=zone, r=ri: self._edit_word(z, r))
                self._word_vars[zone].append(v)
        ttk.Label(grid, text="(每区显示前 8 个，共 16)", background=th.c("panel"),
                  foreground=th.c("muted"), font=th.font("small")).grid(
            row=9, column=0, columnspan=8, sticky="w", pady=(4, 0))
        wbar = ttk.Frame(word_box, background=th.c("panel"))
        wbar.pack(fill="x", pady=2)
        ttk.Button(wbar, text="重读字区 (plcPull)", command=self._read_words).pack(side="left",
                                                                                  padx=3)
        ttk.Button(wbar, text="推送待办并清理 (plcWantWrite)",
                   command=self._pump_wq).pack(side="left", padx=3)
        self.wq_lbl = ttk.Label(wbar, text="待办 -", background=th.c("panel"),
                                font=th.font("small"))
        self.wq_lbl.pack(side="left", padx=8)

        self.err_lbl = ttk.Label(self, text="", background=th.c("bg"),
                                 foreground=th.c("err"), font=th.font("bold"), anchor="w")
        self.err_lbl.pack(fill="x", padx=6, pady=(0, 4))

    # ---------------------------------------------------------------- 读写配置
    def on_shown(self):
        self._read_cfg()
        self._read_need()

    def _read_cfg(self):
        arm = self.ctx.arm
        if arm is None:
            return
        d = self.call(arm.mbCfg)
        if not d:
            return
        for key, var in self.fields.items():
            if key in d:
                var.set(str(d.get(key)))
        mode = str(d.get("mode", "") or "")
        if mode:
            self.mode_var.set(mode)
            self.ctx.mb_mode = mode
        self.conn_lbl.configure(text="conn=%s  err=%s  lastOK=%s  map=%s" % (
            d.get("conn", "-"), d.get("err", "-"), d.get("lastOK", "-"),
            str(d.get("map", ""))[:48]))

    def _apply_cfg(self):
        arm = self.ctx.arm
        if arm is None:
            return
        kw = {"mode": self.mode_var.get()}
        for key in ("plc", "port", "unit", "period", "timeout"):
            val = (self.fields[key].get() or "").strip()
            if val == "":
                continue
            if key in ("port", "unit", "period", "timeout"):
                try:
                    kw[key] = int(val, 0)
                except ValueError:
                    self.ctx.error("%s 要填整数" % key)
                    return
            else:
                kw[key] = val
        if kw.get("mode") == "HOST" and self.ctx.plc is None:
            self.ctx.info("提示：当前是 HOST 模式但没连 PLC 主站（启动页用了 --no-plc？）")
        res = self.call(arm.mbCfg, **kw)
        if res is not None:
            self.ctx.info("已写入 mbCfg：%s" % ", ".join("%s=%s" % kv for kv in kw.items()))
            self._read_cfg()

    def _plc_reset(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if self.call(arm.plcReset):
            self.ctx.info("PLC 计数已复位，NEED 表将重取")
            self._read_need()

    # ---------------------------------------------------------------- 桥
    def _connect_plc(self):
        """用界面上填的 PLC 地址建/重连上位机的 Modbus 主站，并交给搬运桥。"""
        ctx = self.ctx
        if ctx.plc is not None:
            try:
                ctx.plc.close()
            except Exception:
                pass
            ctx.plc = None
        if ctx.mb_factory is None:
            self.ctx.error("没有 ModbusMaster 工厂（启动时 --no-plc 或 core 缺失）")
            return
        host = (self.fields["plc"].get() or "").strip()
        if not host:
            self.ctx.error("先填 PLC IP")
            return
        try:
            port = int(self.fields["port"].get() or 502)
            unit = int(self.fields["unit"].get() or 1)
        except ValueError:
            self.ctx.error("端口/单元号要填整数")
            return
        try:
            ctx.plc = ctx.mb_factory(host, port, unit)
        except Exception as exc:
            self.ctx.error("连 PLC 失败：%s" % exc)
            return
        br = ctx.plc_bridge
        if br is not None:
            try:
                br.plc = ctx.plc
            except Exception:
                pass
        self.ctx.info("PLC 主站已连接 %s:%d 单元%d" % (host, port, unit))

    def _start_bridge(self):
        br = self.ctx.plc_bridge
        if br is None:
            self.ctx.error("没有 PlcBridge（启动时 --no-plc 或未连 PLC）")
            return
        if self.ctx.plc is None:
            self.ctx.error("PLC 主站未连接，先在配置页填 PLC IP 连接")
            return
        self.call(br.start)
        self.ctx.info("PLC 搬运桥已启动")
        self._read_need()

    def _stop_bridge(self):
        br = self.ctx.plc_bridge
        if br is None:
            return
        self.call(br.stop)
        self.ctx.info("PLC 搬运桥已停止")

    def _toggle_filter(self):
        br = self.ctx.plc_bridge
        if br is None:
            return
        if self._filter_on:
            self.call(br.setFilter, None)
            self._filter_on = False
            self.ctx.info("已取消搬运筛选")
        else:
            def _flt(kind, area, addr, vals):
                # 演示：EXT 区（脉冲通道）只搬前一半，减少帧数
                if area in ("IR", "INPUT") and int(addr or 0) >= 8:
                    return None
                return vals
            self.call(br.setFilter, _flt)
            self._filter_on = True
            self.ctx.info("已启用筛选：EXT 只搬 0..7")

    # ---------------------------------------------------------------- NEED
    def _read_need(self):
        arm = self.ctx.arm
        if arm is None:
            return
        needs = self.call(arm.plcNeed) or []
        self.need_tree.delete(*self.need_tree.get_children())
        for nd in needs:
            d = _need_to_dict(nd)
            area = str(d.get("plcArea", "") or "")
            a0 = d.get("plcAddr0")
            try:
                habit = habit_text(_norm_area(area), int(a0)) if a0 is not None else "-"
            except (TypeError, ValueError):
                habit = "-"
            self.need_tree.insert("", "end", values=(
                d.get("dir", ""), d.get("zone", ""), d.get("start", ""), d.get("qty", ""),
                d.get("fc", ""), area, "-" if a0 is None else a0, habit))
        self.need_lbl.configure(text="共 %d 条描述符" % len(needs))

    def _pump_once(self):
        """手动搬一轮：PUSH 用假/真 PLC 读，PULL 写回。桥没起时用来验证 NEED。"""
        arm = self.ctx.arm
        plc = self.ctx.plc
        if arm is None:
            return
        if plc is None:
            self.ctx.error("未连接 PLC 主站，无法手动搬运")
            return
        needs = self.safe(arm.plcNeed) or []
        ok = 0
        for nd in needs:
            d = _need_to_dict(nd)
            try:
                zone = str(d["zone"])
                start = int(d["start"])
                qty = int(d["qty"])
                if str(d.get("dir", "")).upper() == "PUSH":
                    vals = _plc_read(plc, str(d.get("fc", "")), int(d.get("plcAddr0", 0)), qty)
                    if vals is not None and self.safe(arm.plcPush, zone, start, list(vals)):
                        ok += 1
                else:
                    vals = self.safe(arm.plcPull, zone, start, qty)
                    if vals is not None:
                        if _plc_write(plc, str(d.get("fc", "")), int(d.get("plcAddr0", 0)),
                                      list(vals)):
                            ok += 1
            except Exception:
                continue
        self.ctx.info("手动搬运完成 %d/%d 条" % (ok, len(needs)))

    # ---------------------------------------------------------------- 映像
    def on_status(self, st):
        if st is None:
            return
        di = list(getattr(st, "di", []) or [])
        do = list(getattr(st, "do", []) or [])
        self.in_grid.update(di)
        self.out_grid.update(do)
        age = getattr(st, "plc_age_ms", None)
        try:
            self.stat_lbls["plcAgeMs"].configure(text="-" if age is None else str(int(age)))
        except Exception:
            pass

    def _flip(self, zone, idx):
        arm = self.ctx.arm
        if arm is None:
            return
        src = getattr(self.ctx.status, "di", []) if zone == "IN" else \
            getattr(self.ctx.status, "do", [])
        src = list(src or []) if self.ctx.status else []
        cur = int(src[idx]) if idx < len(src) else 0
        self.call(arm.sigSet, "%s%d" % (zone, idx), 0 if cur else 1)

    def _read_words(self):
        arm = self.ctx.arm
        if arm is None:
            return
        for zone in WORD_ZONES:
            qty = ZONE_QTY.get(zone, 16)
            vals = self.safe(arm.plcPull, zone, 0, qty)
            if vals is None:
                continue
            self._set_words(zone, vals)

    def _set_words(self, zone, vals):
        vs = self._word_vars.get(zone) or []
        for i, var in enumerate(vs):
            if i < len(vals):
                try:
                    n = int(vals[i])
                    var.set("%6d  %s" % (n, hex16(n)))
                except (TypeError, ValueError):
                    var.set("-")
            else:
                var.set("-")

    def _edit_word(self, zone, row):
        arm = self.ctx.arm
        if arm is None:
            return
        got = form_dialog(self.winfo_toplevel(), self.theme, "改写 %s%d" % (zone, row),
                          [("val", "新值（十进制或 0x）", "0", "int")])
        if got is None:
            return
        val = int(got["val"])
        if self.call(arm.plcPush, zone, row, [val]):
            self._read_words()

    def _pump_wq(self):
        arm = self.ctx.arm
        if arm is None:
            return
        items = self.call(arm.plcWantWrite) or []
        if not items:
            self.wq_lbl.configure(text="待办 0 条")
            self.ctx.info("PLC 写待办为空")
            return
        self.wq_lbl.configure(text="待办 %d 条：%s" % (len(items), _brief(items)))
        plc = self.ctx.plc
        if plc is None:
            self.ctx.error("有 %d 条待办但没连 PLC，无法代发" % len(items))
            return
        sent = 0
        for area, addr0, vals in items:
            try:
                if _plc_write(plc, "FC16" if _norm_area(area) == "HR" else "FC06",
                              int(addr0), list(vals)):
                    sent += 1
            except Exception:
                continue
        if self.safe(arm.plcWriteDone):
            self.ctx.info("已代发 %d 条并清待办" % sent)

    # ---------------------------------------------------------------- 周期
    def refresh(self):
        arm = self.ctx.arm
        br = self.ctx.plc_bridge
        self._cycle += 1
        snap = br.snapshot() if br is not None else None
        stat = self.safe(arm.plcStat) if arm is not None else None
        self._update_counts(snap, stat)
        if self._cycle % 3 == 1:
            self._read_words()
        if br is not None:
            running = bool(br.running)
            self.bridge_lamp.set_state("ok" if running else "off")
            self.bridge_lbl.configure(
                text="桥运行中" if running else "桥已停止",
                foreground=self.theme.c("ok") if running else self.theme.c("muted"))
            self.start_btn.configure(state="disabled" if running else "normal")
            self.stop_btn.configure(state="normal" if running else "disabled")
        else:
            self.bridge_lamp.set_state("off")
            self.bridge_lbl.configure(text="无 PlcBridge")

    def _update_counts(self, snap, stat):
        data = {}
        if isinstance(snap, dict):
            data.update(snap)
        if isinstance(stat, dict):
            for k, name in (("age", "plcAgeMs"), ("werr", "werr"), ("rerr", "rerr"),
                            ("pend", "pend"), ("mapVer", "mapVer"), ("mode", "mode")):
                if k in stat:
                    data[name] = stat[k]
        errs = int(data.get("errors", 0) or 0)
        for key, lbl in self.stat_lbls.items():
            if key in data:
                val = data.get(key)
                if key == "plcAgeMs":
                    lbl.configure(text="-1" if val in (None, -1) else str(int(val or 0)),
                                  foreground=self.theme.c("err") if (
                                      isinstance(val, int) and val > 1000)
                                  else self.theme.c("fg"))
                else:
                    lbl.configure(text=str(val))
        self.err_lbl.configure(text=("PLC 搬运有 %d 次错误 —— 检查 PLC 连线/地址映射" % errs)
                               if errs else "")

    def set_motion_allowed(self, allowed):
        pass


# ---------------------------------------------------------------------------
# 小助手
# ---------------------------------------------------------------------------
def _need_to_dict(nd):
    if isinstance(nd, dict):
        return nd
    out = {}
    for key in ("dir", "zone", "start", "qty", "fc", "plcArea", "plcAddr0"):
        out[key] = getattr(nd, key, None)
    return out


def _norm_area(area):
    """把 NEED 表里的 PLC 区名归一到界面用的写法（IR→INPUT，HOLD→HR…）。"""
    a = ("" if area is None else str(area)).strip().upper()
    if a in ("HOLD", "4X", "HR"):
        return "HR"
    if a in ("IR", "INP", "INPUT", "3X"):
        return "INPUT"
    if a in ("COIL", "0X"):
        return "COIL"
    if a in ("DISC", "1X"):
        return "DISC"
    return a if a in MB_AREA_BASE else "HR"


def _plc_read(plc, fc, addr, qty):
    """按功能码调用 ModbusMaster 的读方法。"""
    fc = (fc or "").upper().replace("FC", "")
    try:
        if fc in ("1", "01"):
            return plc.read_coils(addr, qty)
        if fc in ("2", "02"):
            return plc.read_discrete_inputs(addr, qty)
        if fc in ("3", "03"):
            return plc.read_holding_registers(addr, qty)
        if fc in ("4", "04"):
            return plc.read_input_registers(addr, qty)
    except Exception:
        return None
    return None


def _plc_write(plc, fc, addr, vals):
    fc = (fc or "").upper().replace("FC", "")
    vals = list(vals or [])
    try:
        if fc in ("5", "05"):
            return bool(plc.write_coil(addr, 1 if vals and int(vals[0]) else 0))
        if fc in ("6", "06"):
            return bool(plc.write_register(addr, int(vals[0]) if vals else 0))
        if fc in ("15",):
            return bool(plc.write_coils(addr, [1 if int(v) else 0 for v in vals]))
        if fc in ("16",):
            return bool(plc.write_registers(addr, [int(v) for v in vals]))
    except Exception:
        return False
    return False


def _brief(items, limit=4):
    parts = []
    for it in items[:limit]:
        try:
            area, addr, vals = it
            parts.append("%s Z%s n=%d" % (area, addr, len(list(vals or []))))
        except Exception:
            parts.append(str(it))
    if len(items) > limit:
        parts.append("...")
    return " | ".join(parts)
