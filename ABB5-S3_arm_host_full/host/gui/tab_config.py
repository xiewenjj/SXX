# -*- coding: utf-8 -*-
"""配置页（Settings 全字段）。

  * 读 cfgGet() 拿到所有键值，按"网络 / 舵机标定 / 轴参数 / 连杆 / Modbus / 看门狗与超时 /
    其它"分组显示；键名未知时用行自带的中文说明兜底。
  * 改动记录在表里，"写入"逐条 cfgSet()，再 save("ALL") 落盘。
  * 专门的分组控件：
      舵机标定  -> calib(ax, MIN|MID|MAX, us)
      轴参数    -> axisDir / axisRange / axisSpeed
      连杆尺寸  -> links(L1,L2,L3,shoulderH,baseR)
      Modbus 映射 -> mbMap() 读、mbMap(spec) 写、mbMap("CLEAR") 清空
  * 恢复出厂 factory()（两次确认）、重启 reboot()、保存 save(CFG|PT|PRG|ALL)。
"""

import tkinter as tk
from tkinter import ttk, messagebox

from .widgets import (BaseTab, section, form_dialog, confirm_danger,
                      AXIS_NAMES, AXIS_LABELS)


#: 已知配置键的中文标签（键名按 docs/07 的 CFG 表来；不认识的键用臂返回的说明）
KEY_LABELS = {
    "ip_static": "静态 IP", "ip_addr": "IP 地址", "ip_gw": "网关", "ip_mask": "子网掩码",
    "ip_dns": "DNS", "hostname": "主机名", "mac": "MAC",
    "w5500_spi_hz": "W5500 SPI 频率", "w5500_int": "W5500 INT 引脚",
    "w5500_rst": "W5500 RST 引脚", "w5500_miso_delay": "MISO 采样延迟",
    "i2c_sda": "I2C SDA", "i2c_scl": "I2C SCL", "i2c_hz": "I2C 频率",
    "pca_addr": "PCA9685 地址", "pca_freq_hz": "PWM 频率", "pca_oe_pin": "OE 引脚",
    "servo_on_boot": "上电自动使能", "home_ang": "HOME 位角度",
    "axis_min_us": "J%d 下限脉宽 µs", "axis_max_us": "J%d 上限脉宽 µs",
    "axis_mid_us": "J%d 中位脉宽 µs", "axis_dir": "J%d 方向",
    "axis_range": "J%d 软限位 0.1°", "axis_speed": "J%d 最大速度 °/s×10",
    "link_l1": "L1 大臂长 mm", "link_l2": "L2 小臂长 mm", "link_l3": "L3 腕→法兰 mm",
    "shoulder_h": "肩高 Z0 mm", "base_r": "底座偏移 mm", "safe_z": "最低高度 mm",
    "ik_elbow": "肘上/肘下", "accel_steps": "加速度档数", "min_move_ms": "最短运动 ms",
    "max_move_ms": "最长运动 ms", "speed_default": "默认速度倍率 %",
    "mb_mode": "Modbus 模式", "mb_unit": "从站单元号", "mb_period_ms": "轮询周期 ms",
    "mb_timeout_ms": "Modbus 超时 ms", "mb_retry": "重试次数",
    "mb_plc_ip": "PLC IP", "mb_plc_port": "PLC 端口", "mb_slave_port": "从站端口",
    "map_in_coil_base": "IN→PLC 线圈基址", "map_out_coil_base": "OUT→PLC 线圈基址",
    "map_ext_ir_base": "EXT→PLC 输入寄存器基址", "map_w_hr_base": "W→PLC 保持基址",
    "map_r_hr_base": "R→PLC 保持基址", "map_di_base": "DISC→IN16 基址",
    "mb_map": "MBCFG MAP 映射串",
    "com_timeout_ms": "通讯看门狗 ms", "wdog": "看门狗 ms",
    "waitb_action": "等待超时动作", "hso_autoclr": "HSO 自动复位",
    "max_while": "WHILE 上限", "allow_mbraw": "允许 MBRAW",
    "axis5_mode": "J5 模式", "log_ring": "日志环形条数", "monitor_hz": "监视推送 Hz",
    "prg_name": "程序名槽 %d", "use_littlefs": "使用文件系统", "ws_enable": "启用 Web",
}

SECTIONS = (
    ("net", "网络 / W5500"),
    ("servo", "舵机标定（脉宽 µs）"),
    ("axis", "轴参数（方向 / 软限位 / 速度）"),
    ("link", "连杆尺寸（正逆解用）"),
    ("mb", "Modbus / PLC 映射"),
    ("wd", "看门狗 / 等待超时动作"),
    ("other", "其它设置"),
)
SECTION_WORDS = {
    "net": ("ip", "gw", "mask", "dns", "hostname", "mac", "w5500", "spi", "i2c", "eth",
            "dhcp", "static", "port_server", "ws_"),
    "servo": ("us", "pca", "servo", "calib", "mid", "pulse", "home_ang"),
    "axis": ("axis", "dir", "range", "speed", "accel", "elbow", "j1", "j2", "j3", "j4", "j5"),
    "link": ("link", "l1", "l2", "l3", "l4", "shoulder", "base_r", "safe_z", "dh"),
    "mb": ("mb", "modbus", "plc", "map", "coil", "unit", "period", "retry", "slave"),
    "wd": ("wdog", "watchdog", "com_timeout", "waitb", "hso", "max_while", "mbraw", "timeout"),
}


def _classify(key):
    k = (key or "").lower()
    best = "other"
    best_hits = 0
    for sec, words in SECTION_WORDS.items():
        hits = 0
        for w in words:
            if w in k:
                hits += 1
        if hits > best_hits:
            best = sec
            best_hits = hits
    return best


def _value_of(entry):
    """cfgGet 的值可能是标量，也可能是 (value, 说明) / dict。"""
    if isinstance(entry, dict):
        return entry.get("value", entry.get("v", "")), (entry.get("desc")
                                                       or entry.get("note") or "")
    if isinstance(entry, (tuple, list)) and entry:
        return entry[0], (str(entry[1]) if len(entry) > 1 else "")
    return entry, ""


class ConfigTab(BaseTab):
    """配置 / 标定页。"""

    title = "配置"
    poll_ms = 0

    def __init__(self, master, ctx):
        BaseTab.__init__(self, master, ctx)
        th = self.theme

        bar = ttk.Frame(self)
        bar.pack(fill="x", padx=4, pady=(4, 0))
        ttk.Button(bar, text="读取配置 cfgGet", style="Primary.TButton",
                   command=self.reload).pack(side="left", padx=2)
        ttk.Button(bar, text="写入改动 cfgSet", command=self._apply).pack(side="left", padx=2)
        ttk.Button(bar, text="保存 save(ALL)", command=self._save_all).pack(side="left",
                                                                           padx=2)
        for what in ("CFG", "PT", "PRG"):
            ttk.Button(bar, text="SAVE " + what, width=9, style="Tool.TButton",
                       command=lambda w=what: self._save(w)).pack(side="left", padx=2)
        ttk.Button(bar, text="重启臂", style="Warn.TButton", width=7,
                   command=self._reboot).pack(side="left", padx=6)
        ttk.Button(bar, text="恢复出厂", style="Danger.TButton", width=9,
                   command=self._factory).pack(side="right", padx=2)
        self.chg_lbl = ttk.Label(bar, text="改动 0 项", background=th.c("bg"),
                                 foreground=th.c("muted"), font=th.font("mono"))
        self.chg_lbl.pack(side="right", padx=8)

        nb = ttk.Notebook(self)
        nb.pack(fill="both", expand=True, padx=4, pady=4)
        self.nb = nb
        self.tables = {}
        for sid, label in SECTIONS:
            page = ttk.Frame(nb)
            nb.add(page, text=" %s " % label)
            cols = ("key", "value", "label", "desc")
            tree = ttk.Treeview(page, columns=cols, show="headings", height=14)
            for c, h, w, an in (("key", "配置键", 190, "w"), ("value", "值", 150, "w"),
                                ("label", "名称", 200, "w"), ("desc", "臂内说明", 300, "w")):
                tree.heading(c, text=h)
                tree.column(c, width=w, anchor=an)
            tree.tag_configure("changed", foreground=th.c("err"))
            tree.tag_configure("odd", background=th.c("table_alt"))
            vs = ttk.Scrollbar(page, orient="vertical", command=tree.yview)
            hs = ttk.Scrollbar(page, orient="horizontal", command=tree.xview)
            tree.configure(yscrollcommand=vs.set, xscrollcommand=hs.set)
            tree.grid(row=0, column=0, sticky="nsew")
            vs.grid(row=0, column=1, sticky="ns")
            hs.grid(row=1, column=0, sticky="ew")
            page.rowconfigure(0, weight=1)
            page.columnconfigure(0, weight=1)
            tree.bind("<Double-1>", lambda e, sid=sid: self._edit(sid))
            self.tables[sid] = tree
            hint = ttk.Label(page, text="", background=th.c("panel"),
                             foreground=th.c("muted"), font=th.font("small"), anchor="w")
            hint.grid(row=2, column=0, columnspan=2, sticky="ew")
            setattr(self, "hint_" + sid, hint)

        # 专用工具页（标定 / 轴 / 连杆 / 映射）
        tool = ttk.Frame(nb)
        nb.add(tool, text=" 标定工具 ")
        self._build_calib(tool)
        self._build_axis(tool)
        self._build_links(tool)
        self._build_map(tool)

        self.raw = {}
        self.changes = {}

    # ---------------------------------------------------------------- 分组工具
    def _build_calib(self, parent):
        th = self.theme
        box, body = section(parent, th, "舵机行程标定（先把臂点动到位，再记录极限）")
        box.pack(fill="x", padx=4, pady=4)
        ttk.Label(body, text="轴", background=th.c("panel"), font=th.font("bold")).grid(
            row=0, column=0)
        for c, name in enumerate(("MIN 下限", "MID 中位", "MAX 上限", "手填 µs")):
            ttk.Label(body, text=name, background=th.c("panel"), font=th.font("bold")).grid(
                row=0, column=c + 1, padx=8)
        self.calib_us = {}
        for i, nm in enumerate(AXIS_NAMES):
            r = i + 1
            ttk.Label(body, text="%s %s" % (nm, AXIS_LABELS[i]), background=th.c("panel")).grid(
                row=r, column=0, sticky="w")
            for c, end in enumerate(("MIN", "MID", "MAX")):
                ttk.Button(body, text="记录", width=7, style="Tool.TButton",
                           command=lambda i=i, e=end: self._calib(i, e)).grid(
                    row=r, column=c + 1, padx=8)
            v = tk.StringVar(body, value="1500")
            ttk.Entry(body, textvariable=v, width=8).grid(row=r, column=4, padx=8)
            ttk.Button(body, text="写入", width=6, style="Tool.TButton",
                       command=lambda i=i, v=v: self._calib_us(i, v.get())).grid(
                row=r, column=5, padx=4)
            self.calib_us[i] = v
        ttk.Label(body, text="提示：CALIB 直接写 Flash，掉电保留（docs/01 §2）",
                  background=th.c("panel"), foreground=th.c("muted"),
                  font=th.font("small")).grid(row=6, column=0, columnspan=6, sticky="w",
                                             pady=(6, 0))

    def _build_axis(self, parent):
        th = self.theme
        box, body = section(parent, th, "轴参数（方向 / 软限位 / 最大速度）")
        box.pack(fill="x", padx=4, pady=4)
        heads = ("轴", "方向 DIR", "软限位 0.1°", "最大速度 °/s×10", "滑条范围 °")
        for c, h in enumerate(heads):
            ttk.Label(body, text=h, background=th.c("panel"), font=th.font("bold")).grid(
                row=0, column=c, padx=8, sticky="w")
        self.axis_rows = []
        for i, nm in enumerate(AXIS_NAMES):
            r = i + 1
            ttk.Label(body, text="%s %s" % (nm, AXIS_LABELS[i]),
                      background=th.c("panel")).grid(row=r, column=0, sticky="w")
            d = tk.StringVar(body, value="+1")
            ttk.Combobox(body, textvariable=d, values=("+1", "-1"), width=5,
                         state="readonly").grid(row=r, column=1, padx=8)
            rng = tk.StringVar(body, value=str(int(self.ctx.axis_limits[i][1] * 10)))
            ttk.Entry(body, textvariable=rng, width=8).grid(row=r, column=2, padx=8)
            spd = tk.StringVar(body, value=str(self.ctx.axis_speeds[i] * 10))
            ttk.Entry(body, textvariable=spd, width=8).grid(row=r, column=3, padx=8)
            lim = tk.StringVar(body, value="%.0f ~ %.0f" % self.ctx.axis_limits[i])
            ttk.Entry(body, textvariable=lim, width=14).grid(row=r, column=4, padx=8)
            ttk.Button(body, text="应用", width=6, style="Tool.TButton",
                       command=lambda i=i, d=d, rng=rng, spd=spd, lim=lim:
                       self._apply_axis(i, d.get(), rng.get(), spd.get(), lim.get())).grid(
                row=r, column=5, padx=4)
            self.axis_rows.append((d, rng, spd, lim))
        ttk.Label(body, text="软限位 = AXIS n RANGE（单位 0.1°）；'滑条范围'只改界面显示范围，不写臂",
                  background=th.c("panel"), foreground=th.c("muted"),
                  font=th.font("small")).grid(row=6, column=0, columnspan=6, sticky="w",
                                             pady=(6, 0))

    def _build_links(self, parent):
        th = self.theme
        box, body = section(parent, th, "连杆尺寸 DH（mm）—— MOVL 正逆解用")
        box.pack(fill="x", padx=4, pady=4)
        self.link_vars = {}
        for c, (key, label, default) in enumerate((
                ("L1", "L1 大臂", "150.0"), ("L2", "L2 小臂", "140.0"),
                ("L3", "L3 腕→法兰", "45.0"), ("shoulderH", "肩高 Z0", "95.0"),
                ("baseR", "底座偏移", "45.0"))):
            ttk.Label(body, text=label, background=th.c("panel")).grid(row=0, column=c,
                                                                      padx=6, sticky="w")
            v = tk.StringVar(body, value=default)
            ttk.Entry(body, textvariable=v, width=9).grid(row=1, column=c, padx=6)
            self.link_vars[key] = v
        ttk.Button(body, text="写入 links()", style="Primary.TButton", width=12,
                   command=self._apply_links).grid(row=2, column=0, columnspan=3,
                                                  sticky="w", pady=(8, 0))
        ttk.Label(body, text="docs/01：J1..J4 决定 X/Y/Z，Z 向上为负；改完记得 SAVE CFG",
                  background=th.c("panel"), foreground=th.c("muted"),
                  font=th.font("small")).grid(row=2, column=3, columnspan=3, sticky="w",
                                             pady=(8, 0))

    def _build_map(self, parent):
        th = self.theme
        box, body = section(parent, th, "Modbus 映射表 mbMap()（B 表，决定臂搬运哪些 PLC 地址）")
        box.pack(fill="both", padx=4, pady=4)
        self.map_list = tk.Listbox(body, height=8, width=86, font=th.font("mono"),
                                   bg=th.c("entry_bg"), fg=th.c("entry_fg"),
                                   selectbackground=th.c("sel"))
        self.map_list.pack(side="left", fill="both", expand=True)
        side = ttk.Frame(box, style="Panel.TFrame")
        side.pack(side="left", fill="y", padx=6)
        ttk.Button(side, text="读取", width=10, command=self._read_map).pack(pady=2)
        ttk.Button(side, text="添加一行", width=10, command=self._add_map).pack(pady=2)
        ttk.Button(side, text="删除选中", width=10, command=self._del_map).pack(pady=2)
        ttk.Button(side, text="清空 MAP CLEAR", width=10, style="Warn.TButton",
                   command=self._clear_map).pack(pady=2)
        ttk.Label(side, text="格式示例\nCOIL Z0..15>IN\nCOIL Z100..131>OUT\nHR Z200..215>W\n"
                             "IR Z0..15>EXT", background=th.c("panel"),
                  foreground=th.c("muted"), font=th.font("small"),
                  justify="left").pack(anchor="w", pady=6)

    # ---------------------------------------------------------------- 读取
    def on_shown(self):
        if not self.raw:
            self.reload()

    def reload(self):
        arm = self.ctx.arm
        if arm is None:
            return
        d = self.call(arm.cfgGet)
        if d is None:
            return
        self.raw = dict(d)
        for tree in self.tables.values():
            tree.delete(*tree.get_children())
        counts = dict((s, 0) for s, _l in SECTIONS)
        for idx, (key, entry) in enumerate(sorted(self.raw.items())):
            val, desc = _value_of(entry)
            sec = _classify(key)
            label = self._label_for(key)
            tree = self.tables[sec]
            shown = "" if val is None else str(val)
            tags = ()
            if key in self.changes:
                tags = ("changed",)
            elif idx % 2:
                tags = ("odd",)
            tree.insert("", "end", iid=key, values=(key, shown, label, desc), tags=tags)
            counts[sec] += 1
        for sid, hint in ((s, getattr(self, "hint_" + s)) for s, _l in SECTIONS):
            hint.configure(text="%d 项（双击改值）" % counts[sid])
        self._sync_from_raw()
        self._update_chg()
        self.ctx.info("已读取 %d 个配置项" % len(self.raw))
        self._read_map()

    def _label_for(self, key):
        k = (key or "").lower()
        lab = KEY_LABELS.get(k)
        if lab:
            return lab % 1 if "%d" in lab else lab
        for i, nm in enumerate(AXIS_NAMES):
            if k.endswith("_j%d" % (i + 1)) or k.endswith("_%d" % (i + 1)):
                stem = k[:k.rfind("_")]
                base = KEY_LABELS.get(stem)
                if base and "%d" in base:
                    return base % (i + 1)
                return "%s (%s)" % (stem, nm)
        return ""

    def _sync_from_raw(self):
        """把配置里的限位/速度同步进 ctx，手动页的限位条跟着变。"""
        try:
            for i, (d, rng, spd, lim) in enumerate(self.axis_rows):
                ang = self._pick_val("axis_range", i)
                if ang is not None:
                    half = abs(float(ang)) / 10.0
                    self.ctx.axis_limits[i] = (-half, half) if i < 4 else (0.0, half)
                    lim.set("%.0f ~ %.0f" % self.ctx.axis_limits[i])
                    rng.set(str(int(abs(float(ang)))))
                dv = self._pick_val("axis_dir", i)
                if dv is not None:
                    d.set("-1" if float(dv) < 0 else "+1")
                sv = self._pick_val("axis_speed", i)
                if sv is not None:
                    spd.set(str(sv))
                    self.ctx.axis_speeds[i] = int(clamp_speed(float(sv) / 10.0))
            for key in ("link_l1", "link_l2", "link_l3", "shoulder_h", "base_r"):
                v = self._pick_val(key)
                if v is not None and key in self.link_vars:
                    self.link_vars[{"link_l1": "L1", "link_l2": "L2", "link_l3": "L3",
                                    "shoulder_h": "shoulderH", "base_r": "baseR"}[key]].set(
                        str(v))
            self.ctx.limits_loaded = True
        except Exception:
            pass

    def _pick_val(self, name, axis=None):
        """从 cfgGet 结果里找一个键（容忍带轴号后缀的多种写法）。"""
        if not self.raw:
            return None
        cands = ([name, "%s_%d" % (name, axis + 1), "%s%d" % (name, axis + 1),
                  "%s_j%d" % (name, axis + 1), "j%d_%s" % (axis + 1, name)]
                 if axis is not None else [name])
        lower = dict((k.lower(), k) for k in self.raw)
        for c in cands:
            real = lower.get(c.lower())
            if real is not None:
                val, _d = _value_of(self.raw[real])
                return val
        return None

    # ---------------------------------------------------------------- 编辑
    def _edit(self, sid):
        tree = self.tables[sid]
        sel = tree.selection()
        if not sel:
            return
        key = str(sel[0])
        val, desc = _value_of(self.raw.get(key))
        shown = self.changes.get(key, "" if val is None else str(val))
        got = form_dialog(self.winfo_toplevel(), self.theme, "修改配置",
                          [("key", "配置键", key, "text"), ("value", "新值", shown, "text")],
                          message="说明：%s\n写入后要点『写入改动』+『保存』" % (desc or "-"))
        if got is None:
            return
        new = str(got.get("value", ""))
        if new == str(shown):
            return
        self.changes[key] = new
        tree.item(key, values=(key, new + " *", self._label_for(key), desc),
                  tags=("changed",))
        self._update_chg()

    def _update_chg(self):
        self.chg_lbl.configure(text="改动 %d 项" % len(self.changes),
                               foreground=self.theme.c("err") if self.changes
                               else self.theme.c("muted"))

    def _apply(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not self.changes:
            self.ctx.info("没有待写入的改动")
            return
        if not messagebox.askyesno("写入配置", "确认把 %d 项改动写入臂？\n（运行中可能被拒绝："
                                   "CFG_LOCKED）" % len(self.changes),
                                   parent=self.winfo_toplevel()):
            return
        ok = 0
        for key, val in sorted(self.changes.items()):
            if self.call(arm.cfgSet, key, val):
                self.raw[key] = val
                ok += 1
        self.ctx.info("已写入 %d/%d 项，记得『保存 save(ALL)』" % (ok, len(self.changes)))
        self.changes = {}
        self._update_chg()
        self.reload()

    def _save(self, what):
        arm = self.ctx.arm
        if arm is None:
            return
        if self.call(arm.save, what):
            self.ctx.info("已保存 %s" % what)

    def _save_all(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if self.changes:
            self._apply()
        if self.call(arm.save, "ALL"):
            self.ctx.info("SAVE ALL 完成（点位/程序/配置都已落盘）")

    def _reboot(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not messagebox.askyesno("重启", "重启机械臂会断开当前连接，确定？",
                                   parent=self.winfo_toplevel()):
            return
        self.call(arm.reboot)
        self.ctx.info("已发送重启，等待臂重新上线")

    def _factory(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not confirm_danger(self.winfo_toplevel(), self.theme, "恢复出厂设置",
                              ["这会清空：所有示教点、所有示教程序、全部配置（含舵机标定）。",
                               "臂会随即重启，上位机连接会断开。",
                               "只有在臂完全装好配重、且现场安全的情况下才做。"],
                              keyword="恢复出厂"):
            return
        if self.call(arm.factory):
            self.changes = {}
            self.raw = {}
            self.ctx.info("已恢复出厂，臂正在重启")

    # ---------------------------------------------------------------- 标定动作
    def _calib(self, i, end):
        arm = self.ctx.arm
        if arm is None:
            return
        if not messagebox.askyesno("标定确认", "把 %s 当前实测位置记录为 %s 极限？\n"
                                   "（CALIB 直接写 Flash）" % (AXIS_NAMES[i], end),
                                   parent=self.winfo_toplevel()):
            return
        if self.call(arm.calib, i + 1, end):
            self.ctx.info("%s %s 已标定" % (AXIS_NAMES[i], end))
            self.reload()

    def _calib_us(self, i, text):
        arm = self.ctx.arm
        if arm is None:
            return
        try:
            us = int(float(text))
        except (TypeError, ValueError):
            self.ctx.error("脉宽要填数字（µs）")
            return
        if not 400 <= us <= 2600:
            self.ctx.error("脉宽超出安全范围 400..2600 µs")
            return
        if self.call(arm.calib, i + 1, "MID", us):
            self.ctx.info("%s 中位写入 %d µs" % (AXIS_NAMES[i], us))

    def _apply_axis(self, i, direction, rng, spd, lim):
        arm = self.ctx.arm
        if arm is None:
            return
        try:
            d = -1 if str(direction).strip().startswith("-") else 1
            ang10 = int(float(rng)) if rng else None
            v = int(float(spd)) if spd else None
        except ValueError:
            self.ctx.error("方向/限位/速度要填数字")
            return
        if ang10 is not None and not (0 < ang10 <= 3600):
            self.ctx.error("软限位范围不对（单位 0.1°，例如 ±120° 填 1200）")
            return
        done = []
        if self.call(arm.axisDir, i + 1, d):
            done.append("DIR")
        if ang10 is not None and self.call(arm.axisRange, i + 1, ang10):
            done.append("RANGE")
        if v is not None and self.call(arm.axisSpeed, i + 1, v):
            done.append("SPEED")
        try:
            lo_hi = [x.strip() for x in str(lim).replace("—", "~").split("~")]
            if len(lo_hi) == 2:
                self.ctx.axis_limits[i] = (float(lo_hi[0]), float(lo_hi[1]))
                done.append("界面滑条范围")
        except ValueError:
            pass
        self.ctx.info("%s：%s 已写入（记得保存配置）" % (AXIS_NAMES[i], "/".join(done) or "无"))

    def _apply_links(self):
        arm = self.ctx.arm
        if arm is None:
            return
        try:
            l1 = float(self.link_vars["L1"].get())
            l2 = float(self.link_vars["L2"].get())
            l3 = float(self.link_vars["L3"].get())
            z0 = float(self.link_vars["shoulderH"].get())
            br = float(self.link_vars["baseR"].get())
        except ValueError:
            self.ctx.error("连杆尺寸要填数字（mm）")
            return
        if min(l1, l2, l3) <= 0:
            self.ctx.error("连杆长度必须为正")
            return
        if self.call(arm.links, l1, l2, l3, z0, br):
            self.ctx.info("连杆尺寸已写入：%s/%s/%s Z0=%s R=%s" % (l1, l2, l3, z0, br))

    # ---------------------------------------------------------------- 映射表
    def _read_map(self):
        arm = self.ctx.arm
        if arm is None:
            return
        rows = self.call(arm.mbMap)
        self.map_list.delete(0, "end")
        for r in rows or []:
            self.map_list.insert("end", str(r))

    def _add_map(self):
        arm = self.ctx.arm
        if arm is None:
            return
        got = form_dialog(self.winfo_toplevel(), self.theme, "添加映射",
                          [("spec", "映射串", "COIL Z0..15>IN", "text")],
                          message="区 Z起始..结束>臂区，区 ∈ COIL|DISC|HR|IR，臂区 ∈ IN|OUT|W|R|U|EXT")
        if got is None:
            return
        spec = str(got.get("spec", "")).strip()
        if not spec:
            return
        if self.call(arm.mbMap, spec):
            self._read_map()
            self.ctx.info("已添加映射：%s" % spec)

    def _del_map(self):
        arm = self.ctx.arm
        if arm is None:
            return
        sel = self.map_list.curselection()
        if not sel:
            self.ctx.error("先选中一行")
            return
        spec = str(self.map_list.get(sel[0]))
        if not confirm_danger(self.winfo_toplevel(), self.theme, "删除这条映射",
                              ["将清空并重发整张映射表。", "被删掉的区间在搬运时不再读写。"],
                              keyword=""):
            return
        rows = [str(self.map_list.get(i)) for i in range(self.map_list.size())]
        rest = [r for idx, r in enumerate(rows) if idx != sel[0]]
        if self.call(arm.mbMap, "CLEAR"):
            for r in rest:
                self.safe(arm.mbMap, r)
            self._read_map()
            self.ctx.info("已删除：%s" % spec)

    def _clear_map(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not confirm_danger(self.winfo_toplevel(), self.theme, "清空 Modbus 映射",
                              ["MAP CLEAR 之后臂不再搬运任何 PLC 地址，",
                               "示教程序里的 WAITB/OUT 只会动本地映像。"],
                              keyword="CLEAR"):
            return
        if self.call(arm.mbMap, "CLEAR"):
            self._read_map()
            self.ctx.info("映射表已清空")


def clamp_speed(v):
    return 1 if v < 1 else (100 if v > 100 else v)
