# -*- coding: utf-8 -*-
"""日志页：事件 / 告警列表。

  * 臂推来的实时行（on_event，经 UiBridge 转到主线程）按"推送"级别上色显示
  * logs(n) 拉历史（core 已解析出 seq/ms/级别/文本）
  * 级别过滤 + 关键字过滤 + 自动滚动 + 清屏 + 存文本文件
  * 监视开关：monitor(hz, on) 让臂推曲线数据；eventsOn(True) 让臂推事件
"""

import time
import tkinter as tk
from tkinter import ttk, filedialog

from .widgets import BaseTab, section, stamp_text


MAX_ROWS = 4000
LEVEL_STYLE = {
    "INFO": ("info", False),
    "DEBUG": ("muted", False),
    "EVT": ("accent", False),
    "PUSH": ("accent", False),
    "WARN": ("warn", True),
    "ALARM": ("err", True),
    "ERROR": ("err", True),
    "UI": ("muted", False),
}
LEVELS = ("全部", "INFO", "PUSH", "WARN", "ALARM", "ERROR", "UI")


class LogTab(BaseTab):
    """事件与告警页。"""

    title = "日志"
    poll_ms = 0

    def __init__(self, master, ctx):
        BaseTab.__init__(self, master, ctx)
        th = self.theme

        bar = ttk.Frame(self)
        bar.pack(fill="x", padx=4, pady=(4, 0))
        ttk.Button(bar, text="拉历史 logs", command=self._pull).pack(side="left", padx=2)
        ttk.Button(bar, text="清屏", command=self._clear).pack(side="left", padx=2)
        ttk.Button(bar, text="存文件", command=self._export).pack(side="left", padx=2)
        ttk.Label(bar, text="条数", background=th.c("bg")).pack(side="left", padx=(12, 2))
        self.n_var = tk.StringVar(bar, value="40")
        ttk.Spinbox(bar, from_=10, to=500, increment=10, width=5,
                    textvariable=self.n_var).pack(side="left")
        ttk.Label(bar, text="级别", background=th.c("bg")).pack(side="left", padx=(12, 2))
        self.level_var = tk.StringVar(bar, value="全部")
        lcb = ttk.Combobox(bar, textvariable=self.level_var, values=list(LEVELS), width=7,
                           state="readonly")
        lcb.bind("<<ComboboxSelected>>", lambda e: self._refilter())
        lcb.pack(side="left")
        ttk.Label(bar, text="关键字", background=th.c("bg")).pack(side="left", padx=(10, 2))
        self.kw_var = tk.StringVar(bar)
        e = ttk.Entry(bar, textvariable=self.kw_var, width=14)
        e.pack(side="left")
        e.bind("<Return>", lambda ev: self._refilter())
        e.bind("<KeyRelease>", lambda ev: self._refilter_short())
        self.auto_scroller = tk.BooleanVar(bar, value=True)
        ttk.Checkbutton(bar, text="自动滚动", variable=self.auto_scroller).pack(side="left",
                                                                             padx=10)
        self.count_lbl = ttk.Label(bar, text="0 行", background=th.c("bg"),
                                   foreground=th.c("muted"), font=th.font("mono"))
        self.count_lbl.pack(side="right")

        mon_box, mon = section(self, th, "推送开关（臂 -> 上位机）")
        mon_box.pack(fill="x", padx=4, pady=4)
        self.mon_var = tk.BooleanVar(mon, value=False)
        ttk.Checkbutton(mon, text="曲线监视 monitor", variable=self.mon_var,
                        command=self._toggle_monitor).pack(side="left")
        ttk.Label(mon, text="频率 Hz", background=th.c("panel")).pack(side="left",
                                                                     padx=(12, 2))
        self.hz_var = tk.StringVar(mon, value="10")
        ttk.Spinbox(mon, from_=1, to=50, width=5, textvariable=self.hz_var,
                    command=self._toggle_monitor).pack(side="left")
        self.evt_var = tk.BooleanVar(mon, value=True)
        ttk.Checkbutton(mon, text="事件推送 eventsOn", variable=self.evt_var,
                        command=self._toggle_events).pack(side="left", padx=16)
        self.ui_var = tk.BooleanVar(mon, value=True)
        ttk.Checkbutton(mon, text="显示上位机操作记录", variable=self.ui_var,
                        command=lambda: self._refilter()).pack(side="left", padx=8)

        mid = ttk.Frame(self)
        mid.pack(fill="both", expand=True, padx=4, pady=(0, 4))
        cols = ("time", "src", "level", "text")
        self.tree = ttk.Treeview(mid, columns=cols, show="headings", height=18)
        for c, h, w, an in (("time", "时间", 92, "w"), ("src", "来源", 70, "w"),
                            ("level", "级别", 66, "center"), ("text", "内容", 640, "w")):
            self.tree.heading(c, text=h)
            self.tree.column(c, width=w, anchor=an)
        for level, (color_key, bold) in LEVEL_STYLE.items():
            self.tree.tag_configure("L" + level, foreground=th.c(color_key),
                                    font=th.font("mono_b") if bold else th.font("mono"))
        self.tree.tag_configure("hide", foreground=th.c("panel"),
                                background=th.c("panel"))
        vs = ttk.Scrollbar(mid, orient="vertical", command=self.tree.yview)
        hs = ttk.Scrollbar(mid, orient="horizontal", command=self.tree.xview)
        self.tree.configure(yscrollcommand=vs.set, xscrollcommand=hs.set)
        self.tree.grid(row=0, column=0, sticky="nsew")
        vs.grid(row=0, column=1, sticky="ns")
        hs.grid(row=1, column=0, sticky="ew")
        mid.rowconfigure(0, weight=1)
        mid.columnconfigure(0, weight=1)

        self.rows = []           # (时间戳, 来源, 级别, 文本)
        self._filt_job = None

    # ---------------------------------------------------------------- 写入
    def add(self, level, text, src="臂", when=None):
        """添加一行（主线程调用）。"""
        level = (level or "INFO").upper()
        if level == "EVENT":
            level = "PUSH"
        when = when or stamp_text()
        self.rows.append((when, src, level, str(text)))
        if len(self.rows) > MAX_ROWS:
            del self.rows[:len(self.rows) - MAX_ROWS]
        if not self._row_visible(when, src, level, str(text)):
            return
        iid = self.tree.insert("", "end", values=(when, src, level, text),
                               tags=(_tag_for(level),))
        if self.auto_scroller.get():
            try:
                self.tree.see(iid)
            except Exception:
                pass
        self.count_lbl.configure(text="%d 行" % len(self.rows))


def _tag_for(level):
    key = "L" + str(level or "INFO").upper()
    return key if key in LEVEL_STYLE else "LINFO"

    def _row_visible(self, _when, src, level, text):
        lv = self.level_var.get()
        if lv != "全部":
            if lv == "UI":
                if src != "上位机":
                    return False
            elif level != lv:
                return False
        if src == "上位机" and not self.ui_var.get():
            return False
        kw = (self.kw_var.get() or "").strip()
        if kw and kw.lower() not in str(text).lower():
            return False
        return True

    def _refilter(self):
        self.tree.delete(*self.tree.get_children())
        for when, src, level, text in self.rows:
            if not self._row_visible(when, src, level, text):
                continue
            tag = _tag_for(level)
            self.tree.insert("", "end", values=(when, src, level, text), tags=(tag,))
        if self.auto_scroller.get():
            kids = self.tree.get_children()
            if kids:
                try:
                    self.tree.see(kids[-1])
                except Exception:
                    pass
        self.count_lbl.configure(text="%d / %d 行" % (len(self.tree.get_children()),
                                                     len(self.rows)))

    def _refilter_short(self):
        if self._filt_job:
            try:
                self.after_cancel(self._filt_job)
            except Exception:
                pass
        self._filt_job = self.after(300, self._refilter)

    # ---------------------------------------------------------------- 事件
    def on_event(self, line):
        """臂主动推的行（已经过 UiBridge 到主线程）。"""
        if line is None:
            return
        self.add("PUSH", str(line).strip(), src="臂")

    def on_state(self, connected, why=""):
        self.add("UI", "连接状态：%s %s" % ("在线" if connected else "离线", why or ""),
                 src="上位机")

    # ---------------------------------------------------------------- 动作
    def _pull(self):
        arm = self.ctx.arm
        if arm is None:
            self.ctx.error("未连接，无法拉历史")
            return
        try:
            n = int(self.n_var.get() or 20)
        except ValueError:
            n = 20
        rows = self.call(arm.logs, n) or []
        got = 0
        for r in rows:
            try:
                if isinstance(r, dict):
                    level = str(r.get("level", "INFO"))
                    text = str(r.get("text", ""))
                    ms = r.get("ms")
                    stamp = time.strftime("%H:%M:%S", time.localtime(float(ms) / 1000.0)) \
                        if isinstance(ms, (int, float)) and ms else "-"
                    seq = r.get("seq", "")
                    self.add(level, "#%s %s" % (seq, text) if seq != "" else text,
                             src="历史", when=stamp)
                    got += 1
            except Exception:
                continue
        self.ctx.info("拉到 %d 条历史日志" % got)

    def _clear(self):
        self.rows = []
        self.tree.delete(*self.tree.get_children())
        self.count_lbl.configure(text="0 行")

    def _export(self):
        path = filedialog.asksaveasfilename(
            parent=self.winfo_toplevel(), title="保存日志", defaultextension=".log",
            initialfile="arm_log_%s.log" % time.strftime("%Y%m%d_%H%M%S"),
            filetypes=[("日志", "*.log"), ("文本", "*.txt"), ("所有文件", "*.*")])
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write("# 机械臂上位机日志  %s\n" % stamp_text())
                for when, src, level, text in self.rows:
                    fh.write("%s  %-6s  %-6s  %s\n" % (when, src, level, text))
        except Exception as exc:
            self.ctx.error("写入失败：%s" % exc)
            return
        self.ctx.info("已保存 %d 行 -> %s" % (len(self.rows), path))

    def _toggle_monitor(self):
        arm = self.ctx.arm
        if arm is None:
            return
        try:
            hz = int(float(self.hz_var.get() or 10))
        except ValueError:
            hz = 10
        self.call(arm.monitor, hz, bool(self.mon_var.get()))
        self.ctx.info("曲线监视 %s（%d Hz）" % ("开" if self.mon_var.get() else "关", hz))

    def _toggle_events(self):
        arm = self.ctx.arm
        if arm is None:
            return
        self.call(arm.eventsOn, bool(self.evt_var.get()))
        self.ctx.info("事件推送 %s" % ("开" if self.evt_var.get() else "关"))

    def on_shown(self):
        if not self.rows:
            self._pull()
