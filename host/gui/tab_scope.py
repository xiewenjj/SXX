# -*- coding: utf-8 -*-
"""示波页：用 tkinter.Canvas 手绘曲线（不依赖 matplotlib）。

  * 上图：J1..J5 关节角（度）    下图：X/Y/Z（mm）+ A（度，右侧标尺）
  * 数据来自状态帧轮询（主循环每 periodic_ms 调一次 status() 后推给本页）
  * 暂停 / 清空 / 时间窗 / Y 缩放 / 拖动平移 / 光标读数 / 曲线开关 / 存 CSV
"""

import time
import tkinter as tk
from tkinter import ttk, filedialog

from .widgets import BaseTab, AXIS_NAMES, fnum


MAX_SAMPLES = 20000
PLOT_KEYS_J = list(AXIS_NAMES)
PLOT_KEYS_C = ["X", "Y", "Z", "A"]


class ScopeTab(BaseTab):
    """关节角 / 笛卡尔曲线示波器。"""

    title = "示波"
    poll_ms = 0

    def __init__(self, master, ctx):
        BaseTab.__init__(self, master, ctx)
        th = self.theme
        self.t = []
        self.j = [[] for _ in PLOT_KEYS_J]
        self.c = [[] for _ in PLOT_KEYS_C]
        self.paused = False
        self.window_s = 10.0
        self.y_span = 200.0
        self.pan = 0.0                 # 向右平移的比例（0 = 看最新）
        self._job = None
        self._need_draw = False
        self._drag = None

        bar = ttk.Frame(self)
        bar.pack(fill="x", padx=4, pady=(4, 0))
        self.pause_btn = ttk.Button(bar, text="暂停", width=8, command=self._toggle_pause)
        self.pause_btn.pack(side="left", padx=2)
        ttk.Button(bar, text="清空", width=6, command=self._clear).pack(side="left", padx=2)
        ttk.Button(bar, text="存 CSV", width=7, command=self._export).pack(side="left", padx=2)
        ttk.Label(bar, text="时间窗", background=th.c("bg")).pack(side="left", padx=(12, 2))
        self.win_var = tk.StringVar(bar, value="10 s")
        wcb = ttk.Combobox(bar, textvariable=self.win_var, width=6, state="readonly",
                           values=("2 s", "5 s", "10 s", "30 s", "60 s"))
        wcb.bind("<<ComboboxSelected>>", lambda e: self._win_changed())
        wcb.pack(side="left")
        ttk.Label(bar, text="Y 量程", background=th.c("bg")).pack(side="left", padx=(10, 2))
        self.y_var = tk.StringVar(bar, value="200 °")
        ycb = ttk.Combobox(bar, textvariable=self.y_var, width=8, state="readonly",
                           values=("50 °", "100 °", "200 °", "360 °", "自动"))
        ycb.bind("<<ComboboxSelected>>", lambda e: self._y_changed())
        ycb.pack(side="left")
        ttk.Button(bar, text="跟随最新", width=8, command=self._follow).pack(side="left",
                                                                           padx=6)
        self.info_lbl = ttk.Label(bar, text="0 点", background=th.c("bg"),
                                  foreground=th.c("muted"), font=th.font("mono"))
        self.info_lbl.pack(side="right", padx=4)

        # 曲线开关
        legend = ttk.Frame(self)
        legend.pack(fill="x", padx=6, pady=2)
        self.toggles = {}
        for i, nm in enumerate(PLOT_KEYS_J):
            v = tk.BooleanVar(legend, value=True)
            cb = ttk.Checkbutton(legend, text=nm, variable=v, command=self._redraw_later)
            cb.pack(side="left")
            col = th.series(i, "joint")
            tk.Frame(legend, bg=col, width=12, height=4).pack(side="left", padx=(0, 6))
            self.toggles[nm] = v
        tk.Frame(legend, bg=th.c("border"), width=2, height=14).pack(side="left", padx=8)
        for i, nm in enumerate(PLOT_KEYS_C):
            v = tk.BooleanVar(legend, value=True)
            cb = ttk.Checkbutton(legend, text=nm, variable=v, command=self._redraw_later)
            cb.pack(side="left")
            col = th.series(i, "cart")
            tk.Frame(legend, bg=col, width=12, height=4).pack(side="left", padx=(0, 6))
            self.toggles[nm] = v

        self.canvas = tk.Canvas(self, bg=th.c("curve_bg"), highlightthickness=1,
                                highlightbackground=th.c("border"))
        self.canvas.pack(fill="both", expand=True, padx=4, pady=(0, 4))
        self.canvas.bind("<Configure>", lambda e: self._redraw_later())
        self.canvas.bind("<Motion>", self._on_motion)
        self.canvas.bind("<Leave>", lambda e: self._on_motion(None))
        self.canvas.bind("<ButtonPress-1>", self._on_press)
        self.canvas.bind("<B1-Motion>", self._on_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_release)
        self.canvas.bind("<MouseWheel>", self._on_wheel)
        self.canvas.bind("<Button-4>", lambda e: self._on_wheel_delta(1))
        self.canvas.bind("<Button-5>", lambda e: self._on_wheel_delta(-1))
        self._cursor_x = None

    # ---------------------------------------------------------------- 数据
    def push(self, st):
        """主循环每次拿到新状态就调用（在主线程）。"""
        if st is None or self.paused:
            return
        try:
            j = [float(x) for x in (list(getattr(st, "j", []) or []) + [0] * 5)[:5]]
            cart = [float(x) for x in (list(getattr(st, "cart", []) or []) + [0] * 4)[:4]]
        except (TypeError, ValueError):
            return
        now = time.time()
        self.t.append(now)
        for i, v in enumerate(j):
            self.j[i].append(v)
        for i, v in enumerate(cart):
            self.c[i].append(v)
        if len(self.t) > MAX_SAMPLES:
            drop = len(self.t) - MAX_SAMPLES
            del self.t[:drop]
            for series in self.j + self.c:
                del series[:drop]
        self._redraw_later()

    def on_status(self, st):
        self.push(st)

    def _clear(self):
        self.t = []
        self.j = [[] for _ in PLOT_KEYS_J]
        self.c = [[] for _ in PLOT_KEYS_C]
        self._draw()

    def _toggle_pause(self):
        self.paused = not self.paused
        self.pause_btn.configure(text="继续" if self.paused else "暂停",
                                 style="On.TButton" if self.paused else "")
        self._redraw_later()

    def _win_changed(self):
        try:
            self.window_s = float(self.win_var.get().split()[0])
        except (ValueError, IndexError):
            self.window_s = 10.0
        self._redraw_later()

    def _y_changed(self):
        txt = self.y_var.get().split()[0]
        self.y_span = None if txt == "自动" else float(txt)
        self._redraw_later()

    def _follow(self):
        self.pan = 0.0
        self._redraw_later()

    # ---------------------------------------------------------------- 绘制
    def _redraw_later(self):
        self._need_draw = True
        if self._job is None:
            try:
                self._job = self.after(80, self._do_draw)
            except Exception:
                self._draw()

    def _do_draw(self):
        self._job = None
        if self._need_draw:
            self._need_draw = False
            self._draw()

    def destroy(self):
        if self._job:
            try:
                self.after_cancel(self._job)
            except Exception:
                pass
        BaseTab.destroy(self)

    def _view_slice(self):
        n = len(self.t)
        if n < 2:
            return 0, n, 1
        span = max(0.5, self.window_s)
        cnt = max(2, int(span * n / max(1e-6, (self.t[-1] - self.t[0])))) \
            if self.t[-1] > self.t[0] else n
        cnt = min(cnt, n)
        start = n - cnt - int(self.pan * cnt)
        if start < 0:
            start = 0
        return start, min(n, start + cnt), cnt

    def _draw(self):
        if not self.winfo_exists():
            return
        th = self.theme
        cv = self.canvas
        cv.delete("all")
        w = cv.winfo_width()
        h = cv.winfo_height()
        if w < 40 or h < 40:
            return
        pad_l, pad_r, pad_t, pad_b = 56, 12, 14, 18
        gap = 22
        ph = (h - pad_t - pad_b - gap) // 2
        if ph < 30:
            return
        self._plot(0, pad_l, pad_t, w - pad_r - pad_l, ph,
                   self.j, PLOT_KEYS_J, "joint", "关节角 (°)")
        self._plot(1, pad_l, pad_t + ph + gap, w - pad_r - pad_l, ph,
                   self.c, PLOT_KEYS_C, "cart", "笛卡尔 X/Y/Z (mm) · A(°)")
        start, end, _cnt = self._view_slice()
        self.info_lbl.configure(text="%d 点  窗口 %s 显示 %d 点%s" % (
            len(self.t), self.win_var.get(), max(0, end - start),
            "  [暂停]" if self.paused else ""))

    def _plot(self, row, x0, y0, pw, ph, series, names, kind, title):
        th = self.theme
        cv = self.canvas
        start, end, _ = self._view_slice()
        cv.create_rectangle(x0, y0, x0 + pw, y0 + ph, fill=th.c("panel"),
                            outline=th.c("border"))
        cv.create_text(x0 + 4, y0 + 3, anchor="nw", text=title, fill=th.c("muted"),
                       font=th.font("small"))
        # y 范围
        lo, hi = self._y_range(series, start, end)
        span = (hi - lo) or 1.0
        # 网格 + y 刻度
        for i in range(5):
            yy = y0 + int(ph * i / 4.0)
            cv.create_line(x0, yy, x0 + pw, yy, fill=th.c("grid"))
            val = hi - span * i / 4.0
            cv.create_text(x0 - 5, yy, anchor="e", text="%g" % round(val, 1),
                           fill=th.c("muted"), font=th.font("small"))
        # 时间刻度
        t0 = self.t[start] if start < len(self.t) else 0.0
        t1 = self.t[end - 1] if 0 < end <= len(self.t) else t0 + 1.0
        for i in range(5):
            xx = x0 + int(pw * i / 4.0)
            cv.create_line(xx, y0, xx, y0 + ph, fill=th.c("grid_alt"))
            tt = t0 + (t1 - t0) * i / 4.0
            cv.create_text(xx, y0 + ph + 9, text=time.strftime("%H:%M:%S", time.localtime(tt)),
                           fill=th.c("muted"), font=th.font("small"))
        if end - start < 2:
            return
        # 曲线
        for si, data in enumerate(series):
            if names[si] in self.toggles and not self.toggles[names[si]].get():
                continue
            pts = []
            for idx in range(start, end):
                try:
                    xv = (idx - start) / float(max(1, end - start - 1))
                    yv = (data[idx] - lo) / span
                except (IndexError, ZeroDivisionError, TypeError, ValueError):
                    continue
                pts.append(x0 + xv * pw)
                pts.append(y0 + ph - yv * ph)
            if len(pts) >= 4:
                cv.create_line(*pts, fill=th.series(si, kind), width=1 if row else 2,
                               smooth=False)
        # 光标
        if self._cursor_x is not None and x0 <= self._cursor_x <= x0 + pw:
            cv.create_line(self._cursor_x, y0, self._cursor_x, y0 + ph,
                           fill=th.c("err"), dash=(3, 2))
            frac = (self._cursor_x - x0) / float(pw)
            idx = start + int(frac * max(0, end - start - 1))
            if 0 <= idx < len(self.t):
                label = "t=%s  %s" % (
                    time.strftime("%H:%M:%S", time.localtime(self.t[idx])),
                    "  ".join("%s=%s" % (nm, fnum(series[i][idx], 1))
                              for i, nm in enumerate(names) if idx < len(series[i])))
                cv.create_text(x0 + 6, y0 + ph - 8, anchor="sw", text=label,
                               fill=th.c("fg"), font=th.font("small"))

    def _y_range(self, series, start, end):
        vals = []
        for data in series:
            for v in data[start:end]:
                try:
                    vals.append(float(v))
                except (TypeError, ValueError):
                    pass
        if not vals:
            return -self.y_span / 2.0, self.y_span / 2.0 if self.y_span else 100.0
        lo, hi = min(vals), max(vals)
        if self.y_span:
            mid = (lo + hi) / 2.0
            return mid - self.y_span / 2.0, mid + self.y_span / 2.0
        pad = max((hi - lo) * 0.1, 1.0)
        return lo - pad, hi + pad

    # ---------------------------------------------------------------- 交互
    def _on_motion(self, event):
        self._cursor_x = None if event is None else event.x
        self._redraw_later()

    def _on_press(self, event):
        self._drag = (event.x, self.pan)

    def _on_drag(self, event):
        if self._drag is None:
            return
        try:
            w = max(1, self.canvas.winfo_width())
        except Exception:
            return
        self.pan = self._drag[1] + (event.x - self._drag[0]) / float(w)
        self._redraw_later()

    def _on_release(self, _event):
        self._drag = None

    def _on_wheel(self, event):
        self._on_wheel_delta(getattr(event, "delta", 0) / 120.0)

    def _on_wheel_delta(self, direction):
        try:
            d = float(direction)
        except (TypeError, ValueError):
            return
        if d > 0:
            self.window_s = max(1.0, self.window_s / 1.25)
        elif d < 0:
            self.window_s = min(600.0, self.window_s * 1.25)
        self.win_var.set("%.0f s" % self.window_s)
        self._redraw_later()

    # ---------------------------------------------------------------- 导出
    def _export(self):
        path = filedialog.asksaveasfilename(
            parent=self.winfo_toplevel(), title="保存曲线数据", defaultextension=".csv",
            initialfile="scope_%s.csv" % time.strftime("%Y%m%d_%H%M%S"),
            filetypes=[("CSV 文件", "*.csv"), ("所有文件", "*.*")])
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8") as fh:
                fh.write("time,j1,j2,j3,j4,j5,x,y,z,a\n")
                for i in range(len(self.t)):
                    row = [time.strftime("%H:%M:%S", time.localtime(self.t[i]))]
                    for series in self.j + self.c:
                        row.append("%.3f" % series[i] if i < len(series) else "")
                    fh.write(",".join(row) + "\n")
        except Exception as exc:
            self.ctx.error("写入失败：%s" % exc)
            return
        self.ctx.info("已导出 %d 个采样点 -> %s" % (len(self.t), path))
