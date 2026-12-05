# -*- coding: utf-8 -*-
"""主题 / 样式表 —— GUI 包里唯一决定"长什么样"的地方。

职责
  * 浅色（默认）与深色两套工业风配色；
  * ttk 样式（Notebook / Button / Treeview / Labelframe / Scale / Combobox ...）；
  * 自绘控件（状态灯、限位条、位灯阵列、示波 Canvas）从这里取色与取字体，
    这样切换主题时连手绘部分一起变。

本文件与网络、协议、core 完全无关，只 import 标准库 tkinter 的字体接口。
Python 3.8 兼容。
"""

from tkinter import font as tkfont

# ---------------------------------------------------------------------------
# 字体候选（跨平台：Windows 优先雅黑/Consolas，Linux 优先 Noto/DejaVu）
# ---------------------------------------------------------------------------
SANS_CANDIDATES = ("Microsoft YaHei UI", "Microsoft YaHei", "Noto Sans CJK SC",
                   "WenQuanYi Micro Hei", "Droid Sans Fallback", "DejaVu Sans",
                   "Segoe UI", "Helvetica")
MONO_CANDIDATES = ("Consolas", "Cascadia Mono", "DejaVu Sans Mono", "Liberation Mono",
                   "Menlo", "Courier")

# 逻辑字号：key -> (候选族, 磅值, 粗细)
FONT_TABLE = {
    "title":   (SANS_CANDIDATES, 13, "bold"),
    "h2":      (SANS_CANDIDATES, 11, "bold"),
    "body":    (SANS_CANDIDATES, 10, "normal"),
    "bold":    (SANS_CANDIDATES, 10, "bold"),
    "small":   (SANS_CANDIDATES, 9, "normal"),
    "mono":    (MONO_CANDIDATES, 10, "normal"),
    "mono_b":  (MONO_CANDIDATES, 10, "bold"),
    "num":     (MONO_CANDIDATES, 12, "bold"),
    "num_big": (MONO_CANDIDATES, 16, "bold"),
    "huge":    (SANS_CANDIDATES, 15, "bold"),
    "editor":  (MONO_CANDIDATES, 11, "normal"),
}

# ---------------------------------------------------------------------------
# 配色表。两套主题必须有同一批 key。
# ---------------------------------------------------------------------------
_LIGHT = {
    "bg": "#eceff1",
    "fg": "#16212a",
    "muted": "#5f7079",
    "panel": "#ffffff",
    "panel_alt": "#f2f5f7",
    "panel_dim": "#e3e8eb",
    "border": "#c3ccd2",
    "border_strong": "#8a9aa4",
    "sel": "#cfe4f4",
    "hover": "#dfe8ee",
    "entry_bg": "#ffffff",
    "entry_fg": "#16212a",
    "accent": "#0b5f8a",
    "accent_fg": "#ffffff",
    "ok": "#1b7a3d",
    "warn": "#a85f00",
    "err": "#c62828",
    "info": "#1565c0",
    "disabled": "#9aa6ad",
    "grid": "#d6dde1",
    "grid_alt": "#eef2f4",
    "lamp_on": "#2e9e4f",
    "lamp_off": "#b3bcc2",
    "lamp_set": "#0b5f8a",
    "curve_bg": "#fbfcfd",
    "curve_axis": "#8a9aa4",
    "bit_on": "#2e9e4f",
    "bit_off": "#dde3e7",
    "bit_edge": "#a9b4ba",
    "bar_bg": "#dfe5e9",
    "bar_fill": "#0b5f8a",
    "bar_over": "#c62828",
    "danger": "#b71c1c",
    "danger_fg": "#ffffff",
    "danger_soft": "#fdecea",
    "halt": "#6d4c41",
    "table_head": "#dbe3e8",
    "table_alt": "#f6f8f9",
    "table_line": "#c9d2d8",
    "editor_bg": "#ffffff",
    "editor_fg": "#16212a",
    "editor_cur": "#fff3c4",
    "editor_err": "#f8c9c4",
    "editor_gutter": "#eceff1",
    "tab_strip": "#dfe4e8",
}

_DARK = {
    "bg": "#1c2225",
    "fg": "#dfe6ea",
    "muted": "#94a3ab",
    "panel": "#242c30",
    "panel_alt": "#2b3438",
    "panel_dim": "#333d42",
    "border": "#3d494f",
    "border_strong": "#5c6a72",
    "sel": "#1f4c66",
    "hover": "#2f3a40",
    "entry_bg": "#1a2023",
    "entry_fg": "#e6edf1",
    "accent": "#4aa3d0",
    "accent_fg": "#08171f",
    "ok": "#4bbf72",
    "warn": "#e0a03c",
    "err": "#ef5350",
    "info": "#58a6ff",
    "disabled": "#5c6a72",
    "grid": "#39454b",
    "grid_alt": "#262f33",
    "lamp_on": "#4bd07a",
    "lamp_off": "#48555c",
    "lamp_set": "#4aa3d0",
    "curve_bg": "#141a1d",
    "curve_axis": "#5c6a72",
    "bit_on": "#4bd07a",
    "bit_off": "#333f45",
    "bit_edge": "#4d5b62",
    "bar_bg": "#333d42",
    "bar_fill": "#4aa3d0",
    "bar_over": "#ef5350",
    "danger": "#c62828",
    "danger_fg": "#ffffff",
    "danger_soft": "#4a1f1e",
    "halt": "#a1887f",
    "table_head": "#313c42",
    "table_alt": "#222a2e",
    "table_line": "#3b464c",
    "editor_bg": "#141a1d",
    "editor_fg": "#dfe6ea",
    "editor_cur": "#3d4a2f",
    "editor_err": "#5a2b28",
    "editor_gutter": "#20282c",
    "tab_strip": "#252e33",
}

PALETTES = {"light": _LIGHT, "dark": _DARK}

# 5 条关节曲线 + 3 条笛卡尔曲线的取色（避免纯红绿对，色弱也能分）
JOINT_SERIES = ["#0b5f8a", "#e08214", "#2e7d32", "#7b4fae", "#00838f"]
CART_SERIES = ["#c62828", "#3949ab", "#8d6e63"]
JOINT_SERIES_DARK = ["#4aa3d0", "#ffb74d", "#81c784", "#b39ddb", "#4dd0e1"]
CART_SERIES_DARK = ["#ef5350", "#7986cb", "#bcaaa4"]


class Theme(object):
    """颜色 + 字体的统一入口。

    用法：
        th = Theme("light")
        th.install(root)            # root 建好后调用，生成字体对象
        canvas.create_text(..., fill=th.c("fg"), font=th.font("mono"))
    """

    def __init__(self, name="light"):
        if name not in PALETTES:
            name = "light"
        self.name = name
        self.colors = dict(PALETTES[name])
        self.joint_series = list(JOINT_SERIES_DARK if name == "dark" else JOINT_SERIES)
        self.cart_series = list(CART_SERIES_DARK if name == "dark" else CART_SERIES)
        self._fonts = {}
        self._root = None
        self._style = None

    # -- 颜色 --------------------------------------------------------------
    def c(self, key, default=None):
        return self.colors.get(key, default if default is not None else self.colors["fg"])

    def series(self, idx, kind="joint"):
        table = self.joint_series if kind == "joint" else self.cart_series
        return table[idx % len(table)]

    def other(self):
        """另一套主题的名字（用于切换菜单）。"""
        return "dark" if self.name == "light" else "light"

    # -- 字体 --------------------------------------------------------------
    def install(self, root, style=None):
        """绑定 root，生成字体对象并套用 ttk 样式。"""
        self._root = root
        self._fonts = {}
        try:
            families = set(tkfont.families(root))
        except Exception:
            families = set()
        for key, (candidates, size, weight) in FONT_TABLE.items():
            fam = None
            for cand in candidates:
                if cand in families:
                    fam = cand
                    break
            try:
                if fam:
                    self._fonts[key] = tkfont.Font(root=root, family=fam, size=size,
                                                   weight=weight)
                else:
                    self._fonts[key] = tkfont.Font(root=root, size=size, weight=weight)
            except Exception:
                self._fonts[key] = (candidates[0], size, weight)
        try:
            root.configure(bg=self.c("bg"))
        except Exception:
            pass
        self._style = style
        if style is not None:
            self.apply_ttk(style)
        return self

    def font(self, key="body"):
        f = self._fonts.get(key)
        if f is not None:
            return f
        candidates, size, weight = FONT_TABLE.get(key, FONT_TABLE["body"])
        return (candidates[0], size, weight)

    # -- ttk ---------------------------------------------------------------
    def apply_ttk(self, style):
        """把配色写进 ttk 样式表。切主题时对同一个 style 再调一次即可。"""
        th = self
        try:
            style.theme_use("clam")
        except Exception:
            pass
        bg, fg, panel = th.c("bg"), th.c("fg"), th.c("panel")
        entry_bg, entry_fg = th.c("entry_bg"), th.c("entry_fg")
        border, head = th.c("border"), th.c("table_head")

        style.configure(".", background=bg, foreground=fg, fieldbackground=entry_bg,
                        bordercolor=border, lightcolor=bg, darkcolor=bg,
                        font=th.font("body"), padding=3, troughcolor=th.c("bar_bg"),
                        selectbackground=th.c("sel"), selectforeground=fg)
        style.configure("TLabel", background=bg, foreground=fg)
        style.configure("Panel.TLabel", background=panel, foreground=fg)
        style.configure("Dim.TLabel", background=bg, foreground=th.c("muted"))
        style.configure("Title.TLabel", background=bg, foreground=fg, font=th.font("title"))
        style.configure("H2.TLabel", background=panel, foreground=fg, font=th.font("h2"))
        style.configure("Bad.TLabel", background=bg, foreground=th.c("err"), font=th.font("bold"))
        style.configure("Mono.TLabel", background=bg, foreground=fg, font=th.font("mono"))
        style.configure("Val.TLabel", background=panel, foreground=fg, font=th.font("mono_b"))

        style.configure("Bar.TFrame", background=panel)
        style.configure("Panel.TFrame", background=panel)
        style.configure("Alt.TFrame", background=th.c("panel_alt"))
        style.configure("TFrame", background=bg)

        style.configure("TNotebook", background=bg, tabmargins=[4, 4, 4, 0], borderwidth=0)
        style.configure("TNotebook.Tab", background=th.c("tab_strip"), foreground=fg,
                        padding=[12, 5], font=th.font("bold"), borderwidth=1)
        style.map("TNotebook.Tab",
                  background=[("selected", panel), ("active", th.c("hover"))],
                  foreground=[("selected", th.c("accent"))],
                  expand=[("selected", [0, 0, 0, 0])])

        style.configure("TLabelframe", background=bg, bordercolor=border)
        style.configure("TLabelframe.Label", background=bg, foreground=th.c("accent"),
                        font=th.font("h2"))
        style.configure("Panel.TLabelframe", background=panel, bordercolor=border)
        style.configure("Panel.TLabelframe.Label", background=panel,
                        foreground=th.c("accent"), font=th.font("h2"))

        style.configure("TButton", background=th.c("panel_alt"), foreground=fg, bordercolor=border,
                        focusthickness=1, padding=[8, 4], font=th.font("body"))
        style.map("TButton",
                  background=[("disabled", th.c("panel_dim")), ("pressed", th.c("sel")),
                              ("active", th.c("hover"))],
                  foreground=[("disabled", th.c("disabled"))])
        style.configure("Tool.TButton", padding=[7, 3])
        style.configure("Primary.TButton", background=th.c("accent"), foreground=th.c("accent_fg"),
                        font=th.font("bold"))
        style.map("Primary.TButton",
                  background=[("disabled", th.c("panel_dim")), ("pressed", th.c("sel")),
                              ("active", th.c("accent"))],
                  foreground=[("disabled", th.c("disabled"))])
        style.configure("Jog.TButton", background=th.c("ok"), foreground="#ffffff",
                        font=th.font("num"), padding=[6, 10])
        style.map("Jog.TButton",
                  background=[("disabled", th.c("panel_dim")), ("pressed", th.c("accent")),
                              ("active", th.c("ok"))],
                  foreground=[("disabled", th.c("disabled"))])
        style.configure("Halt.TButton", background=th.c("halt"), foreground="#ffffff",
                        font=th.font("bold"))
        style.map("Halt.TButton", background=[("disabled", th.c("panel_dim")),
                                              ("pressed", th.c("sel"))])
        style.configure("Danger.TButton", background=th.c("danger"), foreground=th.c("danger_fg"),
                        font=th.font("huge"), padding=[14, 12], borderwidth=2)
        style.map("Danger.TButton",
                  background=[("disabled", th.c("panel_dim")), ("pressed", "#7f1414"),
                              ("active", "#d84343")],
                  foreground=[("disabled", th.c("disabled"))])
        style.configure("Warn.TButton", background=th.c("warn"), foreground="#ffffff",
                        font=th.font("bold"))
        style.map("Warn.TButton", background=[("disabled", th.c("panel_dim")),
                                              ("pressed", th.c("sel"))])
        style.configure("On.TButton", background=th.c("ok"), foreground="#ffffff",
                        font=th.font("bold"))
        style.configure("Off.TButton", background=th.c("panel_dim"), foreground=fg,
                        font=th.font("bold"))
        style.configure("Flat.TButton", background=bg, relief="flat", padding=[6, 2])

        style.configure("TCheckbutton", background=bg, foreground=fg)
        style.map("TCheckbutton", background=[("active", bg)],
                  foreground=[("disabled", th.c("disabled"))])
        style.configure("Panel.TCheckbutton", background=panel)
        style.configure("Alt.TCheckbutton", background=th.c("panel_alt"))

        style.configure("TRadiobutton", background=bg, foreground=fg)
        style.map("TRadiobutton", background=[("active", bg)])
        style.configure("Panel.TRadiobutton", background=panel)

        style.configure("TEntry", fieldbackground=entry_bg, foreground=entry_fg,
                        bordercolor=border, insetcolor=entry_bg, padding=2)
        style.map("TEntry", fieldbackground=[("disabled", th.c("panel_dim"))],
                  foreground=[("disabled", th.c("disabled"))])
        style.configure("TSpinbox", fieldbackground=entry_bg, foreground=entry_fg,
                        bordercolor=border, arrowcolor=fg)
        style.map("TSpinbox", fieldbackground=[("disabled", th.c("panel_dim"))])
        style.configure("TCombobox", fieldbackground=entry_bg, foreground=entry_fg,
                        background=th.c("panel_alt"), bordercolor=border, arrowcolor=fg)
        style.map("TCombobox", fieldbackground=[("readonly", entry_bg)],
                  selectbackground=[("readonly", entry_bg)],
                  selectforeground=[("readonly", entry_fg)])

        style.configure("TScale", background=bg, troughcolor=th.c("bar_bg"))
        style.configure("Panel.TScale", background=panel, troughcolor=th.c("bar_bg"))
        style.configure("Horizontal.TScale", background=bg)
        style.configure("Treeview", background=panel, fieldbackground=panel, foreground=fg,
                        rowheight=22, bordercolor=border, font=th.font("mono"))
        style.configure("Treeview.Heading", background=head, foreground=fg, relief="raised",
                        font=th.font("bold"), padding=[4, 3])
        style.map("Treeview", background=[("selected", th.c("sel"))],
                  foreground=[("selected", fg)])
        style.map("Treeview.Heading", background=[("active", th.c("hover"))])

        style.configure("TScrollbar", background=th.c("panel_alt"), troughcolor=bg,
                        bordercolor=border, arrowcolor=fg)
        style.map("TScrollbar", background=[("active", th.c("border_strong"))])

        try:
            style.configure("TFrame.ErrorBar", background=th.c("danger"))
            style.configure("Error.TLabel", background=th.c("danger"),
                            foreground=th.c("danger_fg"), font=th.font("bold"))
        except Exception:
            pass
        return style


def toggle_name(name):
    """返回与 name 相对的那套主题名。"""
    return "dark" if name == "light" else "light"
