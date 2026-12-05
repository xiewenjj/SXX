# -*- coding: utf-8 -*-
"""示教程序页（源码编辑器）。

功能
  * Text 编辑器 + 行号槽 + 语法高亮（指令名 / 信号名 / 数字 / 注释 / 标签）
  * Tab 补全指令名（Ctrl+空格 弹出全部候选）
  * 工具栏：新建 / 上传(prgPut) / 下载(prgGet) / 装载 / 运行 / 暂停 / 恢复 / 停止 / 单步 / 删除
  * 当前执行行高亮（prgState()），语法错误行标红并跳过去（prgPut 返回的 errLine）
  * 内置 3 个完整示例，其中"PLC 握手 + MBREAD/MBWRITE"照 docs/04 §6.1 写

示例程序只是**通过 prgPut 上传的文本数据**，本文件不向臂发送任何命令串。
"""

import tkinter as tk
from tkinter import ttk, messagebox, filedialog

from .widgets import BaseTab, Lamp


# ---------------------------------------------------------------------------
# 指令表（docs/04）
# ---------------------------------------------------------------------------
INSTRUCTIONS = (
    # 运动
    "MOVEJ", "MOVL", "MOVC", "PULSEJ", "EXTFOLLOW", "SPEED", "ACCEL", "GRIP", "HOME",
    "SERVO", "WAITIN", "DLY",
    # PLC 信号
    "WAITB", "WAITBANY", "WAITW", "HSO", "HSI", "OUT", "SET", "CLR", "PULSEB", "SIGNAL",
    # MODBUS
    "MBREAD", "MBWRITE", "MBPULSE", "MBSWAP", "MBRAW", "MBWAIT",
    # 流程
    "LBL", "END", "STOPP", "JMP", "JMPIF", "IF", "ELSE", "ENDIF", "LOOP", "ENDLOOP",
    "WHILE", "ENDWHILE", "CALL", "RET", "STEP",
    # 变量 / 调试
    "LET", "CLRVAR", "INC", "DEC", "LOG", "EVT", "PAUSE",
)
SIGNAL_WORDS = ("IN", "OUT", "DISC", "W", "R", "U", "EXT", "HR", "COIL", "INPUT", "P")
OPERATORS = ("<=", ">=", "!=", "==", "=", "<", ">", "+", "-", "*", "/", "%", "&&", "||",
             "&", "|", "<<", ">>")

# 行首可选的行号 / 注释 / 元信息前缀（docs/04 §0）
KEYWORDS_SET = set(INSTRUCTIONS)


# ---------------------------------------------------------------------------
# 内置示例
# ---------------------------------------------------------------------------
SAMPLE_HANDSHAKE = """!NAME=handshake
; 臂做主站 + 等 PLC 信号 + 标准 MODBUS 读写（docs/04 §6.1）
10 SERVO ON
20 MOVEJ P_HOME V30
30 OUT OUT0=1                       ; 告诉 PLC：我准备好了
40 WAITB IN1=1 T10000 E=TIMEOUT     ; 等 PLC 的"工件到位"，10 秒超时跳 TIMEOUT
50 MBREAD HR 40011 2 TO R0          ; FC03 读 PLC 保持寄存器 40011..40012 -> R0,R1
60 LET R1 = R1 / 10                 ; 0.1mm -> mm
70 MOVL P_PICK V20
80 GRIP 0 T600
90 MBWRITE COIL 21 1 V=1            ; FC05 给 PLC 一个到位线圈
100 MBPULSE COIL 22 T200            ; FC05 200ms 完成脉冲
110 MOVL P_PLACE V25
120 GRIP 100 T500
130 HSO OUT1=1 IN2 T5000            ; 置 OUT1 等 IN2，然后自动清 OUT1
140 LET R5 = R5 + 1
150 OUT W0 = R5                     ; 计数写进映像 W0 -> 主站模式自动 FC16 回 PLC
160 WAITB IN3=0 T2000
170 JMP 40
180 LBL TIMEOUT
190 LOG "PLC 没给工件到位信号"
200 OUT OUT0=0
210 END
"""

SAMPLE_DEMO = """!NAME=demo
; 最小心跳：回零 -> 取放循环
10 SERVO ON
20 HOME V40
30 LOOP 3
40   MOVEJ P_PICK V40
50   GRIP 0 T500
60   MOVEJ P_PLACE V50
70   GRIP 100 T500
80 ENDLOOP
90 MOVEJ P_HOME V30
95 SERVO OFF
99 END
"""

SAMPLE_FOLLOW = """!NAME=follow
; 上位机做主站搬运（MBCFG MODE HOST），PLC 脉冲直接送给臂
10 SERVO ON
20 EXTFOLLOW SRC EXT0 QTY 4 T50 V40   ; PLC 送来的 4 路脉冲(EXT0..3) 持续跟随
30 WAITW W7 = 0x00FF T0               ; 等上位机搬来的 PLC 字
40 MOVEJ P2 V30
50 MBWRITE HR 40072 1 V=1             ; 通过映像告诉 PLC 完成
60 END
"""

SAMPLE_LOOP = """!NAME=pallet
; 码垛：双重循环 + 变量偏移
10 SERVO ON
20 LET R0 = 0                 ; 行
30 LET R1 = 0                 ; 列
40 LBL ROW
50 LBL COL
60 LET R2 = R0 * 100 + R1
70 OUT W1 = R2                ; 当前格号回给 PLC
80 MOVEJ J 90,20,-45,0,1500d V50
90 GRIP 0 T400
100 MOVEJ J 90,20,-45,0,300d V60
110 GRIP 100 T400
120 INC R1
130 JMPIF R1 < 4 COL
140 LET R1 = 0
150 INC R0
160 JMPIF R0 < 3 ROW
170 MOVEJ P_HOME V30
180 END
"""

SAMPLES = (
    ("PLC 握手 + MBREAD/MBWRITE（docs/04 §6.1）", SAMPLE_HANDSHAKE),
    ("取放循环 demo", SAMPLE_DEMO),
    ("上位机搬运 + 脉冲跟随（HOST 模式）", SAMPLE_FOLLOW),
    ("码垛双重循环 pallet", SAMPLE_LOOP),
)


class ProgramTab(BaseTab):
    """示教程序编辑 / 运行页。"""

    title = "示教程序"
    poll_ms = 500

    def __init__(self, master, ctx):
        BaseTab.__init__(self, master, ctx)
        th = self.theme
        self._prg_name = ""
        self._dirty = False
        self._cur_line = 0
        self._hilite_job = None
        self._completion = None

        # ---------------- 工具栏 ----------------
        bar = ttk.Frame(self)
        bar.pack(fill="x", padx=4, pady=(4, 0))
        ttk.Label(bar, text="程序", background=th.c("bg")).pack(side="left")
        self.name_var = tk.StringVar(bar)
        self.name_cb = ttk.Combobox(bar, textvariable=self.name_var, width=14,
                                    values=[])
        self.name_cb.pack(side="left", padx=4)
        self.name_cb.bind("<Return>", lambda e: self._download())
        ttk.Button(bar, text="列表", width=6, command=self._list).pack(side="left", padx=2)
        ttk.Button(bar, text="下载", width=6, command=self._download).pack(side="left", padx=2)
        ttk.Button(bar, text="新建", width=6, command=self._new).pack(side="left", padx=2)
        ttk.Button(bar, text="上传", width=6, style="Primary.TButton",
                   command=self._upload).pack(side="left", padx=6)
        ttk.Button(bar, text="装载", width=6, command=self._load).pack(side="left", padx=2)
        ttk.Button(bar, text="运行", width=6, style="On.TButton",
                   command=self._run).pack(side="left", padx=2)
        ttk.Button(bar, text="暂停", width=6, command=self._pause).pack(side="left", padx=2)
        ttk.Button(bar, text="恢复", width=6, command=self._resume).pack(side="left", padx=2)
        ttk.Button(bar, text="单步", width=6, command=self._step).pack(side="left", padx=2)
        ttk.Button(bar, text="停止", width=6, style="Halt.TButton",
                   command=self._stop).pack(side="left", padx=6)
        ttk.Button(bar, text="删除", width=6, style="Warn.TButton",
                   command=self._delete).pack(side="left", padx=2)
        ttk.Button(bar, text="示例", width=6, command=self._open_sample).pack(side="right")
        ttk.Button(bar, text="存文件", width=7, command=self._save_file).pack(side="right",
                                                                             padx=2)
        ttk.Button(bar, text="读文件", width=7, command=self._open_file).pack(side="right",
                                                                             padx=2)

        # ---------------- 编辑区 ----------------
        mid = ttk.Frame(self)
        mid.pack(fill="both", expand=True, padx=4, pady=4)

        self.gutter = tk.Canvas(mid, width=46, highlightthickness=1,
                                relief="flat", bg=th.c("editor_gutter"),
                                highlightbackground=th.c("border"))
        self.text = tk.Text(mid, wrap="none", undo=True, maxundo=200,
                            padx=6, pady=4, spacing1=1, spacing3=1,
                            bg=th.c("editor_bg"), fg=th.c("editor_fg"),
                            insertbackground=th.c("editor_fg"),
                            selectbackground=th.c("sel"), relief="flat",
                            font=th.font("editor"), dlineinfo=True, height=10)
        self.vsb = ttk.Scrollbar(mid, orient="vertical", command=self._yscroll)
        self.hsb = ttk.Scrollbar(mid, orient="horizontal", command=self.text.xview)
        self.text.configure(yscrollcommand=self._scroll_sync)

        self.gutter.grid(row=0, column=0, sticky="ns")
        self.text.grid(row=0, column=1, sticky="nsew")
        self.vsb.grid(row=0, column=2, sticky="ns")
        self.hsb.grid(row=1, column=1, sticky="ew")
        mid.rowconfigure(0, weight=1)
        mid.columnconfigure(1, weight=1)

        self._make_tags()
        self.text.bind("<KeyRelease>", self._on_edit)
        self.text.bind("<<Modified>>", self._on_modified)
        self.text.bind("<MouseWheel>", lambda e: self.after(20, self._draw_gutter))
        self.text.bind("<ButtonRelease-1>", lambda e: self._cursor_moved())
        self.text.bind("<Tab>", self._complete)
        self.text.bind("<Control-space>", lambda e: self._complete(show_all=True))
        self.text.bind("<Escape>", lambda e: self._close_completion())
        self.gutter.bind("<ButtonRelease-1>", self._gutter_click)
        self.gutter.bind("<MouseWheel>", lambda e: self._scroll_pixels(e.delta))

        # ---------------- 状态条 ----------------
        bottom = ttk.Frame(self)
        bottom.pack(fill="x", padx=4, pady=(0, 4))
        self.run_lamp = Lamp(bottom, th, size=13)
        self.run_lamp.pack(side="left", padx=(2, 4))
        self.state_lbl = ttk.Label(bottom, text="就绪", background=th.c("bg"),
                                   font=th.font("mono"), width=68, anchor="w")
        self.state_lbl.pack(side="left")
        self.err_lbl = ttk.Label(bottom, text="", background=th.c("bg"),
                                 foreground=th.c("err"), font=th.font("bold"), anchor="w")
        self.err_lbl.pack(side="left", fill="x", expand=True, padx=6)
        self.pos_lbl = ttk.Label(bottom, text="行 1 列 1", background=th.c("bg"),
                                 foreground=th.c("muted"), font=th.font("small"))
        self.pos_lbl.pack(side="right")

        self.set_text(SAMPLE_DEMO, name="demo")
        self._dirty = False

    # ------------------------------------------------------------ 高亮
    def _make_tags(self):
        th = self.theme
        t = self.text
        t.tag_configure("kw", foreground=th.c("accent"), font=th.font("mono_b"))
        t.tag_configure("sig", foreground=th.c("warn"))
        t.tag_configure("num", foreground=th.c("ok"))
        t.tag_configure("cmt", foreground=th.c("muted"))
        t.tag_configure("lbl", foreground=th.c("info"), font=th.font("mono_b"))
        t.tag_configure("str", foreground=th.c("halt"))
        t.tag_configure("curline", background=th.c("editor_cur"))
        t.tag_configure("errline", background=th.c("editor_err"))
        t.tag_raise("curline")
        t.tag_raise("errline")

    def _rehighlight(self):
        t = self.text
        th = self.theme
        for tag in ("kw", "sig", "num", "cmt", "lbl", "str"):
            t.tag_remove(tag, "1.0", "end")
        nlines = self.line_count()
        for ln in range(1, nlines + 1):
            raw = t.get("%d.0" % ln, "%d.end" % ln)
            if not raw.strip():
                continue
            stripped = raw.lstrip()
            # 整行注释
            if stripped.startswith(";") or stripped.startswith("#") or stripped.startswith("!"):
                t.tag_add("cmt", "%d.0" % ln, "%d.end" % ln)
                continue
            # 行内注释
            cut = len(raw)
            for ch in (";", "#"):
                p = raw.find(ch)
                if p >= 0 and p < cut:
                    cut = p
            body = raw[:cut]
            tail = raw[cut:]
            if tail.strip():
                t.tag_add("cmt", "%d.%d" % (ln, cut), "%d.%d" % (ln, len(raw)))
            self._scan_line(ln, body)
        self._draw_gutter()

    def _scan_line(self, ln, body):
        t = self.text
        i = 0
        n = len(body)
        first = True
        while i < n:
            ch = body[i]
            if ch.isspace():
                i += 1
                continue
            if ch in "\"'":
                j = body.find(ch, i + 1)
                j = n - 1 if j < 0 else j
                t.tag_add("str", "%d.%d" % (ln, i), "%d.%d" % (ln, j + 1))
                i = j + 1
                first = False
                continue
            if ch.isdigit():
                j = i
                while j < n and (body[j].isdigit() or body[j] in ".xXabcdefABCDEF"):
                    j += 1
                t.tag_add("num", "%d.%d" % (ln, i), "%d.%d" % (ln, j))
                i = j
                continue
            if ch.isalpha() or ch == "_":
                j = i
                while j < n and (body[j].isalnum() or body[j] == "_"):
                    j += 1
                word = body[i:j]
                up = word.upper()
                if first and up in KEYWORDS_SET:
                    t.tag_add("kw", "%d.%d" % (ln, i), "%d.%d" % (ln, j))
                elif up.endswith(":") or (i > 0 and body[i - 1] == ":"):
                    t.tag_add("lbl", "%d.%d" % (ln, i), "%d.%d" % (ln, j))
                elif word and word[0] in SIGNAL_WORDS and not first:
                    t.tag_add("sig", "%d.%d" % (ln, i), "%d.%d" % (ln, j))
                elif j < n and body[j] == ":":
                    t.tag_add("lbl", "%d.%d" % (ln, i), "%d.%d" % (ln, j + 1))
                i = j
                first = False
                continue
            i += 1
            first = False

    # ------------------------------------------------------------ 行号槽
    def _draw_gutter(self):
        if not self.winfo_exists():
            return
        th = self.theme
        g = self.gutter
        g.delete("all")
        t = self.text
        n = self.line_count()
        gw = max(20, g.winfo_width() - 2)
        for ln in range(1, n + 1):
            box = t.bbox("%d.0" % ln)
            if not box:
                continue
            _x, y, _w, h = box
            fg = th.c("muted")
            if ln == self._cur_line:
                g.create_rectangle(1, y, gw, y + h, fill=th.c("editor_cur"), outline="")
                fg = th.c("err")
            elif ln % 10 == 0:
                fg = th.c("fg")
            g.create_text(gw - 7, y + h // 2, text=str(ln), anchor="e",
                          fill=fg, font=th.font("mono"))

    def _gutter_click(self, event):
        idx = self.text.index("@%d,%d" % (self.text.winfo_rootx() -
                                         self.gutter.winfo_rootx() + 4, event.y))
        ln = int(idx.split(".")[0])
        self.text.mark_set("insert", "%d.0" % ln)
        self._cursor_moved()

    def _yscroll(self, *args):
        self.text.yview_moveto(args[0])
        self._draw_gutter()

    def _scroll_sync(self, first, last):
        self.vsb.set(first, last)
        self.after_idle(self._draw_gutter)

    def _scroll_pixels(self, delta):
        self.text.yview_scroll(int(-delta / 120), "units")

    def line_count(self):
        try:
            return int(self.text.index("end-1c").split(".")[0])
        except Exception:
            return 0

    # ------------------------------------------------------------ 文本
    def get_text(self):
        return self.text.get("1.0", "end-1c")

    def set_text(self, text, name=None):
        self.text.delete("1.0", "end")
        self.text.insert("1.0", text or "")
        if name is not None:
            self.name_var.set(name)
        self.text.tag_remove("errline", "1.0", "end")
        self._rehighlight()
        self._dirty = False
        self._cursor_moved()

    def _on_edit(self, _e=None):
        if self._hilite_job:
            try:
                self.after_cancel(self._hilite_job)
            except Exception:
                pass
        self._hilite_job = self.after(140, self._rehighlight)
        self._dirty = True

    def _on_modified(self):
        try:
            if self.text.edit_modified():
                self.text.edit_modified(False)
        except Exception:
            pass

    def _cursor_moved(self):
        try:
            idx = self.text.index("insert")
            ln, col = idx.split(".")
            self.pos_lbl.configure(text="行 %s 列 %d" % (ln, int(col) + 1))
        except Exception:
            pass

    # ------------------------------------------------------------ 补全
    def _current_word(self):
        try:
            idx = self.text.index("insert")
        except Exception:
            return None, None, None
        line = self.text.get("%s linestart" % idx, idx)
        stripped = line.lstrip()
        pos = len(line) - len(stripped)
        i = len(line)
        while i > 0 and (line[i - 1].isalnum() or line[i - 1] == "_"):
            i -= 1
        word = line[i:]
        col0 = pos + i if i >= pos else i
        is_first = (stripped == "" or stripped == line or i <= pos)
        return word, "%d.%d" % (int(idx.split(".")[0]), i), is_first

    def _complete(self, _event=None, show_all=False):
        word, start, is_first = self._current_word()
        if word is None:
            return "break"
        prefix = (word or "").upper()
        if not prefix:
            self.text.insert("insert", "  ")
            return "break"
        matches = [w for w in INSTRUCTIONS if w.startswith(prefix)]
        if not is_first:
            matches = [w for w in SIGNAL_WORDS + list(INSTRUCTIONS)
                       if w.upper().startswith(prefix)]
        matches = sorted(set(matches))
        if not matches:
            return "break"
        if len(matches) == 1 and not show_all:
            self.text.delete(start, "insert")
            self.text.insert("insert", matches[0])
            self._rehighlight()
            return "break"
        self._popup_completion(start, matches, prefix)
        return "break"

    def _popup_completion(self, start, matches, prefix):
        self._close_completion()
        th = self.theme
        try:
            x, y, w, h = self.text.bbox("insert") or (0, 0, 0, 0)
        except Exception:
            x = y = 0
        pop = tk.Toplevel(self)
        pop.wm_overrideredirect(True)
        fx = self.text.winfo_rootx() + x
        fy = self.text.winfo_rooty() + y + h
        pop.geometry("+%d+%d" % (fx, fy))
        var = tk.StringVar(pop)
        lb = tk.Listbox(pop, listvariable=var, height=min(10, len(matches)), width=18,
                        bg=th.c("entry_bg"), fg=th.c("entry_fg"),
                        selectbackground=th.c("sel"), relief="solid", bd=1,
                        font=th.font("mono"))
        lb.insert("end", *matches)
        lb.selection_set(0)
        lb.pack(fill="both", expand=True)

        def _pick(_e=None):
            sel = lb.curselection()
            val = matches[sel[0]] if sel else matches[0]
            try:
                self.text.delete(start, "insert")
                self.text.insert("insert", val)
            except Exception:
                pass
            self._close_completion()
            self._rehighlight()
            return "break"

        def _key(ev):
            if ev.keysym in ("Up", "Down"):
                delta = -1 if ev.keysym == "Up" else 1
                sel = lb.curselection()
                idx = clamp_idx((sel[0] if sel else 0) + delta, len(matches))
                lb.selection_clear(0, "end")
                lb.selection_set(idx)
                lb.see(idx)
                return "break"
            if ev.keysym in ("Return", "KP_Enter", "Tab"):
                return _pick()
            if ev.keysym == "Escape":
                self._close_completion()
                return "break"
            return None

        lb.bind("<Key>", _key)
        lb.bind("<ButtonRelease-1>", _pick)
        pop.bind("<Key>", _key)
        lb.focus_set()
        self._completion = (pop, lb)

    def _close_completion(self):
        if self._completion:
            try:
                self._completion[0].destroy()
            except Exception:
                pass
            self._completion = None

    # ------------------------------------------------------------ 工具栏动作
    def _list(self):
        arm = self.ctx.arm
        if arm is None:
            return
        names = self.call(arm.prgList) or []
        self.name_cb.configure(values=list(names))
        self.ctx.info("臂内程序：%s" % (", ".join(names) if names else "（空）"))
        cur = self.name_var.get()
        if not cur and names:
            self.name_var.set(names[0])

    def _download(self):
        arm = self.ctx.arm
        if arm is None:
            return
        name = (self.name_var.get() or "").strip()
        if not name:
            self.ctx.error("先填程序名（或点『列表』选择）")
            return
        text = self.call(arm.prgGet, name)
        if text is None:
            return
        self.set_text(text, name=name)
        self.ctx.info("已下载 %s（%d 行）" % (name, self.line_count()))

    def _new(self):
        arm = self.ctx.arm
        name = (self.name_var.get() or "").strip()
        if not name:
            name = "PRG0"
        if arm is not None:
            self.call(arm.prgNew, name)
        self.set_text(SAMPLE_DEMO, name=name)
        self.ctx.info("已用模板新建 %s" % name)
        self._upload()

    def _upload(self):
        arm = self.ctx.arm
        if arm is None:
            return
        name = (self.name_var.get() or "").strip()
        if not name:
            self.ctx.error("先填程序名（≤10 字符）")
            return
        if len(name) > 10:
            self.ctx.error("程序名太长（≤10 字符）")
            return
        src = self.get_text()
        if not src.strip():
            self.ctx.error("编辑器是空的，不上传")
            return
        res = self.busy(arm.prgPut, name, src)
        if res is None:
            return
        try:
            ok, err_line, err_text = res
        except (TypeError, ValueError):
            ok, err_line, err_text = bool(res), 0, ""
        self.text.tag_remove("errline", "1.0", "end")
        if ok:
            self._dirty = False
            self.err_lbl.configure(text="")
            self.ctx.info("上传 %s 成功（%d 行）" % (name, self.line_count()))
            self._list()
        else:
            msg = "语法错误 行 %s：%s" % (err_line, err_text or "未知")
            self.err_lbl.configure(text=msg)
            self.ctx.error(msg)
            self.jump_to_error(int(err_line or 0))

    def jump_to_error(self, line):
        if line <= 0:
            return
        self.text.tag_remove("errline", "1.0", "end")
        try:
            self.text.tag_add("errline", "%d.0" % line, "%d.end" % line)
            self.text.mark_set("insert", "%d.0" % line)
            self.text.see("%d.0" % line)
        except Exception:
            pass
        self._draw_gutter()

    def _load(self):
        arm = self.ctx.arm
        name = (self.name_var.get() or "").strip()
        if arm is None or not name:
            return
        if self.call(arm.prgLoad, name):
            self.ctx.info("已装载 %s（未运行）" % name)

    def _run(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not self.ctx.motion_allowed:
            self.ctx.error("急停/报警状态，不能运行程序")
            return
        name = (self.name_var.get() or "").strip()
        if self._dirty and name:
            self._upload()
        self.ctx.info("运行程序 %s" % (name or "（已装载）"))
        self.call(arm.prgRun, name or None)

    def _pause(self):
        if self.ctx.arm is not None:
            self.call(self.ctx.arm.prgPause)

    def _resume(self):
        if self.ctx.arm is not None:
            self.call(self.ctx.arm.prgResume)

    def _stop(self):
        if self.ctx.arm is not None:
            self.call(self.ctx.arm.prgStop)

    def _step(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not self.ctx.motion_allowed:
            self.ctx.error("当前状态不允许单步")
            return
        self.call(arm.prgStep, 1)

    def _delete(self):
        arm = self.ctx.arm
        name = (self.name_var.get() or "").strip()
        if arm is None or not name:
            return
        if not messagebox.askyesno("删除程序", "删除臂内程序 %s ？" % name,
                                   parent=self.winfo_toplevel()):
            return
        if self.call(arm.prgDelete, name):
            self._list()

    def _open_sample(self):
        names = [s[0] for s in SAMPLES]
        chosen = _pick_dialog(self.winfo_toplevel(), self.theme, "插入内置示例", names)
        if chosen is None:
            return
        for title, body in SAMPLES:
            if title == chosen:
                self.set_text(body)
                tag = ""
                for line in body.splitlines():
                    if line.strip().upper().startswith("!NAME="):
                        tag = line.strip()[6:]
                        break
                if tag:
                    self.name_var.set(tag)
                self.ctx.info("已插入示例：%s" % title)
                break

    def _open_file(self):
        path = filedialog.askopenfilename(parent=self.winfo_toplevel(), title="打开示教程序",
                                          filetypes=[("文本", "*.txt"), ("程序", "*.prg"),
                                                     ("所有文件", "*.*")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as fh:
                self.set_text(fh.read())
        except Exception as exc:
            self.ctx.error("读文件失败：%s" % exc)
            return
        self.ctx.info("已读入 %s" % path)

    def _save_file(self):
        name = (self.name_var.get() or "program").strip()
        path = filedialog.asksaveasfilename(parent=self.winfo_toplevel(), title="保存示教程序",
                                            defaultextension=".txt", initialfile=name + ".txt",
                                            filetypes=[("文本", "*.txt"), ("所有文件", "*.*")])
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(self.get_text())
        except Exception as exc:
            self.ctx.error("写文件失败：%s" % exc)
            return
        self.ctx.info("已保存 %s" % path)

    # ------------------------------------------------------------ 周期
    def refresh(self):
        arm = self.ctx.arm
        if arm is None:
            return
        d = self.safe(arm.prgState)
        if not d:
            return
        try:
            st = str(d.get("st", ""))
            line = int(d.get("line", 0) or 0)
            total = int(d.get("total", 0) or 0)
            instr = str(d.get("instr", "") or "")
            waiting = str(d.get("waiting", "") or "")
        except (TypeError, ValueError):
            return
        if st in ("RUN", "STEP", "HOLD"):
            self._highlight_current(line)
        self.run_lamp.set_state({"RUN": "ok", "HOLD": "warn", "STEP": "idle",
                                 "ESTOP": "err", "ALARM": "err"}.get(st, "off"))
        extra = ""
        if waiting:
            extra = "  等待=%s" % waiting
        self.state_lbl.configure(text="执行 %s  行 %d/%d  %s%s" % (
            st or "-", line, total, instr[:38], extra))

    def _highlight_current(self, line):
        if line == self._cur_line:
            return
        self._cur_line = line
        self.text.tag_remove("curline", "1.0", "end")
        if line > 0:
            try:
                self.text.tag_add("curline", "%d.0" % line, "%d.end" % line)
                self.text.see("%d.0" % line)
            except Exception:
                pass
        self._draw_gutter()

    def on_status(self, st):
        if st is None:
            return
        try:
            line = int(getattr(st, "line", 0) or 0)
            total = int(getattr(st, "total", 0) or 0)
            run = str(getattr(st, "run", "") or "")
            prg = str(getattr(st, "prg", "") or "-")
            pct = getattr(st, "pct", 0)
            if run in ("RUN", "STEP", "HOLD") and line:
                self._highlight_current(line)
                self.state_lbl.configure(text="执行 %s  行 %d/%d  (%d%%)  程序 %s" % (
                    run, line, total, int(pct or 0), prg))
            elif run:
                self.state_lbl.configure(text="空闲  程序 %s" % prg)
        except (TypeError, ValueError):
            pass

    def on_hidden(self):
        self._close_completion()


def clamp_idx(i, n):
    return 0 if i < 0 else (n - 1 if i >= n else i)


def _pick_dialog(parent, theme, title, values):
    """简单单选对话框，返回选中的字符串。"""
    dlg = tk.Toplevel(parent)
    dlg.title(title)
    dlg.configure(bg=theme.c("bg"))
    dlg.transient(parent)
    holder = {"value": None}
    lb = tk.Listbox(dlg, height=min(12, max(4, len(values))), width=48,
                    bg=theme.c("entry_bg"), fg=theme.c("entry_fg"),
                    selectbackground=theme.c("sel"), font=theme.font("body"))
    for v in values:
        lb.insert("end", v)
    lb.selection_set(0)
    lb.pack(fill="both", expand=True, padx=8, pady=8)

    def _ok(_e=None):
        sel = lb.curselection()
        holder["value"] = values[sel[0]] if sel else None
        dlg.destroy()

    box = ttk.Frame(dlg, background=theme.c("bg"))
    box.pack(pady=(0, 8))
    ttk.Button(box, text="插入", style="Primary.TButton", command=_ok).pack(side="left", padx=4)
    ttk.Button(box, text="取消", command=lambda: dlg.destroy()).pack(side="left")
    lb.bind("<Double-1>", _ok)
    lb.bind("<Return>", _ok)
    lb.bind("<Escape>", lambda e: dlg.destroy())
    lb.focus_set()
    dlg.grab_set()
    parent.wait_window(dlg)
    return holder["value"]
