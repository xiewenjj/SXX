# -*- coding: utf-8 -*-
"""点位页（示教点管理）。

表格列出 32 个点位（名称 / J1..J5 / 速度 / 备注），支持
  记录当前位置、运动到、改名、删除、新建、写备注、CSV 导入导出。
只用 ArmLink 的 ptList / ptGet / ptSave / ptDelete / ptNote / moveJ。
"""

from tkinter import ttk, messagebox

from .widgets import (BaseTab, section, form_dialog, read_csv_rows, write_csv_rows,
                      ask_open_csv, ask_save_csv, fnum, parse_float_list,
                      AXIS_NAMES, MAX_POINTS)


COLS = ("name", "j1", "j2", "j3", "j4", "j5", "v", "note")
HEADS = ("点名", "J1°", "J2°", "J3°", "J4°", "J5°", "速度%", "备注")
WIDTHS = (96, 74, 74, 74, 74, 74, 62, 210)


class PointsTab(BaseTab):
    """示教点页。"""

    title = "点位"
    poll_ms = 0                    # 点位不会自己变，只在显示/操作后拉取

    def __init__(self, master, ctx):
        BaseTab.__init__(self, master, ctx)
        th = self.theme
        top, tbody = section(self, th, "示教点（最多 %d 个，点名 ≤ 12 字符）" % MAX_POINTS)
        top.pack(fill="x", padx=4, pady=(4, 0))

        bar = ttk.Frame(tbody)
        bar.pack(fill="x")
        ttk.Button(bar, text="刷新", command=self.reload).pack(side="left", padx=2)
        ttk.Button(bar, text="记录当前位置", style="Primary.TButton",
                   command=self._record).pack(side="left", padx=2)
        ttk.Button(bar, text="运动到 ▶", style="On.TButton",
                   command=self._move_to).pack(side="left", padx=2)
        ttk.Button(bar, text="新建", command=self._create).pack(side="left", padx=2)
        ttk.Button(bar, text="改名", command=self._rename).pack(side="left", padx=2)
        ttk.Button(bar, text="写备注", command=self._note).pack(side="left", padx=2)
        ttk.Button(bar, text="删除", style="Warn.TButton",
                   command=self._delete).pack(side="left", padx=2)
        ttk.Button(bar, text="导出 CSV", command=self._export).pack(side="right", padx=2)
        ttk.Button(bar, text="导入 CSV", command=self._import).pack(side="right", padx=2)
        self.count_lbl = ttk.Label(bar, text="0 / %d" % MAX_POINTS, background=th.c("panel"),
                                   font=th.font("mono"), foreground=th.c("muted"))
        self.count_lbl.pack(side="right", padx=8)

        mid = ttk.Frame(self)
        mid.pack(fill="both", expand=True, padx=4, pady=4)

        style = ttk.Style(mid)
        self.tree = ttk.Treeview(mid, columns=COLS, show="headings", selectmode="browse",
                                 style="Treeview")
        for col, head, w in zip(COLS, HEADS, WIDTHS):
            self.tree.heading(col, text=head)
            self.tree.column(col, width=w, anchor="w" if col in ("name", "note") else "e",
                             stretch=(col in ("name", "note")))
        self.tree.tag_configure("odd", background=th.c("table_alt"))
        self.tree.tag_configure("sel", foreground=th.c("accent"))
        self.tree.tag_configure("full", foreground=th.c("err"))
        vs = ttk.Scrollbar(mid, orient="vertical", command=self.tree.yview)
        hs = ttk.Scrollbar(mid, orient="horizontal", command=self.tree.xview)
        self.tree.configure(yscrollcommand=vs.set, xscrollcommand=hs.set)
        self.tree.grid(row=0, column=0, sticky="nsew")
        vs.grid(row=0, column=1, sticky="ns")
        hs.grid(row=1, column=0, sticky="ew")
        mid.rowconfigure(0, weight=1)
        mid.columnconfigure(0, weight=1)
        self.tree.bind("<Double-1>", lambda e: self._move_to())

        self.detail = ttk.Label(self, text="选中一行后：双击 = 运动到该点",
                                background=th.c("bg"), foreground=th.c("muted"),
                                font=th.font("small"), justify="left")
        self.detail.pack(fill="x", padx=6, pady=(0, 4))
        self.tree.bind("<<TreeviewSelect>>", lambda e: self._show_detail())
        self.rows = {}

    # ---------------------------------------------------------------- 数据
    def on_shown(self):
        if not self.rows:
            self.reload()

    def reload(self):
        arm = self.ctx.arm
        if arm is None:
            self._fill([])
            return
        names = self.call(arm.ptList) or []
        data = []
        for nm in names:
            d = self.safe(arm.ptGet, nm)
            if d is None:
                d = {"name": nm, "j": [None] * 5, "v": None, "note": ""}
            data.append(d)
        self._fill(data)
        self.ctx.info("读取到 %d 个点位" % len(data))

    def _fill(self, data):
        self.tree.delete(*self.tree.get_children())
        self.rows = {}
        for idx, d in enumerate(data):
            name = str(d.get("name") or "")
            j = list(d.get("j") or [])
            while len(j) < 5:
                j.append(None)
            v = d.get("v")
            note = str(d.get("note") or "")
            vals = (name, fnum(j[0]), fnum(j[1]), fnum(j[2]), fnum(j[3]), fnum(j[4]),
                    "-" if v is None else "%d" % int(v), note)
            tags = ("odd",) if idx % 2 else ()
            self.tree.insert("", "end", iid=name or ("ROW%d" % idx), values=vals, tags=tags)
            self.rows[name] = {"j": j, "v": v, "note": note}
        self.count_lbl.configure(text="%d / %d" % (len(data), MAX_POINTS),
                                 foreground=th_color(self.theme, len(data) >= MAX_POINTS))

    def _picked(self):
        sel = self.tree.selection()
        if not sel:
            return None
        return str(self.tree.item(sel[0], "iid"))

    def _show_detail(self):
        name = self._picked()
        d = self.rows.get(name)
        if not d:
            self.detail.configure(text="未选中点位")
            return
        self.detail.configure(text="%s   J=%s   速度=%s   备注=%s" % (
            name, ",".join(fnum(x, 1) for x in d["j"]),
            d["v"] if d["v"] is not None else "-", d["note"] or "-"))

    # ---------------------------------------------------------------- 动作
    def _record(self):
        arm = self.ctx.arm
        if arm is None:
            return
        fields = [("name", "点名（留空=自动）", "", "text"),
                  ("v", "速度 %", "50", "int")]
        got = form_dialog(self.winfo_toplevel(), self.theme, "记录当前位置", fields,
                          message="把当前实测位姿存成示教点（角度留空即存实测值）")
        if got is None:
            return
        name = got.get("name") or None
        v = int(got.get("v") or 50)
        real = self.call(arm.ptSave, name)
        if real:
            self.safe(arm.ptNote, str(real), "V%d" % v)
            self.ctx.info("已保存点位 %s" % real)
            self.reload()

    def _move_to(self):
        arm = self.ctx.arm
        if arm is None:
            return
        if not self.ctx.motion_allowed:
            self.ctx.error("当前状态禁止运动（急停/报警/离线）")
            return
        name = self._picked()
        d = self.rows.get(name)
        if not d:
            messagebox.showinfo(self.title, "先选中一个点位")
            return
        angles = []
        for x in d["j"]:
            try:
                angles.append(float(x))
            except (TypeError, ValueError):
                angles.append(None)
        if not any(a is not None for a in angles):
            self.ctx.error("%s 没有有效角度" % name)
            return
        self.ctx.info("运动到 %s" % name)
        self.call(arm.moveJ, angles, int(d["v"]) if d["v"] else None)

    def _create(self):
        arm = self.ctx.arm
        if arm is None:
            return
        st = self.ctx.status
        j = list(getattr(st, "j", []) or []) if st else []
        defaults = [fnum(j[i], 1) if i < len(j) else "0" for i in range(5)]
        fields = [("name", "点名", "P_NEW", "text")]
        for i, nm in enumerate(AXIS_NAMES):
            fields.append((nm.lower(), "%s°" % nm, defaults[i], "float"))
        fields.append(("v", "速度%", "50", "int"))
        fields.append(("note", "备注", "", "text"))
        got = form_dialog(self.winfo_toplevel(), self.theme, "新建点位", fields)
        if got is None:
            return
        name = (got.get("name") or "").strip()
        if not name:
            self.ctx.error("点名不能为空")
            return
        try:
            angles = [float(got.get(k.lower())) for k in AXIS_NAMES]
        except (TypeError, ValueError):
            self.ctx.error("角度要填数字")
            return
        real = self.call(arm.ptSave, name, angles)
        if real:
            self.safe(arm.ptNote, str(real), str(got.get("note") or ""))
            self.reload()

    def _rename(self):
        arm = self.ctx.arm
        if arm is None:
            return
        name = self._picked()
        d = self.rows.get(name)
        if not d:
            messagebox.showinfo(self.title, "先选中要改名的点位")
            return
        got = form_dialog(self.winfo_toplevel(), self.theme, "点位改名",
                          [("old", "原点名", name, "text"),
                           ("new", "新点名", name, "text")])
        if got is None:
            return
        new = (got.get("new") or "").strip()
        if not new or new == name:
            return
        angles = []
        for x in d["j"]:
            try:
                angles.append(float(x))
            except (TypeError, ValueError):
                angles.append(None)
        real = self.call(arm.ptSave, new, angles)
        if real:
            self.safe(arm.ptNote, str(real), d.get("note") or "")
            self.safe(arm.ptDelete, name)
            self.reload()

    def _note(self):
        arm = self.ctx.arm
        if arm is None:
            return
        name = self._picked()
        d = self.rows.get(name)
        if not d:
            messagebox.showinfo(self.title, "先选中一个点位")
            return
        got = form_dialog(self.winfo_toplevel(), self.theme, "写备注",
                          [("note", "备注", d.get("note") or "", "text")])
        if got is None:
            return
        if self.call(arm.ptNote, name, str(got.get("note") or "")):
            self.reload()

    def _delete(self):
        arm = self.ctx.arm
        if arm is None:
            return
        name = self._picked()
        if not name:
            messagebox.showinfo(self.title, "先选中一个点位")
            return
        if not messagebox.askyesno("删除点位", "确定删除点位 %s ？" % name,
                                   parent=self.winfo_toplevel()):
            return
        if self.call(arm.ptDelete, name):
            self.reload()

    # ---------------------------------------------------------------- CSV
    def _export(self):
        path = ask_save_csv(self.winfo_toplevel(), "导出点位 CSV",
                            default="teach_points.csv")
        if not path:
            return
        rows = []
        for iid in self.tree.get_children():
            rows.append(list(self.tree.item(iid, "values")))
        try:
            write_csv_rows(path, rows, header=("name",) + tuple(k.lower() for k in AXIS_NAMES)
                           + ("speed", "note"))
        except Exception as exc:
            self.ctx.error("写入失败：%s" % exc)
            return
        self.ctx.info("已导出 %d 个点位 -> %s" % (len(rows), path))

    def _import(self):
        arm = self.ctx.arm
        if arm is None:
            return
        path = ask_open_csv(self.winfo_toplevel(), "导入点位 CSV")
        if not path:
            return
        try:
            rows = read_csv_rows(path)
        except Exception as exc:
            self.ctx.error("读取失败：%s" % exc)
            return
        if not rows:
            self.ctx.error("文件是空的")
            return
        start = 0
        if rows and rows[0] and str(rows[0][0]).lower() in ("name", "点名"):
            start = 1
        n = 0
        errs = []
        for r in rows[start:]:
            if len(r) < 6:
                continue
            name = str(r[0]).strip()[:12]
            if not name:
                continue
            try:
                angles = parse_float_list(",".join(r[1:6]), count=5)
            except ValueError as exc:
                errs.append("%s: %s" % (name, exc))
                continue
            v = None
            if len(r) > 6 and r[6]:
                try:
                    v = int(float(r[6]))
                except ValueError:
                    v = None
            note = str(r[7]) if len(r) > 7 else ""
            real = self.call(arm.ptSave, name, angles)
            if real:
                if note:
                    self.safe(arm.ptNote, str(real), note)
                n += 1
        self.reload()
        msg = "导入 %d 个点位" % n
        if errs:
            msg += "，跳过 %d 行（%s）" % (len(errs), errs[0])
        self.ctx.info(msg)


def th_color(theme, err):
    return theme.c("err") if err else theme.c("muted")
