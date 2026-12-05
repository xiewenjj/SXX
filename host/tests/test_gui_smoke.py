#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GUI 冒烟测试（无显示环境也能跑）。

    python3 -I host/tests/test_gui_smoke.py

检查项
  1) 每个交付的 .py 都能 py_compile；
  2) gui 包里没有 socket / struct / threading / select / subprocess 之类的 import，
     没有任何 ACP 命令串（示教程序的示例文本除外，它是 prgPut 的数据不是命令）；
  3) gui 里对 arm/link/plc/bridge 对象调用的方法名，全部出现在 docs/07 的表里；
  4) fake_core 把 docs/07 列出的 ArmLink / ModbusMaster / PlcBridge 方法都实现了，
     Status 的字段也和文档一致；
  5) 如果这台机器有可用的 Tk（能 import tkinter 且能建 Tk()），
     进一步：实例化每个 tab、遍历按钮 command、模拟按下/松开点动、跑状态刷新、退出。
     没有 libtk / 没有 DISPLAY 时自动跳过，只打印原因。
"""

import ast
import os
import py_compile
import re
import sys
import traceback
import types

HERE = os.path.dirname(os.path.abspath(__file__))
HOST = os.path.dirname(HERE)
ROOT = os.path.dirname(HOST)
DOCS = os.path.join(ROOT, "docs")
GUI_DIR = os.path.join(HOST, "gui")
DOC07 = os.path.join(DOCS, "07_上位机API.md")

GUI_FILES = [
    os.path.join(HOST, "gui_app.py"),
    os.path.join(GUI_DIR, "__init__.py"),
    os.path.join(GUI_DIR, "theme.py"),
    os.path.join(GUI_DIR, "widgets.py"),
    os.path.join(GUI_DIR, "main_window.py"),
    os.path.join(GUI_DIR, "tab_manual.py"),
    os.path.join(GUI_DIR, "tab_points.py"),
    os.path.join(GUI_DIR, "tab_program.py"),
    os.path.join(GUI_DIR, "tab_plc.py"),
    os.path.join(GUI_DIR, "tab_modbus.py"),
    os.path.join(GUI_DIR, "tab_config.py"),
    os.path.join(GUI_DIR, "tab_scope.py"),
    os.path.join(GUI_DIR, "tab_log.py"),
    os.path.join(HERE, "fake_core.py"),
    os.path.join(HERE, "test_gui_smoke.py"),
]

FORBIDDEN_MODULES = ("socket", "struct", "threading", "_thread", "select", "selectors",
                     "asyncio", "subprocess", "multiprocessing", "ssl", "ctypes")
# 只在 gui 包里禁止（core 由别人实现，gui_app 允许 import core）
GUI_ONLY = [p for p in GUI_FILES if os.path.dirname(p) == GUI_DIR]

# ACP 命令字（docs/02）。判定标准：
#   * 纯 ASCII 的 "命令 + 参数" 形态（如 "JOG 1 1"、"MBRD HR 40011 2"）= 违规；
#   * 整个字面量就是一个线上命令（如 "STA"、"PRG STATE"）= 违规；
#   * Status 字段值（ESTOP/ALARM/RUN/HOLD/HOMING…）、区名（HR/COIL/IN/OUT…）、
#     示教指令名（编辑器高亮/补全用）都不算命令串。
WIRE_VERBS = ("JOG", "JNT", "POS", "MBRD", "MBWR", "MBCFG", "PLCWQ", "CALIB", "AXIS",
              "DH", "WDT", "MON", "PT", "PRG", "SERVO", "ESTOP", "HOME", "GRIP",
              "SPEED", "ACCEL", "MODE", "SAVE", "FACTORY", "REBOOT", "HELLO", "STA",
              "VER", "NET", "SIG", "CFG", "LOG", "ALARM")
WIRE_EXACT = {"STA", "HELLO", "JNT", "MBRD", "MBWR", "MBCFG", "PLCWQ", "CALIB",
              "FACTORY", "REBOOT", "LOGT", "PTN", "PRGS", "SIGS", "CFGK", "CFGV",
              "WDT", "ESTOP CLR", "SERVO 1", "SERVO 0", "MON START", "MON STOP",
              "EVT ON", "EVT OFF", "PRG STATE", "PT LIST", "SAVE ALL", "ALARM CLR"}
CMD_ARGS_RE = re.compile(r"^([A-Z][A-Z0-9]{1,8})\s+[A-Za-z0-9]")
CORE_ATTRS = ("arm", "link", "plc", "bridge", "mb", "master")
EXTRA_ALLOWED = {"connect", "close", "connected", "running", "snapshot", "setFilter",
                 "start", "stop", "raw", "host", "port", "unit", "timeout", "mbap_auto"}

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    mark = "PASS" if ok else "FAIL"
    line = "  [%s] %s" % (mark, name)
    if detail:
        line += "  -- %s" % detail
    print(line)
    return bool(ok)


# ===========================================================================
# docs/07 解析
# ===========================================================================
def parse_doc07():
    with open(DOC07, "r", encoding="utf-8") as fh:
        text = fh.read()
    sections = {}
    parts = re.split(r"^##\s+", text, flags=re.M)
    for part in parts[1:]:
        head = part.splitlines()[0].strip()
        sections[head] = part
    arm_strict, arm_all = set(), set()
    mb_strict, mb_all = set(), set()
    br_strict, br_all = set(), set()

    def cell_names(cell):
        out = []
        for span in re.findall(r"`([^`]+)`", cell):
            for piece in span.split("/"):
                piece = piece.strip()
                m = re.match(r"^([A-Za-z_][A-Za-z0-9_]*)", piece)
                if not m:
                    continue
                nm = m.group(1)
                out.append((nm, "(" in piece))
        return out

    arm_sec = next((v for k, v in sections.items() if "ArmLink" in k), "")
    for line in arm_sec.splitlines():
        if not line.strip().startswith("|"):
            continue
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) < 2:
            continue
        for nm, has_paren in cell_names(cells[0]):
            arm_all.add(nm)
            if has_paren:
                arm_strict.add(nm)

    mb_sec = next((v for k, v in sections.items() if "ModbusMaster" in k), "")
    for block in re.findall(r"```[a-zA-Z]*\n(.*?)```", mb_sec, re.S):
        for nm in re.findall(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*\(", block):
            mb_strict.add(nm)
            mb_all.add(nm)
    for line in mb_sec.splitlines():
        if line.strip().startswith("|") and "`" in line:
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            for nm, _p in cell_names(cells[0]):
                mb_all.add(nm)

    br_sec = next((v for k, v in sections.items() if "PlcBridge" in k), "")
    for block in re.findall(r"```[a-zA-Z]*\n(.*?)```", br_sec, re.S):
        for nm in re.findall(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*\(", block):
            br_strict.add(nm)
            br_all.add(nm)
        for nm in re.findall(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*:", block, re.M):
            br_all.add(nm)

    # 过滤掉类名/参数名；PlcBridge 段里出现的臂方法（plcNeed/plcPush…）不算桥自己的方法
    noise = {"ArmLink", "ModbusMaster", "PlcBridge", "CmdResult", "Status", "Need",
             "discover", "mb_addr", "fn", "dict", "bytes", "list", "int", "str", "bool",
             "ModbusException", "ModbusTimeout", "MbError", "ArmError", "LinkClosed"}
    arm_names = arm_all | arm_strict
    mb_strict = {n for n in mb_strict if n not in noise}
    br_strict = {n for n in br_strict if n not in noise and n not in arm_names}
    arm_strict = {n for n in arm_strict if n not in noise}
    mb_all = {n for n in mb_all if n not in noise}
    br_all = {n for n in br_all if n not in noise}

    # Status 字段
    m = re.search(r"`Status`\s*dataclass.*?```python\n(.*?)```", text, re.S)
    fields = set()
    if m:
        body = re.sub(r"#.*", "", m.group(1))
        for tok in re.findall(r"[A-Za-z_][A-Za-z0-9_]*", body):
            if tok not in ("list", "float", "int", "str", "dict", "Status"):
                fields.add(tok)
    return {"arm": arm_strict, "arm_all": arm_all, "mb": mb_strict, "mb_all": mb_all,
            "bridge": br_strict, "bridge_all": br_all, "status_fields": fields,
            "text": text}


# ===========================================================================
# AST 工具
# ===========================================================================
def dotted(node):
    """把 a.b.c / a.b() 这类表达式还原成字符串（不用 ast.unparse，兼容 3.8）。"""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        base = dotted(node.value)
        return ("%s.%s" % (base, node.attr)) if base else node.attr
    if isinstance(node, ast.Call):
        return dotted(node.func)
    return ""


def core_object(name_str):
    """判断这个表达式是不是 core 对象（arm / plc / bridge / master…）。"""
    if not name_str:
        return None
    tail = name_str.split(".")[-1].lstrip("_").lower()
    if tail in ("arm", "link"):
        return "arm"
    if tail in ("plc", "master", "mb"):
        return "mb"
    if tail in ("bridge", "plc_bridge"):
        return "bridge"
    if tail.startswith("arm") or tail.endswith("arm"):
        return "arm"
    return None


def imported_modules(tree):
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                out.add(a.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom):
            if node.module:
                out.add(node.module.split(".")[0])
    return out


def string_constants(tree):
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            yield node


# ===========================================================================
# 各项检查
# ===========================================================================
def step_compile():
    print("\n[1] py_compile")
    ok = True
    for path in GUI_FILES:
        rel = os.path.relpath(path, ROOT)
        if not os.path.exists(path):
            ok &= check("存在 " + rel, False, "文件缺失")
            continue
        try:
            py_compile.compile(path, doraise=True)
            ok &= check("py_compile " + rel, True)
        except Exception as exc:
            ok &= check("py_compile " + rel, False, str(exc)[:180])
    return ok


def is_wire_command(val):
    """这个字符串字面量是不是"发往臂的命令串"。"""
    s = (val or "").strip()
    if not s or len(s) > 60:
        return False
    if not all(ord(ch) < 128 for ch in s):
        return False                          # 含中文的一律当界面文案
    if s != s.upper():
        return False                          # 线上命令都是大写，小写的（calib/hr…）是键名片段
    if s in WIRE_EXACT:
        return True
    m = CMD_ARGS_RE.match(s)
    if m and m.group(1) in WIRE_VERBS:
        return True
    return False


def step_ast(allowed):
    print("\n[2] AST：禁用 import / 协议字符串 / core 方法名（gui 包 + gui_app.py）")
    ok = True
    allowed_any = (allowed["arm_all"] | allowed["mb_all"] | allowed["bridge_all"]
                   | allowed["arm"] | allowed["mb"] | allowed["bridge"] | EXTRA_ALLOWED)
    for path in GUI_FILES:
        rel = os.path.relpath(path, ROOT)
        try:
            with open(path, "r", encoding="utf-8") as fh:
                src = fh.read()
            tree = ast.parse(src, filename=path)
        except Exception as exc:
            ok &= check("AST 解析 " + rel, False, str(exc)[:160])
            continue
        in_gui = path in GUI_ONLY
        checked = in_gui or os.path.basename(path) == "gui_app.py"
        if not checked:
            print("  [SKIP] %s 不属于 gui 层（假核/测试自己允许用协议文本）" % rel)
            continue
        # 2a 禁用的 import
        mods = imported_modules(tree)
        bad_mods = sorted(m for m in mods if m in FORBIDDEN_MODULES)
        if bad_mods:
            ok &= check("禁用 import：" + rel, False, ",".join(bad_mods))
        else:
            ok &= check("禁用 import：" + rel, True,
                        "无 " + "/".join(FORBIDDEN_MODULES[:5]) + "…")
        # 2b 线程 API
        threads = sorted(set(re.findall(r"\b(threading|Thread|start_new_thread|"
                                        r"_thread)\b", src)))
        ok &= check("无 threading/Thread 出现：" + rel, not threads, str(threads) if threads
                    else "干净")
        # 2c 协议命令串
        bad_cmds = []
        for node in string_constants(tree):
            if "\n" in node.value:
                continue                      # 示教程序示例是 prgPut 的数据，不是命令
            if is_wire_command(node.value):
                bad_cmds.append(node.value[:40])
        if bad_cmds:
            ok &= check("无 ACP 命令串：" + rel, False, "; ".join(bad_cmds[:4]))
        else:
            ok &= check("无 ACP 命令串：" + rel, True)
        # 2d 从不使用"发原始命令行"的通道（cmd/kv）——这是"界面不含协议"最硬的证据
        raw_calls = sorted(set(n.attr for n in ast.walk(tree)
                               if isinstance(n, ast.Attribute)
                               and n.attr in ("cmd", "kv")
                               and core_object(dotted(n.value)) is not None))
        ok &= check("从不调用 cmd()/kv() 发命令行：" + rel, not raw_calls,
                    str(raw_calls) if raw_calls else "只用具名方法")
        # 2e core 对象的方法名必须都在 docs/07
        used = {}
        for node in ast.walk(tree):
            if not isinstance(node, ast.Attribute):
                continue
            obj = core_object(dotted(node.value))
            if obj is None:
                continue
            used.setdefault(obj, set()).add(node.attr)
        offenders = set()
        for _obj, names in used.items():
            for nm in names:
                if nm.startswith("_") or nm in ("plc", "arm"):
                    continue
                if nm not in allowed_any:
                    offenders.add(nm)
        if offenders:
            ok &= check("core 方法名都在 docs/07：" + rel, False,
                        ",".join(sorted(offenders)))
        elif used:
            total = sum(len(v) for v in used.values())
            ok &= check("core 方法名都在 docs/07：" + rel, True,
                        "%d 处（arm/mb/bridge）" % total)
    return ok


def step_fakes(allowed):
    print("\n[3] fake_core 覆盖 docs/07 全部签名")
    if HOST not in sys.path:
        sys.path.insert(0, HOST)
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    try:
        import fake_core as fc
    except Exception as exc:
        return check("导入 fake_core", False, str(exc)[:180])
    ok = True
    arm = fc.FakeArmLink("127.0.0.1", 5000, 1.0)
    missing = sorted(n for n in allowed["arm"] if not hasattr(arm, n))
    ok &= check("FakeArmLink 实现 ArmLink 方法", not missing,
                "缺失 %s" % missing if missing else "%d 个方法" % len(allowed["arm"]))
    ok &= check("FakeArmLink.connected 属性", hasattr(arm, "connected"))
    mb = fc.FakeModbusMaster("127.0.0.1", 502, 1)
    mbneed = set(allowed["mb"])
    missing = sorted(n for n in mbneed if not hasattr(mb, n))
    ok &= check("FakeModbusMaster 实现读/写方法", not missing,
                "缺失 %s" % missing if missing else "%d 个" % len(mbneed))
    br = fc.FakePlcBridge(arm, mb, 0.05, on_log=lambda t: None)
    missing = sorted(n for n in allowed["bridge"] if not hasattr(br, n))
    ok &= check("FakePlcBridge 实现 start/stop/snapshot/setFilter", not missing,
                "缺失 %s" % missing if missing else "")
    ok &= check("PlcBridge.running 属性", hasattr(br, "running"))
    fields = allowed["status_fields"]
    st = fc.Status()
    missing = sorted(n for n in fields if not hasattr(st, n))
    ok &= check("Status 字段齐全", not missing,
                "缺失 %s" % missing if missing else "%d 个字段" % len(fields))
    # 行为抽查
    ok &= check("mb_addr('HR', 40011) == 10", fc.mb_addr("HR", "40011") == 10,
                "实际 %s" % fc.mb_addr("HR", "40011"))
    ok &= check("mb_addr('COIL', '00021') == 20", fc.mb_addr("COIL", "00021") == 20,
                "实际 %s" % fc.mb_addr("COIL", "00021"))
    ok &= check("discover() 返回设备列表",
                isinstance(fc.discover(), list) and "ip" in fc.discover()[0])
    arm.connect()
    s1 = arm.status()
    ok &= check("jog 之后 status().j 会动",
                arm.jog(1, 1, 30) and len(arm.status().j) == 5)
    ok &= check("prgPut 能报语法错误行",
                arm.prgPut("t1", "10 FOOBAR 1\n20 END\n")[0] is False)
    ok &= check("plcNeed 返回 4 条描述符", len(arm.plcNeed()) == 4)
    ok &= check("调用被记录", len(arm.calls_of("status")) >= 2,
                "status 调用 %d 次" % len(arm.calls_of("status")))
    return ok


def step_tk(allowed):
    print("\n[5] Tk 实机冒烟")
    # 上一步用过桩 tkinter，这里必须先清干净，否则会把假 Tk 当成真 Tk
    for name in list(sys.modules):
        if name == "tkinter" or name.startswith("tkinter.") or name == "gui" \
                or name.startswith("gui."):
            del sys.modules[name]
    try:
        import tkinter as tk
    except Exception as exc:
        print("  [SKIP] 这台机器没有可用的 Tk（%s）—— 已用 AST 检查代替" % exc)
        return True
    if HOST not in sys.path:
        sys.path.insert(0, HOST)
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    try:
        root = tk.Tk()
    except Exception as exc:
        print("  [SKIP] 无法创建 Tk 根窗口（无 DISPLAY？）：%s" % exc)
        return True
    root.withdraw()
    try:
        from gui.theme import Theme
        from gui.widgets import AppContext, UiBridge, JogButton
        import gui.main_window as mw
        import fake_core as fc
    except Exception as exc:
        root.destroy()
        return check("导入 gui 包", False, str(exc)[:200])

    ok = True
    events = []
    ui = UiBridge()
    arm = fc.FakeArmLink("127.0.0.1", 5000, 1.0, on_event=ui.on_event,
                         on_state=ui.on_state)
    mb = fc.FakeModbusMaster("127.0.0.1", 502, 1)
    br = fc.FakePlcBridge(arm, mb, 0.05, on_log=lambda t: ui.post(lambda: None))
    ctx = AppContext(arm=arm, plc=mb, plc_bridge=br, theme=Theme("light"), ui=ui,
                     mb_factory=lambda h, p=502, u=1, timeout=None: mb,
                     discover_fn=fc.discover, mb_addr_fn=fc.mb_addr, periodic_ms=40,
                     demo=True)
    # 屏蔽所有模态框，让按钮真的能被点
    answers = {"yes": True, "info": [], "warn": [], "danger": True}

    def _yes(*a, **k):
        return answers["yes"]

    def _note(kind):
        def _f(*a, **k):
            answers[kind].append(a[1] if len(a) > 1 else "")
            return True
        return _f

    from tkinter import messagebox
    real = (messagebox.askyesno, messagebox.showinfo, messagebox.showwarning,
            messagebox.showerror, mw.confirm_danger)
    messagebox.askyesno = _yes
    messagebox.showinfo = _note("info")
    messagebox.showwarning = _note("warn")
    messagebox.showerror = _note("warn")
    mw.confirm_danger = lambda *a, **k: answers["danger"]
    win = None
    try:
        win = mw.MainWindow(ctx, ui, host="127.0.0.1", port=5000)
        win.withdraw()
        win.update_idletasks()
        ok &= check("主窗口创建", True)
        ok &= check("8 个 tab 都建出来了", len(win.tabs) == 8,
                    "实际 %d: %s" % (len(win.tabs), sorted(win.tabs)))
        arm.connect()
        st = arm.status()
        # 每页都喂一次状态 + 事件 + 刷新
        for label, tab in win.tabs.items():
            try:
                tab.on_status(st)
                tab.on_event("EVT code=1 text=假事件")
                tab.on_state(True, "test")
                tab.on_shown()
                tab.refresh()
                tab.set_motion_allowed(True)
                tab.set_motion_allowed(False)
                tab.set_motion_allowed(True)
                ok &= check("tab %s 生命周期" % label, True)
            except Exception:
                ok &= check("tab %s 生命周期" % label, False, traceback.format_exc()[-260:])
        # 遍历所有按钮 command 并调用
        state = {"called": 0, "bad": []}
        jog_btns = []

        def safe_text(w):
            try:
                return str(w.cget("text"))[:16]
            except Exception:
                return w.__class__.__name__

        def fail(what, exc):
            state["bad"].append("%s :: %s" % (what, exc.strip().splitlines()[-1][:150]))

        def walk(w):
            for child in w.winfo_children():
                walk(child)
            cls = w.__class__.__name__
            if cls == "Button":
                cmd = None
                try:
                    cmd = w.cget("command")
                except Exception:
                    cmd = None
                if cmd:
                    try:
                        w.invoke()
                        state["called"] += 1
                    except Exception:
                        fail("按钮 %s" % safe_text(w), traceback.format_exc())
            elif cls == "Scale":
                try:
                    w.set(float(w.cget("to")) / 2.0)
                    state["called"] += 1
                except Exception:
                    fail("滑条 %s" % safe_text(w), traceback.format_exc())
            elif cls == "Checkbutton":
                try:
                    if callable(w.cget("command")):
                        w.invoke()
                    else:
                        v = w.cget("variable")
                        var = w.master.nametowidget(v) if isinstance(v, str) else v
                        if hasattr(var, "set"):
                            var.set(not var.get())
                        if hasattr(var, "tk_call"):
                            w.invoke()
                    state["called"] += 1
                except Exception:
                    fail("复选框 %s" % safe_text(w), traceback.format_exc())
            if isinstance(w, JogButton):
                jog_btns.append(w)
                try:
                    w._press()
                    w._release()
                    w.force_stop()
                    state["called"] += 1
                except Exception:
                    fail("点动按钮 %s" % safe_text(w), traceback.format_exc())

        walk(win)
        ok &= check("按钮/滑条/点动 command 全部可调用", not state["bad"]
                    and state["called"] > 20,
                    "调了 %d 个控件；异常 %s" % (state["called"], state["bad"][:3]))
        ok &= check("点动按钮数量 >= 10（5 轴 ±）", len(jog_btns) >= 10,
                    "%d 个" % len(jog_btns))
        jog_calls = arm.calls_of("jog")
        dirs = [c[1][1] for c in jog_calls if len(c[1]) >= 2]
        ok &= check("按下发方向、松开发 0", 0 in dirs and (1 in dirs or -1 in dirs),
                    "jog 调用 %d 次，方向集合 %s" % (len(jog_calls), sorted(set(map(str, dirs)))))
        # UiBridge：后台回调要 marshal 到主线程
        arm.pump(5)
        for _ in range(20):
            win.update()
        log = win.tabs.get("日志")
        rows = len(getattr(log, "rows", [])) if log is not None else 0
        ok &= check("on_event 经 UiBridge 进了日志页", rows > 0, "%d 行" % rows)
        ok &= check("UiBridge 派发计数增加", ui.handled > 0, "handled=%d" % ui.handled)
        # 刷新循环真的调了 status()
        for _ in range(30):
            win.update()
        ok &= check("状态循环调用了 status()", len(arm.calls_of("status")) > 3,
                    "%d 次" % len(arm.calls_of("status")))
        # 急停禁用运动
        arm.estop()
        for _ in range(10):
            win.update()
        ok &= check("急停后 motion_allowed=False", ctx.motion_allowed is False)
        arm.estopClear()
        for _ in range(10):
            win.update()
        ok &= check("清除急停后恢复", ctx.motion_allowed is True)
        # 主题切换重建界面
        try:
            win._toggle_theme()
            win.update_idletasks()
            ok &= check("深浅主题切换", len(win.tabs) == 8)
        except Exception:
            ok &= check("深浅主题切换", False, traceback.format_exc()[-260:])
        # 退出（程序在运行 -> 询问 -> prgStop）
        arm.prgRun("demo")
        win.on_close()
        ok &= check("退出时调用了 prgStop", bool(arm.calls_of("prgStop")))
        ok &= check("退出时关闭了连接", arm.connected is False)
    except Exception:
        ok &= check("Tk 冒烟整体", False, traceback.format_exc()[-700:])
    finally:
        (messagebox.askyesno, messagebox.showinfo, messagebox.showwarning,
         messagebox.showerror, mw.confirm_danger) = real
        if win is not None:
            try:
                win.destroy()
            except Exception:
                pass
        try:
            root.destroy()
        except Exception:
            pass
    return ok


# ===========================================================================
# 纯逻辑检查（用桩 tkinter，让没有 libtk 的机器也能验证界面层的算法）
# ===========================================================================
def install_stub_tkinter():
    """造一个够用的假 tkinter，只为 import gui 包里的纯函数。"""
    class _Any(object):
        def __init__(self, *a, **k):
            pass

        def __getattr__(self, item):
            return _Any()

        def __call__(self, *a, **k):
            return _Any()

    def make(name):
        mod = types.ModuleType(name)
        for attr in ("Frame", "Canvas", "Button", "Label", "Entry", "Scale", "Tk",
                     "Toplevel", "Menu", "Listbox", "StringVar", "IntVar", "DoubleVar",
                     "BooleanVar", "Checkbutton", "RadioButton", "Scrollbar"):
            setattr(mod, attr, type(attr, (_Any,), {}))
        return mod

    tk = make("tkinter")
    for sub in ("ttk", "messagebox", "filedialog", "font"):
        child = make("tkinter." + sub)
        setattr(tk, sub, child)
        sys.modules["tkinter." + sub] = child
    sys.modules["tkinter"] = tk
    return tk


def step_logic():
    print("\n[4] 纯逻辑（桩 Tk）：地址换算 / UiBridge 派发 / 配置分组 / 主题")
    for mod in list(sys.modules):
        if mod == "gui" or mod.startswith("gui."):
            del sys.modules[mod]
    real_tk = sys.modules.get("tkinter")
    try:
        install_stub_tkinter()
        from gui import widgets as W
        from gui import tab_config as C
        from gui import tab_plc as P
        from gui import theme as TH
    except Exception as exc:
        if real_tk is not None:
            sys.modules["tkinter"] = real_tk
        return check("桩 Tk 下导入 gui 包", False, str(exc)[:200])

    ok = True
    # 每个模块都能 import（模块级与类体代码全部执行过一遍，能抓到大部分笔误）
    import importlib
    names = ["gui.theme", "gui.widgets", "gui.tab_manual", "gui.tab_points",
             "gui.tab_program", "gui.tab_plc", "gui.tab_modbus", "gui.tab_config",
             "gui.tab_scope", "gui.tab_log", "gui.main_window", "gui"]
    bad = []
    for nm in names:
        try:
            importlib.import_module(nm)
        except Exception as exc:
            bad.append("%s:%s" % (nm, str(exc)[:60]))
    ok &= check("桩 Tk 下 import 全部 12 个模块", not bad, "; ".join(bad) or "OK")
    prog = sys.modules.get("gui.tab_program")
    ok &= check("内置示例 >= 3 且含 PLC 握手 + MBREAD/MBWRITE",
                prog is not None and len(prog.SAMPLES) >= 3
                and any("MBREAD" in s[1] and "MBWRITE" in s[1] for s in prog.SAMPLES),
                "%d 个示例" % (len(prog.SAMPLES) if prog else 0))
    ok &= check("编辑器指令表非空（docs/04）",
                prog is not None and len(prog.INSTRUCTIONS) >= 30,
                "%d 条指令" % (len(prog.INSTRUCTIONS) if prog else 0))
    ok &= check("每个 tab 都是 BaseTab 子类",
                all(hasattr(getattr(sys.modules["gui.main_window"], cls, None), "on_status")
                    for cls in ("ManualTab", "PointsTab", "ProgramTab", "PlcTab",
                                "ModbusTab", "ConfigTab", "ScopeTab", "LogTab")))

    # 地址换算（docs/03）
    cases = (("HR", "40011", 10), ("HR", "Z10", 10), ("HR", "0x000A", 10),
             ("COIL", "00021", 20), ("COIL", "Z21", 21), ("INPUT", "30005", 4),
             ("DISC", "10001", 0), ("HR", "21", 21))
    bad = []
    for area, text, want in cases:
        got = W.addr_from_text(area, text)[0]
        if got != want:
            bad.append("%s %s -> %s(应为 %s)" % (area, text, got, want))
    ok &= check("地址换算 40011<->Z10<->0x", not bad, "; ".join(bad) or
                "%d 组用例全对" % len(cases))
    ok &= check("空/坏地址返回错误说明", W.addr_from_text("HR", "")[0] is None
                and W.addr_from_text("HR", "abc")[0] is None)
    ok &= check("0 基 -> 习惯地址回写", W.habit_text("HR", 10) == "40011"
                and W.habit_text("COIL", 20) == "00021"
                and W.habit_text("INPUT", 4) == "30005")
    ok &= check("hex16 负数按补码", W.hex16(-30) == "0xFFE2")
    ok &= check("数值解析容错（中文逗号/分号）",
                W.parse_float_list("1，2;3") == [1.0, 2.0, 3.0])
    try:
        W.parse_float_list("1,x", count=2)
        ok &= check("数量不符要报错", False)
    except ValueError:
        ok &= check("数量不符要报错", True)
    # 配置分组
    groups = (("ip_addr", "net"), ("w5500_spi_hz", "net"), ("axis1_range", "axis"),
              ("axis1_min_us", "servo"), ("link_l1", "link"), ("mb_period_ms", "mb"),
              ("com_timeout_ms", "wd"), ("zzz_unknown", "other"))
    bad = ["%s->%s" % (k, C._classify(k)) for k, want in groups if C._classify(k) != want]
    ok &= check("cfg 键自动分组", not bad, "; ".join(bad) or "%d 组" % len(groups))
    ok &= check("NEED 区名归一 IR->INPUT", P._norm_area("IR") == "INPUT"
                and P._norm_area("HOLD") == "HR")
    # 主题
    ok &= check("两套主题 key 一致",
                set(TH.PALETTES["light"]) == set(TH.PALETTES["dark"]))
    ok &= check("5 条关节曲线颜色互不相同",
                len(set(TH.Theme("light").joint_series)) == 5)

    # UiBridge：缓存 / 派发 / 合并 / 异常隔离
    class FakeWidget(object):
        def __init__(self):
            self.fns = []

        def after(self, _delay, fn):
            self.fns.append(fn)
            return len(self.fns)

        def after_cancel(self, _j):
            pass

    w = FakeWidget()
    ui = W.UiBridge(poll_ms=10)
    got = []
    ui.subscribe("arm_state", lambda c, why: got.append(("state", c, why)))
    ui.subscribe("arm_event", lambda line: got.append(("event", line)))
    ui.post(lambda v: got.append(("post", v)), "x")
    ui.attach(w)
    ui.on_state(True, "hi")
    ui.on_event("EVT line")
    ui.post_latest("k", lambda: got.append(("latest",)))
    ui.post_latest("k", lambda: got.append(("latest2",)))
    for fn in list(w.fns):
        fn()
    ok &= check("attach 前的回调不丢（core 可能在建窗前就连上）",
                ("state", True, "hi") in got and ("event", "EVT line") in got)
    ok &= check("post 的函数在轮询里执行", ("post", "x") in got)
    ok &= check("post_latest 同键只留最后一次",
                ("latest2",) in got and ("latest",) not in got)

    def boom():
        raise RuntimeError("故意抛错")

    ui.post(boom)
    ui.on_event("after-boom")
    w.fns[-1]()
    ok &= check("回调抛异常不带崩主循环", ("event", "after-boom") in got)
    ui2 = W.UiBridge(poll_ms=5)
    ui2.attach(FakeWidget())
    for i in range(W.UiBridge.MAX_PENDING + 60):
        ui2.on_event("x%d" % i)
    ok &= check("臂狂发事件时丢最老并计数", ui2.dropped > 0,
                "dropped=%d" % ui2.dropped)
    ui2.detach()
    if real_tk is not None:
        sys.modules["tkinter"] = real_tk
    return ok


def main():
    print("=" * 74)
    print("GUI 冒烟测试  root=%s" % ROOT)
    print("Python %s  tkinter 可用性见 [4]" % sys.version.split()[0])
    print("=" * 74)
    if not os.path.exists(DOC07):
        check("找到 docs/07_上位机API.md", False, DOC07)
        return report()
    allowed = parse_doc07()
    print("\n[0] docs/07 解析：ArmLink %d 个方法 / ModbusMaster %d / PlcBridge %d / "
          "Status %d 字段" % (len(allowed["arm"]), len(allowed["mb"]),
                            len(allowed["bridge"]), len(allowed["status_fields"])))
    check("docs/07 方法表非空", len(allowed["arm"]) > 40 and len(allowed["mb"]) >= 8
          and len(allowed["bridge"]) >= 4)
    ok = True
    ok &= step_compile()
    ok &= step_ast(allowed)
    ok &= step_fakes(allowed)
    ok &= step_logic()
    ok &= step_tk(allowed)
    return report(ok)


def report(ok=True):
    fails = [n for n, o, _d in RESULTS if not o]
    print("\n" + "=" * 74)
    print("总计 %d 项检查，失败 %d 项" % (len(RESULTS), len(fails)))
    for f in fails:
        print("  FAIL: %s" % f)
    print("=" * 74)
    return 0 if not fails and ok else 1


if __name__ == "__main__":
    sys.exit(main())
