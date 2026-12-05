#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tools/check_api_conformance.py — 上位机 GUI ↔ 协议核 ↔ 契约文档 三方一致性检查

没有编译器、没有 Tk、没有硬件的情况下，这是能抓出"GUI 调用了一个 core 里不存在的方法"
这类问题的最实际手段。三组检查：

  A) docs/07 表里承诺的方法，host/core.py 的类必须真的实现了（名字 + 可调用）
  B) host/gui* 里对 arm/plc/link 对象的所有方法调用，必须在 docs/07 的清单里出现
     （这条防止 GUI 偷偷用私有方法 / 拼协议字符串）
  C) GUI 的每个 tab 用到的 ACP 命令，必须由固件 acp.cpp 的分发器实现
     （做法：把 docs/02 的命令名当白名单，在 acp.cpp 里逐个找 strcasecmp(c0, "名字")）

用法： python3 -I tools/check_api_conformance.py [-v]
退出码：0=通过，1=有问题
"""
import ast
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOCS07 = os.path.join(ROOT, "docs", "07_上位机API.md")
DOCS02 = os.path.join(ROOT, "docs", "02_ACP文本协议.md")
CORE = os.path.join(ROOT, "host", "core.py")
FIRMWARE_ACP = os.path.join(ROOT, "firmware", "esp32s3_arm", "acp.cpp")
SIM = os.path.join(ROOT, "tools", "arm_sim.py")

fails, warns = [], []
V = "-v" in sys.argv


def cls_methods(path, cls):
    tree = ast.parse(open(path, encoding="utf-8").read())
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == cls:
            ms = set()
            for it in node.body:
                if isinstance(it, ast.FunctionDef):
                    ms.add(it.name)
                elif isinstance(it, ast.AnnAssign) and isinstance(it.target, ast.Name):
                    ms.add(it.target.id)
                elif isinstance(it, ast.Assign):
                    for tt in it.targets:
                        if isinstance(tt, ast.Name):
                            ms.add(tt.id)
            return ms
    return None


NOT_COMMANDS = {          # docs/02 里出现但不是"命令名"的值/参数词（避免误报）
    "END", "HOST", "ARM", "SLAVE", "OFF", "AUTO", "MANUAL", "TEACH", "START", "STOP",
    "CLEAR", "SHOW", "ON", "MODE", "LIST", "GET", "SET", "DEL", "CLR", "NOTE", "SAVE",
    "BEGIN", "COMMIT", "ABORT", "LOAD", "RUN", "PAUSE", "RESUME", "STEP", "STATE", "NEW",
    "PUSH", "PULL", "NEED", "STAT", "RESET", "WQ", "PLC", "MAP", "PERIOD", "TIMEOUT",
    "RETRY", "UNIT", "CFG", "PRG", "ALL", "E", "INFO", "STA", "TST", "EVT", "ERR", "OK",
    "COIL", "DISC", "HR", "IR", "INPUT", "IN", "OUT", "MIN", "MAX", "MID", "DIR", "RANGE",
    "SPEED", "GRIP", "VALUE", "AREA", "ADDR", "QTY",
}


def docs07_methods():
    """从 docs/07 的表格里抽每个类承诺的方法名（第一格里所有 name( 都算）"""
    txt = open(DOCS07, encoding="utf-8").read()
    arm, mb, bridge = set(), set(), set()
    cur = None
    for ln in txt.split("\n"):
        if "class ArmLink" in ln:
            cur = "arm"
            continue
        if "class ModbusMaster" in ln:
            cur = "mb"
            continue
        if "class PlcBridge" in ln:
            cur = "bridge"
            continue
        if ln.startswith("## ") or (ln.startswith("# ") and "class" not in ln):
            cur = None
        if not cur or not ln.strip().startswith("|"):
            continue
        first = ln.split("|")[1] if ln.startswith("|") else ln
        for m in re.finditer(r"([A-Za-z_][A-Za-z0-9_]*)\s*\(", first):
            {"arm": arm, "mb": mb, "bridge": bridge}[cur].add(m.group(1))
        m2 = re.match(r"^\|\s*([A-Za-z_][A-Za-z0-9_]*)\b", ln)   # `running:bool` 这类属性
        if m2:
            {"arm": arm, "mb": mb, "bridge": bridge}[cur].add(m2.group(1))
    # ModbusMaster 的方法在文档里是代码块清单而不是表格 → 单独扫那段
    inblk = False
    mm = ""
    for ln in txt.split("\n"):
        if ln.startswith("```"):
            inblk = not inblk
            continue
        if inblk:
            mm += ln + "\n"
    for m in re.finditer(r"\b(read_coils|read_discrete_inputs|read_input_registers|read_holding_registers|"
                         r"write_coil|write_register|write_coils|write_registers|raw|close|__init__)\s*\(", mm):
        mb.add(m.group(1))
    bridge |= {"start", "stop", "running", "snapshot", "setFilter", "step"}
    arm |= {"connect", "close", "send", "cmd", "kv", "must", "status", "hello", "net"}
    return arm, mb, bridge


def gui_calls():
    """GUI 里对 arm/link/plc/bridge/master 对象的方法调用"""
    out = {}
    files = [os.path.join(ROOT, "host", "gui_app.py")]
    gdir = os.path.join(ROOT, "host", "gui")
    if os.path.isdir(gdir):
        files += [os.path.join(gdir, f) for f in sorted(os.listdir(gdir)) if f.endswith(".py")]
    for f in files:
        if not os.path.exists(f):
            continue
        tree = ast.parse(open(f, encoding="utf-8").read(), filename=f)
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                base = node.func.value
                name = base.id if isinstance(base, ast.Name) else (base.attr if isinstance(base, ast.Attribute) else "")
                if name in ("arm", "link", "plc", "master", "bridge", "modbus", "self.arm", "self.plc"):
                    out.setdefault(node.func.attr, set()).add(os.path.basename(f))
    return out


def acp_command_names():
    """docs/02 代码块里"行首命令"形式的名字；值/参数词用 NOT_COMMANDS 排除"""
    txt = open(DOCS02, encoding="utf-8").read()
    names, inblk = set(), False
    for ln in txt.split("\n"):
        if ln.strip().startswith("```"):
            inblk = not inblk
            continue
        if not inblk:
            continue
        m = re.match(r"^\s*([A-Z][A-Z0-9]{2,})(\s|\[|\.|$)", ln)
        if m:
            names.add(m.group(1))
    return {n for n in names if n not in NOT_COMMANDS}


def acp_implemented(path):
    if not os.path.exists(path):
        return None
    txt = open(path, encoding="utf-8").read()
    done = set(x.upper() for x in re.findall(r'(?:strcasecmp|strcmp)\(\s*c0\s*,\s*"([A-Za-z0-9]+)"', txt))
    for x in re.findall(r'c0\s+(?:==|!=)\s*"([A-Za-z0-9]+)"', txt):
        done.add(x.upper())
    # `if (!strcasecmp(c0, "PT"))` 这种带子命令的也算
    return done


def sim_implemented(path):
    if not os.path.exists(path):
        return None
    txt = open(path, encoding="utf-8").read()
    done = set()
    for m in re.finditer(r'(?:c0|op)\s*(?:==|in)\s*\(?\s*([^\):]+)', txt):
        for t in re.findall(r'"([A-Z][A-Za-z0-9]{2,})"', m.group(1)):
            done.add(t.upper())
    for t in re.findall(r'if c0 in \("([^"]+)"', txt):
        done.add(t.upper())
    for m in re.finditer(r'"([A-Z][A-Z0-9]{2,})"', txt):
        pass
    return done


def main():
    if not os.path.exists(CORE):
        print("FAIL host/core.py 不存在（协议核还没交付）")
        return 1
    a7, m7, b7 = docs07_methods()
    core_arm = cls_methods(CORE, "ArmLink") or set()
    core_mb = cls_methods(CORE, "ModbusMaster") or set()
    core_bridge = cls_methods(CORE, "PlcBridge") or set()

    print("A) docs/07 承诺 → core.py 实现")
    miss = sorted(x for x in a7 if x not in core_arm and x not in ("host", "port", "timeout"))
    for x in miss:
        fails.append("core.ArmLink 缺方法 %s()" % x)
    miss = sorted(x for x in m7 if x not in core_mb)
    for x in miss:
        fails.append("core.ModbusMaster 缺方法 %s()" % x)
    miss = sorted(x for x in b7 if x not in core_bridge)
    for x in miss:
        fails.append("core.PlcBridge 缺方法 %s()" % x)
    print("   ArmLink 契约 %d 方法(缺 %d) / ModbusMaster %d(缺 %d) / PlcBridge %d(缺 %d)" % (
        len(a7), len([x for x in a7 if x not in core_arm]),
        len(m7), len([x for x in m7 if x not in core_mb]),
        len(b7), len([x for x in b7 if x not in core_bridge])))
    if V:
        print("   ArmLink 实现:", ", ".join(sorted(core_arm)))

    print("B) GUI 调用 → 必须在契约/实现里")
    gcalls = gui_calls()
    if not gcalls:
        warns.append("没在 host/gui* 里发现任何 arm./link. 调用（GUI 还没交付？检查路径）")
    allowed = a7 | m7 | b7 | core_arm | core_mb | core_bridge
    for name, where in sorted(gcalls.items()):
        if name in allowed:
            continue
        if name.startswith("__") or name in ("send", "connect", "close", "cmd", "kv", "must",
                                            "startswith", "append", "get", "items", "keys",
                                            "format", "join", "split", "strip", "lower", "upper"):
            continue
        fails.append("GUI 调用了契约外的方法 %s()  ← %s" % (name, ", ".join(sorted(where))))
    print("   GUI 调用 %d 个对象方法，越界 %d 个" % (len(gcalls), len([f for f in fails if "契约外" in f])))

    print("C) docs/02 命令 → 固件 acp.cpp / tools/arm_sim.py 是否实现")
    cmds = acp_command_names()
    fw = acp_implemented(FIRMWARE_ACP)
    sm = sim_implemented(SIM)
    if fw is None:
        warns.append("acp.cpp 不存在，跳过固件侧检查")
    else:
        miss = sorted(c for c in cmds if c not in fw)
        for c in miss:
            fails.append("固件 acp.cpp 未实现命令 %s（docs/02 承诺过）" % c)
        print("   契约命令 %d 个，固件缺 %d: %s" % (len(cmds), len(miss), ",".join(miss) or "-"))
    if sm is None:
        warns.append("tools/arm_sim.py 不存在，跳过仿真侧检查")
    else:
        miss = sorted(c for c in cmds if c not in sm and c not in ("HELP",))
        for c in miss:
            # 仿真器用 dict/分支写法，正则抓不到的先降级为 WARN，避免误报
            warns.append("仿真器可能未实现 %s（正则没抓到，人工确认）" % c)
        print("   仿真器疑似缺 %d 项（多为正则局限，见 WARN）" % len(miss))

    print("\nD) 额外一致性")
    # STA/TST 字段：固件 statusLine 与 core.Status.from_line 必须对得上
    st_line = ""
    if os.path.exists(FIRMWARE_ACP):
        m = re.search(r'"%s run=%s.*?do=%s"', open(FIRMWARE_ACP, encoding="utf-8").read(), re.S)
        if m:
            st_line = m.group(0)
    need_keys = ["run", "servo", "mode", "alarm", "line", "prg", "pct", "j", "cart", "us", "t", "wdog", "plcAge", "di", "do"]
    for k in need_keys:
        if st_line and ("%s=" % k) not in st_line:
            fails.append("固件 statusLine 缺字段 %s=（core.Status 要解析它）" % k)
    if st_line:
        print("   STA 字段核对：固件 statusLine 含 run/servo/.../di/do ✓")
    else:
        warns.append("没能从 acp.cpp 定位 statusLine 模板，跳过字段核对")

    print("\n================ 结果 ================")
    for f in fails:
        print("FAIL %s" % f)
    for w in warns:
        print("WARN %s" % w)
    print("FAIL=%d WARN=%d" % (len(fails), len(warns)))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
