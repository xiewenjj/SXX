#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tools/py_undefined_names.py — 用标准库 symtable 抓“运行期才炸”的未定义名字

动机（本项目真踩过）：这个开发环境里没有 libtk，GUI 的渲染代码从来没被执行过，
`host/gui/theme.py` 里 `background=panel_alt`（少写 th.c("…")）一路混到 Windows
打成 exe，双击才 NameError: name 'panel_alt' is not defined。
py_compile 只查语法，查不出这个；这个检查器查的是“作用域里根本没绑定的名字”。

判据（对每个名字空间）：
  Symbol 既 not is_local / not is_parameter / not is_imported / not is_free，
  却又 is_referenced → 它必须在外层（模块/内层函数闭包/内建）里存在；
  若模块可见集合 + builtins 里都没有 → 运行时必然 NameError。
刻意宽松的地方（宁可漏报也不误报）：
  * 祖先空间（含类体）绑定的名字一律算可见 —— 因此“方法里直接引用类属性”
    这种真错误这里不报（Python 里也会 NameError，但很少见，误报代价更大）。
  * 用了 `from x import *` 的文件整体跳过（无法确定可见名字）。

用法： python3 -I tools/py_undefined_names.py [-q] [目录或文件...]   默认 host tools packaging plc
退出码：0 干净 / 1 有疑似未定义名
"""
import argparse
import ast
import builtins
import os
import symtable
import sys

BUILTIN = set(dir(builtins)) | {
    "__name__", "__file__", "__doc__", "__class__", "__package__", "__spec__",
    "__loader__", "__builtins__", "__debug__", "_", "self", "cls",
}
SKIP_DIRS = {"__pycache__", ".git", ".pio", "node_modules", "dist", "build", ".tmpw"}


def bound_in(tbl):
    out = set()
    for s in tbl.get_symbols():
        if s.is_local() or s.is_parameter() or s.is_imported() or s.is_assigned():
            out.add(s.get_name())
        if s.get_name() != "<tmp ..." and s.is_namespace():
            out.add(s.get_name())
    return out


def ast_lines(tree):
    """(所在 def 名, 名字) → 行号集合，用来把 symtable 的发现定位到具体行"""
    lines = {}

    def add(scope, node):
        for sub in ast.walk(node):
            if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Load):
                lines.setdefault((scope, sub.id), set()).add(sub.lineno)

    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            add(node.name, node)
        elif isinstance(node, ast.Lambda):
            add("<lambda>", node)
        elif isinstance(node, ast.Module):
            add("<module>", node)
    return lines


def has_star_import(tree):
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            for al in node.names:
                if al.name == "*":
                    return True
    return False


def check_file(path):
    src = open(path, encoding="utf-8").read()
    tree = ast.parse(src, filename=path)
    if has_star_import(tree):
        return [], "跳过（from … import *）"
    root = symtable.symtable(src, path, "exec")
    module_bound = bound_in(root)
    lines = ast_lines(tree)
    found = []

    def walk(tbl, visible):
        here = bound_in(tbl)
        scope_visible = visible | here
        scope = tbl.get_name() or "<module>"
        for s in tbl.get_symbols():
            if not s.is_referenced():
                continue
            n = s.get_name()
            if (s.is_local() or s.is_parameter() or s.is_imported() or s.is_assigned()
                    or s.is_free() or s.is_namespace()):
                continue
            if n in BUILTIN or n in module_bound or n in visible:
                continue
            ln = min(lines.get((scope, n)) or lines.get(("<module>", n)) or [0])
            found.append("%s:%s  [%s] 用了未绑定的名字 '%s'" % (path, ln or "?", scope, n))
        for c in tbl.get_children():
            walk(c, scope_visible)

    walk(root, set())
    return found, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="*")
    ap.add_argument("-q", "--quiet", action="store_true")
    ap.add_argument("--selftest", action="store_true", help="反向对照：确认它真能抓到笔误")
    a = ap.parse_args()

    if a.selftest:
        bad = ("class T:\n"
               "    def apply(self):\n"
               "        return configure(background=panel_alt)\n"        # ← 就是 theme.py 的笔误
               "def configure(**k):\n    return k\n")
        p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_neg_ctrl.py")
        open(p, "w", encoding="utf-8").write(bad)
        try:
            got, _ = check_file(p)
        finally:
            os.remove(p)
        hit = any("panel_alt" in g for g in got)
        print("反向对照：故意写错的 panel_alt %s" % ("被抓到 ✔" if hit else "**没抓到 ✗ 检查器无效**"))
        for g in got:
            print("   ", g)
        return 0 if hit else 1

    targets = a.paths or ["host", "tools", "packaging", "plc"]
    files = []
    for t in targets:
        if os.path.isfile(t):
            files.append(t)
            continue
        for root, sub, fs in os.walk(t):
            sub[:] = [x for x in sub if x not in SKIP_DIRS]
            for f in fs:
                if f.endswith(".py"):
                    files.append(os.path.join(root, f))
    files = sorted(set(files))
    total = 0
    skipped = 0
    for p in files:
        try:
            found, note = check_file(p)
        except SyntaxError as e:
            print("FAIL %s 语法错误：%s" % (p, e)); total += 1; continue
        except Exception as e:
            print("?? %s 检查器异常：%r（不计入结论）" % (p, e)); continue
        if note:
            skipped += 1
            if not a.quiet:
                print("skip %-44s %s" % (p, note))
            continue
        if found:
            total += len(found)
            for g in found:
                print("FAIL", g)
        elif not a.quiet:
            print("ok   %s" % p)
    print("\n扫 %d 个文件，疑似未绑定名字 %d 处，跳过 %d 个" % (len(files), total, skipped))
    return 1 if total else 0


if __name__ == "__main__":
    sys.exit(main())
