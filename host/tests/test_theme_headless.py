#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
host/tests/test_theme_headless.py — 无显示器执行 theme.py 的全部 ttk 配色代码

背景（这就是 Windows exe 一双击就 NameError 的那次事故）：
开发环境里没有 libtk，`host/gui/theme.py` 里那 ~120 行 style.configure/style.map
从来没被执行过，`background=panel_alt`（少写 th.c("…")）这种笔误只能等用户机器上炸。
本测试用一个假 style 对象把 apply_ttk()/install() 真跑一遍，另外做两件纯静态的事：
  1) theme.py 里每个 th.c("键") 必须在 light 和 dark 两套调色板里都存在
     —— 否则 th.c() 会静默回退成 fg，颜色错但不报错，比崩更难查；
  2) 每个 th.font("键") 必须在 FONT_TABLE 里。

为了让它在**没有 tkinter 的机器上也能跑**，先往 sys.modules 里塞一个假 tkinter。

用法： python3 -I host/tests/test_theme_headless.py
"""
import os
import re
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
HOST = os.path.dirname(HERE)
sys.path.insert(0, HOST)

FAIL = []


def install_fake_tkinter():
    """只有在真 tkinter 不可用时才装假模块（有真的就用真的，两边都能跑本测试）。"""
    try:
        import tkinter                      # noqa: F401
        return False
    except Exception:
        pass
    tk = types.ModuleType("tkinter")

    class _Font(object):
        def __init__(self, root=None, family=None, size=None, weight=None, **kw):
            self.actual = {"family": family or "TkDefaultFont", "size": size, "weight": weight}

    font_mod = types.ModuleType("tkinter.font")
    font_mod.Font = _Font
    tk.font = font_mod
    tk.TclError = type("TclError", (Exception,), {})
    sys.modules["tkinter"] = tk
    sys.modules["tkinter.font"] = font_mod
    return True


class FakeStyle(object):
    """记日志的 ttk.Style：任何 configure/map 调用都执行到，绝不提前返回。"""

    def __init__(self):
        self.calls = []

    def theme_use(self, name=None):
        self.calls.append(("theme_use", name))
        return "clam"

    def theme_names(self):
        return ["clam", "alt", "default"]

    def configure(self, style=None, **kw):
        self.calls.append(("configure", style, sorted(kw)))
        # 把值真的取出来走一遍：值里有未定义名字就在这儿抛（正是 NameError 的暴露点）
        for k, v in kw.items():
            _ = repr(v)
        return self

    def map(self, style=None, **kw):
        self.calls.append(("map", style, sorted(kw)))
        for k, v in kw.items():
            _ = repr(v)
        return self

    def layout(self, *a, **k):
        return ""


class FakeRoot(object):
    def __init__(self):
        self.options = {}

    def configure(self, **kw):
        self.options.update(kw)

    def option_add(self, *a, **k):
        pass

    def tk_setPaletteColor(self, *a, **k):
        pass

    def tk_bell(self):
        pass


def check(name, cond, detail=""):
    if cond:
        print("  PASS  %s" % name)
    else:
        FAIL.append("%s (%s)" % (name, detail))
        print("  FAIL  %s — %s" % (name, detail))


def main():
    used_fake = install_fake_tkinter()
    print("假 tkinter:", "已注入（本机没有 libtk）" if used_fake else "不需要（用的是真 tkinter）")

    from gui import theme as T                                    # noqa: E402

    # ---- 1) 真跑 apply_ttk：两套主题都要跑完 ----
    for pal in ("light", "dark"):
        th = T.Theme(pal)
        st = FakeStyle()
        try:
            th.apply_ttk(st)
            ok = len(st.calls) > 20
            check("apply_ttk(%s) 全程执行不抛异常" % pal, ok, "只记录了 %d 次调用" % len(st.calls))
        except Exception as e:
            check("apply_ttk(%s) 全程执行不抛异常" % pal, False, "%r" % (e,))
    # ---- 2) 真跑 install(root, style)：字体表 + ttk 一把过 ----
    for pal in ("light", "dark"):
        try:
            th = T.Theme(pal).install(FakeRoot(), FakeStyle())
            check("install(%s) 返回可用主题" % pal, th is not None)
        except Exception as e:
            check("install(%s) 返回可用主题" % pal, False, "%r" % (e,))

    # ---- 3) 静态：所有 th.c("键") 必须在两套调色板里都有 ----
    src = open(os.path.join(HOST, "gui", "theme.py"), encoding="utf-8").read()
    keys = set(re.findall(r'\.c\(\s*"([a-z0-9_]+)"', src))
    missing = {}
    for pal_name, pal in T.PALETTES.items():
        miss = sorted(k for k in keys if k not in pal)
        if miss:
            missing[pal_name] = miss
    check("theme.py 用到的 %d 个颜色键在 light/dark 里都齐全" % len(keys),
          not missing, missing)
    fkeys = set(re.findall(r'\.font\(\s*"([a-z0-9_]+)"', src))
    missf = sorted(k for k in fkeys if k not in T.FONT_TABLE)
    check("theme.py 用到的 %d 个字体键都在 FONT_TABLE 里" % len(fkeys), not missf, missf)

    # ---- 4) 反向对照：证明这个测试真的能抓到 panel_alt 那一类笔误 ----
    bad_src = ('def apply_ttk(th, style):\n'
               '    style.configure("X", background=panel_alt)\n')
    try:
        ns = {}
        exec(compile(bad_src, "<neg>", "exec"), ns)
        ns["apply_ttk"](T.Theme("light"), FakeStyle())
        caught = False
    except NameError:
        caught = True
    check("反向对照：裸 panel_alt 会抛 NameError（说明上面的执行确实有牙）", caught)

    print("\n%s  失败 %d 项" % ("=" * 58, len(FAIL)))
    for f in FAIL:
        print("   ✗", f)
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
