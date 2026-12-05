#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tools/fix_audit.py — “历次修复是否还在”清单自检（功能性判据，不用会误报的精确字符串）

动机：开发期间工作区的文件可能被外部同步/回滚覆盖掉某几处修改（本项目真的发生过一次：
teach.cpp 的 #include <strings.h> 补上后又变回去了）。而这类“少了 1 行”的问题，
py_compile 查不出来、本地也跑得动，只有上板/上 CI 才炸。所以把每一处修复变成一个可判定的断言，
每次跑一遍，红了就说明某个修复丢了。

用法： python3 -I tools/fix_audit.py [-q]
退出码：0 全部在位，1 有缺失
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
Q = "-q" not in sys.argv
fails = []


def F(name, ok, detail=""):
    if not ok:
        fails.append("%s%s" % (name, (" — " + detail) if detail else ""))
    if Q:
        print(("  ✔ " if ok else "  ✗ ") + name + ("" if ok else "  ← " + detail))


def read(rel):
    p = os.path.join(ROOT, rel)
    if not os.path.exists(p):
        return None
    return open(p, encoding="utf-8", errors="replace").read()


def enabled_os_rows(txt):
    """真正生效的 matrix 行（注释掉的不算）"""
    return re.findall(r"(?m)^          - os: (\S+)", txt)


def live_defines(txt, macro):
    """按行首判断“生效的宏定义”条数（注释里提到该宏名不算）"""
    return len([l for l in txt.split("\n") if re.match(r"^\s*#\s*define\s+" + macro + r"\b", l)])


# ---------- 固件侧 ----------
t = read("firmware/esp32s3_arm/config.h")
F("config.h: 非法宏 #define CFG_HOME_ANG[...] 已被数组取代",
  t is not None and live_defines(t, "CFG_HOME_ANG") == 0 and "CFG_HOME_ANG_DEFAULT" in t,
  "config.h 缺失或旧宏仍在")
t = read("firmware/esp32s3_arm/storage.cpp")
F("storage.cpp: 用的是 CFG_HOME_ANG_DEFAULT", t is not None and "CFG_HOME_ANG_DEFAULT[a]" in t)

for f in ["teach.cpp", "arm.cpp", "modbus.cpp", "storage.cpp", "acp.cpp", "net.cpp"]:
    t = read("firmware/esp32s3_arm/" + f)
    if t is None:
        F("%s 存在" % f, False, "文件不见了")
        continue
    uses = re.search(r"\b(strcasecmp|strncasecmp|strcasestr)\s*\(", t)
    if uses:
        F("%s: 用了 strcasecmp 且有 #include <strings.h>" % f, "#include <strings.h>" in t,
          "缺 include（部分 core 会报未声明）")

t = read("firmware/esp32s3_arm/acp.cpp")
F("acp.cpp: STA 的 di/do 是“最左=IN0”（与 docs/02、GUI、仿真器一致）",
  t is not None and "1u << i" in t and "1u << (31 - i)" not in t, "位序又反了 → 上位机位灯左右颠倒")
F("acp.cpp: PRG 上传行数无条件累加", t is not None and re.search(r"\n\s+s_ingLines\+\+;", t) is not None)

t = read("firmware/esp32s3_arm/modbus.cpp")
F("modbus.cpp: 主站帧缓冲整块清零（FC15 不会带出上一帧的位）",
  t is not None and "memset(a, 0, sizeof(s_aduBuf))" in t)
F("modbus.cpp: 30012..16 是目标角（不是重复实际角）", t is not None and "arm.getTgt(tg)" in t)

t = read("firmware/esp32s3_arm/net.cpp")
F("net.cpp: rx 缓冲有 +1，头解析不会越界写 1 字节", t is not None and "rx[RXCAP + 1]" in t)

t = read("firmware/esp32s3_arm/pca9685.cpp")
F("pca9685.cpp: Wire.begin/setClock 有 core 2.x/3.x 分支", t is not None and "ESP_ARDUINO_VERSION_MAJOR" in t)

t = read("firmware/esp32s3_arm/esp32s3_arm.ino")
F(".ino: 急停 ISR 只置标志（不在中断里拿互斥量）", t is not None and "s_isrEstop = true" in t
  and "tripEstop" in t)
F(".ino: 心跳带真实 IP（不是 0.0.0.0）", t is not None and "ARP HB ip=%d.%d.%d.%d sn=%s run=%s mb=%s" in t)
F(".ino: 笛卡尔直控按有符号解释", t is not None and "(int16_t)x / 10.0f" in t)

t = read("firmware/esp32s3_arm/w5500.h")
F("w5500.h: SPI 帧控制字段的宏来自已核对的 w5500_defs.h",
  t is not None and '#include "w5500_defs.h"' in t)

# ---------- 上位机 / 仿真器侧 ----------
sys.path.insert(0, os.path.join(ROOT, "host"))
try:
    from core import parse_kv                                   # noqa: E402
    d = parse_kv('RUN st=RUN line=2/13 instr="50 MBREAD HR 40011 2 TO R0" wait=PLC')
    F("core.py: parse_kv 能解析带空格的引号值（PRG STATE 的 instr）",
      d.get("instr", "").startswith("50 MBREAD"), str(d))
    d2 = parse_kv("STA run=IDLE j=1.0,2.0,-3.0,4.0,5.0 di=0010")
    F("core.py: parse_kv 对普通 k=v 仍正常", d2.get("run") == "IDLE" and d2.get("di") == "0010")
except Exception as e:
    F("core.py 可导入并能做引号解析", False, repr(e))

t = read("host/gui/theme.py")
F("theme.py: 没有裸 panel_alt 这类未加 th.c() 的颜色名",
  t is not None and len(re.findall(r"background=panel_alt\b", t)) == 0,
  "还有 %d 处" % (len(re.findall(r"background=panel_alt\b", t)) if t else -1))
F("theme.py: Alt.TFrame/Alt.TCheckbutton/TButton 都走 th.c(\"panel_alt\")",
  t is not None and t.count('th.c("panel_alt")') >= 3)

t = read("tools/arm_sim.py")
F("arm_sim: 点动步长带方向符号（反向点动真的反转）",
  t is not None and "self.dirsign[i] * self.jog[i]" in t)
F("arm_sim: 同步指令执行完会 advance（不会在第 1 行死转）",
  t is not None and "self.advance()                                  # 同步完成的指令" in t.replace("\r", ""))
F("arm_sim: 地址换算知道是哪一区（HR 40011 → 10 而不是 40010）",
  t is not None and "_letter(fc)" in t)

# ---------- CI 侧 ----------
t = read("platformio.ini")
F("platformio.ini: [env] 有 platform 行（否则 UndefinedEnvPlatformError）",
  t is not None and re.search(r"(?m)^platform = espressif32", t) is not None)
t = read(".github/workflows/firmware.yml")
F("firmware.yml: 逐 env 编译且一次报全三套错误", t is not None and "::group::$E" in t)
t = read(".github/workflows/host-gui.yml")
F("host-gui.yml: 默认只打 Windows", t is not None and enabled_os_rows(t) == ["windows-latest"])
F("host-gui.yml: 设了 PYTHONIOENCODING（Windows 控制台编码）", t is not None and "PYTHONIOENCODING" in t)
t = read(".github/workflows/release.yml")
F("release.yml: GUI 默认只打 Windows + PYTHONIOENCODING",
  t is not None and enabled_os_rows(t) == ["windows-latest"] and "PYTHONIOENCODING" in t)
t = read(".github/workflows/ci-tests.yml")
F("ci-tests.yml: 含未定义名检查 + ttk 无头执行 + 固件交叉引用 + W5500 头自检",
  t is not None and all(k in t for k in ["py_undefined_names", "test_theme_headless",
                                          "c_fwcheck", "w5500_defs_test"]))

print("\n%s  fix_audit：%s" % ("=" * 56, "全部修复在位 ✔" if not fails else "有 %d 项丢失 ✗" % len(fails)))
for f in fails:
    print("   ✗", f)
sys.exit(1 if fails else 0)
