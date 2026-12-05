#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PC 桌面上位机入口 —— 只有这里允许 import core（协议核由别人实现）。

    python host/gui_app.py                     连 192.168.1.66:5000
    python host/gui_app.py --host 192.168.1.80 --port 5000
    python host/gui_app.py --no-plc            不建 Modbus 主站 / PLC 搬运桥
    python host/gui_app.py --demo              用 host/tests/fake_core.py 的假对象演示界面

界面层（host/gui/）不含网络连接、字节打包、线程与协议字符串：
所有网络与线程都在 core.py，本文件负责把 core 的对象和回调接到界面上。
"""

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, "tests")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

DEFAULT_IP = "192.168.1.66"


class BridgeLogSink(object):
    """PlcBridge(on_log=...) 的落点：后台线程 -> UiBridge -> 界面提示通道。"""

    def __init__(self, ui):
        self.ui = ui
        self.ctx = None

    def __call__(self, text):
        try:
            self.ui.post(self._emit, text)
        except Exception:
            pass

    def _emit(self, text):
        if self.ctx is None:
            return
        msg = str(text)
        low = msg.lower()
        if "error" in low or "fail" in low or "超时" in msg or "失败" in msg or "错" in msg:
            self.ctx.log("ERROR", msg)
            if "停止" in msg or "stop" in low:
                self.ctx.alert(msg)
        else:
            self.ctx.log("PLC", msg)


def build_parser():
    p = argparse.ArgumentParser(
        prog="gui_app.py",
        description="ABB5S3 机械臂 PC 上位机（Tkinter GUI）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="例：python host/gui_app.py --host 192.168.1.66 --plc-host 192.168.1.10")
    p.add_argument("--host", default=os.environ.get("ARM_HOST", DEFAULT_IP),
                   help="机械臂 IP（默认 %s，也可用环境变量 ARM_HOST）" % DEFAULT_IP)
    p.add_argument("--port", type=int, default=5000, help="ACP 端口，默认 5000")
    p.add_argument("--timeout", type=float, default=2.0, help="单条命令超时秒，默认 2.0")
    p.add_argument("--no-plc", action="store_true",
                   help="不创建 ModbusMaster / PlcBridge（只走 ACP 示教）")
    p.add_argument("--demo", action="store_true",
                   help="用假对象（host/tests/fake_core.py）演示界面，不联网")
    p.add_argument("--connect", action="store_true", help="启动后自动尝试连接")
    p.add_argument("--plc-host", default=os.environ.get("PLC_HOST", ""),
                   help="PLC 的 IP（MBCFG MODE HOST 时上位机要连的从站）")
    p.add_argument("--plc-port", type=int, default=502, help="PLC Modbus 端口，默认 502")
    p.add_argument("--plc-unit", type=int, default=1, help="PLC 单元号，默认 1")
    p.add_argument("--plc-period", type=float, default=0.05,
                   help="搬运周期秒，默认 0.05（=50ms）")
    p.add_argument("--period", type=int, default=100, help="状态刷新周期 ms，默认 100")
    p.add_argument("--theme", choices=("light", "dark"), default="light",
                   help="配色，默认浅色；界面『视图』菜单可切换")
    return p


def load_core(demo):
    """返回 (名字->对象 的字典, 错误文本)。core 缺失时给出可操作的提示。"""
    if demo:
        try:
            from fake_core import (FakeArmLink as ArmLink, FakeModbusMaster as ModbusMaster,
                                   FakePlcBridge as PlcBridge, discover, mb_addr)
        except Exception as exc:
            return None, "假核 host/tests/fake_core.py 导入失败：%s" % exc
        return {"ArmLink": ArmLink, "ModbusMaster": ModbusMaster, "PlcBridge": PlcBridge,
                "discover": discover, "mb_addr": mb_addr, "demo": True}, ""
    try:
        from core import ArmLink, ModbusMaster, PlcBridge, discover
    except ImportError as exc:
        return None, (
            "找不到协议核 host/core.py（%s）。\n"
            "\n"
            "gui 层只调用 docs/07_上位机API.md 里的方法，网络与线程都在 core.py：\n"
            "  class ArmLink(host, port, timeout, on_event, on_state)   status/jog/moveJ/"
            "prgPut/plcNeed/cfgGet ...\n"
            "  class ModbusMaster(host, port, unit, timeout)            read_coils/"
            "write_registers ...\n"
            "  class PlcBridge(arm, plc, period, on_log)                start/stop/"
            "snapshot/setFilter\n"
            "  def discover(timeout=1.2) -> list[dict]\n"
            "\n"
            "想先看界面：python host/gui_app.py --demo" % exc)
    try:
        from core import mb_addr                     # 地址换算工具函数，可能没实现
    except Exception:
        mb_addr = None
    return {"ArmLink": ArmLink, "ModbusMaster": ModbusMaster, "PlcBridge": PlcBridge,
            "discover": discover, "mb_addr": mb_addr, "demo": False}, ""


def main(argv=None):
    args = build_parser().parse_args(argv)
    core, err = load_core(args.demo)
    if core is None:
        sys.stderr.write(err + "\n")
        return 2

    try:
        from gui import TK_AVAILABLE, TK_ERROR
    except Exception as exc:
        sys.stderr.write("gui 包导入失败：%s\n" % exc)
        return 3
    if not TK_AVAILABLE:
        sys.stderr.write(
            "无法启动 GUI：这台电脑/容器缺少 Tk 运行库。\n"
            "  %s\n"
            "Windows 上装官方 Python（自带 Tk）即可；Debian/Ubuntu：sudo apt install python3-tk\n"
            % TK_ERROR)
        return 3

    from gui.widgets import AppContext
    from gui.theme import Theme
    from gui.widgets import UiBridge
    from gui.main_window import MainWindow

    ui = UiBridge()
    ArmLink = core["ArmLink"]
    try:
        arm = ArmLink(args.host, args.port, args.timeout,
                      on_event=ui.on_event, on_state=ui.on_state)
    except TypeError:
        arm = ArmLink(host=args.host, port=args.port, timeout=args.timeout,
                      on_event=ui.on_event, on_state=ui.on_state)

    plc = None
    bridge = None
    sink = BridgeLogSink(ui)
    if not args.no_plc:
        ModbusMaster = core["ModbusMaster"]
        PlcBridge = core["PlcBridge"]

        def mb_factory(host, port=502, unit=1, timeout=None):
            return ModbusMaster(host, port, unit, timeout if timeout is not None
                                else args.timeout)
        ctx_mb_factory = mb_factory
        if args.plc_host:
            try:
                plc = mb_factory(args.plc_host, args.plc_port, args.plc_unit)
            except Exception as exc:
                sys.stderr.write("连 PLC %s:%d 失败（界面仍可用，稍后可在 PLC 桥页重连）：%s\n"
                                 % (args.plc_host, args.plc_port, exc))
                plc = None
        try:
            bridge = PlcBridge(arm, plc, period=args.plc_period, on_log=sink)
        except TypeError:
            bridge = PlcBridge(arm=arm, plc=plc, period=args.plc_period, on_log=sink)
    else:
        ctx_mb_factory = None

    theme = Theme(args.theme)
    ctx = AppContext(arm=arm, plc=plc, plc_bridge=bridge, theme=theme, ui=ui,
                     mb_factory=ctx_mb_factory, discover_fn=core.get("discover"),
                     mb_addr_fn=core.get("mb_addr"), periodic_ms=args.period,
                     demo=bool(core.get("demo")))
    sink.ctx = ctx

    win = MainWindow(ctx, ui, host=args.host, port=args.port)
    if args.connect:
        ui.post(win._connect)
    win.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
