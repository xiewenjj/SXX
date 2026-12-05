# -*- coding: utf-8 -*-
"""gui 包 —— 机械臂 PC 上位机的界面层（Tkinter，纯标准库）。

分层规矩（docs/07）：本包只调用 core 暴露的对象方法，绝不碰网络连接、字节打包、
线程与协议字符串。core 的回调是后台线程来的，全部经 widgets.UiBridge 转到主线程。

入口：python host/gui_app.py [--host IP] [--port 5000] [--no-plc] [--demo]

tkinter 不可用（精简系统 / 无 libtk）时本包仍可被 import，
TK_AVAILABLE=False + TK_ERROR 里带原因，便于测试脚本降级检查。
"""

__version__ = "1.0.0"
__all__ = ["MainWindow", "AppContext", "UiBridge", "Theme", "TK_AVAILABLE", "TK_ERROR"]

TK_AVAILABLE = False
TK_ERROR = ""

try:
    from .theme import Theme                      # noqa: F401
    from .widgets import UiBridge, AppContext     # noqa: F401
    from .main_window import MainWindow           # noqa: F401
    TK_AVAILABLE = True
except Exception as _exc:                         # pragma: no cover
    TK_ERROR = "%s: %s" % (type(_exc).__name__, _exc)


def run(arm=None, plc=None, plc_bridge=None, ui=None, theme="light", host="",
        port=5000, periodic_ms=100, discover_fn=None, mb_factory=None,
        mb_addr_fn=None, demo=False):
    """建主窗口并进入事件循环，返回窗口对象（便于测试里 withdraw 后不跑 mainloop）。"""
    from .theme import Theme as _Theme
    from .widgets import AppContext as _AppContext
    from .main_window import MainWindow as _MainWindow
    th = _Theme(theme)
    ctx = _AppContext(arm=arm, plc=plc, plc_bridge=plc_bridge, theme=th, ui=ui,
                      mb_factory=mb_factory, discover_fn=discover_fn,
                      mb_addr_fn=mb_addr_fn, periodic_ms=periodic_ms, demo=demo)
    win = _MainWindow(ctx, ui, host=host, port=port)
    return win
