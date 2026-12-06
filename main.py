# host/main.py — 程序入口
import sys
import os
from PyQt6.QtWidgets import QApplication
from PyQt6.QtGui import QFont
from ui.main_window import MainWindow


def resource_path(rel: str) -> str:
    """兼容 PyInstaller 打包后的资源路径"""
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, rel)


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("机械臂控制系统")
    app.setOrganizationName("RobotCtrl")

    qss_path = resource_path(os.path.join("assets", "style.qss"))
    if os.path.exists(qss_path):
        with open(qss_path, encoding="utf-8") as f:
            app.setStyleSheet(f.read())

    app.setFont(QFont("Microsoft YaHei UI", 10))

    # 程序保存目录（exe 旁边）
    prog_dir = os.path.join(os.path.dirname(os.path.abspath(sys.argv[0])), "programs")
    os.makedirs(prog_dir, exist_ok=True)

    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
