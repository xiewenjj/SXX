from __future__ import annotations

import multiprocessing
import os
import sys

from PySide6.QtWidgets import QApplication

from app.ui.main_window import MainWindow


def main() -> int:
    multiprocessing.freeze_support()
    # Keep OpenMP/MKL thread contention lower on typical office PCs.
    os.environ.setdefault("OMP_NUM_THREADS", "4")
    app = QApplication(sys.argv)
    app.setApplicationName("番石榴表皮缺陷检测系统")
    app.setOrganizationName("GuavaDefectInspector")
    window = MainWindow()
    window.show()
    if "--smoke-test" in sys.argv:
        app.processEvents()
        window.close()
        app.processEvents()
        return 0
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
