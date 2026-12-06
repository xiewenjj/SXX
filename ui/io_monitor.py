# ui/io_monitor.py
from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGroupBox,
    QLabel, QPushButton, QTableWidget, QTableWidgetItem,
    QSpinBox, QHeaderView
)
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QColor
from core.plc_client import PLCClient


class IOMonitor(QWidget):
    def __init__(self, plc: PLCClient, parent=None):
        super().__init__(parent)
        self.plc = plc
        self._watch_di = list(range(8))
        self._watch_do = list(range(8))
        self._build_ui()
        self._timer = QTimer(self)
        self._timer.setInterval(500)
        self._timer.timeout.connect(self._refresh)
        self._timer.start()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setSpacing(8)

        # DI 表格
        di_box = QGroupBox("数字输入 DI  (Discrete Input — 只读)")
        dil = QVBoxLayout(di_box)
        self.di_table = self._make_table(["地址", "值", "状态"])
        dil.addWidget(self.di_table)
        layout.addWidget(di_box)

        # DO 表格
        do_box = QGroupBox("数字输出 DO  (Coil — 可强制)")
        dol = QVBoxLayout(do_box)
        self.do_table = self._make_table(["地址", "值", "状态", "强制ON", "强制OFF"])
        dol.addWidget(self.do_table)
        layout.addWidget(do_box)

        # 保持寄存器读取
        reg_box = QGroupBox("保持寄存器  (Holding Register)")
        rel = QHBoxLayout(reg_box)
        rel.addWidget(QLabel("地址:"))
        self.reg_addr = QSpinBox()
        self.reg_addr.setRange(0, 65535)
        rel.addWidget(self.reg_addr)
        btn_read = QPushButton("读取")
        btn_read.setFixedWidth(60)
        btn_read.clicked.connect(self._read_register)
        rel.addWidget(btn_read)
        self.reg_val_lbl = QLabel("—")
        self.reg_val_lbl.setStyleSheet("color:#4a90d9; font-size:16px; padding-left:12px;")
        rel.addWidget(self.reg_val_lbl)
        rel.addStretch()
        layout.addWidget(reg_box)
        layout.addStretch()@staticmethod
    def _make_table(headers: list[str]) -> QTableWidget:
        t = QTableWidget(0, len(headers))
        t.setHorizontalHeaderLabels(headers)
        t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        t.verticalHeader().setVisible(False)
        t.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        t.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        t.setMaximumHeight(240)
        t.setAlternatingRowColors(True)
        return t

    def _refresh(self):
        if not self.plc.connected:
            return
        self._update_di()
        self._update_do()

    def _update_di(self):
        self.di_table.setRowCount(len(self._watch_di))
        for row, addr in enumerate(self._watch_di):
            val = self.plc.read_di(addr)
            self._fill_bool_row(self.di_table, row, addr, val)

    def _update_do(self):
        self.do_table.setRowCount(len(self._watch_do))
        for row, addr in enumerate(self._watch_do):
            val = self.plc.read_coil(addr)
            self._fill_bool_row(self.do_table, row, addr, val)
            if self.do_table.cellWidget(row, 3) is None:
                btn_on  = QPushButton("ON")
                btn_off = QPushButton("OFF")
                btn_on.setStyleSheet(
                    "background:#1f6b2e;color:#fff;border-radius:3px;padding:2px 6px;"
                )
                btn_off.setStyleSheet(
                    "background:#7a1f1f;color:#fff;border-radius:3px;padding:2px 6px;"
                )
                btn_on.clicked.connect(lambda _, a=addr: self.plc.write_coil(a, True))
                btn_off.clicked.connect(lambda _, a=addr: self.plc.write_coil(a, False))
                self.do_table.setCellWidget(row, 3, btn_on)
                self.do_table.setCellWidget(row, 4, btn_off)

    @staticmethod
    def _fill_bool_row(table: QTableWidget, row: int,
                       addr: int, val: bool | None):
        def cell(text, color=None):
            item = QTableWidgetItem(text)
            item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            if color:
                item.setForeground(QColor(color))
            return item

        table.setItem(row, 0, cell(str(addr)))
        if val is None:
            table.setItem(row, 1, cell("ERR", "#c03030"))
            table.setItem(row, 2, cell("通信错误", "#c03030"))elif val:
            table.setItem(row, 1, cell("1", "#2ea84a"))
            table.setItem(row, 2, cell("● ON",  "#2ea84a"))else:
            table.setItem(row, 1, cell("0", "#555e72"))
            table.setItem(row, 2, cell("○ OFF", "#555e72"))

    def _read_register(self):
        val = self.plc.read_register(self.reg_addr.value())
        if val is None:
            self.reg_val_lbl.setText("通信错误")
            self.reg_val_lbl.setStyleSheet("color:#c03030; font-size:16px; padding-left:12px;")
        else:
            self.reg_val_lbl.setText(str(val))
            self.reg_val_lbl.setStyleSheet("color:#4a90d9; font-size:16px; padding-left:12px;")