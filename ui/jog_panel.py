# ui/jog_panel.py
from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGroupBox,
    QLabel, QSlider, QPushButton, QSpinBox
)
from PyQt6.QtCore import Qt, pyqtSignal
from config import AXIS_LIMITS


class JogPanel(QWidget):
    angle_changed   = pyqtSignal(str, float)
    gripper_changed = pyqtSignal(float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._sliders: dict[str, QSlider] = {}
        self._val_labels: dict[str, QLabel] = {}
        self.btn_home  = QPushButton("⟲  回零点")
        self.btn_teach = QPushButton("📍  记录当前点位")
        self._build_ui()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setSpacing(6)
        layout.setContentsMargins(0, 0, 0, 0)

        # 速度
        spd_box = QGroupBox("运动速度")
        spd_lay = QHBoxLayout(spd_box)
        self.spd_spin = QSpinBox()
        self.spd_spin.setRange(1, 100)
        self.spd_spin.setValue(30)
        self.spd_spin.setSuffix(" %")
        spd_lay.addWidget(QLabel("速度:"))
        spd_lay.addWidget(self.spd_spin)
        spd_lay.addStretch()
        layout.addWidget(spd_box)

        # 四轴滑块
        axes_box = QGroupBox("关节点动 (JOG)")
        axes_lay = QVBoxLayout(axes_box)AXIS_DISPLAY = {
            "J1": "轴1  CH15",
            "J2": "轴2  CH14",
            "J3": "轴3  CH13",
            "J4": "轴4  CH12",
        }
        for axis, display in AXIS_DISPLAY.items():
            row = QHBoxLayout()
            lbl = QLabel(display)
            lbl.setFixedWidth(90)
            lo, hi = AXIS_LIMITS[axis]
            sl = QSlider(Qt.Orientation.Horizontal)
            sl.setRange(int(lo * 10), int(hi * 10))
            sl.setValue(0)
            sl.setTickPosition(QSlider.TickPosition.TicksBelow)
            sl.setTickInterval(300)
            val_lbl = QLabel("  0.0°")
            val_lbl.setFixedWidth(58)
            val_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

            def _on_change(v, a=axis, vl=val_lbl):
                deg = v / 10.0
                vl.setText(f"{deg:+.1f}°")
                self.angle_changed.emit(a, deg)

            sl.valueChanged.connect(_on_change)
            self._sliders[axis]    = sl
            self._val_labels[axis] = val_lbl
            row.addWidget(lbl)
            row.addWidget(sl)
            row.addWidget(val_lbl)
            axes_lay.addLayout(row)
        layout.addWidget(axes_box)

        # 夹爪
        grip_box = QGroupBox("夹爪  CH11")
        grip_lay = QHBoxLayout(grip_box)
        self.grip_sl  = QSlider(Qt.Orientation.Horizontal)
        self.grip_sl.setRange(0, 100)
        self.grip_sl.setValue(0)
        self.grip_lbl = QLabel("全开  0%")
        self.grip_lbl.setFixedWidth(70)

        def _on_grip(v):
            self.grip_lbl.setText(f"{'全闭' if v > 50 else '全开'}  {v}%")
            self.gripper_changed.emit(v / 100.0)

        self.grip_sl.valueChanged.connect(_on_grip)
        grip_lay.addWidget(QLabel("开合:"))
        grip_lay.addWidget(self.grip_sl)
        grip_lay.addWidget(self.grip_lbl)
        layout.addWidget(grip_box)

        # 操作按钮
        btn_box = QGroupBox("快捷操作")
        btn_lay = QVBoxLayout(btn_box)
        btn_lay.addWidget(self.btn_teach)
        btn_lay.addWidget(self.btn_home)
        layout.addWidget(btn_box)
        layout.addStretch()

    def set_position(self, joints: dict):
        for axis, angle in joints.items():
            if axis in self._sliders:
                self._sliders[axis].blockSignals(True)
                self._sliders[axis].setValue(int(angle * 10))
                self._val_labels[axis].setText(f"{angle:+.1f}°")
                self._sliders[axis].blockSignals(False)
        if "GRIP" in joints:
            pct = int(joints["GRIP"] / 90.0 * 100)
            self.grip_sl.blockSignals(True)
            self.grip_sl.setValue(pct)
            self.grip_lbl.setText(f"{'全闭' if pct > 50 else '全开'}  {pct}%")
            self.grip_sl.blockSignals(False)
```

---

## `ui/program_panel.py`

```python
# ui/program_panel.py
from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QListWidget,
    QListWidgetItem, QPushButton, QGroupBox, QLabel,
    QComboBox, QDoubleSpinBox, QSpinBox, QCheckBox,
    QLineEdit, QFileDialog, QMessageBox, QSplitter,
    QDialog, QDialogButtonBox, QFormLayout
)
from PyQt6.QtCore import Qt, pyqtSignal, QTimer
from PyQt6.QtGui import QColor, QFont
from core.program_model import Program, Instr
from core.program_engine import EngineState


# ── 指令添加对话框 ──────────────────────────────────────────────────
class AddInstrDialog(QDialog):
    def __init__(self, instr_type: str, current_joints: dict, parent=None):
        super().__init__(parent)
        self.setWindowTitle(f"添加指令 — {instr_type}")
        self.setMinimumWidth(380)
        self.instr_type   = instr_type
        self.result_instr: Instr | None = None
        self._fields = {}
        self._build(current_joints)

    def _build(self, joints: dict):
        layout = QVBoxLayout(self)
        form   = QFormLayout()

        match self.instr_type:
            case "MOVJ":
                for axis in ("J1", "J2", "J3", "J4"):
                    sp = QDoubleSpinBox()
                    sp.setRange(-180, 180)
                    sp.setDecimals(1)
                    sp.setSuffix("°")
                    sp.setValue(joints.get(axis, 0.0))
                    form.addRow(f"{axis} 角度:", sp)
                    self._fields[axis] = sp
                spd = QSpinBox()
                spd.setRange(1, 100)
                spd.setValue(50)
                spd.setSuffix(" %")
                form.addRow("速度:", spd)
                self._fields["speed"] = spd

            case "GRIP":
                sp = QDoubleSpinBox()
                sp.setRange(0, 100)
                sp.setDecimals(0)
                sp.setSuffix(" %")
                form.addRow("开合度 (0=全开 100=全闭):", sp)
                self._fields["value"] = sp

            case "WAIT_DI":
                addr = QSpinBox()
                addr.setRange(0, 65535)
                form.addRow("Modbus 地址:", addr)
                self._fields["address"] = addr
                val = QCheckBox("期望值 = 1 (ON)")
                val.setChecked(True)
                form.addRow("期望信号:", val)
                self._fields["value"] = val
                to = QDoubleSpinBox()
                to.setRange(0, 3600)
                to.setDecimals(1)
                to.setSuffix(" s   (0=永久)")
                form.addRow("超时:", to)
                self._fields["timeout"] = to

            case "SET_DO":
                addr = QSpinBox()
                addr.setRange(0, 65535)
                form.addRow("Modbus 地址:", addr)
                self._fields["address"] = addr
                val = QCheckBox("输出值 = 1 (ON)")
                val.setChecked(True)
                form.addRow("输出值:", val)
                self._fields["value"] = val

            case "WAIT_TIME":
                sp = QDoubleSpinBox()
                sp.setRange(0.01, 9999)
                sp.setDecimals(2)
                sp.setSuffix(" s")
                sp.setValue(1.0)
                form.addRow("等待时间:", sp)
                self._fields["seconds"] = sp

            case "LABEL":
                le = QLineEdit()
                le.setPlaceholderText("标签名称，例如 LOOP_START")
                form.addRow("标签名:", le)
                self._fields["name"] = le

            case "JUMP":
                le = QLineEdit()
                le.setPlaceholderText("目标标签名")
                form.addRow("跳转到:", le)
                self._fields["name"] = le

            case "COMMENT":
                le = QLineEdit()
                le.setPlaceholderText("注释内容")
                form.addRow("注释:", le)
                self._fields["comment"] = lelayout.addLayout(form)
        btns = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok |
            QDialogButtonBox.StandardButton.Cancel
        )
        btns.accepted.connect(self._accept)
        btns.rejected.connect(self.reject)
        layout.addWidget(btns)

    def _accept(self):
        params = {}
        match self.instr_type:
            case "MOVJ":
                params["joints"] = {
                    ax: self._fields[ax].value()
                    for ax in ("J1", "J2", "J3", "J4")
                }
                params["speed"] = self._fields["speed"].value()
            case "GRIP":
                params["value"] = self._fields["value"].value() / 100.0
            case "WAIT_DI":
                params["address"] = self._fields["address"].value()
                params["value"]   = self._fields["value"].isChecked()
                params["timeout"] = self._fields["timeout"].value()
            case "SET_DO":
                params["address"] = self._fields["address"].value()
                params["value"]   = self._fields["value"].isChecked()
            case "WAIT_TIME":
                params["seconds"] = self._fields["seconds"].value()
            case "LABEL":
                params["name"] = self._fields["name"].text().strip()
            case "JUMP":
                params["target"] = self._fields["name"].text().strip()
            case "COMMENT":
                params["comment"] = self._fields["comment"].text().strip()

        self.result_instr = Instr(type=self.instr_type, params=params)
        self.accept()


# ── 程序面板 ────────────────────────────────────────────────────────
class ProgramPanel(QWidget):
    def __init__(self, engine, parent=None):
        super().__init__(parent)
        self.engine  = engine
        self.program = Program("NewProgram")
        self.current_joints: dict = {ax: 0.0 for ax in ("J1","J2","J3","J4")}
        self._build_ui()
        self._bind_engine()

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setSpacing(4)

        # 程序名 + 文件操作
        head = QHBoxLayout()
        head.addWidget(QLabel("程序名:"))
        self.prog_name = QLineEdit("NewProgram")
        self.prog_name.setMaximumWidth(200)
        self.prog_name.textChanged.connect(
            lambda t: setattr(self.program, "name", t)
        )
        head.addWidget(self.prog_name)
        head.addStretch()
        for text, slot in (
            ("📂 打开", self._open),
            ("💾 保存", self._save),
            ("🗑 清空", self._clear),
        ):
            b = QPushButton(text)
            b.setFixedWidth(76)
            b.clicked.connect(slot)
            head.addWidget(b)
        root.addLayout(head)

        # 分割：指令列表 | 添加指令
        splitter = QSplitter(Qt.Orientation.Horizontal)

        # 左：列表
        left = QWidget()
        ll = QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.addWidget(QLabel("指令列表"))
        self.instr_list = QListWidget()
        self.instr_list.setAlternatingRowColors(True)
        self.instr_list.setFont(QFont("Consolas", 11))
        ll.addWidget(self.instr_list)
        row_btns = QHBoxLayout()
        for text, slot in (
            ("▲ 上移", self._move_up),
            ("▼ 下移", self._move_down),
            ("✖ 删除", self._delete_instr),
        ):
            b = QPushButton(text)
            b.clicked.connect(slot)
            row_btns.addWidget(b)
        ll.addLayout(row_btns)
        splitter.addWidget(left)

        # 右：添加指令
        right = QGroupBox("插入指令")
        rl = QVBoxLayout(right)
        self.instr_combo = QComboBox()
        INSTR_CHOICES = [
            ("MoveJ    — 关节运动",     "MOVJ"),
            ("Gripper  — 夹爪",         "GRIP"),
            ("WaitDI   — 等待PLC输入",  "WAIT_DI"),
            ("SetDO    — 输出PLC信号",  "SET_DO"),
            ("WaitTime — 延时",         "WAIT_TIME"),
            ("Label    — 标签",         "LABEL"),
            ("Jump     — 跳转",         "JUMP"),
            ("Comment  — 注释",         "COMMENT"),
        ]
        for label, code in INSTR_CHOICES:
            self.instr_combo.addItem(label, code)
        rl.addWidget(self.instr_combo)
        btn_add = QPushButton("➕  添加到末尾")
        btn_ins = QPushButton("⬆  插入到选中行前")
        btn_add.clicked.connect(self._add_instr)
        btn_ins.clicked.connect(self._insert_instr)
        rl.addWidget(btn_add)
        rl.addWidget(btn_ins)
        rl.addSpacing(16)
        lbl2 = QLabel("快速示教")
        lbl2.setStyleSheet("color:#7eb3e0; font-weight:bold;")
        rl.addWidget(lbl2)
        btn_teach = QPushButton("📍  记录当前点位为 MoveJ")
        btn_teach.clicked.connect(self._teach_point)
        rl.addWidget(btn_teach)
        rl.addStretch()
        splitter.addWidget(right)
        splitter.setSizes([440, 240])
        root.addWidget(splitter)

        # 执行控制
        exec_box = QGroupBox("程序执行")
        ex = QHBoxLayout(exec_box)
        self.btn_run   = QPushButton("▶  运行")
        self.btn_pause = QPushButton("⏸  暂停")
        self.btn_stop  = QPushButton("⏹  停止")
        self.btn_run.setObjectName("btn_run")
        self.btn_stop.setObjectName("btn_stop")
        self.btn_pause.setObjectName("btn_pause")
        self.exec_lbl = QLabel("● 空闲")
        self.exec_lbl.setStyleSheet("color:#555e72; padding-left:8px;")
        for w in (self.btn_run, self.btn_pause, self.btn_stop, self.exec_lbl):
            ex.addWidget(w)
        ex.addStretch()
        self.btn_run.clicked.connect(self._run)
        self.btn_pause.clicked.connect(self._pause)
        self.btn_stop.clicked.connect(self._stop)
        root.addWidget(exec_box)

    def _bind_engine(self):
        self.engine.on_state_change = self._on_engine_state
        self._pending_line = -1
        self._hl_timer = QTimer(self)
        self._hl_timer.setSingleShot(True)
        self._hl_timer.timeout.connect(self._highlight_line)

    def _on_engine_state(self, state: str, line: int):
        self._pending_line = line
        self._hl_timer.start(0)

    def _highlight_line(self):
        line = self._pending_line
        BG = {
            EngineState.RUNNING: "#1f4175",
            EngineState.PAUSED:  "#4a3a10",
            EngineState.ERROR:   "#4a1010",
        }
        bg = BG.get(self.engine.state, "")
        for i in range(self.instr_list.count()):
            item = self.instr_list.item(i)
            if i == line and bg:
                item.setBackground(QColor(bg))
            else:
                item.setBackground(
                    QColor("#14161c") if i % 2 == 0 else QColor("#1c1f28")
                )
        STATUS = {
            EngineState.RUNNING: ("● 运行中", "#2ea84a"),
            EngineState.PAUSED:  ("⏸ 已暂停", "#c09030"),
            EngineState.ERROR:   ("✖ 错误",   "#c03030"),
            EngineState.IDLE:    ("● 空闲",   "#555e72"),
        }
        text, color = STATUS.get(self.engine.state, ("● 空闲", "#555e72"))
        self.exec_lbl.setText(text)
        self.exec_lbl.setStyleSheet(f"color:{color}; padding-left:8px;")

    def _refresh_list(self):
        self.instr_list.clear()
        for idx, instr in enumerate(self.program.instructions):
            item = QListWidgetItem(f"{idx+1:03d}  {instr.label()}")
            if instr.type == "COMMENT":
                item.setForeground(QColor("#6a7a5a"))
                item.setFont(QFont("Consolas", 11, weight=QFont.Weight.Normal,
                                   italic=True))
            elif instr.type in ("LABEL", "JUMP"):
                item.setForeground(QColor("#c09030"))
            elif instr.type == "WAIT_DI":
                item.setForeground(QColor("#9b59b6"))
            elif instr.type == "SET_DO":
                item.setForeground(QColor("#e67e22"))
            elif instr.type == "MOVJ":
                item.setForeground(QColor("#4a90d9"))
            elif instr.type == "GRIP":
                item.setForeground(QColor("#2ea84a"))
            self.instr_list.addItem(item)

    def _dialog_for_type(self, instr_type: str) -> Instr | None:
        dlg = AddInstrDialog(instr_type, self.current_joints, self)
        if dlg.exec() == QDialog.DialogCode.Accepted:
            return dlg.result_instr
        return None

    def _add_instr(self):
        code = self.instr_combo.currentData()
        instr = self._dialog_for_type(code)
        if instr:
            self.program.instructions.append(instr)
            self._refresh_list()
            self.instr_list.setCurrentRow(len(self.program.instructions) - 1)

    def _insert_instr(self):
        code  = self.instr_combo.currentData()
        instr = self._dialog_for_type(code)
        if instr:
            row = self.instr_list.currentRow()
            if row < 0:
                self.program.instructions.append(instr)
            else:
                self.program.instructions.insert(row, instr)
            self._refresh_list()

    def _teach_point(self):
        instr = Instr(
            type="MOVJ",
            params={"joints": dict(self.current_joints), "speed": 50}
        )
        self.program.instructions.append(instr)
        self._refresh_list()
        self.instr_list.setCurrentRow(len(self.program.instructions) - 1)

    def _delete_instr(self):
        row = self.instr_list.currentRow()
        if 0 <= row < len(self.program.instructions):
            self.program.instructions.pop(row)
            self._refresh_list()

    def _move_up(self):
        row = self.instr_list.currentRow()
        lst = self.program.instructions
        if row > 0:
            lst[row - 1], lst[row] = lst[row], lst[row - 1]
            self._refresh_list()
            self.instr_list.setCurrentRow(row - 1)

    def _move_down(self):
        row = self.instr_list.currentRow()
        lst = self.program.instructions
        if 0 <= row < len(lst) - 1:
            lst[row], lst[row + 1] = lst[row + 1], lst[row]
            self._refresh_list()
            self.instr_list.setCurrentRow(row + 1)

    def _save(self):
        path = self.program.save()
        QMessageBox.information(self, "保存成功", f"已保存至:\n{path}")

    def _open(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "打开程序", "programs", "Robot Program (*.json)"
        )
        if path:
            self.program = Program.load(path)
            self.prog_name.setText(self.program.name)
            self._refresh_list()

    def _clear(self):
        if QMessageBox.question(
            self, "确认清空", "清空当前所有指令？",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        ) == QMessageBox.StandardButton.Yes:
            self.program.instructions.clear()
            self._refresh_list()

    def _run(self):
        if not self.program.instructions:
            QMessageBox.warning(self, "提示", "程序为空，请先添加指令")
            return
        self.engine.run(self.program)

    def _pause(self):
        if self.engine.state == EngineState.RUNNING:
            self.engine.pause()elif self.engine.state == EngineState.PAUSED:
            self.engine.resume()

    def _stop(self):
        self.engine.stop()