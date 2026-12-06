# ui/main_window.py
from PyQt6.QtWidgets import (
    QMainWindow, QWidget, QHBoxLayout, QVBoxLayout,
    QTabWidget, QGroupBox, QLabel, QPushButton,
    QPlainTextEdit, QFrame
)
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QFont
from core.robot_client import RobotClient
from core.plc_client import PLCClient
from core.program_engine import ProgramEngine, EngineState
from ui.jog_panel import JogPanel
from ui.program_panel import ProgramPanel
from ui.io_monitor import IOMonitor
from config import ROBOT_IP, ROBOT_PORT, PLC_IP, PLC_PORT
from datetime import datetime


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("机械臂控制系统  v1.0  |  ESP32-S3 + PCA9685 + W5500")
        self.setMinimumSize(1280, 820)

        self.robot  = RobotClient()
        self.plc    = PLCClient(PLC_IP, PLC_PORT)
        self.engine = ProgramEngine(self.robot, self.plc)
        self.engine.on_log = self._append_log

        self._build_ui()
        self._setup_timers()

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setSpacing(6)
        root.setContentsMargins(8, 8, 8, 8)

        # 左侧：连接 + 点动
        left = QWidget()
        left.setFixedWidth(320)
        ll = QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.setSpacing(6)
        ll.addWidget(self._build_conn_panel())
        self.jog = JogPanel()
        self.jog.angle_changed.connect(self._on_jog_angle)
        self.jog.gripper_changed.connect(self._on_jog_grip)
        self.jog.btn_home.clicked.connect(self._go_home)
        self.jog.btn_teach.clicked.connect(self._on_teach_btn)
        ll.addWidget(self.jog)
        root.addWidget(left)

        # 中间：标签页
        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(True)
        self.prog_panel = ProgramPanel(self.engine)
        self.io_panel   = IOMonitor(self.plc)
        self.tabs.addTab(self.prog_panel, "📋  程序编辑 / 执行")
        self.tabs.addTab(self.io_panel,   "🔌  I/O 监控")
        root.addWidget(self.tabs, stretch=1)

        # 右侧：日志
        right = QWidget()
        right.setFixedWidth(300)
        rl = QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        log_lbl = QLabel("系统日志")
        log_lbl.setStyleSheet(
            "color:#7eb3e0; font-weight:bold; padding:4px 2px;"
        )
        rl.addWidget(log_lbl)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(600)
        rl.addWidget(self.log_view)
        btn_clear = QPushButton("清空日志")
        btn_clear.clicked.connect(self.log_view.clear)
        rl.addWidget(btn_clear)
        root.addWidget(right)

        self._build_statusbar()

    def _build_conn_panel(self) -> QGroupBox:
        box = QGroupBox("连接管理")
        lay = QVBoxLayout(box)

        for attr, label_text, ip, port, toggle_slot in (
            ("robot", f"机器人  {ROBOT_IP}:{ROBOT_PORT}",
             ROBOT_IP, ROBOT_PORT, self._toggle_robot),
            ("plc",   f"PLC      {PLC_IP}:{PLC_PORT}",
             PLC_IP,  PLC_PORT,   self._toggle_plc),):
            row = QHBoxLayout()
            led = QLabel()
            led.setObjectName("led_idle")
            led.setFixedSize(14, 14)
            setattr(self, f"led_{attr}", led)
            row.addWidget(led)
            row.addWidget(QLabel(label_text))
            row.addStretch()
            btn = QPushButton("连接")
            btn.setFixedWidth(60)
            btn.clicked.connect(toggle_slot)
            setattr(self, f"btn_{attr}_conn", btn)
            row.addWidget(btn)
            lay.addLayout(row)
        return box

    def _build_statusbar(self):
        sb = self.statusBar()
        sb.setStyleSheet(
            "background:#14161c; color:#888;"
            "border-top:1px solid #3a3f4b; padding:2px 6px;"
        )
        self.sb_robot = QLabel("机器人: 未连接")
        self.sb_plc   = QLabel("PLC: 未连接")
        self.sb_state = QLabel("引擎: 空闲")
        self.sb_pos   = QLabel("J1:0.0°  J2:0.0°  J3:0.0°  J4:0.0°  GRIP:0%")

        for lbl in (self.sb_robot, self.sb_plc, self.sb_state):
            sb.addWidget(lbl)sep = QFrame()
            sep.setFrameShape(QFrame.Shape.VLine)
            sep.setStyleSheet("color:#3a3f4b;")
            sb.addWidget(sep)
        sb.addPermanentWidget(self.sb_pos)

    def _setup_timers(self):
        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(500)
        self._poll_timer.timeout.connect(self._poll_robot)
        self._poll_timer.start()

        self._state_timer = QTimer(self)
        self._state_timer.setInterval(250)
        self._state_timer.timeout.connect(self._update_state_lbl)
        self._state_timer.start()

    # ── 连接 ─────────────────────────────────────────────
    def _toggle_robot(self):
        if self.robot.connected:
            self.robot.disconnect()
            self._set_led(self.led_robot, "idle")
            self.btn_robot_conn.setText("连接")
            self.sb_robot.setText("机器人: 未连接")
            self._append_log("机器人已断开")
        else:
            self._append_log(f"连接机器人 {ROBOT_IP}:{ROBOT_PORT} …")
            if self.robot.connect():
                self._set_led(self.led_robot, "ok")
                self.btn_robot_conn.setText("断开")
                self.sb_robot.setText(f"机器人: {ROBOT_IP}")
                self._append_log("机器人连接成功")
            else:
                self._set_led(self.led_robot, "err")
                self._append_log("机器人连接失败，检查 IP 和网络")

    def _toggle_plc(self):
        if self.plc.connected:
            self.plc.disconnect()
            self._set_led(self.led_plc, "idle")
            self.btn_plc_conn.setText("连接")
            self.sb_plc.setText("PLC: 未连接")
            self._append_log("PLC 已断开")
        else:
            self._append_log(f"连接 PLC {PLC_IP}:{PLC_PORT} …")
            if self.plc.connect():
                self._set_led(self.led_plc, "ok")
                self.btn_plc_conn.setText("断开")
                self.sb_plc.setText(f"PLC: {PLC_IP}")
                self._append_log("PLC 连接成功")
            else:
                self._set_led(self.led_plc, "err")
                self._append_log("PLC 连接失败，检查 IP 和端口")

    @staticmethod
    def _set_led(lbl: QLabel, state: str):
        names = {
            "ok":   "led_ok",
            "err":  "led_err",
            "idle": "led_idle",
            "warn": "led_warn",
        }
        lbl.setObjectName(names.get(state, "led_idle"))
        lbl.style().unpolish(lbl)
        lbl.style().polish(lbl)
        lbl.update()

    # ── 点动 ─────────────────────────────────────────────
    def _on_jog_angle(self, axis: str, angle: float):
        if self.robot.connected:
            self.robot.set_angle(axis, angle)
        self.prog_panel.current_joints[axis] = angle

    def _on_jog_grip(self, value: float):
        if self.robot.connected:
            self.robot.set_gripper(value)

    def _on_teach_btn(self):
        self.prog_panel._teach_point()
        self._append_log("已记录当前点位为 MoveJ 指令")

    def _go_home(self):
        home = {ax: 0.0 for ax in ("J1", "J2", "J3", "J4")}
        if self.robot.connected:
            self.robot.move_to(home, speed=20)
        self.jog.set_position({**home, "GRIP": 0.0})
        self._append_log("回零点")

    # ── 轮询 ─────────────────────────────────────────────
    def _poll_robot(self):
        if not self.robot.connected:
            return
        pos = self.robot.get_position()
        if pos and "joints" in pos:
            j = pos["joints"]
            self.jog.set_position(j)
            self.prog_panel.current_joints.update(
                {k: v for k, v in j.items() if k != "GRIP"}
            )
            grip_pct = int(j.get("GRIP", 0.0) / 90.0 * 100)
            self.sb_pos.setText(
                f"J1:{j.get('J1',0):.1f}°  J2:{j.get('J2',0):.1f}°  "
                f"J3:{j.get('J3',0):.1f}°  J4:{j.get('J4',0):.1f}°  "
                f"GRIP:{grip_pct}%"
            )

    def _update_state_lbl(self):
        TEXT = {
            EngineState.IDLE:    "引擎: 空闲",
            EngineState.RUNNING: "引擎: ▶ 运行中",
            EngineState.PAUSED:  "引擎: ⏸ 暂停",
            EngineState.ERROR:   "引擎: ✖ 错误",
        }
        self.sb_state.setText(TEXT.get(self.engine.state, "引擎: 空闲"))

    # ── 日志 ─────────────────────────────────────────────
    def _append_log(self, msg: str):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_view.appendPlainText(f"[{ts}] {msg}")

    def closeEvent(self, event):
        self.engine.stop()
        self.robot.disconnect()
        self.plc.disconnect()
        event.accept()
```

---

## `assets/style.qss`

```css
QWidget {
    background-color: #1a1d23;
    color: #c8ccd4;
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 13px;
}
QGroupBox {
    border: 1px solid #3a3f4b;
    border-radius: 4px;
    margin-top: 20px;
    padding: 8px 6px 6px 6px;
    font-weight: bold;
    color: #7eb3e0;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
    background-color: #1a1d23;
}
QPushButton {
    background-color: #2d3240;
    border: 1px solid #4a5168;
    border-radius: 3px;
    padding: 5px 14px;
    color: #c8ccd4;
    min-height: 26px;
}
QPushButton:hover   { background-color: #374060; border-color: #6a7a9b; }
QPushButton:pressed { background-color: #1e2535; }
QPushButton:disabled{ color: #555; border-color: #333; background:#222; }
QPushButton#btn_run {
    background-color: #1f6b2e;
    border-color: #2ea84a;
    color: #fff;
    font-weight: bold;
}
QPushButton#btn_run:hover { background-color: #267a37; }
QPushButton#btn_stop {
    background-color: #7a1f1f;
    border-color: #c03030;
    color: #fff;
    font-weight: bold;
}
QPushButton#btn_stop:hover { background-color: #902525; }
QPushButton#btn_pause {
    background-color: #6b5a1f;
    border-color: #c09030;
    color: #fff;
}
QSlider::groove:horizontal {
    height: 4px;
    background: #2d3240;
    border-radius: 2px;
}
QSlider::handle:horizontal {
    width: 16px; height: 16px;
    margin: -6px 0;
    background: #4a90d9;
    border-radius: 8px;
    border: 2px solid #2a6cb0;
}
QSlider::sub-page:horizontal { background: #3a7abf; border-radius: 2px; }
QListWidget {
    background-color: #14161c;
    border: 1px solid #3a3f4b;
    border-radius: 3px;
    alternate-background-color: #1c1f28;
