from __future__ import annotations

from datetime import datetime
from pathlib import Path

import cv2
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QComboBox, QDialog, QFileDialog, QHBoxLayout, QLabel, QMessageBox,
    QPushButton, QVBoxLayout,
)

from app.utils.paths import default_output_dir


class CameraCaptureDialog(QDialog):
    """Simple live camera acquisition window for USB/web cameras."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("图像采集")
        self.resize(850, 620)
        self.capture = None
        self.current_frame = None
        self.saved_path: str | None = None

        root = QVBoxLayout(self)
        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("摄像头："))
        self.camera_select = QComboBox()
        self.camera_select.addItems(["摄像头 0", "摄像头 1", "摄像头 2", "摄像头 3"])
        toolbar.addWidget(self.camera_select)
        self.btn_switch = QPushButton("打开摄像头")
        toolbar.addWidget(self.btn_switch)
        toolbar.addStretch(1)
        root.addLayout(toolbar)

        self.preview = QLabel("摄像头画面将在此显示")
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setMinimumSize(640, 430)
        self.preview.setStyleSheet("background:#17212d;color:#d9e2ec;border:1px solid #cbd5e1;border-radius:8px;")
        root.addWidget(self.preview, 1)

        bottom = QHBoxLayout()
        self.save_dir = QPushButton("保存目录：用户数据目录下的 captures 文件夹")
        self.save_dir.setToolTip("选择拍摄图片的保存位置")
        bottom.addWidget(self.save_dir, 1)
        self.btn_capture = QPushButton("拍照并导入")
        self.btn_capture.setEnabled(False)
        self.btn_capture.setStyleSheet("background:#176dc2;color:white;border:1px solid #176dc2;font-weight:600;padding:9px 18px;")
        self.btn_close = QPushButton("关闭")
        bottom.addWidget(self.btn_capture)
        bottom.addWidget(self.btn_close)
        root.addLayout(bottom)

        self.output_dir = default_output_dir() / "captures"
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.save_dir.setText(f"保存目录：{self.output_dir}")
        self.timer = QTimer(self)
        self.timer.setInterval(33)
        self.timer.timeout.connect(self._update_frame)
        self.btn_switch.clicked.connect(self._toggle_camera)
        self.btn_capture.clicked.connect(self._capture_image)
        self.save_dir.clicked.connect(self._choose_directory)
        self.btn_close.clicked.connect(self.reject)
        self._open_camera(0)

    def _open_camera(self, index: int) -> bool:
        self._release_camera()
        backend = cv2.CAP_DSHOW if hasattr(cv2, "CAP_DSHOW") else cv2.CAP_ANY
        cap = cv2.VideoCapture(index, backend)
        if not cap.isOpened():
            cap.release()
            QMessageBox.warning(self, "摄像头不可用", f"无法打开摄像头 {index}。请检查 USB 摄像头连接或选择其他编号。")
            self.btn_capture.setEnabled(False)
            self.btn_switch.setText("重新打开")
            return False
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        self.capture = cap
        self.timer.start()
        self.btn_capture.setEnabled(True)
        self.btn_switch.setText("切换摄像头")
        return True

    def _toggle_camera(self):
        self._open_camera(self.camera_select.currentIndex())

    def _update_frame(self):
        if self.capture is None:
            return
        ok, frame = self.capture.read()
        if not ok or frame is None:
            self.preview.setText("摄像头读取失败，请检查连接")
            return
        self.current_frame = frame
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        height, width = rgb.shape[:2]
        qimage = QImage(rgb.data, width, height, int(rgb.strides[0]), QImage.Format_RGB888).copy()
        pixmap = QPixmap.fromImage(qimage).scaled(self.preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.preview.setPixmap(pixmap)
        self.preview.setText("")

    def _choose_directory(self):
        folder = QFileDialog.getExistingDirectory(self, "选择图片保存目录", str(self.output_dir))
        if folder:
            self.output_dir = Path(folder)
            self.output_dir.mkdir(parents=True, exist_ok=True)
            self.save_dir.setText(f"保存目录：{self.output_dir}")

    def _capture_image(self):
        if self.current_frame is None:
            QMessageBox.warning(self, "提示", "当前没有可保存的摄像头画面。")
            return
        path = self.output_dir / f"番石榴采集_{datetime.now():%Y%m%d_%H%M%S_%f}.jpg"
        ok, encoded = cv2.imencode(".jpg", self.current_frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        if not ok:
            QMessageBox.critical(self, "保存失败", "图像编码失败。")
            return
        try:
            encoded.tofile(str(path))
        except OSError as exc:
            QMessageBox.critical(self, "保存失败", str(exc))
            return
        self.saved_path = str(path)
        self.accept()

    def _release_camera(self):
        self.timer.stop()
        if self.capture is not None:
            self.capture.release()
            self.capture = None

    def closeEvent(self, event):
        self._release_camera()
        super().closeEvent(event)

    def reject(self):
        self._release_camera()
        super().reject()

    def accept(self):
        self._release_camera()
        super().accept()
