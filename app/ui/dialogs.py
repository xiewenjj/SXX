from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox, QDialog, QDialogButtonBox, QDoubleSpinBox, QFileDialog, QFormLayout,
    QHBoxLayout, QLabel, QLineEdit, QPlainTextEdit, QPushButton, QSpinBox,
    QVBoxLayout, QWidget,
)

from app.core.grading import GradeSettings
from app.ui.workers import TrainingWorker


class SettingsDialog(QDialog):
    def __init__(self, settings: GradeSettings, confidence: float, image_size: int, device: str, preprocess: bool, color_correction: bool, suppress_highlights: bool, parent=None):
        super().__init__(parent)
        self.setWindowTitle("检测与分级设置")
        self.setMinimumWidth(420)
        form = QFormLayout(self)

        self.grade1 = QDoubleSpinBox(); self.grade1.setRange(0, 100); self.grade1.setDecimals(2); self.grade1.setSuffix(" %"); self.grade1.setValue(settings.grade1_max_percent)
        self.grade2 = QDoubleSpinBox(); self.grade2.setRange(0, 100); self.grade2.setDecimals(2); self.grade2.setSuffix(" %"); self.grade2.setValue(settings.grade2_max_percent)
        self.weight_black = self._weight(settings.black_spot_weight)
        self.weight_disease = self._weight(settings.disease_spot_weight)
        self.weight_scab = self._weight(settings.scab_weight)
        self.weight_sunburn = self._weight(settings.sunburn_weight)
        self.weight_rot = self._weight(settings.blossom_end_rot_weight)
        self.confidence = QDoubleSpinBox(); self.confidence.setRange(.01, .99); self.confidence.setSingleStep(.05); self.confidence.setDecimals(2); self.confidence.setValue(confidence)
        self.image_size = QSpinBox(); self.image_size.setRange(320, 1280); self.image_size.setSingleStep(32); self.image_size.setValue(image_size)
        self.device = QLineEdit(device); self.device.setPlaceholderText("留空=自动；CPU；0")
        self.preprocess = QCheckBox("启用 CLAHE 与双边滤波")
        self.preprocess.setChecked(preprocess)
        self.color_correction = QCheckBox("启用轻量灰度世界色彩校正")
        self.color_correction.setChecked(color_correction)
        self.suppress = QCheckBox("启用高亮反光抑制（建议先对比效果）")
        self.suppress.setChecked(suppress_highlights)

        form.addRow("一级果缺陷占比上限", self.grade1)
        form.addRow("二级果缺陷占比上限", self.grade2)
        form.addRow("黑斑权重", self.weight_black)
        form.addRow("病斑权重", self.weight_disease)
        form.addRow("疮痂病权重", self.weight_scab)
        form.addRow("日烧权重", self.weight_sunburn)
        form.addRow("花柱端腐病权重", self.weight_rot)
        form.addRow("模型置信度阈值", self.confidence)
        form.addRow("推理图像尺寸", self.image_size)
        form.addRow("计算设备", self.device)
        form.addRow(self.preprocess)
        form.addRow(self.color_correction)
        form.addRow(self.suppress)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept); buttons.rejected.connect(self.reject)
        form.addRow(buttons)

    @staticmethod
    def _weight(value: float) -> QDoubleSpinBox:
        box = QDoubleSpinBox(); box.setRange(.1, 5); box.setSingleStep(.1); box.setDecimals(2); box.setValue(value)
        return box

    def values(self):
        grade = GradeSettings(
            grade1_max_percent=self.grade1.value(), grade2_max_percent=self.grade2.value(),
            black_spot_weight=self.weight_black.value(), disease_spot_weight=self.weight_disease.value(),
            scab_weight=self.weight_scab.value(),
            sunburn_weight=self.weight_sunburn.value(), blossom_end_rot_weight=self.weight_rot.value(),
        )
        grade.validate()
        return {
            "grade": grade,
            "confidence": self.confidence.value(), "image_size": self.image_size.value(),
            "device": self.device.text().strip(), "preprocess": self.preprocess.isChecked(),
            "color_correction": self.color_correction.isChecked(), "suppress_highlights": self.suppress.isChecked(),
        }


class TrainingDialog(QDialog):
    def __init__(self, device: str = "", parent=None):
        super().__init__(parent)
        self.setWindowTitle("YOLOv8-Seg 模型训练")
        self.resize(620, 420)
        self.worker = None
        self.output_model = ""
        layout = QVBoxLayout(self)
        form = QFormLayout()

        self.data_yaml = QLineEdit(); self.base_weights = QLineEdit("yolov8n-seg.pt")
        self.epochs = QSpinBox(); self.epochs.setRange(1, 1000); self.epochs.setValue(100)
        self.image_size = QSpinBox(); self.image_size.setRange(320, 1280); self.image_size.setSingleStep(32); self.image_size.setValue(640)
        self.device = QLineEdit(device)
        form.addRow("数据集 YAML", self._browse_row(self.data_yaml, "yaml"))
        form.addRow("预训练权重", self._browse_row(self.base_weights, "weights"))
        form.addRow("训练轮数", self.epochs)
        form.addRow("训练图像尺寸", self.image_size)
        form.addRow("本地训练设备（CPU；GPU请用主界面云端训练）", self.device)
        layout.addLayout(form)
        layout.addWidget(QLabel("说明：轻量版本地训练使用 CPU；NVIDIA GPU 训练请返回主界面选择“免费云端 GPU (Kaggle)”。首次使用 yolov8n-seg.pt 需要联网下载；数据、训练权重、日志和检测结果保存在软件目录 data 文件夹内。训练输出：data/output/training_runs。"))
        self.log_view = QPlainTextEdit(); self.log_view.setReadOnly(True); layout.addWidget(self.log_view, 1)
        buttons = QHBoxLayout()
        self.start_btn = QPushButton("开始训练"); self.close_btn = QPushButton("关闭")
        self.start_btn.clicked.connect(self.start_training); self.close_btn.clicked.connect(self.reject)
        buttons.addWidget(self.start_btn); buttons.addStretch(1); buttons.addWidget(self.close_btn)
        layout.addLayout(buttons)

    def _browse_row(self, edit: QLineEdit, kind: str) -> QWidget:
        widget = QWidget(); row = QHBoxLayout(widget); row.setContentsMargins(0, 0, 0, 0)
        button = QPushButton("浏览…")
        def browse():
            if kind == "yaml":
                path, _ = QFileDialog.getOpenFileName(self, "选择数据集配置", "", "YAML (*.yaml *.yml)")
            else:
                path, _ = QFileDialog.getOpenFileName(self, "选择预训练权重", "", "模型权重 (*.pt);;全部文件 (*.*)")
            if path: edit.setText(path)
        button.clicked.connect(browse); row.addWidget(edit, 1); row.addWidget(button)
        return widget

    def start_training(self):
        data = self.data_yaml.text().strip()
        if not data or not Path(data).exists():
            self.log_view.appendPlainText("请选择有效的数据集 YAML 文件。")
            return
        self.start_btn.setEnabled(False)
        self.close_btn.setEnabled(False)
        self.log_view.appendPlainText("训练启动中，请勿关闭窗口……")
        self.worker = TrainingWorker(data, self.base_weights.text().strip() or "yolov8n-seg.pt", self.epochs.value(), self.image_size.value(), self.device.text().strip())
        self.worker.log.connect(self.log_view.appendPlainText)
        self.worker.completed.connect(self.training_completed)
        self.worker.failed.connect(self.training_failed)
        self.worker.start()

    def training_completed(self, model_path: str):
        self.output_model = model_path
        self.log_view.appendPlainText(f"训练结束，权重位置：{model_path}")
        self.start_btn.setEnabled(True)
        self.close_btn.setEnabled(True)

    def training_failed(self, message: str):
        self.log_view.appendPlainText(f"训练失败：{message}")
        self.start_btn.setEnabled(True)
        self.close_btn.setEnabled(True)
    def reject(self):
        if self.worker is not None and self.worker.isRunning():
            QMessageBox.information(self, "训练正在运行", "模型训练尚未结束，请等待训练完成后再关闭窗口。")
            return
        super().reject()

    def closeEvent(self, event):
        if self.worker is not None and self.worker.isRunning():
            QMessageBox.information(self, "训练正在运行", "模型训练尚未结束，请等待训练完成后再关闭窗口。")
            event.ignore()
            return
        super().closeEvent(event)

