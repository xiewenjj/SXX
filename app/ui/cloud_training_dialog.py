from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QDialog, QFileDialog, QFormLayout, QHBoxLayout, QLabel, QLineEdit,
    QMessageBox, QPlainTextEdit, QPushButton, QSpinBox, QVBoxLayout,
)

from app.cloud.kaggle_backend import KaggleCredentials, TrainingRequest
from app.ui.workers import CloudTrainingWorker
from app.utils.paths import app_data_dir


class CloudTrainingDialog(QDialog):
    """Explicit, private Kaggle dataset upload and remote YOLOv8-Seg training UI."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("免费云端 GPU 训练（Kaggle）")
        self.resize(720, 620)
        self.worker: CloudTrainingWorker | None = None
        self.output_model = ""
        self.model_sha256 = ""

        layout = QVBoxLayout(self)
        form = QFormLayout()

        self.data_yaml = QLineEdit()
        browse = QPushButton("浏览…")
        browse.clicked.connect(self._browse_yaml)
        yaml_row = QHBoxLayout()
        yaml_row.addWidget(self.data_yaml, 1)
        yaml_row.addWidget(browse)
        yaml_widget = QVBoxLayout()
        yaml_widget.addLayout(yaml_row)

        self.username = QLineEdit()
        self.username.setPlaceholderText("Kaggle 用户名")
        self.api_token = QLineEdit()
        self.api_token.setEchoMode(QLineEdit.Password)
        self.api_token.setPlaceholderText("粘贴 Kaggle API Token（不会保存到配置文件）")
        self.dataset_slug = QLineEdit()
        self.dataset_slug.setPlaceholderText("username/guava-seg-dataset")
        self.kernel_slug = QLineEdit()
        self.kernel_slug.setPlaceholderText("username/sxx-guava-seg")
        self.weights = QLineEdit("yolov8n-seg.pt")

        self.epochs = QSpinBox()
        self.epochs.setRange(1, 10000)
        self.epochs.setValue(100)
        self.image_size = QSpinBox()
        self.image_size.setRange(320, 1280)
        self.image_size.setSingleStep(32)
        self.image_size.setValue(640)
        self.batch = QSpinBox()
        self.batch.setRange(-1, 64)
        self.batch.setValue(-1)
        self.workers = QSpinBox()
        self.workers.setRange(0, 8)
        self.workers.setValue(2)
        self.patience = QSpinBox()
        self.patience.setRange(0, 1000)
        self.patience.setValue(30)

        form.addRow("数据集 YAML", yaml_row)
        form.addRow("Kaggle 用户名", self.username)
        form.addRow("Kaggle API Token", self.api_token)
        form.addRow("私有数据集标识", self.dataset_slug)
        form.addRow("训练任务标识", self.kernel_slug)
        form.addRow("预训练权重", self.weights)
        form.addRow("训练轮数", self.epochs)
        form.addRow("图像尺寸", self.image_size)
        form.addRow("Batch（-1=自动）", self.batch)
        form.addRow("数据加载线程", self.workers)
        form.addRow("早停耐心值", self.patience)
        layout.addLayout(form)

        note = QLabel(
            "开始后会把所选数据集复制并上传到你的 Kaggle 私有数据集，再提交 GPU 训练任务。"
            "请确认图片和标注允许上传到你的 Kaggle 账户。Token 仅在本次运行期间使用，不写入软件配置。"
            "GPU 可用性和免费额度由 Kaggle 账户决定；SXX 不会自动购买或启用付费服务。"
        )
        note.setWordWrap(True)
        note.setStyleSheet("color:#586779;padding:8px;background:#f3f6fa;border-radius:6px;")
        layout.addWidget(note)

        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setPlaceholderText("云端任务状态和训练日志会显示在这里。")
        layout.addWidget(self.log_view, 1)

        buttons = QHBoxLayout()
        self.start_button = QPushButton("上传数据并开始云端训练")
        self.close_button = QPushButton("关闭")
        self.start_button.clicked.connect(self.start_training)
        self.close_button.clicked.connect(self.reject)
        buttons.addWidget(self.start_button)
        buttons.addStretch(1)
        buttons.addWidget(self.close_button)
        layout.addLayout(buttons)

    def _browse_yaml(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择数据集配置", "", "YAML (*.yaml *.yml)"
        )
        if path:
            self.data_yaml.setText(path)

    def start_training(self):
        yaml_path = Path(self.data_yaml.text().strip()).expanduser()
        username = self.username.text().strip()
        token = self.api_token.text().strip()
        dataset_slug = self.dataset_slug.text().strip()
        kernel_slug = self.kernel_slug.text().strip()
        weights = self.weights.text().strip() or "yolov8n-seg.pt"

        if not yaml_path.is_file():
            QMessageBox.warning(self, "数据集无效", "请选择存在的 data.yaml 文件。")
            return
        try:
            KaggleCredentials(username=username, api_token=token).validate()
            request = TrainingRequest(
                dataset_dir=yaml_path.parent,
                data_yaml=yaml_path.name,
                weights=weights,
                epochs=self.epochs.value(),
                image_size=self.image_size.value(),
                batch=self.batch.value(),
                workers=self.workers.value(),
                patience=self.patience.value(),
                private=True,
            )
            request.validate()
            if not dataset_slug.startswith(username + "/") or not kernel_slug.startswith(username + "/"):
                raise ValueError("数据集标识和训练任务标识都必须以 Kaggle 用户名/ 开头。")
            if not dataset_slug.split("/", 1)[1] or not kernel_slug.split("/", 1)[1]:
                raise ValueError("请填写有效的数据集标识和训练任务标识。")
        except Exception as exc:
            QMessageBox.warning(self, "参数检查失败", str(exc))
            return

        answer = QMessageBox.question(
            self,
            "确认上传私有数据集",
            "即将把所选数据集（包含图片和标注）上传到你的 Kaggle 私有数据集，并提交 GPU 训练任务。\n\n"
            "请确认你拥有这些数据的上传权限。是否继续？",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return

        root = app_data_dir()
        work_dir = root / "cloud_jobs" / kernel_slug.split("/", 1)[1]
        output_dir = root / "output" / "cloud_models"
        self.worker = CloudTrainingWorker(
            username=username,
            api_token=token,
            dataset_dir=str(yaml_path.parent),
            data_yaml=yaml_path.name,
            dataset_slug=dataset_slug,
            kernel_slug=kernel_slug,
            weights=weights,
            epochs=self.epochs.value(),
            image_size=self.image_size.value(),
            batch=self.batch.value(),
            workers=self.workers.value(),
            patience=self.patience.value(),
            work_dir=str(work_dir),
            output_dir=str(output_dir),
        )
        self.api_token.clear()
        self.start_button.setEnabled(False)
        self.close_button.setEnabled(False)
        self.log_view.appendPlainText("已确认上传。正在准备 Kaggle 私有数据集……")
        self.worker.log.connect(self.log_view.appendPlainText)
        self.worker.completed.connect(self.training_completed)
        self.worker.failed.connect(self.training_failed)
        self.worker.start()

    def training_completed(self, model_path: str, digest: str):
        self.output_model = model_path
        self.model_sha256 = digest
        self.log_view.appendPlainText(
            f"云端训练完成，模型已下载并通过 SHA-256 校验：\n{model_path}\nSHA-256：{digest}"
        )
        self.start_button.setEnabled(False)
        self.close_button.setEnabled(True)
        self.close_button.setText("完成并关闭")
        QMessageBox.information(self, "云端训练完成", "模型已下载到软件目录 data/output/cloud_models。关闭窗口后将自动加载该权重。")

    def training_failed(self, message: str):
        self.log_view.appendPlainText(f"云端训练失败：{message}")
        self.start_button.setEnabled(True)
        self.close_button.setEnabled(True)
        QMessageBox.critical(self, "云端训练失败", message)

    def reject(self):
        if self.worker is not None and self.worker.isRunning():
            QMessageBox.information(self, "云端任务正在运行", "云端任务尚未结束，请等待完成后再关闭窗口。")
            return
        super().reject()

    def closeEvent(self, event):
        if self.worker is not None and self.worker.isRunning():
            QMessageBox.information(self, "云端任务正在运行", "云端任务尚未结束，请等待完成后再关闭窗口。")
            event.ignore()
            return
        super().closeEvent(event)
