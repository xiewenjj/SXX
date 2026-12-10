from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtGui import QImage, QPixmap, QAction
from PySide6.QtWidgets import (
    QAbstractItemView, QApplication, QFileDialog, QGroupBox, QHBoxLayout,
    QLabel, QMainWindow, QMessageBox, QProgressBar, QPushButton, QScrollArea,
    QSplitter, QTabWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from app.core.config import grade_settings_from_config, load_config, save_config
from app.core.engine import DetectionResult, GuavaSegmentationEngine
from app.core.reporting import export_csv
from app.ui.dialogs import SettingsDialog, TrainingDialog
from app.ui.cloud_training_dialog import CloudTrainingDialog
from app.ui.dataset_dialog import DatasetConversionDialog
from app.ui.camera_dialog import CameraCaptureDialog
from app.ui.workers import DetectionWorker, ValidationWorker
from app.utils.paths import default_output_dir

IMAGE_FILTER = "图像文件 (*.jpg *.jpeg *.png *.bmp *.tif *.tiff *.webp)"


class ImageView(QScrollArea):
    def __init__(self, title: str, parent=None):
        super().__init__(parent)
        self.setWidgetResizable(True)
        self.setAlignment(Qt.AlignCenter)
        self.label = QLabel(f"{title}\n\n请导入图像并执行检测")
        self.label.setAlignment(Qt.AlignCenter)
        self.label.setMinimumSize(260, 220)
        self.label.setStyleSheet("color:#7c8795; background:#f7f9fc; border:1px dashed #cbd5e1; border-radius:8px;")
        self.setWidget(self.label)
        self._image: QImage | None = None

    def set_cv_image(self, image: np.ndarray | None, is_mask: bool = False):
        if image is None:
            self._image = None
            self.label.setPixmap(QPixmap())
            self.label.setText("暂无图像")
            return
        if image.ndim == 2:
            rgb = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
        else:
            rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        self._image = QImage(rgb.data, w, h, int(rgb.strides[0]), QImage.Format_RGB888).copy()
        self._refresh()

    def _refresh(self):
        if self._image is None:
            return
        available = self.viewport().size()
        pixmap = QPixmap.fromImage(self._image).scaled(available, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.label.setPixmap(pixmap)
        self.label.setText("")
        self.label.resize(pixmap.size())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._refresh()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("番石榴表皮缺陷检测系统 | Guava Surface Defect Inspector")
        self.resize(1480, 900)
        self.setMinimumSize(1120, 720)
        self.config = load_config()
        self.results: list[DetectionResult] = []
        self.image_paths: list[str] = []
        self.worker = None
        self.validation_worker = None
        self.current_result: DetectionResult | None = None
        self.engine = GuavaSegmentationEngine(
            model_path=self.config.get("model_path") or None,
            settings=grade_settings_from_config(self.config),
            confidence=self.config.get("confidence", .25),
            image_size=self.config.get("image_size", 640),
            device=self.config.get("device", ""),
        )
        self._build_ui()
        self._update_model_status()
        self._set_status("系统已启动。请加载训练完成的 YOLOv8-Seg 模型权重（best.pt）。")

    def _build_ui(self):
        self.setStyleSheet("""
            QMainWindow { background:#eef2f6; }
            QWidget { font-family:'Microsoft YaHei UI','Microsoft YaHei',sans-serif; font-size:13px; color:#243244; }
            QGroupBox { font-weight:600; border:1px solid #d5dde7; border-radius:8px; margin-top:10px; padding:10px; background:#ffffff; }
            QGroupBox::title { subcontrol-origin:margin; left:12px; padding:0 5px; }
            QPushButton { background:#ffffff; border:1px solid #cbd5e1; border-radius:6px; padding:8px 13px; min-height:20px; }
            QPushButton:hover { background:#eaf2ff; border-color:#5794e8; }
            QPushButton:disabled { color:#9aa5b1; background:#edf0f3; }
            QTableWidget { background:#ffffff; border:1px solid #d5dde7; border-radius:6px; gridline-color:#edf0f4; selection-background-color:#dceaff; }
            QHeaderView::section { background:#f3f6fa; padding:7px; border:0; border-bottom:1px solid #d5dde7; font-weight:600; }
            QTabWidget::pane { border:1px solid #d5dde7; border-radius:8px; background:#ffffff; }
            QTabBar::tab { background:#e6ebf2; padding:8px 16px; border-top-left-radius:6px; border-top-right-radius:6px; margin-right:3px; }
            QTabBar::tab:selected { background:#ffffff; color:#1764bd; font-weight:600; }
            QProgressBar { border:1px solid #cbd5e1; border-radius:5px; text-align:center; background:#fff; height:17px; }
            QProgressBar::chunk { background:#2878d0; border-radius:4px; }
        """)

        central = QWidget(); root = QVBoxLayout(central); root.setContentsMargins(16, 14, 16, 10); root.setSpacing(10)
        header = QHBoxLayout()
        title_col = QVBoxLayout()
        title = QLabel("番石榴表皮缺陷检测系统")
        title.setStyleSheet("font-size:23px; font-weight:700; color:#183b63;")
        subtitle = QLabel("YOLOv8-Seg 实例分割 · 缺陷面积量化 · 外观品质分级")
        subtitle.setStyleSheet("color:#65758a; font-size:12px;")
        title_col.addWidget(title); title_col.addWidget(subtitle)
        header.addLayout(title_col); header.addStretch(1)
        self.model_status = QLabel("模型：未加载")
        self.model_status.setStyleSheet("padding:7px 12px; background:#fff4df; color:#8b5b00; border:1px solid #f0d49c; border-radius:6px;")
        header.addWidget(self.model_status)
        root.addLayout(header)

        toolbar = QHBoxLayout()
        self.btn_model = QPushButton("加载模型权重")
        self.btn_add = QPushButton("导入图片")
        self.btn_folder = QPushButton("导入文件夹")
        self.btn_camera = QPushButton("相机采集")
        self.btn_run = QPushButton("开始检测")
        self.btn_run.setStyleSheet("background:#176dc2;color:white;border-color:#176dc2;font-weight:600;padding-left:20px;padding-right:20px;")
        self.btn_dataset = QPushButton("生成训练数据集")
        self.btn_train = QPushButton("本地 CPU 训练")
        self.btn_cloud_train = QPushButton("免费云端 GPU 训练")
        self.btn_eval = QPushButton("模型评估")
        self.btn_settings = QPushButton("检测设置")
        self.btn_export = QPushButton("导出检测报告")
        for button in (self.btn_model, self.btn_add, self.btn_folder, self.btn_camera, self.btn_run, self.btn_dataset, self.btn_train, self.btn_cloud_train, self.btn_eval, self.btn_settings, self.btn_export):
            toolbar.addWidget(button)
        toolbar.addStretch(1)
        root.addLayout(toolbar)

        splitter = QSplitter(Qt.Horizontal)
        left_panel = QWidget(); left = QVBoxLayout(left_panel); left.setContentsMargins(0, 0, 0, 0)
        list_group = QGroupBox("待检测图像 / 检测记录")
        list_layout = QVBoxLayout(list_group)
        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["图像名称", "品质等级", "缺陷占比", "状态"])
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setColumnWidth(0, 185); self.table.setColumnWidth(1, 120); self.table.setColumnWidth(2, 100)
        list_layout.addWidget(self.table)
        left.addWidget(list_group, 1)
        self.progress = QProgressBar(); self.progress.setRange(0, 100); self.progress.setValue(0)
        self.progress_label = QLabel("等待检测任务")
        left.addWidget(self.progress_label); left.addWidget(self.progress)
        left_panel.setMinimumWidth(350); splitter.addWidget(left_panel)

        center_panel = QWidget(); center = QVBoxLayout(center_panel); center.setContentsMargins(0, 0, 0, 0)
        self.image_tabs = QTabWidget()
        self.original_view = ImageView("原始图像")
        self.annotated_view = ImageView("检测标注结果")
        self.mask_view = ImageView("缺陷分割掩码")
        self.processed_view = ImageView("预处理图像")
        self.image_tabs.addTab(self.original_view, "原始图像")
        self.image_tabs.addTab(self.annotated_view, "检测结果")
        self.image_tabs.addTab(self.mask_view, "缺陷掩码")
        self.image_tabs.addTab(self.processed_view, "预处理")
        center.addWidget(self.image_tabs)
        splitter.addWidget(center_panel)

        right_panel = QWidget(); right = QVBoxLayout(right_panel); right.setContentsMargins(0, 0, 0, 0)
        summary_group = QGroupBox("检测结果")
        summary = QVBoxLayout(summary_group)
        self.grade_label = QLabel("—")
        self.grade_label.setAlignment(Qt.AlignCenter)
        self.grade_label.setStyleSheet("font-size:25px;font-weight:700;color:#65758a;padding:10px;background:#f3f6fa;border-radius:6px;")
        summary.addWidget(self.grade_label)
        self.ratio_label = QLabel("缺陷面积占比：—")
        self.weighted_label = QLabel("加权缺陷占比：—")
        self.fruit_area_label = QLabel("果皮区域面积：—")
        self.defect_area_label = QLabel("缺陷区域面积：—")
        for label in (self.ratio_label, self.weighted_label, self.fruit_area_label, self.defect_area_label):
            label.setStyleSheet("padding:4px 2px;color:#48576a;")
            summary.addWidget(label)
        right.addWidget(summary_group)

        defect_group = QGroupBox("各类型缺陷量化")
        defect_layout = QVBoxLayout(defect_group)
        self.defect_table = QTableWidget(5, 4)
        self.defect_table.setHorizontalHeaderLabels(["缺陷类型", "面积(px)", "占果皮(%)", "置信度"])
        self.defect_table.setVerticalHeaderLabels(["", "", "", ""])
        self.defect_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.defect_table.horizontalHeader().setStretchLastSection(True)
        self.defect_table.setColumnWidth(0, 105); self.defect_table.setColumnWidth(1, 82); self.defect_table.setColumnWidth(2, 82)
        defect_layout.addWidget(self.defect_table)
        right.addWidget(defect_group)

        info_group = QGroupBox("检测说明")
        info_layout = QVBoxLayout(info_group)
        self.info_text = QLabel("导入图像后点击“开始检测”。系统将定位果实体，分割黑斑、病斑、日烧和花柱端腐病，并计算缺陷占果皮面积比例。")
        self.info_text.setWordWrap(True); self.info_text.setStyleSheet("color:#64748b; line-height:1.4;")
        info_layout.addWidget(self.info_text)
        right.addWidget(info_group)
        right_panel.setMinimumWidth(310); splitter.addWidget(right_panel)
        splitter.setSizes([360, 740, 340])
        root.addWidget(splitter, 1)

        self.status_label = QLabel("就绪")
        self.status_label.setStyleSheet("padding:6px 8px;background:#e2e8f0;color:#526174;border-radius:5px;")
        root.addWidget(self.status_label)
        self.setCentralWidget(central)

        self.btn_model.clicked.connect(self.select_model)
        self.btn_add.clicked.connect(self.add_images)
        self.btn_folder.clicked.connect(self.add_folder)
        self.btn_camera.clicked.connect(self.capture_from_camera)
        self.btn_run.clicked.connect(self.run_detection)
        self.btn_export.clicked.connect(self.export_report)
        self.btn_settings.clicked.connect(self.open_settings)
        self.btn_train.clicked.connect(self.open_training)
        self.btn_cloud_train.clicked.connect(self.open_cloud_training)
        self.btn_dataset.clicked.connect(self.convert_dataset)
        self.btn_eval.clicked.connect(self.run_validation)
        self.table.itemSelectionChanged.connect(self.on_table_selection)

        menu = self.menuBar().addMenu("文件")
        open_action = QAction("导入图片", self); open_action.triggered.connect(self.add_images); menu.addAction(open_action)
        export_action = QAction("导出 CSV 报告", self); export_action.triggered.connect(self.export_report); menu.addAction(export_action)
        menu.addSeparator()
        exit_action = QAction("退出", self); exit_action.triggered.connect(self.close); menu.addAction(exit_action)
        help_menu = self.menuBar().addMenu("帮助")
        about_action = QAction("关于本系统", self); about_action.triggered.connect(self.show_about); help_menu.addAction(about_action)

    def _set_status(self, text: str):
        self.status_label.setText(text)

    def _update_model_status(self):
        if self.engine.is_loaded:
            path = self.engine.model_path.name if self.engine.model_path else "best.pt"
            self.model_status.setText(f"模型：已加载 · {path}")
            self.model_status.setStyleSheet("padding:7px 12px;background:#e5f5eb;color:#16723c;border:1px solid #add9bd;border-radius:6px;")
        else:
            if self.engine.load_error:
                self.model_status.setText("模型：上次权重加载失败")
                self.model_status.setToolTip(self.engine.load_error)
            else:
                self.model_status.setText("模型：未加载")
            self.model_status.setStyleSheet("padding:7px 12px;background:#fff4df;color:#8b5b00;border:1px solid #f0d49c;border-radius:6px;")

    def select_model(self):
        path, _ = QFileDialog.getOpenFileName(self, "选择 YOLOv8-Seg 模型权重", "", "PyTorch 权重 (*.pt);;全部文件 (*.*)")
        if not path:
            return
        try:
            self.engine.load_model(path)
            self.config["model_path"] = path
            save_config(self.config)
            self._update_model_status()
            self._set_status(f"模型加载成功：{path}")
        except Exception as exc:
            QMessageBox.critical(self, "模型加载失败", str(exc))

    def add_images(self):
        paths, _ = QFileDialog.getOpenFileNames(self, "选择番石榴图像", "", IMAGE_FILTER)
        self._add_paths(paths)

    def add_folder(self):
        folder = QFileDialog.getExistingDirectory(self, "选择图像文件夹")
        if not folder:
            return
        extensions = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}
        paths = [str(p) for p in sorted(Path(folder).rglob("*")) if p.is_file() and p.suffix.lower() in extensions]
        self._add_paths(paths)

    def capture_from_camera(self):
        dialog = CameraCaptureDialog(self)
        if dialog.exec() and dialog.saved_path:
            self._add_paths([dialog.saved_path])
            self._set_status(f"已采集并导入图像：{dialog.saved_path}")

    def _add_paths(self, paths: list[str]):
        count = 0
        for path in paths:
            absolute = str(Path(path).resolve())
            if absolute not in self.image_paths:
                self.image_paths.append(absolute); count += 1
                row = self.table.rowCount(); self.table.insertRow(row)
                self.table.setItem(row, 0, QTableWidgetItem(Path(path).name))
                self.table.setItem(row, 1, QTableWidgetItem("待检测"))
                self.table.setItem(row, 2, QTableWidgetItem("—"))
                self.table.setItem(row, 3, QTableWidgetItem("已导入"))
        if count:
            self._set_status(f"已导入 {count} 张图像，当前队列共 {len(self.image_paths)} 张。")
            self.table.selectRow(max(0, self.table.rowCount() - count))
        else:
            self._set_status("没有新增图像。")

    def run_detection(self):
        if not self.image_paths:
            QMessageBox.information(self, "提示", "请先导入一张或多张番石榴图像。")
            return
        if not self.engine.is_loaded:
            QMessageBox.warning(self, "尚未加载模型", "当前没有检测权重。请加载训练完成的 YOLOv8-Seg best.pt，或先通过“训练模型”完成训练。")
            return
        self.btn_run.setEnabled(False)
        self.btn_train.setEnabled(False)
        self.progress.setValue(0)
        self.progress_label.setText("检测任务启动中……")
        self.results = []
        self.worker = DetectionWorker(
            self.engine, self.image_paths,
            bool(self.config.get("preprocess", True)),
            bool(self.config.get("color_correction", True)),
            bool(self.config.get("suppress_highlights", False)),
        )
        self.worker.progress.connect(self.on_progress)
        self.worker.completed.connect(self.on_detection_completed)
        self.worker.failed.connect(self.on_detection_failed)
        self.worker.start()

    def on_progress(self, current: int, total: int, message: str):
        self.progress.setValue(int(current / max(total, 1) * 100))
        self.progress_label.setText(f"{message}（{current}/{total}）")
        self._set_status(message)

    def on_detection_completed(self, results: list, errors: list | None = None):
        errors = errors or []
        self.results = results
        for failed_path, message in errors:
            try:
                failed_row = self.image_paths.index(str(Path(failed_path).resolve()))
                self.table.setItem(failed_row, 3, QTableWidgetItem("失败"))
            except ValueError:
                continue
        output = default_output_dir() / f"检测结果_{datetime.now():%Y%m%d_%H%M%S}"
        if results:
            output.mkdir(parents=True, exist_ok=True)
        for index, result in enumerate(results, 1):
            stem = Path(result.image_path).stem
            self._write_image(output / f"{index:03d}_{stem}_检测结果.jpg", result.annotated)
            self._write_image(output / f"{index:03d}_{stem}_果体掩码.png", result.fruit_mask.astype(np.uint8) * 255)
            self._write_image(output / f"{index:03d}_{stem}_缺陷掩码.png", result.defect_mask.astype(np.uint8) * 255)
            class_files = {
                "black_spot": "黑斑", "disease_spot": "病斑", "scab": "疮痂病",
                "sunburn": "日烧", "blossom_end_rot": "花柱端腐病",
            }
            for class_name, class_mask in result.defect_masks.items():
                self._write_image(output / f"{index:03d}_{stem}_{class_files[class_name]}掩码.png", class_mask.astype(np.uint8) * 255)
            row = self.image_paths.index(str(Path(result.image_path).resolve()))
            self.table.setItem(row, 1, QTableWidgetItem(result.grade.grade_name))
            self.table.setItem(row, 2, QTableWidgetItem(f"{result.grade.raw_defect_percent:.2f}%"))
            self.table.setItem(row, 3, QTableWidgetItem("完成"))
        if results:
            self.table.selectRow(self.image_paths.index(str(Path(results[0].image_path).resolve())))
            self.show_result(results[0])
        self.btn_run.setEnabled(True); self.btn_train.setEnabled(True)
        self.progress.setValue(100)
        self.progress_label.setText(f"处理完成：成功 {len(results)} 张，失败 {len(errors)} 张")
        if results:
            self._set_status(f"批量检测完成。成功 {len(results)} 张，失败 {len(errors)} 张；结果已保存到：{output}")
        else:
            self._set_status(f"本批次未产生有效检测结果，失败 {len(errors)} 张。请检查图像文件或模型权重。")
        if errors:
            details = "\n".join(f"{Path(path).name}：{message}" for path, message in errors[:8])
            QMessageBox.warning(self, "部分图像检测失败", f"成功 {len(results)} 张，失败 {len(errors)} 张。\n\n{details}")

    @staticmethod
    def _write_image(path: Path, image: np.ndarray):
        suffix = path.suffix or ".png"
        ok, encoded = cv2.imencode(suffix, image)
        if ok:
            encoded.tofile(str(path))

    def on_detection_failed(self, message: str):
        self.btn_run.setEnabled(True); self.btn_train.setEnabled(True)
        self.progress_label.setText("检测中断")
        self._set_status(f"检测失败：{message}")
        QMessageBox.critical(self, "检测失败", message)

    def on_table_selection(self):
        row = self.table.currentRow()
        if row < 0:
            return
        selected_path = self.image_paths[row] if row < len(self.image_paths) else ""
        match = next((r for r in self.results if str(Path(r.image_path).resolve()) == selected_path), None)
        if match:
            self.show_result(match)
        else:
            try:
                from app.ui.workers import read_image
                image = read_image(selected_path)
                self.original_view.set_cv_image(image)
                self.annotated_view.set_cv_image(None)
                self.mask_view.set_cv_image(None)
                self.processed_view.set_cv_image(None)
                self.grade_label.setText("待检测")
                self.ratio_label.setText("缺陷面积占比：—")
                self.weighted_label.setText("加权缺陷占比：—")
                self.fruit_area_label.setText("果皮区域面积：—")
                self.defect_area_label.setText("缺陷区域面积：—")
            except Exception as exc:
                self._set_status(str(exc))

    def show_result(self, result: DetectionResult):
        self.current_result = result
        self.original_view.set_cv_image(result.original)
        self.annotated_view.set_cv_image(result.annotated)
        self.mask_view.set_cv_image(result.defect_mask.astype(np.uint8) * 255)
        self.processed_view.set_cv_image(result.processed)
        colors = {0: "#9a5b00", 1: "#187443", 2: "#a96a00", 3: "#b42318"}
        self.grade_label.setText(result.grade.grade_name)
        self.grade_label.setStyleSheet(f"font-size:25px;font-weight:700;color:{colors.get(result.grade.grade, '#9a5b00')};padding:10px;background:#f3f6fa;border-radius:6px;")
        self.ratio_label.setText(f"缺陷面积占比：{result.grade.raw_defect_percent:.3f}%")
        self.weighted_label.setText(f"加权缺陷占比：{result.grade.weighted_defect_percent:.3f}%")
        self.fruit_area_label.setText(f"果皮区域面积：{result.fruit_area:,} px")
        self.defect_area_label.setText(f"缺陷区域面积：{int(result.defect_mask.sum()):,} px")
        names = [("黑斑", "black_spot"), ("病斑", "disease_spot"), ("疮痂病", "scab"), ("日烧", "sunburn"), ("花柱端腐病", "blossom_end_rot")]
        for row, (label, key) in enumerate(names):
            self.defect_table.setItem(row, 0, QTableWidgetItem(label))
            self.defect_table.setItem(row, 1, QTableWidgetItem(f"{result.defect_area_by_class.get(key, 0):,}"))
            percent = result.defect_area_by_class.get(key, 0) / result.fruit_area * 100.0 if result.fruit_area else 0.0
            self.defect_table.setItem(row, 2, QTableWidgetItem(f"{percent:.3f}"))
            self.defect_table.setItem(row, 3, QTableWidgetItem(f"{result.confidence_by_class.get(key, 0.0):.3f}"))
        text = result.grade.conclusion
        if result.warnings:
            text += "\n\n注意：" + "；".join(result.warnings)
        self.info_text.setText(text)

    def export_report(self):
        if not self.results:
            QMessageBox.information(self, "提示", "当前没有检测结果可以导出。")
            return
        folder = str(default_output_dir())
        try:
            path = export_csv(self.results, folder)
            QMessageBox.information(self, "导出完成", f"检测报告已导出：\n{path}")
            self._set_status(f"报告已导出：{path}")
        except Exception as exc:
            QMessageBox.critical(self, "导出失败", str(exc))

    def open_settings(self):
        dialog = SettingsDialog(
            self.engine.settings, self.engine.confidence, self.engine.image_size,
            self.engine.device, self.config.get("preprocess", True), self.config.get("color_correction", True), self.config.get("suppress_highlights", False), self,
        )
        if dialog.exec():
            try:
                values = dialog.values()
                self.engine.settings = values["grade"]
                self.engine.confidence = values["confidence"]
                self.engine.image_size = values["image_size"]
                self.engine.device = values["device"]
                self.config.update({k: v for k, v in values.items() if k != "grade"})
                self.config["grade"] = values["grade"].to_dict()
                save_config(self.config)
                self._set_status("检测参数与品质分级阈值已保存。")
            except Exception as exc:
                QMessageBox.warning(self, "参数错误", str(exc))

    def convert_dataset(self):
        dialog = getattr(self, "_dataset_dialog", None)
        if dialog is None:
            dialog = DatasetConversionDialog(self)
            dialog.setAttribute(Qt.WA_DeleteOnClose, False)
            self._dataset_dialog = dialog
        dialog.show()
        dialog.raise_()
        dialog.activateWindow()

    def open_training(self):
        dialog = TrainingDialog(self.engine.device, self)
        dialog.exec()
        if dialog.output_model and Path(dialog.output_model).exists():
            try:
                self.engine.load_model(dialog.output_model)
                self.config["model_path"] = dialog.output_model
                save_config(self.config)
                self._update_model_status()
                QMessageBox.information(self, "训练完成", f"已自动加载训练权重：\n{dialog.output_model}")
            except Exception as exc:
                QMessageBox.warning(self, "模型加载提示", f"训练结束，但加载权重失败：{exc}")

    def open_cloud_training(self):
        dialog = CloudTrainingDialog(self)
        dialog.exec()
        if dialog.output_model and Path(dialog.output_model).is_file():
            try:
                self.engine.load_model(dialog.output_model)
                self.config["model_path"] = dialog.output_model
                save_config(self.config)
                self._update_model_status()
                QMessageBox.information(
                    self, "云端模型已加载",
                    f"已自动加载 Kaggle 训练完成的模型：\\n{dialog.output_model}\\n\\nSHA-256：{dialog.model_sha256}",
                )
                self._set_status(f"已加载云端训练模型：{dialog.output_model}")
            except Exception as exc:
                QMessageBox.warning(self, "模型加载提示", f"训练完成，但自动加载模型失败：{exc}")

    def run_validation(self):
        if not self.engine.is_loaded:
            QMessageBox.warning(self, "提示", "请先加载模型权重。")
            return
        data_yaml, _ = QFileDialog.getOpenFileName(self, "选择测试数据集 YAML", "", "YAML (*.yaml *.yml)")
        if not data_yaml:
            return
        self.btn_eval.setEnabled(False)
        self._set_status("正在执行模型验证，计算 Precision、Recall、mAP、IoU、Dice 与推理速度……")
        self.validation_worker = ValidationWorker(self.engine, data_yaml)
        self.validation_worker.completed.connect(self.on_validation_completed)
        self.validation_worker.failed.connect(self.on_validation_failed)
        self.validation_worker.start()

    def on_validation_completed(self, metrics: dict):
        self.btn_eval.setEnabled(True)
        if not metrics:
            QMessageBox.information(self, "模型评估", "验证完成，但当前未返回可读取指标。")
            return
        lines = [f"验证数据划分：{metrics.get('split', 'val')}"]
        for group_key, group_name in (("box", "检测框指标"), ("seg", "实例分割指标")):
            group = metrics.get(group_key, {})
            if group:
                lines.append(f"\n[{group_name}]")
                for key, value in group.items():
                    label = {"precision": "Precision", "recall": "Recall", "mAP50": "mAP@0.5", "mAP50_95": "mAP@0.5:0.95"}.get(key, key)
                    lines.append(f"{label}：{float(value):.4f}")
        pixel = metrics.get("pixel_metrics", {})
        overall = pixel.get("overall", {})
        if overall:
            lines.append("\n[像素级分割指标]")
            for key in ("precision", "recall", "IoU", "Dice"):
                if key in overall:
                    lines.append(f"{key}：{float(overall[key]):.4f}")
        speed = metrics.get("speed", {})
        if speed:
            lines.append("\n[推理速度]")
            lines.append(f"平均单张推理耗时：{float(speed.get('average_inference_ms_per_image', 0)):.2f} ms")
            lines.append(f"平均处理速度：{float(speed.get('images_per_second', 0)):.2f} 张/秒")
            lines.append(f"参与统计图像：{int(speed.get('evaluated_images', 0))} 张")
        per_class = pixel.get("per_class", {})
        if per_class:
            lines.append("\n[各类别 IoU / Dice]")
            class_label = {"guava": "番石榴", "black_spot": "黑斑", "disease_spot": "病斑", "scab": "疮痂病", "sunburn": "日烧", "blossom_end_rot": "花柱端腐病"}
            for name, values in per_class.items():
                lines.append(f"{class_label.get(name, name)}：IoU {float(values.get('IoU', 0)):.4f} / Dice {float(values.get('Dice', 0)):.4f}")
        output = default_output_dir() / f"模型评估_{datetime.now():%Y%m%d_%H%M%S}.json"
        output.write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
        QMessageBox.information(self, "模型评估完成", "\n".join(lines) + f"\n\n详细结果：{output}")
        self._set_status("模型验证完成。")

    def on_validation_failed(self, message: str):
        self.btn_eval.setEnabled(True)
        QMessageBox.critical(self, "模型评估失败", message)
        self._set_status(f"模型评估失败：{message}")

    def show_about(self):
        QMessageBox.about(self, "关于本系统", "番石榴表皮缺陷检测系统 1.0.0\n\n基于 Python、OpenCV、PyTorch 与 Ultralytics YOLOv8-Seg。\n用于番石榴果体定位、表皮缺陷实例分割、面积量化与品质分级。\n\n检测准确率取决于训练数据、标注质量、模型权重与采集条件。")
    def closeEvent(self, event):
        active = []
        for worker in (self.worker, self.validation_worker):
            if worker is not None and worker.isRunning():
                active.append(worker)
        if active:
            QMessageBox.information(self, "任务正在运行", "检测或模型评估任务尚未结束。请等待任务完成后再退出软件。")
            event.ignore()
            return
        super().closeEvent(event)

