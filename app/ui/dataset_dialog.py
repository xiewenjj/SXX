from __future__ import annotations
from pathlib import Path
from PySide6.QtCore import QThread, Signal
from PySide6.QtWidgets import (QDialog, QVBoxLayout, QHBoxLayout, QPushButton, QLabel,
    QFileDialog, QListWidget, QFormLayout, QDoubleSpinBox, QLineEdit, QPlainTextEdit,
    QMessageBox, QDialogButtonBox)
from tools.convert_labelme import convert_labelme
from app.utils.paths import app_data_dir

class ConvertWorker(QThread):
    completed = Signal(dict)
    failed = Signal(str)
    def __init__(self, sources, output, val_ratio, test_ratio):
        super().__init__(); self.sources=sources; self.output=output
        self.val_ratio=val_ratio; self.test_ratio=test_ratio
    def run(self):
        try:
            result=convert_labelme(self.sources,self.output,self.val_ratio,self.test_ratio)
            self.completed.emit(result)
        except Exception as exc: self.failed.emit(str(exc))

class DatasetConversionDialog(QDialog):
    def __init__(self,parent=None):
        super().__init__(parent); self.setWindowTitle("LabelMe 转 YOLOv8-Seg 数据集"); self.resize(680,560)
        self.worker=None; self.sources=[]
        root=QVBoxLayout(self)
        root.addWidget(QLabel("选择包含 LabelMe JSON 和对应图片的原始数据文件夹。支持多个类别文件夹及其子目录。"))
        row=QHBoxLayout(); self.list=QListWidget(); row.addWidget(self.list,1)
        actions=QVBoxLayout(); add=QPushButton("添加文件夹"); remove=QPushButton("移除选中"); clear=QPushButton("清空")
        for b in (add,remove,clear): actions.addWidget(b)
        actions.addStretch(1); row.addLayout(actions); root.addLayout(row,1)
        add.clicked.connect(self.add_source); remove.clicked.connect(self.remove_source); clear.clicked.connect(self.clear_sources)
        form=QFormLayout()
        self.output=QLineEdit(str(app_data_dir() / "datasets" / "guava"))
        browse=QPushButton("选择…"); browse.clicked.connect(self.choose_output)
        outrow=QHBoxLayout(); outrow.addWidget(self.output,1); outrow.addWidget(browse)
        form.addRow("输出数据集目录",outrow)
        self.val=QDoubleSpinBox(); self.val.setRange(0,80); self.val.setSingleStep(5); self.val.setDecimals(0); self.val.setValue(20); self.val.setSuffix(" %")
        self.test=QDoubleSpinBox(); self.test.setRange(0,80); self.test.setSingleStep(5); self.test.setDecimals(0); self.test.setValue(10); self.test.setSuffix(" %")
        form.addRow("验证集比例",self.val); form.addRow("测试集比例",self.test); root.addLayout(form)
        root.addWidget(QLabel("类别映射：fruit / Healthy → guava；Anthracnose → disease_spot；Scab → scab（独立类别）；sunburn → sunburn；Styler end root → blossom_end_rot。"))
        self.log=QPlainTextEdit(); self.log.setReadOnly(True); root.addWidget(self.log,1)
        buttons=QHBoxLayout(); self.start=QPushButton("生成训练数据集"); self.close_btn=QPushButton("关闭")
        buttons.addWidget(self.start); buttons.addStretch(1); buttons.addWidget(self.close_btn); root.addLayout(buttons)
        self.start.clicked.connect(self.start_convert); self.close_btn.clicked.connect(self.reject)
    def add_source(self):
        folder=QFileDialog.getExistingDirectory(self,"选择原始标注文件夹")
        if folder and folder not in self.sources:
            self.sources.append(folder); self.list.addItem(folder)
    def remove_source(self):
        row=self.list.currentRow()
        if row>=0: self.sources.pop(row); self.list.takeItem(row)
    def clear_sources(self): self.sources=[]; self.list.clear()
    def choose_output(self):
        folder=QFileDialog.getExistingDirectory(self,"选择 YOLO 数据集保存目录")
        if folder:\n            try:\n                Path(folder).resolve().relative_to(app_data_dir().resolve())\n            except ValueError:\n                QMessageBox.warning(self,"保存位置限制","数据集只能保存在软件目录下的 data 文件夹中。")\n                return\n            self.output.setText(folder)
    def start_convert(self):
        if not self.sources:
            QMessageBox.information(self,"提示","请先添加至少一个原始数据文件夹。"); return
        target=self.output.text().strip()
        if not target:
            QMessageBox.information(self,"提示","请选择数据集输出目录。"); return
        if self.val.value()+self.test.value()>=100:
            QMessageBox.warning(self,"比例错误","验证集与测试集比例之和必须小于 100%。"); return
        try:\n            Path(target).resolve().relative_to(app_data_dir().resolve())\n        except ValueError:\n            QMessageBox.warning(self,"保存位置限制","数据集只能保存在软件目录下的 data 文件夹中。")\n            return\n        self.start.setEnabled(False); self.close_btn.setEnabled(True)
        self.log.appendPlainText("开始扫描 JSON、匹配图像并生成 YOLOv8-Seg 标签，请稍候……")
        self.worker=ConvertWorker(self.sources,target,self.val.value()/100.0,self.test.value()/100.0)
        self.worker.completed.connect(self.on_conversion_completed); self.worker.failed.connect(self.error); self.worker.start()
    def on_conversion_completed(self,report):
        self.start.setEnabled(True); self.close_btn.setEnabled(True)
        self.log.appendPlainText("转换完成：")
        for key,value in report.items(): self.log.appendPlainText(f"{key}: {value}")
        self.log.appendPlainText(f"训练配置文件：{Path(self.output.text())/'data.yaml'}")
        if self.isVisible():
            QMessageBox.information(self,"数据集转换完成",f"已生成 {report['images']} 张图像的数据集。\n可在“训练模型”中选择 data.yaml。")
    def error(self,message):
        self.start.setEnabled(True); self.close_btn.setEnabled(True)
        self.log.appendPlainText("转换失败："+message)
        QMessageBox.critical(self,"转换失败",message)
    def reject(self):
        # Closing the window only hides it; conversion continues safely in its worker.
        if self.worker is not None and self.worker.isRunning():
            self.hide()
            return
        super().reject()
    def closeEvent(self,event):
        if self.worker is not None and self.worker.isRunning():
            event.accept()
            self.hide()
            return
        super().closeEvent(event)
