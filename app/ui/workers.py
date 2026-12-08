from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import QThread, Signal

from app.core.engine import GuavaSegmentationEngine
from app.core.evaluation import evaluate_model


def read_image(path: str) -> np.ndarray:
    data = np.fromfile(path, dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"无法读取图像：{path}")
    return image


class DetectionWorker(QThread):
    progress = Signal(int, int, str)
    completed = Signal(list, list)
    failed = Signal(str)

    def __init__(self, engine: GuavaSegmentationEngine, image_paths: list[str], do_preprocess: bool, use_color_correction: bool, suppress_highlights: bool):
        super().__init__()
        self.engine = engine
        self.image_paths = image_paths
        self.do_preprocess = do_preprocess
        self.use_color_correction = use_color_correction
        self.suppress_highlights = suppress_highlights

    def run(self) -> None:
        results = []
        errors = []
        try:
            for index, path in enumerate(self.image_paths, 1):
                self.progress.emit(index, len(self.image_paths), f"正在检测：{Path(path).name}")
                try:
                    image = read_image(path)
                    result = self.engine.predict(
                        image,
                        image_path=path,
                        do_preprocess=self.do_preprocess,
                        use_color_correction=self.use_color_correction,
                        suppress_highlights=self.suppress_highlights,
                    )
                    results.append(result)
                except Exception as exc:
                    errors.append((path, str(exc)))
            self.completed.emit(results, errors)
        except Exception as exc:
            self.failed.emit(str(exc))


class TrainingWorker(QThread):
    log = Signal(str)
    completed = Signal(str)
    failed = Signal(str)

    def __init__(self, data_yaml: str, base_weights: str, epochs: int, image_size: int, device: str):
        super().__init__()
        self.data_yaml = data_yaml
        self.base_weights = base_weights
        self.epochs = epochs
        self.image_size = image_size
        self.device = device

    def run(self) -> None:
        try:
            from ultralytics import YOLO
            from app.utils.paths import default_output_dir

            self.log.emit("正在初始化 YOLOv8-Seg 训练模型……")
            model = YOLO(self.base_weights)

            def on_epoch_end(trainer):
                epoch = int(getattr(trainer, "epoch", 0)) + 1
                total = int(getattr(trainer, "epochs", self.epochs))
                metrics = getattr(trainer, "metrics", {}) or {}
                items = []
                if isinstance(metrics, dict):
                    for key, value in metrics.items():
                        if any(k in key.lower() for k in ("map", "precision", "recall")):
                            try:
                                items.append(f"{key}={float(value):.4f}")
                            except (TypeError, ValueError):
                                continue
                suffix = " | " + ", ".join(items[:4]) if items else ""
                self.log.emit(f"训练进度：{epoch}/{total}{suffix}")

            model.add_callback("on_fit_epoch_end", on_epoch_end)
            run_root = default_output_dir() / "training_runs"
            model.train(
                data=self.data_yaml,
                epochs=self.epochs,
                imgsz=self.image_size,
                project=str(run_root),
                name="guava_yolov8_seg",
                exist_ok=True,
                device=self.device or None,
                # The GUI is frozen with PyInstaller on Windows; zero DataLoader
                # workers avoids child-process re-entry into the packaged GUI.
                workers=0,
                patience=30,
                plots=True,
                fliplr=0.5, flipud=0.25, scale=0.5, hsv_h=0.015, hsv_s=0.7, hsv_v=0.4,
            )
            save_dir = Path(getattr(getattr(model, "trainer", None), "save_dir", run_root / "guava_yolov8_seg"))
            best = save_dir / "weights" / "best.pt"
            if best.exists():
                self.completed.emit(str(best))
            else:
                self.completed.emit(str(save_dir / "weights"))
        except Exception as exc:
            self.failed.emit(str(exc))


class ValidationWorker(QThread):
    completed = Signal(dict)
    failed = Signal(str)

    def __init__(self, engine: GuavaSegmentationEngine, data_yaml: str):
        super().__init__()
        self.engine = engine
        self.data_yaml = data_yaml

    def run(self) -> None:
        try:
            self.completed.emit(evaluate_model(self.engine.model, self.data_yaml, self.engine.image_size, self.engine.device))
        except Exception as exc:
            self.failed.emit(str(exc))
