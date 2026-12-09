from __future__ import annotations

from pathlib import Path
import os
import shutil

import cv2
import numpy as np
from PySide6.QtCore import QThread, Signal

from app.core.engine import GuavaSegmentationEngine
from app.core.evaluation import evaluate_model

def _prepare_ultralytics_font(log) -> bool:
    """Seed Ultralytics Arial.ttf locally to avoid unreliable asset downloads."""
    try:
        from ultralytics.utils import USER_CONFIG_DIR
        target = Path(USER_CONFIG_DIR) / "Arial.ttf"
        if target.is_file() and target.stat().st_size > 10000:
            return True
        windir = Path(os.environ.get("WINDIR", "C:/Windows"))
        candidates = [windir / "Fonts" / "arial.ttf", windir / "Fonts" / "Arial.ttf", windir / "Fonts" / "calibri.ttf"]
        for candidate in candidates:
            if candidate.is_file() and candidate.stat().st_size > 10000:
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(candidate, target)
                log.emit(f"已使用本机字体：{candidate.name}，跳过在线下载 Arial.ttf。")
                return True
        from matplotlib import font_manager
        for item in font_manager.fontManager.ttflist:
            candidate = Path(item.fname)
            if candidate.is_file() and candidate.stat().st_size > 10000:
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(candidate, target)
                log.emit(f"本机没有 Arial，已使用本地字体：{candidate.name}。")
                return True
    except Exception as exc:
        log.emit(f"本地字体准备失败：{exc}")
    return False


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
            from app.utils.paths import default_output_dir

            self.log.emit("正在检查训练字体，避免从网络下载 Arial.ttf……")
            font_ready = _prepare_ultralytics_font(self.log)
            from ultralytics import YOLO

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
                plots=font_ready,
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
