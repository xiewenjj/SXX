from __future__ import annotations

from pathlib import Path
import os
import shutil
import sys
import traceback

import cv2
import numpy as np
from PySide6.QtCore import QThread, Signal

from app.core.engine import GuavaSegmentationEngine
from app.core.evaluation import evaluate_model
# Set portable cache paths before Ultralytics/PyTorch are imported.
from app.utils.paths import app_data_dir, bundle_dir, default_output_dir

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
        # PyInstaller --windowed may expose None for stdout/stderr. Ultralytics
        # and dependencies can call write() during model initialization.
        old_stdout, old_stderr = sys.stdout, sys.stderr
        stdout_guard = open(os.devnull, "w", encoding="utf-8") if old_stdout is None else None
        stderr_guard = open(os.devnull, "w", encoding="utf-8") if old_stderr is None else None
        if stdout_guard is not None:
            sys.stdout = stdout_guard
        if stderr_guard is not None:
            sys.stderr = stderr_guard
        try:
            from app.utils.paths import bundle_dir, default_output_dir
            self.log.emit("步骤 1/4：检查本地训练字体……")
            font_ready = _prepare_ultralytics_font(self.log)
            self.log.emit("步骤 2/4：加载 Ultralytics 训练组件（首次启动可能需要几十秒）……")
            import torch
            thread_limit = max(1, min(4, os.cpu_count() or 4))
            torch.set_num_threads(thread_limit)
            try:
                torch.set_num_interop_threads(2)
            except RuntimeError:
                pass
            requested_device = self.device.strip().lower()
            if requested_device not in ("", "cpu") and not torch.cuda.is_available():
                raise RuntimeError("当前轻量版本地运行环境不包含 CUDA 训练运行时。请在主界面选择“免费云端 GPU (Kaggle)”进行 NVIDIA GPU 训练，或选择 CPU 本地训练。")
            use_cuda = torch.cuda.is_available() and requested_device != "cpu"
            if use_cuda:
                train_device = self.device.strip() or "0"
                train_batch = -1  # Ultralytics auto-selects a safe batch from available VRAM.
                train_workers = 2
                gpu_name = torch.cuda.get_device_name(0)
                self.log.emit(f"已启用 NVIDIA CUDA：{gpu_name}；批量大小自动适配显存；数据加载线程 {train_workers}。")
            else:
                train_device = "cpu"
                train_batch = 2
                train_workers = 0
                self.log.emit(f"未检测到可用 CUDA，使用 CPU；CPU线程 {thread_limit}；训练批量 {train_batch}。")
            from ultralytics import YOLO
            weights = Path(self.base_weights).expanduser()
            if not weights.is_absolute() and not weights.is_file():
                bundled_weights = bundle_dir() / weights.name
                if bundled_weights.is_file():
                    weights = bundled_weights
            if not weights.is_file() and not weights.is_absolute():
                self.log.emit(f"本地未找到权重 {weights.name}，将尝试联网下载……")
            elif weights.is_file():
                self.log.emit(f"已找到本地预训练权重：{weights}（{weights.stat().st_size / 1024 / 1024:.1f} MB）")
            self.log.emit("步骤 3/4：初始化 YOLOv8-Seg 模型，请稍候……")
            model = YOLO(str(weights), task="segment")
            self.log.emit("步骤 4/4：模型初始化完成，正在准备数据集并启动训练……")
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
            def on_train_batch_end(trainer):
                batch_index = int(getattr(trainer, "batch_i", 0)) + 1
                batch_total = int(getattr(trainer, "nb", 0) or 0)
                if batch_index == 1 or batch_index % 10 == 0 or (batch_total and batch_index >= batch_total):
                    epoch = int(getattr(trainer, "epoch", 0)) + 1
                    total_epochs = int(getattr(trainer, "epochs", self.epochs))
                    self.log.emit(f"当前进度：第 {epoch}/{total_epochs} 轮，批次 {batch_index}/{batch_total or '?'}")
            model.add_callback("on_train_batch_end", on_train_batch_end)
            run_root = default_output_dir() / "training_runs"
            model.train(data=self.data_yaml, epochs=self.epochs, imgsz=self.image_size,
                project=str(run_root), name="guava_yolov8_seg", exist_ok=True,
                device=train_device, batch=train_batch, workers=train_workers, cache=False, amp=use_cuda, patience=30, plots=font_ready,
                fliplr=0.5, flipud=0.25, scale=0.5, hsv_h=0.015, hsv_s=0.7, hsv_v=0.4)
            save_dir = Path(getattr(getattr(model, "trainer", None), "save_dir", run_root / "guava_yolov8_seg"))
            best = save_dir / "weights" / "best.pt"
            if not best.is_file():
                raise FileNotFoundError(f"训练结束但没有生成 best.pt：{best}")
            self.completed.emit(str(best))
        except Exception as exc:
            detail = traceback.format_exc()
            try:
                from app.utils.paths import default_output_dir
                log_path = default_output_dir() / "training_error.log"
                log_path.parent.mkdir(parents=True, exist_ok=True)
                log_path.write_text(detail, encoding="utf-8")
                message = f"{exc}\n详细错误日志：{log_path}"
            except Exception:
                message = f"{exc}\n{detail}"
            self.failed.emit(message)
        finally:
            if stdout_guard is not None:
                sys.stdout = old_stdout
                stdout_guard.close()
            if stderr_guard is not None:
                sys.stderr = old_stderr
                stderr_guard.close()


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


class CloudTrainingWorker(QThread):
    log = Signal(str)
    completed = Signal(str, str)
    failed = Signal(str)

    def __init__(self, username: str, api_token: str, dataset_dir: str, data_yaml: str,
                 dataset_slug: str, kernel_slug: str, weights: str, epochs: int,
                 image_size: int, batch: int, workers: int, patience: int,
                 work_dir: str, output_dir: str):
        super().__init__()
        self.username = username
        self.api_token = api_token
        self.dataset_dir = dataset_dir
        self.data_yaml = data_yaml
        self.dataset_slug = dataset_slug
        self.kernel_slug = kernel_slug
        self.weights = weights
        self.epochs = epochs
        self.image_size = image_size
        self.batch = batch
        self.workers = workers
        self.patience = patience
        self.work_dir = work_dir
        self.output_dir = output_dir

    def run(self) -> None:
        try:
            from app.cloud.kaggle_backend import KaggleCli, KaggleCredentials, TrainingRequest
            request = TrainingRequest(
                dataset_dir=Path(self.dataset_dir),
                data_yaml=self.data_yaml,
                weights=self.weights,
                epochs=self.epochs,
                image_size=self.image_size,
                batch=self.batch,
                workers=self.workers,
                patience=self.patience,
                private=True,
            )
            client = KaggleCli(KaggleCredentials(username=self.username, api_token=self.api_token))
            model_path, digest = client.submit_training_job(
                request=request,
                dataset_slug=self.dataset_slug,
                kernel_slug=self.kernel_slug,
                work_dir=Path(self.work_dir),
                output_dir=Path(self.output_dir),
                on_update=lambda value: self.log.emit(value.strip()),
            )
            self.completed.emit(str(model_path), digest)
        except Exception as exc:
            self.failed.emit(str(exc))
