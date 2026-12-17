from __future__ import annotations

import argparse
import json
import os
import sys
import traceback
from pathlib import Path


def app_root() -> Path:
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent.parent
    return Path(__file__).resolve().parents[1]


def configure_portable_paths() -> None:
    data = app_root() / "data"
    data.mkdir(parents=True, exist_ok=True)
    os.environ["YOLO_CONFIG_DIR"] = str(data / "ultralytics")
    os.environ["TORCH_HOME"] = str(data / "torch")
    os.environ.setdefault("OMP_NUM_THREADS", "4")
    os.environ.setdefault("MKL_NUM_THREADS", "4")


def command_gui(args: argparse.Namespace) -> int:
    configure_portable_paths()
    if sys.platform == "win32":
        try:
            import ctypes
            console = ctypes.windll.kernel32.GetConsoleWindow()
            if console:
                ctypes.windll.user32.ShowWindow(console, 0)
        except Exception:
            pass
    # Explicit imports keep PyInstaller from omitting GUI modules.
    from app.ui.camera_dialog import CameraCaptureDialog  # noqa: F401
    from app.ui.cloud_training_dialog import CloudTrainingDialog  # noqa: F401
    from app.ui.dataset_dialog import DatasetConversionDialog  # noqa: F401
    from app.ui.dialogs import SettingsDialog, TrainingDialog  # noqa: F401
    from app.ui.main_window import MainWindow  # noqa: F401
    from app.ui.workers import DetectionWorker, ValidationWorker  # noqa: F401
    from app.main import main as run_gui
    return int(run_gui())


def command_convert(args: argparse.Namespace) -> int:
    from tools.convert_labelme import convert_labelme
    report = convert_labelme(args.sources, args.output, args.val_ratio, args.test_ratio, args.seed)
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    print("DATA_YAML=" + str(Path(args.output) / "data.yaml"), flush=True)
    return 0


def command_train(args: argparse.Namespace) -> int:
    configure_portable_paths()
    import torch
    from ultralytics import YOLO

    weights = Path(args.weights)
    if args.weights == "yolov8n-seg.pt" and not weights.exists():
        weights = app_root() / "data" / "models" / "yolov8n-seg.pt"
        weights.parent.mkdir(parents=True, exist_ok=True)
        print(f"预训练权重将保存在软件目录：{weights}", flush=True)
    if args.device == "cpu":
        train_device = "cpu"
    elif args.device == "0":
        if not torch.cuda.is_available():
            raise RuntimeError("已选择 NVIDIA GPU，但当前电脑/构建环境未检测到 CUDA。请选择自动或 CPU。")
        train_device = 0
    else:
        train_device = 0 if torch.cuda.is_available() else "cpu"
    use_amp = bool(torch.cuda.is_available() and train_device != "cpu")
    print(f"训练设备：{'NVIDIA GPU' if use_amp else 'CPU'}；AMP：{use_amp}", flush=True)
    model = YOLO(str(weights))

    def epoch_end(trainer):
        epoch = int(getattr(trainer, "epoch", 0)) + 1
        total = int(getattr(trainer, "epochs", args.epochs))
        metrics = getattr(trainer, "metrics", {}) or {}
        values = []
        if isinstance(metrics, dict):
            for key, value in metrics.items():
                if any(k in key.lower() for k in ("map", "precision", "recall")):
                    try:
                        values.append(f"{key}={float(value):.4f}")
                    except (TypeError, ValueError):
                        pass
        print(f"训练进度：{epoch}/{total}" + ((" | " + ", ".join(values[:4])) if values else ""), flush=True)

    def batch_end(trainer):
        index = int(getattr(trainer, "batch_i", 0)) + 1
        total = int(getattr(trainer, "nb", 0) or 0)
        if index == 1 or index % 10 == 0 or (total and index >= total):
            epoch = int(getattr(trainer, "epoch", 0)) + 1
            print(f"当前进度：第 {epoch}/{args.epochs} 轮，批次 {index}/{total or '?'}", flush=True)

    model.add_callback("on_fit_epoch_end", epoch_end)
    model.add_callback("on_train_batch_end", batch_end)
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    batch_size = -1 if str(args.batch) == "-1" else int(args.batch)
    model.train(
        data=str(Path(args.data).resolve()), epochs=args.epochs, imgsz=args.imgsz,
        batch=batch_size, device=train_device, workers=args.workers,
        project=str(output), name="guava_yolov8_seg", exist_ok=True,
        cache=False, amp=use_amp, patience=30, plots=True,
        fliplr=0.5, flipud=0.25, scale=0.5, hsv_h=0.015, hsv_s=0.7, hsv_v=0.4,
    )
    save_dir = Path(model.trainer.save_dir)
    best = save_dir / "weights" / "best.pt"
    if not best.is_file():
        raise FileNotFoundError(f"训练结束但未生成 best.pt：{best}")
    print("BEST_MODEL=" + str(best), flush=True)
    return 0

def command_cloud_train(args: argparse.Namespace) -> int:
    configure_portable_paths()
    from app.cloud.kaggle_backend import KaggleCli, KaggleCredentials, TrainingRequest
    data_yaml = Path(args.data).expanduser().resolve()
    if not data_yaml.is_file():
        raise FileNotFoundError(f"找不到数据集配置：{data_yaml}")
    credentials = KaggleCredentials(username=args.username, api_token=os.environ.get("KAGGLE_API_TOKEN", ""))
    request = TrainingRequest(
        dataset_dir=data_yaml.parent, data_yaml=data_yaml.name, weights=args.weights,
        epochs=args.epochs, image_size=args.imgsz, batch=args.batch,
        workers=args.workers, patience=args.patience, private=True,
    )
    client = KaggleCli(credentials)
    def report_status(value: str) -> None:
        print(value.strip(), flush=True)
    model_path, digest = client.submit_training_job(
        request=request, dataset_slug=args.dataset_slug, kernel_slug=args.kernel_slug,
        work_dir=Path(args.work_dir).resolve(), output_dir=Path(args.output).resolve(),
        on_update=report_status,
    )
    print("BEST_MODEL=" + str(model_path), flush=True)
    print("SHA256=" + digest, flush=True)
    return 0

def command_export(args: argparse.Namespace) -> int:
    configure_portable_paths()
    from tools.export_onnx import export_model
    output = Path(args.output).resolve()
    result = export_model(Path(args.weights).resolve(), output, args.imgsz, args.device, args.opset)
    print("ONNX=" + str(result), flush=True)
    print("METADATA=" + str(result.with_suffix(result.suffix + ".json")), flush=True)
    return 0


def command_evaluate(args: argparse.Namespace) -> int:
    configure_portable_paths()
    from ultralytics import YOLO
    from app.core.evaluation import evaluate_model
    model = YOLO(str(Path(args.weights).resolve()), task="segment")
    metrics = evaluate_model(model, args.data, image_size=args.imgsz, device=args.device)
    output = Path(args.output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(metrics, ensure_ascii=False, indent=2), flush=True)
    print("METRICS_FILE=" + str(output), flush=True)
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="SXX Python training / dataset / evaluation bridge")
    sub = parser.add_subparsers(dest="command", required=True)

    gui = sub.add_parser("gui", help="Open the original full-feature Python desktop workbench")
    gui.set_defaults(func=command_gui)

    convert = sub.add_parser("convert", help="LabelMe to YOLOv8-Seg")
    convert.add_argument("--sources", nargs="+", required=True)
    convert.add_argument("--output", required=True)
    convert.add_argument("--val-ratio", type=float, default=0.2)
    convert.add_argument("--test-ratio", type=float, default=0.1)
    convert.add_argument("--seed", type=int, default=42)
    convert.set_defaults(func=command_convert)

    train = sub.add_parser("train", help="Train YOLOv8-Seg")
    train.add_argument("--data", required=True)
    train.add_argument("--weights", default="yolov8n-seg.pt")
    train.add_argument("--epochs", type=int, default=100)
    train.add_argument("--imgsz", type=int, default=640)
    train.add_argument("--batch", default="-1")
    train.add_argument("--device", default="")
    train.add_argument("--workers", type=int, default=2)
    train.add_argument("--output", default="")
    train.set_defaults(func=command_train)

    cloud = sub.add_parser("cloud-train", help="Train YOLOv8-Seg on free Kaggle GPU")
    cloud.add_argument("--data", required=True)
    cloud.add_argument("--username", required=True)
    cloud.add_argument("--dataset-slug", required=True)
    cloud.add_argument("--kernel-slug", required=True)
    cloud.add_argument("--weights", default="yolov8n-seg.pt")
    cloud.add_argument("--epochs", type=int, default=100)
    cloud.add_argument("--imgsz", type=int, default=640)
    cloud.add_argument("--batch", type=int, default=-1)
    cloud.add_argument("--workers", type=int, default=2)
    cloud.add_argument("--patience", type=int, default=30)
    cloud.add_argument("--work-dir", required=True)
    cloud.add_argument("--output", required=True)
    cloud.set_defaults(func=command_cloud_train)
    export = sub.add_parser("export", help="Export trained weights to ONNX")
    export.add_argument("--weights", required=True)
    export.add_argument("--output", required=True)
    export.add_argument("--imgsz", type=int, default=640)
    export.add_argument("--device", default="cpu")
    export.add_argument("--opset", type=int, default=17)
    export.set_defaults(func=command_export)

    evaluate = sub.add_parser("evaluate", help="Evaluate YOLOv8-Seg")
    evaluate.add_argument("--weights", required=True)
    evaluate.add_argument("--data", required=True)
    evaluate.add_argument("--imgsz", type=int, default=640)
    evaluate.add_argument("--device", default="")
    evaluate.add_argument("--output", required=True)
    evaluate.set_defaults(func=command_evaluate)
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        if args.command == "train" and not args.output:
            args.output = str(app_root() / "data" / "output" / "training_runs")
        return int(args.func(args))
    except Exception as exc:
        print(f"操作失败：{exc}", file=sys.stderr, flush=True)
        traceback.print_exc()
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
