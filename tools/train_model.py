from __future__ import annotations

import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description="训练番石榴表皮缺陷 YOLOv8-Seg 实例分割模型")
    parser.add_argument("--data", required=True, help="YOLO 数据集 data.yaml")
    parser.add_argument("--weights", default="yolov8n-seg.pt", help="预训练分割权重或模型配置")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", default="-1", help="批量大小；-1 表示自动")
    parser.add_argument("--device", default="", help="留空自动选择；CPU 可填写 cpu；GPU 可填写 0")
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--project", default="runs/segment")
    parser.add_argument("--name", default="guava_yolov8_seg")
    args = parser.parse_args()
    if not Path(args.data).is_file():
        parser.error(f"找不到数据集配置：{args.data}")
    from ultralytics import YOLO
    model = YOLO(args.weights)
    model.train(
        data=args.data, epochs=args.epochs, imgsz=args.imgsz,
        batch=args.batch, device=args.device or None, workers=args.workers,
        project=args.project, name=args.name, patience=30, plots=True,
        fliplr=0.5, flipud=0.25, scale=0.5, hsv_h=0.015, hsv_s=0.7, hsv_v=0.4,
    )
    save_dir = Path(model.trainer.save_dir)
    best = save_dir / "weights" / "best.pt"
    print(f"训练结束。最佳权重：{best}")


if __name__ == "__main__":
    main()
