from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml
from ultralytics import YOLO

CLASS_NAMES = ["guava", "black_spot", "disease_spot", "sunburn", "blossom_end_rot"]


def resolve_images(data: dict, yaml_path: Path, split: str | None = None) -> list[Path]:
    root = Path(data.get("path", yaml_path.parent))
    if not root.is_absolute():
        root = (yaml_path.parent / root).resolve()
    value = data.get(split) if split else (data.get("test") or data.get("val"))
    if isinstance(value, list):
        entries = value
    else:
        entries = [value]
    images: list[Path] = []
    for entry in entries:
        if not entry:
            continue
        item = Path(entry)
        item = item if item.is_absolute() else (root / item)
        if item.is_file() and item.suffix.lower() == ".txt":
            for line in item.read_text(encoding="utf-8").splitlines():
                line = line.strip()
                if line:
                    p = Path(line)
                    images.append(p if p.is_absolute() else (item.parent / p).resolve())
        elif item.is_dir():
            images.extend(p for p in item.rglob("*") if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"})
        elif item.is_file():
            images.append(item)
    return sorted(set(p.resolve() for p in images if p.exists()))


def ground_truth_masks(label_path: Path, width: int, height: int) -> list[np.ndarray]:
    masks = [np.zeros((height, width), np.uint8) for _ in CLASS_NAMES]
    if not label_path.exists():
        return masks
    for line in label_path.read_text(encoding="utf-8").splitlines():
        parts = line.strip().split()
        if len(parts) < 7:
            continue
        cid = int(float(parts[0]))
        if not 0 <= cid < len(masks):
            continue
        coords = np.array([float(x) for x in parts[1:]], dtype=np.float32)
        if len(coords) % 2:
            continue
        points = coords.reshape(-1, 2)
        points[:, 0] *= width
        points[:, 1] *= height
        polygon = np.round(points).astype(np.int32)
        cv2.fillPoly(masks[cid], [polygon], 1)
    return masks


def main():
    parser = argparse.ArgumentParser(description="评估 YOLOv8-Seg 模型：mAP 与像素级 IoU/Dice")
    parser.add_argument("--weights", required=True)
    parser.add_argument("--data", required=True)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--device", default="")
    parser.add_argument("--output", default="model_metrics.json")
    args = parser.parse_args()
    yaml_path = Path(args.data).resolve()
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    model = YOLO(args.weights)
    test_images = resolve_images(data, yaml_path, "test") if data.get("test") else []
    split = "test" if test_images else "val"
    images = test_images if test_images else resolve_images(data, yaml_path, "val")
    if not images:
        raise RuntimeError(f"数据集的 {split} 划分没有图像，请检查 data.yaml。")
    val_metrics = model.val(data=str(yaml_path), imgsz=args.imgsz, device=args.device or None, split=split, verbose=False)
    metrics = {}
    for prefix in ("box", "seg"):
        item = getattr(val_metrics, prefix, None)
        if item is not None:
            for key, attr in (("precision", "mp"), ("recall", "mr"), ("mAP50", "map50"), ("mAP50_95", "map")):
                val = getattr(item, attr, None)
                if val is not None:
                    metrics[f"{prefix}_{key}"] = float(val)

    totals = {i: {"tp": 0, "fp": 0, "fn": 0} for i in range(len(CLASS_NAMES))}
    for image_path in images:
        image = cv2.imdecode(np.fromfile(str(image_path), dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        height, width = image.shape[:2]
        # Standard YOLO directory layout: images/<split>/x.jpg -> labels/<split>/x.txt
        label_path = image_path.parent.parent.parent / "labels" / image_path.parent.name / (image_path.stem + ".txt")
        truth = ground_truth_masks(label_path, width, height)
        pred = [np.zeros((height, width), np.uint8) for _ in CLASS_NAMES]
        result = model.predict(source=image, imgsz=args.imgsz, device=args.device or None, verbose=False)[0]
        if result.masks is not None and result.boxes is not None:
            data_masks = result.masks.data.cpu().numpy()
            class_ids = result.boxes.cls.cpu().numpy().astype(int)
            names = model.names
            for mask, cid in zip(data_masks, class_ids):
                if 0 <= cid < len(pred):
                    resized = cv2.resize(mask.astype(np.uint8), (width, height), interpolation=cv2.INTER_NEAREST)
                    pred[cid] |= (resized > 0).astype(np.uint8)
        for cid in range(len(CLASS_NAMES)):
            p, t = pred[cid].astype(bool), truth[cid].astype(bool)
            totals[cid]["tp"] += int(np.logical_and(p, t).sum())
            totals[cid]["fp"] += int(np.logical_and(p, ~t).sum())
            totals[cid]["fn"] += int(np.logical_and(~p, t).sum())

    pixel_metrics = {}
    for cid, name in enumerate(CLASS_NAMES):
        tp, fp, fn = totals[cid]["tp"], totals[cid]["fp"], totals[cid]["fn"]
        precision = tp / (tp + fp) if tp + fp else 0.0
        recall = tp / (tp + fn) if tp + fn else 0.0
        iou = tp / (tp + fp + fn) if tp + fp + fn else 0.0
        dice = 2 * tp / (2 * tp + fp + fn) if 2 * tp + fp + fn else 0.0
        pixel_metrics[name] = {"precision": precision, "recall": recall, "IoU": iou, "Dice": dice}
    metrics["pixel_metrics"] = pixel_metrics
    metrics["evaluated_images"] = len(images)
    Path(args.output).write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(metrics, ensure_ascii=False, indent=2))
    print(f"评估结果已保存：{Path(args.output).resolve()}")


if __name__ == "__main__":
    main()
