from __future__ import annotations

import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

from .engine import canonical_class

CLASS_ORDER = ["guava", "disease_spot", "scab", "sunburn", "blossom_end_rot", "black_spot"]


def _resolve_images(data: dict[str, Any], yaml_path: Path, split: str) -> list[Path]:
    root = Path(data.get("path", yaml_path.parent))
    if not root.is_absolute():
        root = (yaml_path.parent / root).resolve()
    value = data.get(split) or data.get("val")
    entries = value if isinstance(value, list) else [value]
    images: list[Path] = []
    for entry in entries:
        if not entry:
            continue
        item = Path(entry)
        item = item if item.is_absolute() else root / item
        if item.is_file() and item.suffix.lower() == ".txt":
            for line in item.read_text(encoding="utf-8").splitlines():
                raw = line.strip()
                if raw:
                    p = Path(raw)
                    images.append(p if p.is_absolute() else (item.parent / p).resolve())
        elif item.is_dir():
            images.extend(p for p in item.rglob("*") if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"})
        elif item.is_file():
            images.append(item)
    return sorted({p.resolve() for p in images if p.exists()})


def _truth_masks(label_path: Path, width: int, height: int) -> list[np.ndarray]:
    masks = [np.zeros((height, width), np.uint8) for _ in CLASS_ORDER]
    if not label_path.exists():
        return masks
    for line in label_path.read_text(encoding="utf-8").splitlines():
        tokens = line.strip().split()
        if len(tokens) < 7:
            continue
        try:
            class_index = int(float(tokens[0]))
            coords = np.asarray([float(v) for v in tokens[1:]], dtype=np.float32)
        except ValueError:
            continue
        if not 0 <= class_index < len(masks) or len(coords) < 6 or len(coords) % 2:
            continue
        points = coords.reshape(-1, 2)
        points[:, 0] *= width
        points[:, 1] *= height
        cv2.fillPoly(masks[class_index], [np.round(points).astype(np.int32)], 1)
    return masks


def evaluate_model(model: Any, data_yaml: str | Path, image_size: int = 640, device: str = "") -> dict[str, Any]:
    """Return box/mask mAP, pixel precision/recall/IoU/Dice and inference speed."""
    yaml_path = Path(data_yaml).resolve()
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
    test_images = _resolve_images(data, yaml_path, "test") if data.get("test") else []
    split = "test" if test_images else "val"
    images = test_images if test_images else _resolve_images(data, yaml_path, "val")
    if not images:
        raise RuntimeError(f"数据集的 {split} 划分没有找到图像，请检查 data.yaml 中的路径。")
    # Use the same held-out split for mAP and the pixel-level IoU/Dice pass.
    val = model.val(data=str(yaml_path), imgsz=image_size, device=device or None, split=split, verbose=False)
    output: dict[str, Any] = {"split": split}
    for prefix in ("box", "seg"):
        obj = getattr(val, prefix, None)
        if obj is not None:
            output[prefix] = {
                "precision": float(getattr(obj, "mp", 0.0)),
                "recall": float(getattr(obj, "mr", 0.0)),
                "mAP50": float(getattr(obj, "map50", 0.0)),
                "mAP50_95": float(getattr(obj, "map", 0.0)),
            }

    totals = {name: {"tp": 0, "fp": 0, "fn": 0} for name in CLASS_ORDER}
    inference_times = []
    for image_path in images:
        image = cv2.imdecode(np.fromfile(str(image_path), dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        height, width = image.shape[:2]
        # YOLO standard layout: <root>/images/<split>/<file> and labels/<split>/<file>.txt
        label_path = image_path.parent.parent.parent / "labels" / image_path.parent.name / f"{image_path.stem}.txt"
        truth = _truth_masks(label_path, width, height)
        pred = {name: np.zeros((height, width), np.uint8) for name in CLASS_ORDER}
        start = time.perf_counter()
        result = model.predict(source=image, imgsz=image_size, device=device or None, verbose=False)[0]
        inference_times.append((time.perf_counter() - start) * 1000.0)
        if result.masks is not None and result.boxes is not None:
            raw_masks = result.masks.data.cpu().numpy()
            class_ids = result.boxes.cls.cpu().numpy().astype(int)
            names = model.names
            for mask, class_id in zip(raw_masks, class_ids):
                raw_name = names.get(int(class_id), str(class_id)) if isinstance(names, dict) else names[int(class_id)]
                class_name = canonical_class(str(raw_name))
                if class_name in pred:
                    resized = cv2.resize(mask.astype(np.uint8), (width, height), interpolation=cv2.INTER_NEAREST)
                    pred[class_name] |= (resized > 0).astype(np.uint8)
        for class_index, class_name in enumerate(CLASS_ORDER):
            p = pred[class_name].astype(bool)
            t = truth[class_index].astype(bool)
            totals[class_name]["tp"] += int(np.logical_and(p, t).sum())
            totals[class_name]["fp"] += int(np.logical_and(p, ~t).sum())
            totals[class_name]["fn"] += int(np.logical_and(~p, t).sum())

    per_class = {}
    aggregate = {"tp": 0, "fp": 0, "fn": 0}
    for name, values in totals.items():
        tp, fp, fn = values["tp"], values["fp"], values["fn"]
        aggregate["tp"] += tp; aggregate["fp"] += fp; aggregate["fn"] += fn
        per_class[name] = {
            "precision": tp / (tp + fp) if tp + fp else 0.0,
            "recall": tp / (tp + fn) if tp + fn else 0.0,
            "IoU": tp / (tp + fp + fn) if tp + fp + fn else 0.0,
            "Dice": 2 * tp / (2 * tp + fp + fn) if 2 * tp + fp + fn else 0.0,
        }
    tp, fp, fn = aggregate["tp"], aggregate["fp"], aggregate["fn"]
    output["pixel_metrics"] = {
        "overall": {
            "precision": tp / (tp + fp) if tp + fp else 0.0,
            "recall": tp / (tp + fn) if tp + fn else 0.0,
            "IoU": tp / (tp + fp + fn) if tp + fp + fn else 0.0,
            "Dice": 2 * tp / (2 * tp + fp + fn) if 2 * tp + fp + fn else 0.0,
        },
        "per_class": per_class,
    }
    output["speed"] = {
        "average_inference_ms_per_image": float(np.mean(inference_times)) if inference_times else 0.0,
        "images_per_second": 1000.0 / float(np.mean(inference_times)) if inference_times and np.mean(inference_times) > 0 else 0.0,
        "evaluated_images": len(inference_times),
    }
    return output
