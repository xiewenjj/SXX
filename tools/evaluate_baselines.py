from __future__ import annotations

import argparse
import sys
import json
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import cv2
import numpy as np
import torch

from app.core.baselines import (
    CLASS_NAMES, PolygonDataset, UnetPlusPlus, build_maskrcnn,
    label_path_for, parse_yolo_polygons, pixel_metrics_from_counts, resolve_split_images,
)



def mask_iou(first: np.ndarray, second: np.ndarray) -> float:
    a = np.asarray(first, dtype=bool)
    b = np.asarray(second, dtype=bool)
    union = int(np.logical_or(a, b).sum())
    return float(np.logical_and(a, b).sum()) / union if union else 0.0


def instance_ap(predictions, ground_truth, class_id: int, threshold: float) -> dict[str, float]:
    """Compute mask AP for one class using score-sorted, one-to-one IoU matching."""
    total_gt = sum(len(items.get(class_id, [])) for items in ground_truth.values())
    if total_gt == 0:
        return {"AP": 0.0, "precision": 0.0, "recall": 0.0, "ground_truth_instances": 0}
    ranked = sorted(predictions.get(class_id, []), key=lambda item: item["score"], reverse=True)
    matched: dict[int, set[int]] = {}
    true_positive = np.zeros(len(ranked), dtype=np.float64)
    false_positive = np.zeros(len(ranked), dtype=np.float64)
    for index, detection in enumerate(ranked):
        image_index = detection["image_index"]
        candidates = ground_truth.get(image_index, {}).get(class_id, [])
        used = matched.setdefault(image_index, set())
        best_iou, best_index = 0.0, -1
        for gt_index, gt_mask in enumerate(candidates):
            if gt_index in used:
                continue
            overlap = mask_iou(detection["mask"], gt_mask)
            if overlap > best_iou:
                best_iou, best_index = overlap, gt_index
        if best_index >= 0 and best_iou >= threshold:
            true_positive[index] = 1.0
            used.add(best_index)
        else:
            false_positive[index] = 1.0
    cumulative_tp = np.cumsum(true_positive)
    cumulative_fp = np.cumsum(false_positive)
    recall_curve = cumulative_tp / max(total_gt, 1)
    precision_curve = cumulative_tp / np.maximum(cumulative_tp + cumulative_fp, 1e-12)
    if len(precision_curve):
        mrec = np.concatenate(([0.0], recall_curve, [1.0]))
        mpre = np.concatenate(([0.0], precision_curve, [0.0]))
        for position in range(len(mpre) - 2, -1, -1):
            mpre[position] = max(mpre[position], mpre[position + 1])
        changes = np.where(mrec[1:] != mrec[:-1])[0]
        ap = float(np.sum((mrec[changes + 1] - mrec[changes]) * mpre[changes + 1]))
    else:
        ap = 0.0
    tp = int(true_positive.sum())
    fp = int(false_positive.sum())
    return {
        "AP": ap,
        "precision": tp / (tp + fp) if tp + fp else 0.0,
        "recall": tp / total_gt if total_gt else 0.0,
        "ground_truth_instances": total_gt,
    }


def evaluate_mask_instance_map(predictions, ground_truth) -> dict:
    per_class = {}
    ap50_values, ap_range_values = [], []
    total_tp = total_fp = total_gt = 0
    for class_id, class_name in enumerate(CLASS_NAMES):
        at_50 = instance_ap(predictions, ground_truth, class_id, 0.5)
        at_thresholds = [
            instance_ap(predictions, ground_truth, class_id, threshold)["AP"]
            for threshold in np.arange(0.5, 0.96, 0.05)
        ]
        per_class[class_name] = {
            "AP50": at_50["AP"],
            "AP50_95": float(np.mean(at_thresholds)) if at_thresholds else 0.0,
            "precision_at_0.5": at_50["precision"],
            "recall_at_0.5": at_50["recall"],
            "ground_truth_instances": at_50["ground_truth_instances"],
        }
        class_gt = at_50["ground_truth_instances"]
        class_tp = round(at_50["recall"] * class_gt)
        class_fp = max(0, len(predictions.get(class_id, [])) - class_tp)
        total_tp += class_tp
        total_fp += class_fp
        total_gt += class_gt
        if class_gt > 0:
            ap50_values.append(at_50["AP"])
            ap_range_values.append(per_class[class_name]["AP50_95"])
    return {
        "mAP_mask50": float(np.mean(ap50_values)) if ap50_values else 0.0,
        "mAP_mask50_95": float(np.mean(ap_range_values)) if ap_range_values else 0.0,
        "precision_at_0.5": total_tp / (total_tp + total_fp) if total_tp + total_fp else 0.0,
        "recall_at_0.5": total_tp / total_gt if total_gt else 0.0,
        "per_class": per_class,
    }

def main():
    parser = argparse.ArgumentParser(description="评估 Mask R-CNN / U-Net++ 对比模型的 Precision、Recall、IoU、Dice 和推理速度")
    parser.add_argument("--weights", required=True)
    parser.add_argument("--data", required=True)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--output", default="baseline_metrics.json")
    args = parser.parse_args()
    device = f"cuda:{args.device}" if str(args.device).isdigit() else args.device
    checkpoint = torch.load(args.weights, map_location="cpu", weights_only=False)
    model_type = checkpoint["model_type"]
    image_size = int(checkpoint["image_size"])
    if model_type == "unetpp":
        model = UnetPlusPlus(in_channels=3, num_classes=5, base_channels=int(checkpoint.get("base_channels", 16)))
    elif model_type == "maskrcnn":
        model = build_maskrcnn(num_classes=6, pretrained_backbone=False)
    else:
        raise ValueError(f"不支持的模型类型：{model_type}")
    model.load_state_dict(checkpoint["state_dict"])
    model.to(device).eval()

    import yaml
    yaml_path = Path(args.data).resolve()
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
    test_images = resolve_split_images(args.data, "test") if data.get("test") else []
    split = "test" if test_images else "val"
    images = test_images if test_images else resolve_split_images(args.data, "val")
    if not images:
        raise RuntimeError(f"数据集的 {split} 划分没有图像，请检查 data.yaml。")
    dataset = PolygonDataset.semantic(args.data, split, image_size, augment=False)
    totals = {name: {"tp": 0, "fp": 0, "fn": 0} for name in CLASS_NAMES}
    inference_ms: list[float] = []
    gt_instances = {}
    pred_instances = {class_id: [] for class_id in range(len(CLASS_NAMES))}

    with torch.no_grad():
        for index, image_path in enumerate(images):
            encoded = np.fromfile(str(image_path), dtype=np.uint8)
            image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
            if image is None:
                continue
            original_h, original_w = image.shape[:2]
            tensor, truth_tensor = dataset[index]
            tensor = tensor.unsqueeze(0).to(device)
            start = time.perf_counter()
            if model_type == "unetpp":
                semantic = model(tensor).argmax(1)[0].cpu().numpy()
                pred_masks = [(semantic == (class_id + 1)) for class_id in range(len(CLASS_NAMES))]
            else:
                outputs = model([tensor[0]])[0]
                pred_masks = [np.zeros((image_size, image_size), dtype=bool) for _ in CLASS_NAMES]
                for mask, label, score in zip(outputs["masks"], outputs["labels"], outputs["scores"]):
                    class_id = int(label.item()) - 1
                    confidence = float(score.item())
                    if 0 <= class_id < len(CLASS_NAMES):
                        instance_mask = mask[0].cpu().numpy() >= 0.5
                        # AP needs the full confidence ranking; do not truncate it
                        # with the display/confusion-matrix threshold.
                        if confidence >= 1e-6:
                            pred_instances[class_id].append({
                                "image_index": index,
                                "score": confidence,
                                "mask": instance_mask,
                            })
                        if confidence >= args.conf:
                            pred_masks[class_id] |= instance_mask
            inference_ms.append((time.perf_counter() - start) * 1000.0)
            truth = truth_tensor.numpy()
            image_instances = {class_id: [] for class_id in range(len(CLASS_NAMES))}
            for class_id, polygon in parse_yolo_polygons(label_path_for(image_path, split), original_w, original_h):
                gt_mask = np.zeros((original_h, original_w), dtype=np.uint8)
                cv2.fillPoly(gt_mask, [polygon], 1)
                gt_mask = cv2.resize(gt_mask, (image_size, image_size), interpolation=cv2.INTER_NEAREST).astype(bool)
                image_instances[class_id].append(gt_mask)
            gt_instances[index] = image_instances
            for class_id, name in enumerate(CLASS_NAMES):
                pred = cv2.resize(pred_masks[class_id].astype(np.uint8), (image_size, image_size), interpolation=cv2.INTER_NEAREST).astype(bool)
                gt = truth == (class_id + 1)
                totals[name]["tp"] += int(np.logical_and(pred, gt).sum())
                totals[name]["fp"] += int(np.logical_and(pred, ~gt).sum())
                totals[name]["fn"] += int(np.logical_and(~pred, gt).sum())

    per_class = {}
    aggregate = {"tp": 0, "fp": 0, "fn": 0}
    for name, counts in totals.items():
        per_class[name] = pixel_metrics_from_counts(**counts)
        for key in aggregate:
            aggregate[key] += counts[key]
    avg_ms = float(np.mean(inference_ms)) if inference_ms else 0.0
    output = {
        "model": model_type,
        "split": split,
        "evaluated_images": len(inference_ms),
        "overall_pixel_metrics": pixel_metrics_from_counts(**aggregate),
        "per_class": per_class,
        "speed": {
            "average_inference_ms_per_image": avg_ms,
            "images_per_second": 1000.0 / avg_ms if avg_ms > 0 else 0.0,
        },
        "note": "U-Net++ 为语义分割网络，不产生实例检测框或实例 mAP；Mask R-CNN 提供基于掩码 IoU 匹配的实例 mAP。",
    }
    if model_type == "maskrcnn":
        output["instance_metrics"] = evaluate_mask_instance_map(pred_instances, gt_instances)
    Path(args.output).write_text(json.dumps(output, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(output, ensure_ascii=False, indent=2))
    print(f"评估报告：{Path(args.output).resolve()}")


if __name__ == "__main__":
    main()
