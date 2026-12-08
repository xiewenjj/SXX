from __future__ import annotations

import csv
from datetime import datetime
from pathlib import Path
from typing import Iterable

from .engine import DetectionResult
from .grading import DEFECT_CLASSES


def result_to_row(result: DetectionResult) -> dict[str, str | int | float]:
    row: dict[str, str | int | float] = {
        "文件名": Path(result.image_path).name if result.image_path else "未命名图像",
        "检测模式": result.model_mode,
        "果皮面积_px": result.fruit_area,
        "缺陷总面积_px": int(result.defect_mask.sum()),
        "缺陷面积占比_%": round(result.grade.raw_defect_percent, 4),
        "加权缺陷占比_%": round(result.grade.weighted_defect_percent, 4),
        "品质等级": result.grade.grade_name,
    }
    for key, label in DEFECT_CLASSES.items():
        class_area = int(result.defect_area_by_class.get(key, 0))
        row[f"{label}面积_px"] = class_area
        row[f"{label}占果皮_%"] = round(class_area / result.fruit_area * 100.0, 4) if result.fruit_area else 0.0
        row[f"{label}置信度"] = round(result.confidence_by_class.get(key, 0.0), 4)
    return row


def export_csv(results: Iterable[DetectionResult], output_dir: str | Path) -> Path:
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    rows = [result_to_row(item) for item in results]
    path = output / f"番石榴缺陷检测报告_{datetime.now():%Y%m%d_%H%M%S}.csv"
    if not rows:
        raise ValueError("没有可导出的检测结果")
    with path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    return path
