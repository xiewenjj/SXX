from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import os
from typing import Any

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .grading import DEFECT_CLASSES, GradeResult, GradeSettings, calculate_grade
from .preprocess import preprocess_image


CLASS_ALIASES = {
    "guava": {"guava", "fruit", "番石榴", "果实", "水果"},
    "black_spot": {"black_spot", "black spot", "blackspot", "黑斑"},
    "disease_spot": {"disease_spot", "disease spot", "lesion", "anthracnose", "病斑", "病害斑"},
    "scab": {"scab", "疮痂", "疮痂病"},
    "sunburn": {"sunburn", "sun burn", "日烧", "日灼"},
    "blossom_end_rot": {"blossom_end_rot", "blossom end rot", "blossom-end rot", "花柱端腐病", "蒂腐"},
}




def clean_binary_mask(mask: np.ndarray, min_component_area: int = 3, kernel_size: int = 3) -> np.ndarray:
    """Filter tiny connected components and close small gaps in a binary mask."""
    binary = np.asarray(mask, dtype=np.uint8)
    if binary.ndim != 2:
        raise ValueError("分割掩码必须是二维数组")
    binary = (binary > 0).astype(np.uint8)

    def filter_components(source: np.ndarray) -> np.ndarray:
        if not source.any():
            return source
        count, labels, stats, _ = cv2.connectedComponentsWithStats(source, connectivity=8)
        filtered = np.zeros_like(source)
        for label_index in range(1, count):
            if int(stats[label_index, cv2.CC_STAT_AREA]) >= max(1, int(min_component_area)):
                filtered[labels == label_index] = 1
        return filtered

    binary = filter_components(binary)
    if kernel_size > 1 and binary.any():
        kernel = np.ones((kernel_size, kernel_size), dtype=np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        binary = filter_components(binary)
    return binary.astype(bool)



def canonical_class(name: str) -> str:
    normalized = str(name).strip().lower().replace("-", "_")
    for canonical, aliases in CLASS_ALIASES.items():
        if normalized == canonical or normalized in {x.lower().replace("-", "_") for x in aliases}:
            return canonical
    # Permit names with an informative suffix/prefix, e.g. guava_fruit.
    for canonical, aliases in CLASS_ALIASES.items():
        if any(alias.lower().replace("-", "_") in normalized for alias in aliases if len(alias) > 2):
            return canonical
    return normalized


@dataclass
class DetectionResult:
    image_path: str
    original: np.ndarray
    processed: np.ndarray
    annotated: np.ndarray
    fruit_mask: np.ndarray
    defect_mask: np.ndarray
    defect_masks: dict[str, np.ndarray]
    fruit_area: int
    defect_area_by_class: dict[str, int]
    grade: GradeResult
    confidence_by_class: dict[str, float] = field(default_factory=dict)
    fruit_bbox: tuple[int, int, int, int] | None = None
    model_mode: str = "YOLOv8-Seg"
    warnings: list[str] = field(default_factory=list)

    @property
    def defect_percent(self) -> float:
        return self.grade.raw_defect_percent


class GuavaSegmentationEngine:
    """YOLOv8 instance-segmentation inference and pixel-area quantification."""

    def __init__(
        self,
        model_path: str | Path | None = None,
        settings: GradeSettings | None = None,
        confidence: float = 0.25,
        image_size: int = 640,
        device: str = "",
    ) -> None:
        self.model_path = Path(model_path) if model_path else None
        self.settings = settings or GradeSettings()
        self.confidence = float(confidence)
        self.image_size = int(image_size)
        self.device = device
        self.model: Any = None
        self.class_names: dict[int, str] = {}
        self.load_error: str | None = None
        if self.model_path and self.model_path.exists():
            try:
                self.load_model(self.model_path)
            except Exception as exc:
                # A stale or incompatible saved model must not prevent the GUI from opening.
                self.load_error = str(exc)

    @property
    def is_loaded(self) -> bool:
        return self.model is not None

    def load_model(self, model_path: str | Path) -> None:
        path = Path(model_path)
        if not path.exists():
            raise FileNotFoundError(f"找不到模型权重：{path}")
        # Keep the desktop responsive on CPU-only machines. Limit OpenCV and
        # PyTorch worker threads instead of allowing each library to occupy
        # every logical CPU core.
        thread_limit = max(1, min(4, os.cpu_count() or 4))
        try:
            cv2.setNumThreads(thread_limit)
        except Exception:
            pass
        try:
            import torch
            torch.set_num_threads(thread_limit)
            try:
                torch.set_num_interop_threads(2)
            except RuntimeError:
                pass  # PyTorch may already have started its inter-op pool.
        except Exception:
            pass
        try:
            from ultralytics import YOLO
        except Exception as exc:
            raise RuntimeError("未安装 Ultralytics。请运行 install_windows.bat 安装依赖。") from exc
        try:
            self.model = YOLO(str(path))
            raw_names = self.model.names
            if isinstance(raw_names, dict):
                self.class_names = {int(k): str(v) for k, v in raw_names.items()}
            else:
                self.class_names = {i: str(v) for i, v in enumerate(raw_names)}
            self.model_path = path
            self.load_error = None
        except Exception as exc:
            self.model = None
            self.load_error = str(exc)
            raise RuntimeError(f"模型加载失败：{exc}") from exc

    @staticmethod
    def _as_original_size(mask: np.ndarray, width: int, height: int) -> np.ndarray:
        if mask.shape[:2] != (height, width):
            mask = cv2.resize(mask.astype(np.uint8), (width, height), interpolation=cv2.INTER_NEAREST)
        return mask.astype(bool)

    @staticmethod
    def _largest_contour_mask(image: np.ndarray) -> np.ndarray:
        """Fallback only: approximate fruit outline using GrabCut + color cues."""
        h, w = image.shape[:2]
        scale = min(1.0, 900.0 / max(h, w))
        small = cv2.resize(image, (max(1, int(w * scale)), max(1, int(h * scale)))) if scale < 1 else image.copy()
        sh, sw = small.shape[:2]
        gc_mask = np.zeros((sh, sw), np.uint8)
        rect = (max(1, int(sw * .08)), max(1, int(sh * .08)), max(2, int(sw * .84)), max(2, int(sh * .84)))
        bgd = np.zeros((1, 65), np.float64)
        fgd = np.zeros((1, 65), np.float64)
        try:
            cv2.grabCut(small, gc_mask, rect, bgd, fgd, 3, cv2.GC_INIT_WITH_RECT)
            mask = np.where((gc_mask == cv2.GC_FGD) | (gc_mask == cv2.GC_PR_FGD), 255, 0).astype(np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                best = max(contours, key=cv2.contourArea)
                mask = np.zeros_like(mask)
                cv2.drawContours(mask, [best], -1, 255, -1)
            if scale < 1:
                mask = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
            return mask > 0
        except cv2.error:
            return np.zeros((h, w), dtype=bool)

    def predict(
        self,
        image: np.ndarray,
        image_path: str = "",
        *,
        do_preprocess: bool = True,
        use_color_correction: bool = True,
        suppress_highlights: bool = False,
    ) -> DetectionResult:
        if self.model is None:
            raise RuntimeError("尚未加载 YOLOv8-Seg 模型权重。请在顶部选择 best.pt 后再检测。")
        if image is None or image.size == 0:
            raise ValueError("无法读取图像")

        original = image.copy()
        h, w = original.shape[:2]
        processed = preprocess_image(original, use_color_correction=use_color_correction, suppress_highlights=suppress_highlights) if do_preprocess else original.copy()
        kwargs: dict[str, Any] = {
            "source": processed,
            "conf": self.confidence,
            "imgsz": self.image_size,
            "verbose": False,
            # Return masks aligned to the original image, so pixel-area calculations
            # are not distorted by letterbox padding or inference-size resizing.
            "retina_masks": True,
        }
        if self.device.strip():
            kwargs["device"] = self.device.strip()
        prediction = self.model.predict(**kwargs)[0]

        empty = np.zeros((h, w), dtype=bool)
        candidates: list[tuple[float, str, np.ndarray, tuple[int, int, int, int] | None]] = []
        confidence_by_class: dict[str, float] = {}
        if prediction.masks is not None and prediction.boxes is not None:
            mask_data = prediction.masks.data.cpu().numpy()
            class_ids = prediction.boxes.cls.cpu().numpy().astype(int)
            confidences = prediction.boxes.conf.cpu().numpy()
            xyxy = prediction.boxes.xyxy.cpu().numpy().astype(int)
            for index, raw_mask in enumerate(mask_data):
                class_name = canonical_class(self.class_names.get(int(class_ids[index]), str(class_ids[index])))
                current_mask = clean_binary_mask(self._as_original_size(raw_mask, w, h), min_component_area=3, kernel_size=3)
                x1, y1, x2, y2 = [int(v) for v in xyxy[index]]
                bbox = (max(0, x1), max(0, y1), min(w, x2), min(h, y2))
                candidates.append((float(confidences[index]), class_name, current_mask, bbox))
                confidence_by_class[class_name] = max(confidence_by_class.get(class_name, 0.0), float(confidences[index]))

        fruit_candidates = [item for item in candidates if item[1] == "guava"]
        warnings: list[str] = []
        if fruit_candidates:
            # The largest detected fruit instance is used for single-fruit quality grading.
            fruit_conf, _, fruit_mask, fruit_bbox = max(fruit_candidates, key=lambda x: int(x[2].sum()))
            if int(fruit_mask.sum()) == 0:
                fruit_mask = empty.copy()
        else:
            fruit_mask = self._largest_contour_mask(processed)
            fruit_bbox = None
            warnings.append("模型未检出 guava/番石榴 类，已尝试传统视觉轮廓兜底；该结果需人工复核。建议训练时标注果实体。")

        fruit_area = int(fruit_mask.sum())
        if fruit_area <= 0:
            raise RuntimeError("未能定位番石榴果体。请确认模型包含 guava 类并检查图像背景/光照。")

        per_class_masks: dict[str, np.ndarray] = {name: empty.copy() for name in DEFECT_CLASSES}
        # Each predicted defect mask is clipped to the extracted fruit skin.
        # Pixels are assigned to the most confident class to avoid double counting.
        defect_instances = [item for item in candidates if item[1] in DEFECT_CLASSES]

        # Diagnose raw model output separately from post-processing. This makes it
        # possible to distinguish "model did not predict Sunburn" from "the fruit
        # mask removed an otherwise valid Sunburn prediction".
        sunburn_instances = [item for item in defect_instances if item[1] == "sunburn"]
        if not sunburn_instances:
            warnings.append("模型原始输出中没有日烧（Sunburn）实例；这不是面积统计造成的，需检查训练标注、类别映射和模型召回率。")
        else:
            raw_sunburn_pixels = sum(int(item[2].sum()) for item in sunburn_instances)
            warnings.append(f"模型原始输出日烧实例 {len(sunburn_instances)} 个，掩码像素 {raw_sunburn_pixels:,} px。")

        clipped_sunburn_pixels = 0
        for _, class_name, mask, _ in sorted(defect_instances, key=lambda x: x[0], reverse=True):
            clipped = clean_binary_mask(mask & fruit_mask, min_component_area=3, kernel_size=3) & fruit_mask
            if class_name == "sunburn":
                clipped_sunburn_pixels += int(clipped.sum())
            already_used = np.zeros_like(fruit_mask)
            for existing in per_class_masks.values():
                already_used |= existing
            clipped &= ~already_used
            per_class_masks[class_name] |= clipped

        if sunburn_instances:
            if clipped_sunburn_pixels == 0:
                warnings.append("日烧原始掩码经过果体区域裁剪后变成 0 px；果体掩码可能错误删除了日烧区域。")
            else:
                warnings.append(f"日烧经过果体裁剪后保留 {clipped_sunburn_pixels:,} px。")

        defect_mask = empty.copy()
        area_by_class: dict[str, int] = {}
        for class_name, mask in per_class_masks.items():
            defect_mask |= mask
            area_by_class[class_name] = int(mask.sum())

        grade = calculate_grade(area_by_class, fruit_area, self.settings)
        annotated = original.copy()
        # Fruit outline in white, defect categories in distinct BGR colors.
        colors = {
            "black_spot": (30, 30, 230),
            "disease_spot": (210, 60, 180),
            "scab": (0, 180, 255),
            "sunburn": (0, 165, 255),
            "blossom_end_rot": (0, 220, 220),
        }
        fruit_contours, _ = cv2.findContours(fruit_mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(annotated, fruit_contours, -1, (245, 245, 245), 2)
        overlay = annotated.copy()
        for class_name, mask in per_class_masks.items():
            if mask.any():
                color = colors.get(class_name, (255, 255, 255))
                overlay[mask] = color
                contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(annotated, contours, -1, color, 2)
        annotated = cv2.addWeighted(overlay, 0.28, annotated, 0.72, 0)

        # Draw Chinese defect labels for every detected defect instance.
        # Use Windows Chinese fonts when available; OpenCV's built-in font cannot render CJK.
        font = None
        for font_path in (
            r"C:\Windows\Fonts\msyh.ttc",
            r"C:\Windows\Fonts\simhei.ttf",
            r"C:\Windows\Fonts\simsun.ttc",
        ):
            try:
                font = ImageFont.truetype(font_path, max(18, min(30, int(min(w, h) * 0.035))))
                break
            except OSError:
                continue
        if font is None:
            font = ImageFont.load_default()
        label_names = {
            "black_spot": "黑斑",
            "disease_spot": "病斑",
            "scab": "疮痂病",
            "sunburn": "日烧",
            "blossom_end_rot": "花柱端腐病",
        }
        if fruit_bbox:
            fx1, fy1, fx2, fy2 = fruit_bbox
            cv2.rectangle(annotated, (fx1, fy1), (fx2, fy2), (245, 245, 245), 1)
        pil_image = Image.fromarray(cv2.cvtColor(annotated, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil_image)
        for confidence, class_name, mask, bbox in candidates:
            visible_mask = mask & fruit_mask
            if class_name not in DEFECT_CLASSES or not visible_mask.any():
                continue
            if bbox:
                x1, y1, x2, y2 = bbox
            else:
                bx, by, bw, bh = cv2.boundingRect(visible_mask.astype(np.uint8))
                x1, y1, x2, y2 = bx, by, bx + bw, by + bh
            x1, y1 = max(0, x1), max(0, y1)
            x2, y2 = min(w - 1, x2), min(h - 1, y2)
            color = colors.get(class_name, (255, 255, 255))
            rgb = (color[2], color[1], color[0])
            label = f"{label_names.get(class_name, class_name)} {confidence:.2f}"
            text_box = draw.textbbox((0, 0), label, font=font)
            text_w = text_box[2] - text_box[0]
            text_h = text_box[3] - text_box[1]
            label_y = max(0, y1 - text_h - 8)
            draw.rectangle((x1, y1, x2, y2), outline=rgb, width=3)
            draw.rounded_rectangle(
                (x1, label_y, min(w - 1, x1 + text_w + 12), label_y + text_h + 8),
                radius=4, fill=rgb
            )
            draw.text((x1 + 6, label_y + 3), label, font=font, fill=(255, 255, 255))
        annotated = cv2.cvtColor(np.asarray(pil_image), cv2.COLOR_RGB2BGR)
        # Keep the grade summary readable; this line is numeric/Latin only.
        cv2.putText(annotated, f"{grade.raw_defect_percent:.2f}%", (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2, cv2.LINE_AA)

        return DetectionResult(
            image_path=image_path,
            original=original,
            processed=processed,
            annotated=annotated,
            fruit_mask=fruit_mask,
            defect_mask=defect_mask,
            defect_masks=per_class_masks,
            fruit_area=fruit_area,
            defect_area_by_class=area_by_class,
            grade=grade,
            confidence_by_class=confidence_by_class,
            fruit_bbox=fruit_bbox,
            warnings=warnings,
        )

    def validate(self, data_yaml: str | Path) -> dict[str, float]:
        if self.model is None:
            raise RuntimeError("请先加载待评估的 YOLOv8-Seg 权重")
        metrics = self.model.val(data=str(data_yaml), imgsz=self.image_size, device=self.device or None, verbose=False)
        output: dict[str, float] = {}
        for key, value in {
            "box_precision": getattr(getattr(metrics, "box", None), "mp", None),
            "box_recall": getattr(getattr(metrics, "box", None), "mr", None),
            "box_mAP50": getattr(getattr(metrics, "box", None), "map50", None),
            "box_mAP50_95": getattr(getattr(metrics, "box", None), "map", None),
            "mask_precision": getattr(getattr(metrics, "seg", None), "mp", None),
            "mask_recall": getattr(getattr(metrics, "seg", None), "mr", None),
            "mask_mAP50": getattr(getattr(metrics, "seg", None), "map50", None),
            "mask_mAP50_95": getattr(getattr(metrics, "seg", None), "map", None),
        }.items():
            if value is not None:
                output[key] = float(value)
        return output
