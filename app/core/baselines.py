from __future__ import annotations

from pathlib import Path
from typing import Any

import cv2
import numpy as np

CLASS_NAMES = ["guava", "black_spot", "disease_spot", "scab", "sunburn", "blossom_end_rot"]
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


def parse_yolo_polygons(label_path: Path, width: int, height: int) -> list[tuple[int, np.ndarray]]:
    instances: list[tuple[int, np.ndarray]] = []
    if not label_path.exists():
        return instances
    for line in label_path.read_text(encoding="utf-8").splitlines():
        parts = line.strip().split()
        if len(parts) < 7:
            continue
        try:
            class_id = int(float(parts[0]))
            values = np.asarray([float(x) for x in parts[1:]], dtype=np.float32)
        except ValueError:
            continue
        if not (0 <= class_id < len(CLASS_NAMES)) or values.size < 6 or values.size % 2:
            continue
        points = values.reshape(-1, 2)
        points[:, 0] *= width
        points[:, 1] *= height
        polygon = np.clip(np.round(points), [0, 0], [width - 1, height - 1]).astype(np.int32)
        if len(polygon) >= 3:
            instances.append((class_id, polygon))
    return instances


def resize_image(image: np.ndarray, size: int) -> np.ndarray:
    return cv2.resize(image, (size, size), interpolation=cv2.INTER_AREA if max(image.shape[:2]) > size else cv2.INTER_LINEAR)


def label_path_for(image_path: Path, split: str) -> Path:
    # Standard YOLO layout: dataset/images/<split>/sample.jpg
    root = image_path.parent.parent.parent
    return root / "labels" / split / f"{image_path.stem}.txt"


def resolve_split_images(data_yaml: str | Path, split: str) -> list[Path]:
    import yaml

    yaml_path = Path(data_yaml).resolve()
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
    root = Path(data.get("path", yaml_path.parent))
    if not root.is_absolute():
        root = (yaml_path.parent / root).resolve()
    value = data.get(split)
    if not value and split != "val":
        value = data.get("val")
    if not value:
        return []
    entries = value if isinstance(value, list) else [value]
    output: list[Path] = []
    for entry in entries:
        item = Path(entry)
        item = item if item.is_absolute() else root / item
        if item.is_file() and item.suffix.lower() == ".txt":
            for line in item.read_text(encoding="utf-8").splitlines():
                raw = line.strip()
                if raw:
                    p = Path(raw)
                    output.append(p if p.is_absolute() else item.parent / p)
        elif item.is_dir():
            output.extend(p for p in item.rglob("*") if p.suffix.lower() in IMAGE_SUFFIXES)
        elif item.is_file() and item.suffix.lower() in IMAGE_SUFFIXES:
            output.append(item)
    return sorted({p.resolve() for p in output if p.exists()})


class UnetPlusPlus:
    """A compact UNet++ semantic-segmentation baseline implemented in PyTorch."""

    def __new__(cls, in_channels: int = 3, num_classes: int = 6, base_channels: int = 16):
        import torch
        from torch import nn
        from torch.nn import functional as F

        class ConvBlock(nn.Module):
            def __init__(self, in_ch: int, out_ch: int):
                super().__init__()
                self.layers = nn.Sequential(
                    nn.Conv2d(in_ch, out_ch, 3, padding=1, bias=False),
                    nn.BatchNorm2d(out_ch), nn.ReLU(inplace=True),
                    nn.Conv2d(out_ch, out_ch, 3, padding=1, bias=False),
                    nn.BatchNorm2d(out_ch), nn.ReLU(inplace=True),
                )

            def forward(self, x):
                return self.layers(x)

        class Model(nn.Module):
            def __init__(self):
                super().__init__()
                c0, c1, c2, c3, c4 = [base_channels * (2 ** i) for i in range(5)]
                self.pool = nn.MaxPool2d(2)
                self.x0_0 = ConvBlock(in_channels, c0)
                self.x1_0 = ConvBlock(c0, c1)
                self.x2_0 = ConvBlock(c1, c2)
                self.x3_0 = ConvBlock(c2, c3)
                self.x4_0 = ConvBlock(c3, c4)
                self.x0_1 = ConvBlock(c0 + c1, c0)
                self.x1_1 = ConvBlock(c1 + c2, c1)
                self.x2_1 = ConvBlock(c2 + c3, c2)
                self.x3_1 = ConvBlock(c3 + c4, c3)
                self.x0_2 = ConvBlock(c0 * 2 + c1, c0)
                self.x1_2 = ConvBlock(c1 * 2 + c2, c1)
                self.x2_2 = ConvBlock(c2 * 2 + c3, c2)
                self.x0_3 = ConvBlock(c0 * 3 + c1, c0)
                self.x1_3 = ConvBlock(c1 * 3 + c2, c1)
                self.x0_4 = ConvBlock(c0 * 4 + c1, c0)
                self.head = nn.Conv2d(c0, num_classes, 1)

            @staticmethod
            def up(x, ref):
                return F.interpolate(x, size=ref.shape[-2:], mode="bilinear", align_corners=False)

            def forward(self, x):
                x0_0 = self.x0_0(x)
                x1_0 = self.x1_0(self.pool(x0_0))
                x2_0 = self.x2_0(self.pool(x1_0))
                x3_0 = self.x3_0(self.pool(x2_0))
                x4_0 = self.x4_0(self.pool(x3_0))
                x0_1 = self.x0_1(torch.cat([x0_0, self.up(x1_0, x0_0)], 1))
                x1_1 = self.x1_1(torch.cat([x1_0, self.up(x2_0, x1_0)], 1))
                x2_1 = self.x2_1(torch.cat([x2_0, self.up(x3_0, x2_0)], 1))
                x3_1 = self.x3_1(torch.cat([x3_0, self.up(x4_0, x3_0)], 1))
                x0_2 = self.x0_2(torch.cat([x0_0, x0_1, self.up(x1_1, x0_0)], 1))
                x1_2 = self.x1_2(torch.cat([x1_0, x1_1, self.up(x2_1, x1_0)], 1))
                x2_2 = self.x2_2(torch.cat([x2_0, x2_1, self.up(x3_1, x2_0)], 1))
                x0_3 = self.x0_3(torch.cat([x0_0, x0_1, x0_2, self.up(x1_2, x0_0)], 1))
                x1_3 = self.x1_3(torch.cat([x1_0, x1_1, x1_2, self.up(x2_2, x1_0)], 1))
                x0_4 = self.x0_4(torch.cat([x0_0, x0_1, x0_2, x0_3, self.up(x1_3, x0_0)], 1))
                return self.head(x0_4)

        return Model()


def build_maskrcnn(num_classes: int = 6, pretrained_backbone: bool = False):
    from torchvision.models import ResNet50_Weights
    from torchvision.models.detection import maskrcnn_resnet50_fpn

    weights_backbone = ResNet50_Weights.DEFAULT if pretrained_backbone else None
    return maskrcnn_resnet50_fpn(
        weights=None,
        weights_backbone=weights_backbone,
        num_classes=num_classes,
    )


class PolygonDataset:
    """Factory for datasets to avoid importing torch/torchvision at GUI startup."""

    @staticmethod
    def semantic(data_yaml: str | Path, split: str, image_size: int, augment: bool = False):
        import torch
        from torch.utils.data import Dataset

        images = resolve_split_images(data_yaml, split)

        class DatasetImpl(Dataset):
            def __len__(self):
                return len(images)

            def __getitem__(self, index):
                path = images[index]
                encoded = np.fromfile(str(path), dtype=np.uint8)
                image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                if image is None:
                    raise ValueError(f"图像读取失败：{path}")
                height, width = image.shape[:2]
                instances = parse_yolo_polygons(label_path_for(path, split), width, height)
                semantic = np.zeros((height, width), np.uint8)
                # Render fruit first, then defects so defect pixels take priority.
                for class_id, polygon in sorted(instances, key=lambda item: item[0] != 0):
                    cv2.fillPoly(semantic, [polygon], int(class_id) + 1)
                image = resize_image(image, image_size)
                semantic = cv2.resize(semantic, (image_size, image_size), interpolation=cv2.INTER_NEAREST)
                if augment:
                    if np.random.random() < 0.5:
                        image = cv2.flip(image, 1); semantic = cv2.flip(semantic, 1)
                    if np.random.random() < 0.25:
                        image = cv2.flip(image, 0); semantic = cv2.flip(semantic, 0)
                    gain = float(np.random.uniform(0.85, 1.15))
                    image = np.clip(image.astype(np.float32) * gain, 0, 255).astype(np.uint8)
                image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
                return torch.from_numpy(image.transpose(2, 0, 1)).float(), torch.from_numpy(semantic.astype(np.int64))

        return DatasetImpl()

    @staticmethod
    def instance(data_yaml: str | Path, split: str, image_size: int):
        import torch
        from torch.utils.data import Dataset

        images = resolve_split_images(data_yaml, split)

        class DatasetImpl(Dataset):
            def __len__(self):
                return len(images)

            def __getitem__(self, index):
                path = images[index]
                encoded = np.fromfile(str(path), dtype=np.uint8)
                image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                if image is None:
                    raise ValueError(f"图像读取失败：{path}")
                height, width = image.shape[:2]
                instances = parse_yolo_polygons(label_path_for(path, split), width, height)
                image = resize_image(image, image_size)
                masks, labels, boxes = [], [], []
                for class_id, polygon in instances:
                    mask = np.zeros((height, width), np.uint8)
                    cv2.fillPoly(mask, [polygon], 1)
                    mask = cv2.resize(mask, (image_size, image_size), interpolation=cv2.INTER_NEAREST)
                    if not mask.any():
                        continue
                    ys, xs = np.where(mask > 0)
                    masks.append(mask)
                    labels.append(class_id + 1)
                    boxes.append([float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1)])
                if masks:
                    mask_tensor = torch.as_tensor(np.stack(masks), dtype=torch.uint8)
                    box_tensor = torch.as_tensor(boxes, dtype=torch.float32)
                    label_tensor = torch.as_tensor(labels, dtype=torch.int64)
                else:
                    mask_tensor = torch.zeros((0, image_size, image_size), dtype=torch.uint8)
                    box_tensor = torch.zeros((0, 4), dtype=torch.float32)
                    label_tensor = torch.zeros((0,), dtype=torch.int64)
                area = (mask_tensor > 0).flatten(1).sum(1).to(torch.float32)
                target = {
                    "boxes": box_tensor,
                    "labels": label_tensor,
                    "masks": mask_tensor,
                    "image_id": torch.tensor([index]),
                    "area": area,
                    "iscrowd": torch.zeros((len(labels),), dtype=torch.int64),
                }
                rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
                return torch.from_numpy(rgb.transpose(2, 0, 1)).float(), target

        return DatasetImpl()


def pixel_metrics_from_counts(tp: int, fp: int, fn: int) -> dict[str, float]:
    return {
        "precision": tp / (tp + fp) if tp + fp else 0.0,
        "recall": tp / (tp + fn) if tp + fn else 0.0,
        "IoU": tp / (tp + fp + fn) if tp + fp + fn else 0.0,
        "Dice": 2 * tp / (2 * tp + fp + fn) if 2 * tp + fp + fn else 0.0,
    }


def checkpoint_metadata(model_type: str, image_size: int, state_dict: dict[str, Any]) -> dict[str, Any]:
    return {
        "model_type": model_type,
        "image_size": int(image_size),
        "class_names": ["background"] + CLASS_NAMES,
        "state_dict": state_dict,
    }
