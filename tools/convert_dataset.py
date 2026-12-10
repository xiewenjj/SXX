from __future__ import annotations

import argparse
import json
import random
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

# Keep IDs identical across LabelMe, COCO/VOC, YOLO evaluation and baseline models.
# The original five YOLO classes retain their IDs; black_spot is appended as ID 5.
CLASS_NAMES = ["guava", "disease_spot", "scab", "sunburn", "blossom_end_rot", "black_spot"]
ALIASES = {
    "guava": {"guava", "fruit", "healthy", "番石榴", "果实", "水果"},
    "disease_spot": {"disease_spot", "disease spot", "lesion", "anthracnose", "病斑", "病害斑"},
    "scab": {"scab", "疮痂", "疮痂病"},
    "sunburn": {"sunburn", "sun burn", "日烧", "日灼"},
    "blossom_end_rot": {"blossom_end_rot", "blossom end rot", "blossom-end rot", "styler end root", "styler_end_root", "stylar end rot", "stylar_end_rot", "花柱端腐病", "蒂腐"},
    "black_spot": {"black_spot", "black spot", "blackspot", "黑斑"},
}
IMAGE_EXTENSIONS = [".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"]


def class_id(name: str) -> int | None:
    value = name.strip().lower().replace("-", "_")
    for index, canonical in enumerate(CLASS_NAMES):
        if value == canonical or value in {x.lower().replace("-", "_") for x in ALIASES[canonical]}:
            return index
    return None


def normalize_polygon(points: list[tuple[float, float]], width: int, height: int) -> list[float]:
    if width <= 0 or height <= 0:
        return []
    output = []
    for x, y in points:
        output.extend([min(1.0, max(0.0, float(x) / width)), min(1.0, max(0.0, float(y) / height))])
    if len(output) < 6:
        return []
    return output


def find_image(images_dir: Path, file_name: str) -> Path | None:
    direct = images_dir / file_name
    if direct.exists():
        return direct
    stem = Path(file_name).stem
    for ext in IMAGE_EXTENSIONS:
        for candidate in images_dir.rglob(stem + ext):
            return candidate
    return None


def split_items(items: list[tuple[Path, list[str]]], output: Path, val_ratio: float, seed: int):
    if not items:
        raise RuntimeError("没有找到可转换的图片与标注。")
    for split_name in ("train", "val"):
        (output / "images" / split_name).mkdir(parents=True, exist_ok=True)
        (output / "labels" / split_name).mkdir(parents=True, exist_ok=True)
    random.Random(seed).shuffle(items)
    val_count = max(1, round(len(items) * val_ratio)) if len(items) > 1 and val_ratio > 0 else 0
    val_keys = {str(p) for p, _ in items[:val_count]}
    for image_path, label_lines in items:
        split = "val" if str(image_path) in val_keys else "train"
        target_img_dir = output / "images" / split
        target_label_dir = output / "labels" / split
        target_img_dir.mkdir(parents=True, exist_ok=True)
        target_label_dir.mkdir(parents=True, exist_ok=True)
        target_image = target_img_dir / image_path.name
        shutil.copy2(image_path, target_image)
        label_path = target_label_dir / f"{image_path.stem}.txt"
        label_path.write_text("\n".join(label_lines), encoding="utf-8")
    yaml_lines = [
        f"path: {output.resolve().as_posix()}",
        "train: images/train",
        "val: images/val",
        "names:",
    ] + [f"  {index}: {name}" for index, name in enumerate(CLASS_NAMES)]
    (output / "data.yaml").write_text("\n".join(yaml_lines) + "\n", encoding="utf-8")
    print(f"完成：{len(items)} 张图像 -> {output.resolve()}")
    print("训练配置：", output / "data.yaml")


def convert_coco(json_path: Path, images_dir: Path, output: Path, val_ratio: float, seed: int):
    data = json.loads(json_path.read_text(encoding="utf-8-sig"))
    categories = {int(item["id"]): class_id(item["name"]) for item in data.get("categories", [])}
    images = {int(item["id"]): item for item in data.get("images", [])}
    annotations: dict[int, list[str]] = {key: [] for key in images}
    for ann in data.get("annotations", []):
        image_id = int(ann["image_id"])
        if image_id not in images or ann.get("iscrowd", 0):
            continue
        cid = categories.get(int(ann["category_id"]))
        if cid is None:
            continue
        info = images[image_id]
        width, height = int(info["width"]), int(info["height"])
        segmentation = ann.get("segmentation", [])
        polygons: list[list[float]] = []
        if isinstance(segmentation, list):
            polygons = segmentation
        elif isinstance(segmentation, dict):
            try:
                from pycocotools import mask as mask_utils
                decoded = mask_utils.decode(segmentation)
                contours, _ = __import__("cv2").findContours(decoded.astype("uint8"), __import__("cv2").RETR_EXTERNAL, __import__("cv2").CHAIN_APPROX_SIMPLE)
                polygons = [contour.reshape(-1).astype(float).tolist() for contour in contours if len(contour) >= 3]
            except Exception as exc:
                raise RuntimeError("COCO RLE 分割需要安装 pycocotools：pip install pycocotools") from exc
        for polygon in polygons:
            if len(polygon) < 6 or len(polygon) % 2:
                continue
            normalized = []
            for index in range(0, len(polygon), 2):
                normalized.extend([min(1.0, max(0.0, float(polygon[index]) / width)), min(1.0, max(0.0, float(polygon[index + 1]) / height))])
            annotations[image_id].append(f"{cid} " + " ".join(f"{v:.6f}" for v in normalized))
    items = []
    for image_id, info in images.items():
        image_path = find_image(images_dir, info["file_name"])
        if image_path is None:
            print(f"警告：找不到图片 {info['file_name']}，已跳过")
            continue
        items.append((image_path, annotations[image_id]))
    split_items(items, output, val_ratio, seed)


def convert_voc(annotations_dir: Path, images_dir: Path, output: Path, val_ratio: float, seed: int):
    items = []
    for xml_path in sorted(annotations_dir.glob("*.xml")):
        root = ET.parse(xml_path).getroot()
        filename = root.findtext("filename") or (xml_path.stem + ".jpg")
        image_path = find_image(images_dir, filename)
        if image_path is None:
            print(f"警告：找不到图片 {filename}，已跳过")
            continue
        size = root.find("size")
        if size is None:
            raise RuntimeError(f"VOC 文件缺少 size 节点：{xml_path}")
        width, height = int(size.findtext("width", "0")), int(size.findtext("height", "0"))
        lines = []
        for obj in root.findall("object"):
            cid = class_id(obj.findtext("name", ""))
            if cid is None:
                continue
            polygon_node = obj.find("polygon")
            points = []
            if polygon_node is not None:
                for pt in polygon_node.findall("pt"):
                    x, y = pt.findtext("x"), pt.findtext("y")
                    if x is not None and y is not None:
                        points.append((float(x), float(y)))
            if len(points) < 3:
                # Pascal VOC's standard bbox is not a pixel mask. This conversion
                # uses a rectangle polygon as an approximate segmentation target.
                bbox = obj.find("bndbox")
                if bbox is None:
                    continue
                xmin, ymin = float(bbox.findtext("xmin", "0")), float(bbox.findtext("ymin", "0"))
                xmax, ymax = float(bbox.findtext("xmax", "0")), float(bbox.findtext("ymax", "0"))
                points = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
            normalized = normalize_polygon(points, width, height)
            if normalized:
                lines.append(f"{cid} " + " ".join(f"{v:.6f}" for v in normalized))
        items.append((image_path, lines))
    split_items(items, output, val_ratio, seed)


def main():
    parser = argparse.ArgumentParser(description="将 COCO 实例分割或 Pascal VOC 标注转换为 YOLOv8-Seg 数据集")
    parser.add_argument("--format", choices=["coco", "voc"], required=True)
    parser.add_argument("--images", required=True, help="原始图片目录")
    parser.add_argument("--output", required=True, help="输出 YOLO 数据集目录")
    parser.add_argument("--json", help="COCO instances JSON 文件")
    parser.add_argument("--annotations", help="VOC XML 标注目录")
    parser.add_argument("--val-ratio", type=float, default=0.2)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    if not 0 <= args.val_ratio < 1:
        parser.error("--val-ratio 必须在 [0,1) 范围内")
    images_dir = Path(args.images).resolve()
    output = Path(args.output).resolve()
    if not images_dir.is_dir():
        parser.error(f"图片目录不存在：{images_dir}")
    if args.format == "coco":
        if not args.json:
            parser.error("COCO 转换需要 --json")
        convert_coco(Path(args.json).resolve(), images_dir, output, args.val_ratio, args.seed)
    else:
        if not args.annotations:
            parser.error("VOC 转换需要 --annotations")
        convert_voc(Path(args.annotations).resolve(), images_dir, output, args.val_ratio, args.seed)


if __name__ == "__main__":
    main()
