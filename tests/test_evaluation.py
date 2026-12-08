import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from app.core.evaluation import _resolve_images, _truth_masks


def test_truth_masks_rasterize_normalized_yolo_polygon(tmp_path):
    label = tmp_path / "sample.txt"
    label.write_text("1 0.25 0.25 0.75 0.25 0.75 0.75 0.25 0.75\n", encoding="utf-8")
    masks = _truth_masks(label, 100, 80)
    assert len(masks) == 5
    assert masks[1].sum() > 0
    assert masks[0].sum() == 0


def test_resolve_images_supports_image_folder_and_test_split(tmp_path):
    (tmp_path / "images" / "test").mkdir(parents=True)
    image = np.zeros((10, 12, 3), dtype=np.uint8)
    cv2.imwrite(str(tmp_path / "images" / "test" / "sample.png"), image)
    yaml_path = tmp_path / "data.yaml"
    yaml_path.write_text(yaml.safe_dump({"path": str(tmp_path), "test": "images/test", "val": "images/val"}), encoding="utf-8")
    resolved = _resolve_images(yaml.safe_load(yaml_path.read_text()), yaml_path, "test")
    assert len(resolved) == 1
    assert resolved[0].name == "sample.png"


def test_evaluate_uses_test_split_for_map_and_pixel_metrics(tmp_path):
    from types import SimpleNamespace

    from app.core.evaluation import evaluate_model

    root = tmp_path
    image_dir = root / "images" / "test"
    label_dir = root / "labels" / "test"
    image_dir.mkdir(parents=True)
    label_dir.mkdir(parents=True)
    image = np.zeros((16, 16, 3), dtype=np.uint8)
    cv2.imwrite(str(image_dir / "fruit.png"), image)
    (label_dir / "fruit.txt").write_text("0 0.1 0.1 0.9 0.1 0.9 0.9 0.1 0.9\n", encoding="utf-8")
    yaml_path = root / "data.yaml"
    yaml_path.write_text(yaml.safe_dump({"path": str(root), "train": "images/train", "val": "images/val", "test": "images/test"}), encoding="utf-8")

    class Model:
        names = {0: "guava"}

        def __init__(self):
            self.val_split = None

        def val(self, **kwargs):
            self.val_split = kwargs["split"]
            return SimpleNamespace(box=SimpleNamespace(mp=0.8, mr=0.7, map50=0.75, map=0.6), seg=SimpleNamespace(mp=0.8, mr=0.7, map50=0.75, map=0.6))

        def predict(self, **kwargs):
            return [SimpleNamespace(masks=None, boxes=None)]

    model = Model()
    result = evaluate_model(model, yaml_path, image_size=32)
    assert model.val_split == "test"
    assert result["split"] == "test"
    assert result["speed"]["evaluated_images"] == 1
