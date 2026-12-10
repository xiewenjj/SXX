import json
from pathlib import Path

import cv2
import numpy as np

from app.core.engine import canonical_class
from app.core.evaluation import CLASS_ORDER, _truth_masks
from tools.convert_labelme import CLASS_NAMES, convert_labelme


def _shape(label, x0):
    return {
        "label": label,
        "points": [[x0, 2], [x0 + 8, 2], [x0 + 8, 10], [x0, 10]],
        "group_id": None,
        "shape_type": "polygon",
        "flags": {},
    }


def test_guava_class_contract_keeps_healthy_and_scab_separate():
    assert CLASS_NAMES[:5] == [
        "guava", "disease_spot", "scab", "sunburn", "blossom_end_rot"
    ]
    assert CLASS_NAMES[5] == "black_spot"
    assert canonical_class("Healthy") == "guava"
    assert canonical_class("fruit") == "guava"
    assert canonical_class("Scab") == "scab"
    assert canonical_class("black spot") == "black_spot"
    assert canonical_class("Anthracnose") == "disease_spot"


def test_labelme_conversion_writes_separate_scab_and_black_spot_classes(tmp_path: Path):
    source = tmp_path / "source"
    source.mkdir()
    image = np.full((16, 16, 3), 180, dtype=np.uint8)
    assert cv2.imwrite(str(source / "sample.jpg"), image)
    annotation = {
        "version": "5.0",
        "flags": {},
        "shapes": [
            _shape("Healthy", 1),
            _shape("Scab", 3),
            _shape("black spot", 5),
            _shape("Anthracnose", 7),
        ],
        "imagePath": "sample.jpg",
        "imageHeight": 16,
        "imageWidth": 16,
    }
    (source / "sample.json").write_text(
        json.dumps(annotation), encoding="utf-8"
    )

    output = tmp_path / "dataset"
    report = convert_labelme([source], output, val_ratio=0, test_ratio=0)
    assert report["images"] == 1
    assert report["instances"]["guava"] == 1
    assert report["instances"]["scab"] == 1
    assert report["instances"]["black_spot"] == 1
    assert report["instances"]["disease_spot"] == 1

    labels = next((output / "labels" / "train").glob("*.txt"))
    class_ids = [int(line.split()[0]) for line in labels.read_text().splitlines()]
    assert class_ids == [0, 2, 5, 1]

    yaml_text = (output / "data.yaml").read_text(encoding="utf-8")
    assert "  0: guava" in yaml_text
    assert "  2: scab" in yaml_text
    assert "  5: black_spot" in yaml_text


def test_evaluation_allocates_mask_for_black_spot_class():
    assert CLASS_ORDER[-1] == "black_spot"
    label = Path("black_spot.txt")
    label.write_text("5 0.1 0.1 0.9 0.1 0.9 0.9 0.1 0.9\n", encoding="utf-8")
    try:
        masks = _truth_masks(label, 20, 20)
        assert len(masks) == 6
        assert int(masks[5].sum()) > 0
        assert int(masks[2].sum()) == 0
    finally:
        label.unlink(missing_ok=True)
