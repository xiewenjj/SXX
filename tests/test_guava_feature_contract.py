import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from app.core.engine import canonical_class
from app.core.evaluation import CLASS_ORDER, _truth_masks
from tools.convert_labelme import CLASS_NAMES, convert_labelme
from tools.convert_dataset import CLASS_NAMES as OTHER_CLASS_NAMES, class_id
from app.core.baselines import CLASS_NAMES as BASELINE_CLASS_NAMES


def _shape(label, x0):
    return {
        "label": label,
        "points": [[x0, 2], [x0 + 8, 2], [x0 + 8, 10], [x0, 10]],
        "group_id": None,
        "shape_type": "polygon",
        "flags": {},
    }


def test_guava_class_contract_matches_the_supplied_five_class_dataset():
    expected = [
        "guava", "disease_spot", "scab", "sunburn", "blossom_end_rot"
    ]
    assert CLASS_NAMES == expected
    assert OTHER_CLASS_NAMES == expected
    assert BASELINE_CLASS_NAMES == expected
    assert CLASS_ORDER == expected

    config = yaml.safe_load(Path("configs/guava_seg.yaml").read_text(encoding="utf-8"))
    assert [config["names"][index] for index in range(5)] == expected

    assert class_id("Healthy") == 0
    assert class_id("fruit") == 0
    assert class_id("Anthracnose") == 1
    assert class_id("Scab") == 2
    assert class_id("Styler end root") == 4
    assert class_id("black spot") is None

    assert canonical_class("Healthy") == "guava"
    assert canonical_class("fruit") == "guava"
    assert canonical_class("Scab") == "scab"
    assert canonical_class("Anthracnose") == "disease_spot"
    # Runtime compatibility remains for externally trained models, but black
    # spot is not injected into the user's current five-class training schema.
    assert canonical_class("black spot") == "black_spot"


def test_labelme_conversion_keeps_healthy_and_scab_separate(tmp_path: Path):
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
    assert report["instances"]["disease_spot"] == 1

    labels = next((output / "labels" / "train").glob("*.txt"))
    class_ids = [int(line.split()[0]) for line in labels.read_text().splitlines()]
    assert class_ids == [0, 2, 1]

    yaml_text = (output / "data.yaml").read_text(encoding="utf-8")
    assert "  0: guava" in yaml_text
    assert "  1: disease_spot" in yaml_text
    assert "  2: scab" in yaml_text
    assert "  4: blossom_end_rot" in yaml_text
    assert "black_spot" not in yaml_text


def test_evaluation_allocates_separate_mask_for_scab():
    assert CLASS_ORDER[2] == "scab"
    label = Path("scab.txt")
    label.write_text("2 0.1 0.1 0.9 0.1 0.9 0.9 0.1 0.9\\n", encoding="utf-8")
    try:
        masks = _truth_masks(label, 20, 20)
        assert len(masks) == 5
        assert int(masks[2].sum()) > 0
        assert int(masks[1].sum()) == 0
    finally:
        label.unlink(missing_ok=True)


def test_segmentation_engine_keeps_scab_area_separate_from_fruit():
    class Tensor:
        def __init__(self, value):
            self.value = np.asarray(value)

        def cpu(self):
            return self

        def numpy(self):
            return self.value

    class Boxes:
        cls = Tensor([0, 1])
        conf = Tensor([0.99, 0.95])
        xyxy = Tensor([[2, 2, 18, 18], [5, 5, 10, 10]])

    class Masks:
        def __init__(self):
            fruit = np.zeros((20, 20), dtype=np.uint8)
            fruit[2:18, 2:18] = 1
            scab = np.zeros((20, 20), dtype=np.uint8)
            scab[5:10, 5:10] = 1
            self.data = Tensor([fruit, scab])

    class Prediction:
        boxes = Boxes()
        masks = Masks()

    class Model:
        names = {0: "fruit", 1: "scab"}

        def predict(self, **kwargs):
            return [Prediction()]

    from app.core.engine import GuavaSegmentationEngine

    engine = GuavaSegmentationEngine()
    engine.model = Model()
    engine.class_names = Model.names
    result = engine.predict(
        np.zeros((20, 20, 3), dtype=np.uint8),
        do_preprocess=False,
    )
    assert result.fruit_area == 256
    assert result.defect_area_by_class["scab"] == 25
    assert result.defect_area_by_class.get("disease_spot", 0) == 0
