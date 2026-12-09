import numpy as np

from app.core.engine import GuavaSegmentationEngine
from app.core.grading import GradeSettings


class Tensor:
    def __init__(self, value):
        self.value = np.asarray(value)

    def cpu(self):
        return self

    def numpy(self):
        return self.value


class FakeBoxes:
    def __init__(self):
        self.cls = Tensor([0, 1])
        self.conf = Tensor([0.99, 0.90])
        self.xyxy = Tensor([[5, 5, 45, 45], [15, 15, 25, 25]])


class FakeMasks:
    def __init__(self):
        fruit = np.zeros((50, 50), dtype=np.uint8)
        fruit[5:45, 5:45] = 1
        defect = np.zeros((50, 50), dtype=np.uint8)
        defect[15:25, 15:25] = 1
        self.data = Tensor([fruit, defect])


class FakePrediction:
    masks = FakeMasks()
    boxes = FakeBoxes()


class FakeModel:
    names = {0: "guava", 1: "black_spot"}

    def predict(self, **kwargs):
        return [FakePrediction()]


def test_segmentation_area_quantification_and_grade():
    engine = GuavaSegmentationEngine(settings=GradeSettings())
    engine.model = FakeModel()
    engine.class_names = FakeModel.names
    image = np.zeros((50, 50, 3), dtype=np.uint8)
    result = engine.predict(image, do_preprocess=False)
    assert result.fruit_area == 1600
    assert result.defect_area_by_class["black_spot"] == 100
    assert result.grade.raw_defect_percent == 6.25
    assert result.grade.grade == 3
    assert result.annotated.shape == image.shape


def test_morphology_and_connected_components_remove_tiny_islands():
    from app.core.engine import clean_binary_mask

    mask = np.zeros((30, 30), dtype=np.uint8)
    mask[5:20, 5:20] = 1
    mask[1, 1] = 1
    cleaned = clean_binary_mask(mask, min_component_area=3, kernel_size=3)
    assert cleaned[10, 10]
    assert not cleaned[1, 1]
    assert cleaned.sum() >= 225


def test_zero_defect_prediction_is_not_automatically_graded_as_healthy():
    class FruitOnlyBoxes:
        cls = Tensor([0])
        conf = Tensor([0.99])
        xyxy = Tensor([[5, 5, 45, 45]])

    class FruitOnlyMasks:
        def __init__(self):
            fruit = np.zeros((50, 50), dtype=np.uint8)
            fruit[5:45, 5:45] = 1
            self.data = Tensor([fruit])

    class FruitOnlyPrediction:
        masks = FruitOnlyMasks()
        boxes = FruitOnlyBoxes()

    class FruitOnlyModel:
        names = {0: "guava"}

        def predict(self, **kwargs):
            return [FruitOnlyPrediction()]

    engine = GuavaSegmentationEngine()
    engine.model = FruitOnlyModel()
    engine.class_names = FruitOnlyModel.names
    image = np.zeros((50, 50, 3), dtype=np.uint8)
    result = engine.predict(image, do_preprocess=False)

    assert result.fruit_area == 1600
    assert int(result.defect_mask.sum()) == 0
    assert result.grade.grade == 0
    assert result.grade.grade_name == "待人工复核"
    assert any("不能据此判定" in warning for warning in result.warnings)


def test_styler_end_root_dataset_label_maps_to_blossom_end_rot():
    from app.core.engine import canonical_class

    assert canonical_class("Styler end Root") == "blossom_end_rot"
    assert canonical_class("stylar end rot") == "blossom_end_rot"
    assert canonical_class("Stylar end Root") == "blossom_end_rot"
