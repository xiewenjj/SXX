import importlib.util
from pathlib import Path

import numpy as np

MODULE_PATH = Path(__file__).resolve().parents[1] / "tools" / "evaluate_baselines.py"
SPEC = importlib.util.spec_from_file_location("evaluate_baselines", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_instance_ap_perfect_mask():
    mask = np.zeros((8, 8), dtype=bool)
    mask[2:6, 2:6] = True
    predictions = {0: [{"image_index": 0, "score": 0.7, "mask": mask}]}
    ground_truth = {0: {0: [mask]}}

    result = MODULE.instance_ap(predictions, ground_truth, 0, 0.5)
    assert result["AP"] == 1.0
    assert result["precision"] == 1.0
    assert result["recall"] == 1.0


def test_instance_ap_duplicate_prediction_is_false_positive():
    mask = np.zeros((8, 8), dtype=bool)
    mask[1:5, 1:5] = True
    predictions = {
        0: [
            {"image_index": 0, "score": 0.9, "mask": mask},
            {"image_index": 0, "score": 0.4, "mask": mask},
        ]
    }
    ground_truth = {0: {0: [mask]}}

    result = MODULE.instance_ap(predictions, ground_truth, 0, 0.5)
    assert result["AP"] == 1.0
    assert result["precision"] == 0.5
    assert result["recall"] == 1.0


def test_instance_metrics_count_predictions_for_absent_classes_as_false_positives():
    mask = np.zeros((8, 8), dtype=bool)
    mask[2:6, 2:6] = True
    predictions = {
        0: [{"image_index": 0, "score": 0.9, "mask": mask}],
        1: [{"image_index": 0, "score": 0.8, "mask": mask}],
    }
    ground_truth = {0: {0: [mask], 1: []}}

    result = MODULE.evaluate_mask_instance_map(predictions, ground_truth)
    assert result["mAP_mask50"] == 1.0
    assert result["precision_at_0.5"] == 0.5
    assert result["recall_at_0.5"] == 1.0
