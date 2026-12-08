import pytest

from app.core.grading import GradeSettings, calculate_grade


def test_grade_one_for_small_defect_ratio():
    result = calculate_grade({"black_spot": 5}, 1000, GradeSettings())
    assert result.grade == 1
    assert result.raw_defect_percent == pytest.approx(0.5)


def test_grade_two_for_medium_defect_ratio():
    result = calculate_grade({"black_spot": 20}, 1000, GradeSettings())
    assert result.grade == 2
    assert result.weighted_defect_percent == pytest.approx(2.0)


def test_defect_type_weight_changes_grade():
    result = calculate_grade({"blossom_end_rot": 40}, 1000, GradeSettings())
    assert result.weighted_defect_percent == pytest.approx(6.0)
    assert result.grade == 3


def test_zero_fruit_area_is_rejected():
    with pytest.raises(ValueError):
        calculate_grade({"black_spot": 1}, 0)


def test_invalid_thresholds_are_rejected():
    with pytest.raises(ValueError):
        calculate_grade({}, 100, GradeSettings(grade1_max_percent=6, grade2_max_percent=5))
