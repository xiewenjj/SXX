from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Mapping


DEFECT_CLASSES = {
    "black_spot": "黑斑",
    "disease_spot": "病斑",
    "scab": "疮痂病",
    "sunburn": "日烧",
    "blossom_end_rot": "花柱端腐病",
}


@dataclass(frozen=True)
class GradeSettings:
    """Initial engineering thresholds; tune them with verified grading samples."""

    grade1_max_percent: float = 1.0
    grade2_max_percent: float = 5.0
    black_spot_weight: float = 1.0
    disease_spot_weight: float = 1.2
    scab_weight: float = 1.2
    sunburn_weight: float = 1.1
    blossom_end_rot_weight: float = 1.5

    def weights(self) -> dict[str, float]:
        return {
            "black_spot": self.black_spot_weight,
            "disease_spot": self.disease_spot_weight,
            "scab": self.scab_weight,
            "sunburn": self.sunburn_weight,
            "blossom_end_rot": self.blossom_end_rot_weight,
        }

    def validate(self) -> None:
        if not (0 <= self.grade1_max_percent <= self.grade2_max_percent <= 100):
            raise ValueError("分级阈值必须满足 0 ≤ 一级上限 ≤ 二级上限 ≤ 100")
        if any(v <= 0 for v in self.weights().values()):
            raise ValueError("缺陷类型权重必须大于 0")

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class GradeResult:
    grade: int
    grade_name: str
    raw_defect_percent: float
    weighted_defect_percent: float
    conclusion: str


def calculate_grade(
    defect_area_by_class: Mapping[str, int | float],
    fruit_area: int | float,
    settings: GradeSettings | None = None,
) -> GradeResult:
    """Calculate union-area ratio and a type-weighted grade.

    `defect_area_by_class` must contain non-overlapping pixel areas (the inference
    engine clips each class mask to the fruit mask and unions same-class masks).
    Different defect classes may overlap; callers should preferably provide class
    masks whose pixels are assigned once. The engine does so before this function.
    """
    cfg = settings or GradeSettings()
    cfg.validate()
    if fruit_area <= 0:
        raise ValueError("果实区域面积必须大于 0")

    raw_area = sum(max(0.0, float(v)) for v in defect_area_by_class.values())
    raw_percent = raw_area / float(fruit_area) * 100.0
    weighted_area = 0.0
    weights = cfg.weights()
    for class_name, area in defect_area_by_class.items():
        weighted_area += max(0.0, float(area)) * weights.get(class_name, 1.0)
    weighted_percent = weighted_area / float(fruit_area) * 100.0

    if weighted_percent <= cfg.grade1_max_percent:
        grade, name, conclusion = 1, "一级完好果", "果皮缺陷占比较低，达到一级初始分级条件。"
    elif weighted_percent <= cfg.grade2_max_percent:
        grade, name, conclusion = 2, "二级轻微缺陷果", "存在一定表皮缺陷，达到二级初始分级条件。"
    else:
        grade, name, conclusion = 3, "三级严重缺陷果", "缺陷占比较高，达到三级初始分级条件。"

    return GradeResult(
        grade=grade,
        grade_name=name,
        raw_defect_percent=raw_percent,
        weighted_defect_percent=weighted_percent,
        conclusion=conclusion,
    )
