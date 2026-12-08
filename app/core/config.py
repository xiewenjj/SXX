from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .grading import GradeSettings
from app.utils.paths import bundled_config_path, default_config_path

DEFAULT_CONFIG: dict[str, Any] = {
    "model_path": "",
    "confidence": 0.25,
    "image_size": 640,
    "device": "",
    "preprocess": True,
    "color_correction": True,
    "suppress_highlights": False,
    "grade": GradeSettings().to_dict(),
}


def load_config() -> dict[str, Any]:
    target = default_config_path()
    if not target.exists():
        source = bundled_config_path()
        if source.exists():
            target.write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
    if target.exists():
        try:
            data = json.loads(target.read_text(encoding="utf-8"))
            merged = DEFAULT_CONFIG.copy()
            merged.update(data)
            merged["grade"] = {**DEFAULT_CONFIG["grade"], **data.get("grade", {})}
            return merged
        except (OSError, json.JSONDecodeError):
            pass
    return DEFAULT_CONFIG.copy()


def save_config(data: dict[str, Any]) -> None:
    target = default_config_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def grade_settings_from_config(config: dict[str, Any]) -> GradeSettings:
    return GradeSettings(**config.get("grade", {}))
