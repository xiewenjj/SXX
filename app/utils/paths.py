from __future__ import annotations

import os
import sys
from pathlib import Path

APP_NAME = "GuavaDefectInspector"


def is_frozen() -> bool:
    return bool(getattr(sys, "frozen", False))


def bundle_dir() -> Path:
    """Directory containing bundled read-only application resources."""
    if is_frozen():
        return Path(getattr(sys, "_MEIPASS", Path(sys.executable).parent))
    return Path(__file__).resolve().parents[2]


def app_dir() -> Path:
    """Writable portable application directory beside the EXE (or project root)."""
    if is_frozen():
        executable_dir = Path(sys.executable).resolve().parent
        # The bundled SXXTools helper lives in <application>/tools; keep all
        # mutable data beside the primary C++ executable, not inside tools/.
        if executable_dir.name.lower() == "tools":
            return executable_dir.parent
        return executable_dir
    return bundle_dir()


def app_data_dir() -> Path:
    """All mutable application data stays inside the software directory."""
    path = app_dir() / "data"
    path.mkdir(parents=True, exist_ok=True)
    return path


def user_data_dir() -> Path:
    # Kept as a compatibility alias for existing callers.
    return app_data_dir()


def default_output_dir() -> Path:
    path = app_data_dir() / "output"
    path.mkdir(parents=True, exist_ok=True)
    return path


def default_config_path() -> Path:
    return app_data_dir() / "app_config.json"


def bundled_config_path() -> Path:
    return bundle_dir() / "configs" / "app_config.json"


# Redirect Ultralytics/PyTorch caches before those libraries are imported.
os.environ.setdefault("YOLO_CONFIG_DIR", str(app_data_dir() / "ultralytics"))
os.environ.setdefault("TORCH_HOME", str(app_data_dir() / "torch"))
