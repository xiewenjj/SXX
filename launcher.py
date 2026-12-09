"""PyInstaller entry point; keeps the repository root on the import path."""

import app.ui.dialogs
import app.ui.dataset_dialog
import app.ui.camera_dialog
import app.ui.workers

from app.main import main


if __name__ == "__main__":
    raise SystemExit(main())
