"""PyInstaller entry point; keeps the repository root on the import path."""

from app.main import main


if __name__ == "__main__":
    raise SystemExit(main())
