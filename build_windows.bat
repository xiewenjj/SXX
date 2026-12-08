@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
if not exist .venv\Scripts\activate.bat (
  echo 请先运行 install_windows.bat 安装环境。
  pause
  exit /b 1
)
call .venv\Scripts\activate.bat
python -m pip install pyinstaller pytest
python -m pytest -q
if errorlevel 1 goto :error
python -m PyInstaller --noconfirm --clean --windowed --onedir --name GuavaDefectInspector --add-data "configs;configs" --collect-all ultralytics --collect-all torch --collect-all torchvision --collect-all cv2 --collect-all PySide6 launcher.py
if errorlevel 1 goto :error
echo 编译完成：dist\GuavaDefectInspector\GuavaDefectInspector.exe
pause
exit /b 0
:error
echo 编译失败，请查看上方日志。
pause
exit /b 1
