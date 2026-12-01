@echo off
chcp 65001 >nul
echo ============================================================
echo   Arduino 5舵机虚拟示教器 v16.4.1 (TCP标定 + 免安装 GPU PBR)
echo ============================================================
python --version >nul 2>&1
if errorlevel 1 (
    echo [错误] 未检测到 Python，请先安装 Python 3.10 ~ 3.12 并勾选 Add to PATH！
    pause
    exit /b 1
)
python -m pip install -r requirements.txt -i https://pypi.tuna.tsinghua.edu.cn/simple
python -m PyInstaller --noconfirm --clean --onefile --windowed ^
  --name "ArduinoRobotPendant" ^
  --version-file "version_info.txt" ^
  --hidden-import=matplotlib.backends.backend_qtagg ^
  --hidden-import=mpl_toolkits.mplot3d ^
  --hidden-import=serial.tools.list_ports ^
  --hidden-import=PySide6.QtOpenGLWidgets ^
  --hidden-import=OpenGL.platform.win32 ^
  --hidden-import=OpenGL.arrays.numpymodule ^
  --hidden-import=OpenGL.arrays.ctypesarrays ^
  teach_pendant.py
explorer "%~dp0dist"
pause
