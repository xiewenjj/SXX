@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
where py >nul 2>nul
if errorlevel 1 (
  echo 未检测到 Python。请先安装 Python 3.11 x64，并勾选 Add Python to PATH。
  pause
  exit /b 1
)
py -3.11 -m venv .venv
if errorlevel 1 goto :error
call .venv\Scripts\activate.bat
python -m pip install --upgrade pip
python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
if errorlevel 1 goto :error
python -m pip install -r requirements.txt
if errorlevel 1 goto :error
echo.
echo 环境安装完成。双击 run_windows.bat 启动软件。
pause
exit /b 0
:error
echo 安装失败，请检查网络与 Python 环境。
pause
exit /b 1
