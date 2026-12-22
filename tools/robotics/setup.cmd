@echo off
setlocal
set "ENV=%LOCALAPPDATA%\CGCS\robot-env"
if not exist "%ENV%\Scripts\python.exe" (
  python -m venv "%ENV%" || exit /b 1
)
"%ENV%\Scripts\python.exe" -m pip install --only-binary=:all: -r "%~dp0requirements.txt" || exit /b 1
"%ENV%\Scripts\python.exe" -I -c "import numpy, mujoco, defusedxml; print('CGCS robot backend ready',mujoco.__version__)"
