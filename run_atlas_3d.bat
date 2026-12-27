@echo off
cd /d "%~dp0"
python -c "import mujoco" 2>nul
if errorlevel 1 (
  echo MuJoCo is not installed yet. Installing now...
  pip install mujoco
)
python python\atlas_3d.py %*
pause
