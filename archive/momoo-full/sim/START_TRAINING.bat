@echo off
REM Momoo: one-click setup + learn every skill. Double-click this file.
cd /d "%~dp0"
where python >nul 2>nul
if errorlevel 1 (
    echo Python was not found. Install Python 3.12 from https://www.python.org/downloads/
    echo and tick "Add python.exe to PATH" during install, then run this file again.
    pause
    exit /b 1
)
echo === Installing the simulator and learning libraries (first run only) ===
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
if errorlevel 1 (
    echo Installing failed. Take a screenshot of this window and send it to Claude.
    pause
    exit /b 1
)
python learn.py --list
echo.
echo === Opening the learned skills in a second window ===
start "Momoo - show" cmd /k python play.py stand wave
echo === Opening the learning-curve dashboard: http://localhost:6006 ===
start "Momoo - dashboard" cmd /k python -m tensorboard.main --logdir runs
echo.
echo === Learning every skill not learned yet. Leave this window open. ===
echo === Ctrl+C stops it; double-click this file again to continue.   ===
python learn.py all
python learn.py --list
pause
