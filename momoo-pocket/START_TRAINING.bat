@echo off
REM Momoo Pocket: learn skills in the simulator (stand, walk, tricks). Double-click.
cd /d "%~dp0sim"
where python >nul 2>nul || (echo Install Python 3.12 from python.org, tick "Add to PATH". & pause & exit /b 1)
python -m pip install -q -r requirements.txt || (echo Install failed - send a screenshot to Claude. & pause & exit /b 1)
python learn.py --list
start "Momoo Pocket - dashboard" cmd /k python -m tensorboard.main --logdir runs
python learn.py all
python export_robot.py all
python learn.py --list
echo Done. Watch:  python play.py walk
pause
