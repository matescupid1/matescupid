@echo off
REM Momoo Pocket: train walking AND watch it learn live, side by side. Double-click.
cd /d "%~dp0sim"
where python >nul 2>nul || (echo Install Python 3.12 from python.org, tick "Add to PATH". & pause & exit /b 1)
python -m pip install -q -r requirements.txt || (echo Install failed - send a screenshot to Claude. & pause & exit /b 1)
set SKILL=%1
if "%SKILL%"=="" set SKILL=walk
echo Training "%SKILL%" in this window. A 3D window opens and shows each improved version.
start "Momoo Pocket - watch %SKILL% learn" cmd /k python watch.py %SKILL%
python learn.py %SKILL%
python export_robot.py %SKILL%
pause
