@echo off
REM Momoo Pocket Studio: add animations, train skills, watch them learn, test, export. Double-click.
title Momoo Pocket Studio
cd /d "%~dp0sim"
where python >nul 2>nul || (echo Install Python 3.12 from python.org and tick "Add to PATH". & pause & exit /b 1)
echo Getting everything ready (first time takes a few minutes)...
python -m pip install -q -r requirements.txt || (echo Install failed - send a screenshot to Claude. & pause & exit /b 1)
cd /d "%~dp0studio"
python studio.py
pause
