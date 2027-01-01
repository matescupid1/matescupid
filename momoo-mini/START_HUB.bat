@echo off
REM Momoo Mini Hub: hearing, voice, toddler brain, skill training. Double-click to start.
cd /d "%~dp0"
where python >nul 2>nul || (echo Install Python 3.12 from python.org, tick "Add to PATH". & pause & exit /b 1)
python -m pip install -q -r hub\requirements.txt -r sim\requirements.txt || (echo Install failed - send a screenshot to Claude. & pause & exit /b 1)
if not "%ANTHROPIC_API_KEY%"=="" goto ready
echo.
echo Momoo's brain needs a Claude API key. Get one at https://console.anthropic.com
set /p ANTHROPIC_API_KEY=Paste your API key here and press Enter: 
setx ANTHROPIC_API_KEY "%ANTHROPIC_API_KEY%" >nul
:ready
cd hub
echo Open the address below on your phone (same Wi-Fi) to see Momoo Mini's mind.
python hub.py
pause
