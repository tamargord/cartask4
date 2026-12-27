@echo off
setlocal
cd /d "%~dp0" || exit /b 1
call "Race continuous.cmd" --check || goto failed
".venv\Scripts\python.exe" -m src.web --port 8081 --open-browser
if not errorlevel 1 exit /b 0
:failed
echo Check the setup or close any other simulator using port 8081.
pause
exit /b 1
