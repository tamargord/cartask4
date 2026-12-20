@echo off
cd /d "%~dp0"
".venv\Scripts\python.exe" -m src.web --host 0.0.0.0 --open-browser
if errorlevel 1 pause
