@echo off
cd /d "%~dp0"
".venv\Scripts\python.exe" -m src.web --remote
if errorlevel 1 pause
