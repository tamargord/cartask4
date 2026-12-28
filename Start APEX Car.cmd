@echo off
setlocal
cd /d "%~dp0" || exit /b 1
call "Race continuous.cmd" --check || goto failed
".venv\Scripts\python.exe" -c "from car_wifi import ensure_car_wifi; ensure_car_wifi()" || goto failed
set "OPENCV_FFMPEG_CAPTURE_OPTIONS=rtsp_transport;tcp|threads;1"
".venv\Scripts\python.exe" -m src.web --car --open-browser
if not errorlevel 1 exit /b 0
:failed
echo Check Python, the saved car Wi-Fi profile and the error above.
pause
exit /b 1
