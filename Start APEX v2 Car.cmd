@echo off
setlocal
cd /d "%~dp0" || exit /b 1
call "Race continuous.cmd" --check || goto failed
set "OPENCV_FFMPEG_CAPTURE_OPTIONS=rtsp_transport;tcp|threads;1"
".venv\Scripts\python.exe" -m src.hardware.drive_v2 --config configs/apex_v2_real_car.json --dry-run --seconds 90 --preview
if not errorlevel 1 exit /b 0
:failed
echo Check Python, the car Wi-Fi connection, and the error above.
pause
exit /b 1
