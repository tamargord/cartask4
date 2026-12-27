@echo off
setlocal
cd /d "%~dp0"
echo Place the car on the starting straight with the track clear.
echo Connect to the car Wi-Fi. Press Q or Escape in the preview to stop.
choice /C YN /M "Start autonomous driving without a time limit under your supervision"
if not "%errorlevel%"=="1" exit /b
set "OPENCV_FFMPEG_CAPTURE_OPTIONS=rtsp_transport;tcp|threads;1"
".venv\Scripts\python.exe" rc_race.py --car --preview --continuous
echo Drive ended. Review the status above before another run.
pause
