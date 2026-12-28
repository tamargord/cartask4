@echo off
setlocal
set "OPENCV_FFMPEG_CAPTURE_OPTIONS=rtsp_transport;udp|threads;1|reorder_queue_size;0"
cd /d "%~dp0"
".venv\Scripts\python.exe" -m src.web.keyboard
if errorlevel 1 pause
