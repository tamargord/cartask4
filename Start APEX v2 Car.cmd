@echo off
setlocal
cd /d "%~dp0" || exit /b 1
call "Race continuous.cmd" --check || goto failed
set "OPENCV_FFMPEG_CAPTURE_OPTIONS=rtsp_transport;udp|fflags;nobuffer|flags;low_delay|max_delay;0|reorder_queue_size;0"
".venv\Scripts\python.exe" -m src.hardware.drive_v2 --config configs/apex_v2_real_car.json --seconds 60 --preview --record output/real-v2
if not errorlevel 1 exit /b 0
:failed
echo Check Python, the car Wi-Fi connection (172.16.11.1), and the error above.
pause
exit /b 1
