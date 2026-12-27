@echo off
setlocal
cd /d "%~dp0" || exit /b 1
set "PYTHON=.venv\Scripts\python.exe"
if exist "%PYTHON%" goto check
echo Setting up Python for this folder...
where py >nul 2>&1
if errorlevel 1 goto fallback
py -3 -m venv .venv || goto failed
goto check
:fallback
python -m venv .venv || goto failed
:check
"%PYTHON%" -c "import cv2, numpy" 2>nul
if not errorlevel 1 goto ready
echo Installing camera packages. Internet access is required for setup.
"%PYTHON%" -m pip install numpy==2.5.5 opencv-python==5.1.0.95 || goto failed
:ready
"%PYTHON%" -c "import rc_race as r; r.settings(True); r.model_for(True)" || goto failed
if /i "%~1"=="--check" exit /b 0
echo Place the RC car on a clear marked track. Keep the power switch accessible.
echo Windows will use the saved WL_FPV_CAR_98889910 Wi-Fi profile.
echo Press Q or Escape in the camera preview to stop.
choice /C YN /M "Start supervised driving with no lap or time limit"
if not "%errorlevel%"=="1" exit /b 0
set "OPENCV_FFMPEG_CAPTURE_OPTIONS=rtsp_transport;tcp|threads;1"
"%PYTHON%" rc_race.py --car --preview --continuous
set "RESULT=%errorlevel%"
echo Check that the car has stopped before leaving it.
pause
exit /b %RESULT%
:failed
echo Setup failed. Check Python 3.14, internet access and the error above.
if /i "%~1"=="--check" exit /b 1
pause
exit /b 1
