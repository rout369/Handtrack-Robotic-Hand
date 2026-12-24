@echo off
REM One command for the whole robot hand: camera -> analyzer -> viewer server. Double-click it, or run it from
REM the HandTrack folder (with your Python venv active).
REM
REM  * The first time (no calibration.json) it calibrates: follow the messages in THIS window.
REM    Hold your hand OPEN, palm toward the camera, fingers up, wrist straight; then make a FIST.
REM  * It opens the viewer in your browser by itself. Keep this window and the camera window running.
REM  * Stop with q in the camera window, then press Ctrl+C here to close the viewer server.
cd /d "%~dp0"
if not exist cpp\build-win\stream_analyzer.exe (
  echo Build the analyzer first:  cd cpp ^& build_windows.bat
  pause
  exit /b 1
)
if exist calibration.json (
  set CAL=--calib calibration.json
) else (
  set CAL=--calibrate calibration.json
)
REM open the browser a few seconds from now, when the server is up (the page keeps retrying the camera link)
start "" cmd /c "timeout /t 3 /nobreak >nul & start http://localhost:8000/viewer/index.html"
python python\camera.py --stdout | cpp\build-win\stream_analyzer.exe --joints %CAL% | python robot\server.py
 