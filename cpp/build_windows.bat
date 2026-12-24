@echo off
REM Builds stream_analyzer natively on Windows (MinGW g++ + CMake), so Python and C++
REM run on the SAME clock and the transfer / end-to-end latency numbers are exact.
REM Run this from the HandTrack\cpp folder:   build_windows.bat
cmake -S . -B build-win -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
if errorlevel 1 goto :fail
cmake --build build-win --target stream_analyzer
if errorlevel 1 goto :fail
echo.
echo Built: build-win\stream_analyzer.exe
goto :eof
:fail
echo Build failed. Check that g++ and cmake are on your PATH, or send me the error.
exit /b 1
 