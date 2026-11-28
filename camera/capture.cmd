@echo off
rem Overhead camera capture (Windows). Double-click for a live preview, or run from a
rem terminal with options, e.g.:  capture.cmd --lens wide120 --label skills5
rem       capture.cmd --list      (which device index is the camera)
rem       capture.cmd --help
rem uv downloads OpenCV (with its preview window), numpy, PyYAML and ffmpeg the first time.
rem "UNC paths are not supported" from cmd when started over \\wsl.localhost is harmless.
setlocal
set "UV=uv"
where uv >nul 2>nul || set "UV=%USERPROFILE%\.local\bin\uv.exe"
"%UV%" run --no-project --with opencv-contrib-python --with numpy --with pyyaml --with imageio-ffmpeg python "%~dp0capture.py" %*
rem A crash exits with a negative code, which "if errorlevel 1" misses.
if not "%ERRORLEVEL%"=="0" (echo exit code %ERRORLEVEL% & pause)
