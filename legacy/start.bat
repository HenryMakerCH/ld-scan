@echo off
cd /d "%~dp0"
set PY=%~dp0..\.venv\Scripts\python.exe
if not exist "%PY%" (
  echo venv missing, run: uv venv .venv ^&^& uv pip install --python .venv\Scripts\python.exe pyserial websockets
  pause
  exit /b 1
)
rem 默认走 WiFi 桥 192.168.1.101:8889；传 usb 走 ESP32-C3 的 USB 串口；也可手动传 COM8 / auto
set PORT=%~1
if "%PORT%"=="" set PORT=tcp://192.168.1.101:8889
if "%PORT%"=="usb" set PORT=auto
echo [start] lidar bridge %PORT% -^> http://127.0.0.1:8777/index.html
start "" http://127.0.0.1:8777/index.html
"%PY%" bridge.py --port %PORT% --baud 230400
