@echo off
title MicoAir BLE bridge  (close this window to stop)
set "PY=%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
"%PY%" -c "import bleak" 2>nul || (
  echo Installing the Bluetooth library ^(bleak^), one time only...
  "%PY%" -m pip install --disable-pip-version-check bleak
)
"%PY%" "%~dp0ble_mavlink_bridge.py" %*
pause
