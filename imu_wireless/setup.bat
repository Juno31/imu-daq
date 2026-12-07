@echo off
rem One-time setup for IMU Wireless (IMU Record): Python packages + the "IMU Record" desktop shortcut.
rem Uses the conda env "daq" (shared with IMU DAQ) when conda is available, otherwise the project's .venv
rem (imu_daq\.venv), which is where start.bat looks for Python. No goto labels: safe with LF line endings.
cd /d "%~dp0"
set "FAILED="
where conda >nul 2>nul
if %errorlevel%==0 (
  call conda env list | findstr /b /c:"daq " >nul
  if errorlevel 1 (
    echo Creating conda env "daq" ...
    call conda create -y -n daq -c conda-forge python=3.11 "numpy>=1.24" "pandas>=2.0" "pyserial>=3.5" || set "FAILED=1"
  ) else (
    echo Updating conda env "daq" ...
    call conda install -y -n daq -c conda-forge "numpy>=1.24" "pandas>=2.0" "pyserial>=3.5" || set "FAILED=1"
  )
  rem ffmpeg for the Review video player, not fatal - the GUI installs it on first use
  call conda run -n daq python -m pip install "imageio-ffmpeg>=0.5"
) else (
  echo conda not found - using .venv with the system Python ...
  if not exist "..\.venv\Scripts\python.exe" python -m venv "..\.venv" || set "FAILED=1"
  if not defined FAILED "..\.venv\Scripts\python.exe" -m pip install --upgrade pip || set "FAILED=1"
  if not defined FAILED "..\.venv\Scripts\python.exe" -m pip install -r requirements.txt || set "FAILED=1"
)
if not defined FAILED powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0make_shortcut.ps1" || set "FAILED=1"
echo.
if defined FAILED (
  echo Setup failed - see the messages above.
) else (
  echo Done. Double-click "IMU Record" on the desktop ^(or start.bat^) to open the GUI.
)
pause
if defined FAILED exit /b 1
exit /b 0
