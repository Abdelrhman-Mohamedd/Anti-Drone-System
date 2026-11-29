@echo off
setlocal
cd /d "%~dp0"
if not exist "run_gui.py" (
    echo Put this launcher in the same folder as run_gui.py.
    pause
    exit /b 1
)
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\start_windows.ps1" %*
if errorlevel 1 (
    echo.
    echo Startup failed. Copy the error above when asking for help.
    pause
    exit /b 1
)
