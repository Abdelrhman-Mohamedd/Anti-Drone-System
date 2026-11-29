@echo off
setlocal
cd /d "%~dp0"
call "%~dp0Start-Anti-Drone.cmd" --lan %*
