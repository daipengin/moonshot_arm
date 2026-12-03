@echo off
rem White-arm PC: send the white Arm 102 angles to the silver-arm PC. Ctrl+C stops.
rem Usage: double-click and type the silver-arm PC's IP, or: Start_Leader_Send.cmd 192.168.0.20
cd /d "%~dp0"
set TARGET=%1
if "%TARGET%"=="" set /p TARGET=Silver-arm PC IP address: 
uv run python arm.py leader-send --to %TARGET%
pause
