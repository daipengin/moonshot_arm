@echo off
rem Silver-arm PC: silver B601 follows the white arm on the other PC. Ctrl+C stops.
cd /d "%~dp0"
uv run python arm.py teleop --remote %*
pause
