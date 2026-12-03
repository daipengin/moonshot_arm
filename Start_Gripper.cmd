@echo off
rem Double-click: silver B601 gripper follows the white Arm 102 gripper. Ctrl+C stops.
cd /d "%~dp0"
uv run python arm.py gripper %*
pause
