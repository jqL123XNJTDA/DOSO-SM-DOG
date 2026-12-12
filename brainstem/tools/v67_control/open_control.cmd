@echo off
setlocal
python.exe -B "%~dp0pc_bridge.py" open
if errorlevel 1 pause
