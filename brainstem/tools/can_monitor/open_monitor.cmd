@echo off
setlocal
cd /d "%~dp0"
curl.exe --noproxy "*" -fsS -o NUL http://127.0.0.1:18092/ 2>NUL
if errorlevel 1 (
  start "" pythonw.exe -B "%~dp0pc_view.py"
  timeout /t 1 /nobreak >NUL
)
start "" "http://127.0.0.1:18092/"
