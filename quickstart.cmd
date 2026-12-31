@echo off
rem Double-click: sets up, updates and starts the flight simulator. Options: see quickstart.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0quickstart.ps1" %*
set result=%errorlevel%
if not %result%==0 pause
exit /b %result%
