@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0MiaoBoard-Tools.ps1" -Mode Setup
if errorlevel 1 echo Setup failed. Read the error above.
pause
