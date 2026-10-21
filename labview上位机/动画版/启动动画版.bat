@echo off
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0..\..\tools\start-animation.ps1"
if errorlevel 1 (
    echo Animation startup failed. See docs/QUICKSTART.md.
    pause
    exit /b 1
)
endlocal
