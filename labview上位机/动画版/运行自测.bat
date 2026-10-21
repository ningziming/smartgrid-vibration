@echo off
setlocal
"%~dp0engine\SmartGridAnimationSelfTest.exe" --self-test "%~dp0测试报告"
pause
endlocal
