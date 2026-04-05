@echo off
setlocal

call "%~dp0build.bat"
if errorlevel 1 exit /b 1

echo [test] Running smoke test
"%~dp0..\build\vsat_smoke_test.exe"
exit /b %errorlevel%
