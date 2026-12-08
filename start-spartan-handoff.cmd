@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\Start-PolyFly.ps1" -WithRViz -SpartanHandoff %*
set "spartan_exit=%ERRORLEVEL%"
if not "%spartan_exit%"=="0" pause
exit /b %spartan_exit%
