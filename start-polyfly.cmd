@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\Start-PolyFly.ps1" -WithRViz %*
exit /b %ERRORLEVEL%
