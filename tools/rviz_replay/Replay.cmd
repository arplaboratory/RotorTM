@echo off
pushd "%~dp0"
wsl.exe -d Ubuntu-20.04 -- bash ./replay.sh
if errorlevel 1 pause
popd
