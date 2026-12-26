@echo off
setlocal DisableDelayedExpansion
set "PILOT_LOG=latest"
if not "%~1"=="" set "PILOT_LOG=%~f1"
pushd "%~dp0" || exit /b 1
python -B -m quest_s5_lab.pilot --replay "%PILOT_LOG%"
set "rc=%errorlevel%"
popd
if not "%rc%"=="0" pause
exit /b %rc%
