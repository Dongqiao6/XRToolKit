@echo off
setlocal DisableDelayedExpansion
set "PILOT_LOG=latest"
if not "%~1"=="" set "PILOT_LOG=%~f1"
pushd "%~dp0.." || exit /b 1
python -B -m quest_s5_lab.pilot --replay "%PILOT_LOG%"
set "ec=%ERRORLEVEL%"
if not "%ec%"=="0" pause
popd
exit /b %ec%
