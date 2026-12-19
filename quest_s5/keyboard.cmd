@echo off
setlocal DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
python -B -m quest_s5_lab.pilot
set "rc=%errorlevel%"
popd
if not "%rc%"=="0" pause
exit /b %rc%
