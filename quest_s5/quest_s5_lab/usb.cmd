@echo off
setlocal DisableDelayedExpansion
pushd "%~dp0.." || exit /b 1
python -B -u -m quest_s5_lab.connect_usb %*
set "ec=%ERRORLEVEL%"
popd
if "%~1"=="" pause
exit /b %ec%
