@echo off
setlocal DisableDelayedExpansion
pushd "%~dp0.." || exit /b 1
python -B -m quest_s5_lab.report latest --open
set "ec=%ERRORLEVEL%"
if not "%ec%"=="0" pause
popd
exit /b %ec%
