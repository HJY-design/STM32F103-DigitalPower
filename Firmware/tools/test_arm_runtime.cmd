@echo off
rem Execute the actual linked ARM images; see tests/requirements-arm.txt.
setlocal
cd /d "%~dp0.."
python -X utf8 tests/test_arm_runtime.py --toolchain gcc %*
if errorlevel 1 exit /b 1
python -X utf8 tests/test_arm_runtime.py --toolchain keil %*
exit /b %errorlevel%
