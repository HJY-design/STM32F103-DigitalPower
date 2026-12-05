@echo off
rem Compile the actual high power firmware logic; no GPIO is accessed.
setlocal
set psu_native_profile=tests_maxpower
set psu_native_defines=
if "%~1"=="full" (
  set psu_native_profile=tests_fullpower
  set psu_native_defines=/DPSU_PD_CONTRACT_MA=3350 /DPSU_BKIN_BOTTOM_OHM=20000 /DPSU_L_REFERENCE_NH=47000 /DPSU_L_MIN_NH=37600
)
call "D:\VS\VC\Auxiliary\Build\vcvars64.bat" >nul
cd /d "%~dp0.."
if not exist "Build\%psu_native_profile%" mkdir "Build\%psu_native_profile%"
cl /nologo /std:c11 /O2 /W4 /utf-8 /D_CRT_SECURE_NO_WARNINGS /DPSU_ENABLE_CONTROL=1 /DPSU_MAX_POWER=1 %psu_native_defines% /I App\Inc tests\test_maxpower.c App\Src\psu.c App\Src\pwm.c App\Src\power.c App\Src\measurement.c App\Src\nv.c /FoBuild\%psu_native_profile%\ /FeBuild\%psu_native_profile%\test_maxpower.exe > Build\%psu_native_profile%\compile.log 2>&1
if errorlevel 1 (
  type Build\%psu_native_profile%\compile.log
  exit /b 1
)
Build\%psu_native_profile%\test_maxpower.exe > Build\%psu_native_profile%\results.txt
set psu_test_exit=%errorlevel%
type Build\%psu_native_profile%\results.txt
exit /b %psu_test_exit%
