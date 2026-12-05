@echo off
rem Exercise startup/fault boundaries in every actual firmware configuration.
setlocal
if not exist "D:\VS\VC\Auxiliary\Build\vcvars64.bat" (
  echo MSVC missing. Edit vcvars64 path in this file.
  exit /b 2
)
call "D:\VS\VC\Auxiliary\Build\vcvars64.bat" >nul
cd /d "%~dp0.."
call :profile BringUp "/DPSU_ENABLE_CONTROL=0 /DPSU_MAX_POWER=0"
if errorlevel 1 exit /b 1
call :profile Control "/DPSU_ENABLE_CONTROL=1 /DPSU_MAX_POWER=0"
if errorlevel 1 exit /b 1
call :profile MaxPower "/DPSU_ENABLE_CONTROL=1 /DPSU_MAX_POWER=1"
if errorlevel 1 exit /b 1
call :profile MaxPower67_R20k_L47 "/DPSU_ENABLE_CONTROL=1 /DPSU_MAX_POWER=1 /DPSU_PD_CONTRACT_MA=3350 /DPSU_BKIN_BOTTOM_OHM=20000 /DPSU_L_REFERENCE_NH=47000 /DPSU_L_MIN_NH=37600"
exit /b %errorlevel%

:profile
set psu_startup_folder=Build\tests_startup_%~1
if not exist "%psu_startup_folder%" mkdir "%psu_startup_folder%"
cl /nologo /std:c11 /O2 /W4 /utf-8 /D_CRT_SECURE_NO_WARNINGS %~2 /I App\Inc tests\test_startup.c App\Src\psu.c App\Src\pwm.c App\Src\power.c App\Src\measurement.c /Fo%psu_startup_folder%\ /Fe%psu_startup_folder%\test_startup.exe > "%psu_startup_folder%\compile.log" 2>&1
if errorlevel 1 (
  type "%psu_startup_folder%\compile.log"
  exit /b 1
)
"%psu_startup_folder%\test_startup.exe" > "%psu_startup_folder%\results.txt"
set psu_startup_exit=%errorlevel%
echo %~1
type "%psu_startup_folder%\results.txt"
exit /b %psu_startup_exit%
