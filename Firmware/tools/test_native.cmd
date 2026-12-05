@echo off
rem Compile and run the actual firmware logic on the host using MSVC.
setlocal
if not exist "D:\VS\VC\Auxiliary\Build\vcvars64.bat" (
  echo MSVC missing. Edit vcvars64 path in this file.
  exit /b 2
)
call "D:\VS\VC\Auxiliary\Build\vcvars64.bat" >nul
cd /d "%~dp0.."
if not exist "Build\tests" mkdir "Build\tests"
cl /nologo /std:c11 /O2 /W4 /utf-8 /D_CRT_SECURE_NO_WARNINGS /I App\Inc tests\test_logic.c App\Src\psu.c App\Src\pwm.c App\Src\measurement.c App\Src\nv.c App\Src\protocol.c /FoBuild\tests\ /FeBuild\tests\test_logic.exe > Build\tests\compile.log 2>&1
if errorlevel 1 (
  type Build\tests\compile.log
  exit /b 1
)
Build\tests\test_logic.exe > Build\tests\results.txt
set psu_test_exit=%errorlevel%
type Build\tests\results.txt
exit /b %psu_test_exit%
