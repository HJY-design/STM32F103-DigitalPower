@echo off
setlocal
call "D:\VS\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
cd /d "%~dp0.."
if not exist "Build\tests_pd_recovery" mkdir "Build\tests_pd_recovery"
cl /nologo /std:c11 /O2 /W4 /utf-8 /D_CRT_SECURE_NO_WARNINGS /DPSU_ENABLE_CONTROL=1 /DPSU_PD_SUPPLY=1 /DPSU_BENCH_MODE=1 /DPSU_BENCH_FULL_RANGE=1 /DPSU_BENCH_12V=1 /I App\Inc tests\test_pd_recovery.c App\Src\pwm.c /FoBuild\tests_pd_recovery\ /FeBuild\tests_pd_recovery\test_pd_recovery.exe > Build\tests_pd_recovery\compile.log 2>&1
if errorlevel 1 (
  type Build\tests_pd_recovery\compile.log
  exit /b 1
)
Build\tests_pd_recovery\test_pd_recovery.exe > Build\tests_pd_recovery\results.txt
set pd_recovery_exit=%errorlevel%
type Build\tests_pd_recovery\results.txt
exit /b %pd_recovery_exit%
