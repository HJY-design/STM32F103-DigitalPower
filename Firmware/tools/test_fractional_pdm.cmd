@echo off
setlocal
call "D:\VS\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
cd /d "%~dp0.."
call :run pd "/DPSU_PD_SUPPLY=1 /DPSU_BENCH_MODE=1 /DPSU_BENCH_FULL_RANGE=1 /DPSU_BENCH_12V=1 /DPSU_MAX_POWER=0"
if errorlevel 1 exit /b 1
call :run max "/DPSU_MAX_POWER=1"
exit /b %errorlevel%

:run
set pdm_out=Build\tests_fractional_%~1
if not exist "%pdm_out%" mkdir "%pdm_out%"
cl /nologo /std:c11 /O2 /W4 /utf-8 /D_CRT_SECURE_NO_WARNINGS /DPSU_ENABLE_CONTROL=1 %~2 /I App\Inc tests\test_fractional_pdm.c App\Src\pwm.c /Fo%pdm_out%\ /Fe%pdm_out%\test_fractional_pdm.exe > "%pdm_out%\compile.log" 2>&1
if errorlevel 1 (
  type "%pdm_out%\compile.log"
  exit /b 1
)
"%pdm_out%\test_fractional_pdm.exe" > "%pdm_out%\results.txt"
set pdm_test_exit=%errorlevel%
type "%pdm_out%\results.txt"
exit /b %pdm_test_exit%
