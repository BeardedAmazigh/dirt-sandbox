@echo off
rem Dirt Sandbox native engine: the correctness checks on this PC's graphics card (docs/NATIVE_PHASE7.md).
rem The same GPU tests CI runs on Microsoft's software GPU (WARP), here on the first hardware GPU.
rem Writes checks_report.txt beside this file: send that file back.
rem   check_this_pc.bat --warp   the software GPU instead, without pausing (how CI checks this folder)
setlocal enabledelayedexpansion
set MODE=--hardware
set PAUSE=1
if /i "%~1"=="--warp" (
  set MODE=--warp
  set PAUSE=0
)
cd /d "%~dp0"
set "REPORT=%~dp0checks_report.txt"
> "%REPORT%" echo Dirt Sandbox native - GPU correctness checks
>>"%REPORT%" echo %DATE% %TIME%  mode !MODE!
ver >>"%REPORT%"
rem What every graphics adapter can do, and which one the game picks (dirt_native --gpu-info).
if exist "..\dirt_native.exe" (
  >>"%REPORT%" echo.
  >>"%REPORT%" echo ==== graphics adapters
  "..\dirt_native.exe" --gpu-info "%~dp0gpu_info.json" >nul 2>&1
  if exist "%~dp0gpu_info.json" (
    type "%~dp0gpu_info.json" >>"%REPORT%"
    del "%~dp0gpu_info.json"
  ) else (
    >>"%REPORT%" echo dirt_native --gpu-info wrote nothing
  )
)
set FAILED=0
set PASSED=0
call :run gpu dirt_gpu_tests.exe !MODE!
call :run gpu_slump dirt_gpu_slump_tests.exe !MODE!
call :run gpu_water dirt_gpu_water_tests.exe !MODE! data
call :run gpu_grains dirt_gpu_grains_tests.exe !MODE! data
call :run gpu_world dirt_gpu_world_tests.exe !MODE! data
echo.
>>"%REPORT%" echo ==== summary: !PASSED! passed, !FAILED! failed
if !FAILED! EQU 0 (
  echo All !PASSED! checks passed on this graphics card.
) else (
  echo !FAILED! of 5 checks FAILED on this graphics card.
)
echo The details are in checks_report.txt: please send that file.
echo.
if !PAUSE! EQU 1 pause
exit /b !FAILED!

:run
echo Running %1 ...
>>"%REPORT%" echo.
>>"%REPORT%" echo ==== %1
%2 %3 %4 >>"%REPORT%" 2>&1
if errorlevel 1 (
  set /a FAILED+=1
  echo    %1: FAILED
  >>"%REPORT%" echo ==== %1: FAILED
) else (
  set /a PASSED+=1
  echo    %1: passed
  >>"%REPORT%" echo ==== %1: passed
)
exit /b 0
