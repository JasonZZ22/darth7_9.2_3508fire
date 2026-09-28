@echo off
REM ============================================================
REM  Fix FreeRTOS port for armclang (AC6) after CubeMX regeneration
REM
REM  CubeMX always overwrites the RVDS/ARM_CM4F port with the old
REM  ARMCC (AC5) version, which does not compile with armclang.
REM  This script restores the GNU-style port from .\rtos\ and
REM  applies the __ARM_FP guard patch.
REM
REM  Run this AFTER every CubeMX "Generate Code", then rebuild.
REM ============================================================
setlocal
set "ROOT=%~dp0"
set "SRC=%ROOT%rtos"
set "DST=%ROOT%code_framework v1.1\Middlewares\Third_Party\FreeRTOS\Source\portable\RVDS\ARM_CM4F"

if not exist "%SRC%\port.c" (
    echo [ERROR] Not found: "%SRC%\port.c"
    echo         Put port.c and portmacro.h in the "rtos" folder.
    pause
    exit /b 1
)
if not exist "%DST%" (
    echo [ERROR] Not found: "%DST%"
    pause
    exit /b 1
)

echo [1/3] Backing up the CubeMX-generated AC5 files...
if not exist "%DST%\port.c.bak_ac5"      copy /Y "%DST%\port.c"      "%DST%\port.c.bak_ac5"      >nul
if not exist "%DST%\portmacro.h.bak_ac5" copy /Y "%DST%\portmacro.h" "%DST%\portmacro.h.bak_ac5" >nul

echo [2/3] Copying the armclang port files...
copy /Y "%SRC%\port.c"      "%DST%\port.c"      >nul
copy /Y "%SRC%\portmacro.h" "%DST%\portmacro.h" >nul

echo [3/3] Patching the FPU guard in port.c...
powershell -NoProfile -Command ^
  "$p = Join-Path '%DST%' 'port.c';" ^
  "$c = Get-Content -Raw -LiteralPath $p;" ^
  "if ($c -notmatch '__ARM_FP') {" ^
  "  $c = $c -replace '#ifndef __VFP_FP__', '#if !defined(__VFP_FP__) && !defined(__ARM_FP)';" ^
  "  [IO.File]::WriteAllText($p, $c);" ^
  "  Write-Host '      guard patched.'" ^
  "} else { Write-Host '      already patched.' }"

echo.
echo Done. Rebuild in Keil now.
echo.
pause
