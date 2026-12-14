@echo off
setlocal EnableExtensions DisableDelayedExpansion
cd /d "%~dp0" || exit /b 1
set "V=%VIVADO_BAT%"
if not "%~1"=="" set "V=%~1"
if not defined V if defined XILINX_VIVADO set "V=%XILINX_VIVADO%\bin\vivado.bat"
if not exist "%V%" set "V="
for %%D in (C D E F) do if not defined V if exist "%%D:\2026.2\Vivado\bin\vivado.bat" set "V=%%D:\2026.2\Vivado\bin\vivado.bat"
for %%D in (C D E F) do for %%P in (AMD Xilinx) do (
 if not defined V if exist "%%D:\%%P\2026.2\Vivado\bin\vivado.bat" set "V=%%D:\%%P\2026.2\Vivado\bin\vivado.bat"
 if not defined V if exist "%%D:\%%P\Vivado\2026.2\bin\vivado.bat" set "V=%%D:\%%P\Vivado\2026.2\bin\vivado.bat"
)
if not defined V for %%I in (vivado.bat) do set "V=%%~$PATH:I"
if defined V goto found
echo Drag vivado.bat from Vivado 2026.2 bin folder into this window and press Enter.
set /p "V=Path: "
if not defined V goto fail
set "V=%V:"=%"
:found
if not exist "%V%" goto fail
for %%I in ("%V%") do if /I not "%%~nxI"=="vivado.bat" goto fail
set "JOB=b%RANDOM%_%RANDOM%"
mkdir "%JOB%" || goto fail
cd "%JOB%" || goto fail
echo Vivado: "%V%"
echo Build: "%CD%"
call "%V%" -mode batch -source "../windows.tcl" -log vivado.log -journal vivado.jou
if errorlevel 1 goto fail
if not exist "out\SUCCESS.txt" goto fail
echo SUCCESS: "%CD%\out"
start "" explorer.exe "%CD%\out"
pause
exit /b 0
:fail
echo FAILED. Check Vivado 2026.2, license, Zynq-7000 support and vivado.log in "%CD%".
pause
exit /b 1
