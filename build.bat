@echo off
rem Windows mirror of the top-level Makefile (KV260 / OV9281).
rem Usage: build.bat [all|proj|gui|vivado|vitis|linux|hw|full|clean]
rem
rem Override install location with env vars, e.g.
rem   set XILINX_ROOT=D:\Xilinx ^& set XILINX_VERSION=2024.1 ^& build.bat vivado

setlocal EnableExtensions
set "ROOT=%~dp0"
if "%XILINX_ROOT%"=="" set "XILINX_ROOT=C:\Xilinx"
if "%XILINX_VERSION%"=="" set "XILINX_VERSION=2024.1"

set "VIVADO_DIR=%ROOT%vivado\kv260_ov9281"
set "VITIS_DIR=%ROOT%vitis\kv260_ov9281"
set "LINUX_DIR=%ROOT%linux\kv260_ov9281_plnx"
set "PROJ=kv260_ov9281_proj"

set "TARGET=%~1"
if "%TARGET%"=="" set "TARGET=all"

if /i "%TARGET%"=="all"    goto :all
if /i "%TARGET%"=="proj"   goto :proj
if /i "%TARGET%"=="gui"    goto :gui
if /i "%TARGET%"=="vivado" goto :vivado
if /i "%TARGET%"=="vitis"  goto :vitis
if /i "%TARGET%"=="linux"  goto :linux
if /i "%TARGET%"=="hw"     goto :hw
if /i "%TARGET%"=="full"   goto :full
if /i "%TARGET%"=="clean"  goto :clean
echo Unknown target "%TARGET%".
goto :all_err

:all
echo Available targets:
echo   proj       - clean + create the Vivado project only (no synthesis)
echo   gui        - open the existing project in the Vivado GUI
echo   vivado     - clean + create project + bitstream + bit-bin
echo   vitis      - clean + build_all   (requires make; see note in :vitis)
echo   linux      - NOT SUPPORTED on Windows (PetaLinux is Linux-only)
echo   hw         - vivado + vitis
echo   full       - not supported on Windows (needs linux)
echo   clean      - remove Vivado/Vitis build artifacts
exit /b 0
:all_err
call :all
exit /b 1

:load_env
if defined XILINX_VIVADO exit /b 0
if not exist "%XILINX_ROOT%\Vivado\%XILINX_VERSION%\settings64.bat" (
    echo build.bat: %XILINX_ROOT%\Vivado\%XILINX_VERSION%\settings64.bat not found ^(set XILINX_ROOT / XILINX_VERSION^) 1>&2
    exit /b 1
)
call "%XILINX_ROOT%\Vivado\%XILINX_VERSION%\settings64.bat" >nul
exit /b 0

:load_vitis
if defined XILINX_VITIS exit /b 0
if not exist "%XILINX_ROOT%\Vitis\%XILINX_VERSION%\settings64.bat" (
    echo build.bat: Vitis settings64.bat not found under %XILINX_ROOT% 1>&2
    exit /b 1
)
call "%XILINX_ROOT%\Vitis\%XILINX_VERSION%\settings64.bat" >nul
exit /b 0

:proj
call :load_env || exit /b 1
pushd "%VIVADO_DIR%" || exit /b 1
call :viv_clean || goto :viv_fail
echo === create project ===
call vivado -mode batch -source create_proj.tcl || goto :viv_fail
popd
echo Created %VIVADO_DIR%\%PROJ%\%PROJ%.xpr
exit /b 0

:gui
call :load_env || exit /b 1
if not exist "%VIVADO_DIR%\%PROJ%\%PROJ%.xpr" (
    echo build.bat: no project yet, run "build.bat proj" first 1>&2
    exit /b 1
)
pushd "%VIVADO_DIR%"
start "" vivado "%PROJ%\%PROJ%.xpr"
popd
exit /b 0

:vivado
call :load_env || exit /b 1
call :load_vitis || exit /b 1
pushd "%VIVADO_DIR%" || exit /b 1
call :viv_clean || goto :viv_fail
echo === create project ===
call vivado -mode batch -source create_proj.tcl || goto :viv_fail
echo === bitstream ===
call vivado -mode batch -source export_bitstream.tcl || goto :viv_fail
echo === bit-bin ===
> "%PROJ%\fpgautil.bif" (
    echo all:
    echo {
    echo  %PROJ%.bit
    echo }
)
pushd "%PROJ%"
call bootgen -arch zynqmp -image fpgautil.bif -process_bitstream bin || (popd & goto :viv_fail)
popd
echo Generated %PROJ%\%PROJ%.bit.bin
popd
exit /b 0
:viv_fail
set "RC=%ERRORLEVEL%"
popd
exit /b %RC%

:viv_clean
del /q vivado*.jou vivado*.log 2>nul
if exist .Xil rmdir /s /q .Xil
if exist NA rmdir /s /q NA
if exist "%PROJ%" rmdir /s /q "%PROJ%"
if exist "%PROJ%" (
    echo build.bat: could not delete %PROJ% -- close Vivado / anything holding files in it, then retry 1>&2
    exit /b 1
)
exit /b 0

:vitis
rem The Vitis Makefile is GNU make based; run it through make if available (Git Bash / MSYS).
call :load_env || exit /b 1
call :load_vitis || exit /b 1
where make >nul 2>nul || (echo build.bat: 'make' not found on PATH; cannot run vitis target 1>&2 & exit /b 1)
make -C "%VITIS_DIR%" clean || exit /b 1
make -C "%VITIS_DIR%" build_all || exit /b 1
exit /b 0

:linux
echo build.bat: the linux target needs PetaLinux, which is Linux-only. Use WSL2 or a Linux machine. 1>&2
exit /b 1

:hw
call :vivado || exit /b 1
call :vitis
exit /b %ERRORLEVEL%

:full
call :hw || exit /b 1
call :linux
exit /b %ERRORLEVEL%

:clean
pushd "%VIVADO_DIR%" && (call :viv_clean & popd)
where make >nul 2>nul && make -C "%VITIS_DIR%" clean
echo Linux build tree not touched (Linux-only).
exit /b 0
