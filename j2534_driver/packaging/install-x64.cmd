@echo off
REM SPDX-License-Identifier: GPL-3.0-only
setlocal EnableExtensions DisableDelayedExpansion

set "INSTALL_DIR=C:\OpenDIAG"
set "PACKAGE_FILES=opendiag64.dll odg40464.dll opendiag_config64.exe install-x64.cmd uninstall-x64.cmd README-x64.txt COPYING nanopb-LICENSE.txt"

rem This package is for 64-bit applications and registers in the native (64-bit) registry view.
rem Refuse on 32-bit Windows and on ARM, where these x86-64 DLLs do not match the OS.
set "OS_ARCH=%PROCESSOR_ARCHITECTURE%"
if defined PROCESSOR_ARCHITEW6432 set "OS_ARCH=%PROCESSOR_ARCHITEW6432%"
if /I not "%OS_ARCH%"=="AMD64" (
    echo This package needs 64-bit Windows on an x64 processor. Detected: %OS_ARCH%.
    echo Use the 32-bit package, opendiag-j2534-driver-windows-x86.zip, for 32-bit Windows.
    exit /b 1
)

rem A 32-bit command prompt on 64-bit Windows sees a redirected System32. Sysnative reaches the
rem native reg.exe, and /reg:64 on every call keeps the 64-bit view in both cases.
set "REGEXE=%SystemRoot%\System32\reg.exe"
if exist "%SystemRoot%\Sysnative\reg.exe" set "REGEXE=%SystemRoot%\Sysnative\reg.exe"

for %%F in (%PACKAGE_FILES%) do (
    if exist "%~dp0%%F\" (
        echo Expected a package file, found a directory: "%~dp0%%F"
        exit /b 1
    )
    if not exist "%~dp0%%F" (
        echo Missing file: "%~dp0%%F"
        exit /b 1
    )
    if exist "%INSTALL_DIR%\%%F\" (
        echo Expected an installed file, found a directory: "%INSTALL_DIR%\%%F"
        exit /b 1
    )
)

if not exist "%INSTALL_DIR%\" (
    mkdir "%INSTALL_DIR%"
    if errorlevel 1 goto failed
)

for %%D in ("%~dp0.") do set "SOURCE_DIR=%%~fD"

if /I not "%SOURCE_DIR%"=="%INSTALL_DIR%" (
    for %%F in (%PACKAGE_FILES%) do (
        copy /b /y "%~dp0%%F" "%INSTALL_DIR%\%%F" >nul
        if errorlevel 1 goto failed
    )
)

call :register 05.00 opendiag64.dll
if errorlevel 1 goto failed

call :register 04.04 odg40464.dll
if errorlevel 1 goto failed

echo OpenDIAG installed in %INSTALL_DIR% and registered for 64-bit applications
echo (native registry view, HKLM\SOFTWARE\PassThruSupport.*).
echo 32-bit applications use the 32-bit package, which registers in the 32-bit view.
echo Existing settings were preserved.
echo Configure the adapter with %INSTALL_DIR%\opendiag_config64.exe.
echo Restart diagnostic applications to refresh their adapter list.

exit /b 0

rem Each call sets KEY for one API version, so the protocol flags are written here as well. After
rem the calls, KEY names only the last version registered.
:register
set "KEY=HKLM\SOFTWARE\PassThruSupport.%~1\OpenDIAG - OpenDIAG"
"%REGEXE%" add "%KEY%" /v Vendor /t REG_SZ /d "OpenDIAG" /f /reg:64 >nul
if errorlevel 1 exit /b 1
"%REGEXE%" add "%KEY%" /v Name /t REG_SZ /d "OpenDIAG" /f /reg:64 >nul
if errorlevel 1 exit /b 1
"%REGEXE%" add "%KEY%" /v FunctionLibrary /t REG_SZ /d "%INSTALL_DIR%\%~2" /f /reg:64 >nul
if errorlevel 1 exit /b 1
"%REGEXE%" add "%KEY%" /v ConfigApplication /t REG_SZ /d "%INSTALL_DIR%\opendiag_config64.exe" /f /reg:64 >nul
if errorlevel 1 exit /b 1

for %%P in (CAN ISO15765 J1850PWM J1850VPW ISO9141 ISO14230) do (
    "%REGEXE%" add "%KEY%" /v %%P /t REG_DWORD /d 1 /f /reg:64 >nul
    if errorlevel 1 exit /b 1
)

for %%P in (SCI_A_ENGINE SCI_A_TRANS SCI_B_ENGINE SCI_B_TRANS) do (
    "%REGEXE%" add "%KEY%" /v %%P /t REG_DWORD /d 0 /f /reg:64 >nul
    if errorlevel 1 exit /b 1
)

exit /b 0

:failed
echo Installation failed. Close diagnostic applications and the configuration utility,
echo then run this script again from an administrator command prompt.
exit /b 1
