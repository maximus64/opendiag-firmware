@echo off
REM SPDX-License-Identifier: GPL-3.0-only
setlocal EnableExtensions DisableDelayedExpansion

set "INSTALL_DIR=C:\OpenDIAG"
set "PACKAGE_FILES=opendiag64.dll odg40464.dll opendiag_config64.exe install-x64.cmd uninstall-x64.cmd README-x64.txt"
rem The licence files are shared with the 32-bit package, so they stay while it is installed.
set "SHARED_FILES=COPYING nanopb-LICENSE.txt"

rem Same registry rules as install-x64.cmd: only the native (64-bit) view is touched.
set "OS_ARCH=%PROCESSOR_ARCHITECTURE%"
if defined PROCESSOR_ARCHITEW6432 set "OS_ARCH=%PROCESSOR_ARCHITEW6432%"
if /I not "%OS_ARCH%"=="AMD64" (
    echo This package needs 64-bit Windows on an x64 processor. Detected: %OS_ARCH%.
    exit /b 1
)

set "REGEXE=%SystemRoot%\System32\reg.exe"
if exist "%SystemRoot%\Sysnative\reg.exe" set "REGEXE=%SystemRoot%\Sysnative\reg.exe"

for %%F in (%PACKAGE_FILES% %SHARED_FILES%) do (
    if exist "%INSTALL_DIR%\%%F\" (
        echo Expected an installed file, found a directory: "%INSTALL_DIR%\%%F"
        exit /b 1
    )
)

for %%V in (04.04 05.00) do (
    "%REGEXE%" query "HKLM\SOFTWARE\PassThruSupport.%%V\OpenDIAG - OpenDIAG" /reg:64 >nul 2>&1
    if not errorlevel 1 (
        "%REGEXE%" delete "HKLM\SOFTWARE\PassThruSupport.%%V\OpenDIAG - OpenDIAG" /f /reg:64 >nul
        if errorlevel 1 (
            goto failed
        )
    )
)

for %%F in (%PACKAGE_FILES%) do (
    if /I not "%%F"=="uninstall-x64.cmd" (
        if exist "%INSTALL_DIR%\%%F" del /q "%INSTALL_DIR%\%%F"
        if exist "%INSTALL_DIR%\%%F" goto failed
    )
)

if not exist "%INSTALL_DIR%\opendiag32.dll" (
    for %%F in (%SHARED_FILES%) do (
        if exist "%INSTALL_DIR%\%%F" del /q "%INSTALL_DIR%\%%F"
        if exist "%INSTALL_DIR%\%%F" goto failed
    )
)

rem Keep the final block together so this script can remove its installed copy.

(
    if exist "%INSTALL_DIR%\uninstall-x64.cmd" del /q "%INSTALL_DIR%\uninstall-x64.cmd"
    if exist "%INSTALL_DIR%\uninstall-x64.cmd" (
        echo Cannot remove %INSTALL_DIR%\uninstall-x64.cmd. Run as administrator.
        exit /b 1
    )
    if exist "%INSTALL_DIR%\" rmdir "%INSTALL_DIR%" 2>nul
    echo OpenDIAG 64-bit registrations and installed program files removed.
    echo The 32-bit package, existing opendiag.ini, logs and other files in %INSTALL_DIR% were preserved.
    exit /b 0
)

:failed
echo Removal failed. Close diagnostic applications and the configuration utility,
echo then run this script again from an administrator command prompt.
exit /b 1
