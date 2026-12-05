OpenDIAG J2534 driver - 64-bit Windows

Target baseline: Windows 7 SP1 x64 and later (x64 processors). These DLLs are for native
64-bit applications. 32-bit applications cannot load them and keep using the 32-bit package
(opendiag-j2534-driver-windows-x86.zip), which can be installed beside this one.

Status: this package is built and checked statically (PE headers, imports and exports, see
wincompat.json). wincompat.json records "runtime_validated": false until it has been run on
64-bit Windows with an adapter.

Install
1. Close diagnostic applications and the configuration utility.
2. Extract the ZIP into a temporary folder, keeping its files together.
3. Run install-x64.cmd from an administrator command prompt. It copies the DLLs,
   configuration utility, scripts and license files into C:\OpenDIAG, then registers
   that folder in the native (64-bit) J2534 registry view. It refuses to run on 32-bit
   Windows and on ARM.
4. Run C:\OpenDIAG\opendiag_config64.exe. Select the USB data COM port or TCP endpoint,
   save, and use Save & Test before opening diagnostic software.

This package installs no USB driver. The XP CDC INF belongs to the 32-bit package and is
not needed here. TCP connections need no driver.

Installing both packages
The 32-bit and 64-bit packages use different file names and different registry views, so
they can share C:\OpenDIAG:
  32-bit: opendiag32.dll, odg40432.dll, opendiag_config.exe, install.cmd
  64-bit: opendiag64.dll, odg40464.dll, opendiag_config64.exe, install-x64.cmd
Both read the same opendiag.ini. A 32-bit application finds the 32-bit registration and
a 64-bit application finds the 64-bit one. To see which DLL an application loaded, look
for opendiag32.dll or opendiag64.dll in its module list. Run install-x64.cmd from any
command prompt: it writes to the 64-bit view in both a 32-bit and a 64-bit prompt.

Registry keys written (HKLM, 64-bit view, /reg:64)
  SOFTWARE\PassThruSupport.05.00\OpenDIAG - OpenDIAG  (FunctionLibrary = opendiag64.dll)
  SOFTWARE\PassThruSupport.04.04\OpenDIAG - OpenDIAG  (FunctionLibrary = odg40464.dll)
Each key has Vendor, Name, ConfigApplication (opendiag_config64.exe) and the protocol flags
CAN, ISO15765, J1850PWM, J1850VPW, ISO9141 and ISO14230 set to 1 and SCI_A_ENGINE,
SCI_A_TRANS, SCI_B_ENGINE and SCI_B_TRANS set to 0.

Configuration and logs
  Configuration: %ProgramData%\OpenDIAG\opendiag.ini
  Logs:          %LOCALAPPDATA%\OpenDIAG\logs\

The configuration utility saves the shared file or a custom override. The opendiag.ini in
the ZIP is only a build template. install-x64.cmd does not install it, and the driver does
not read that copy. The active file is the shared configuration above or the
OPENDIAG_DRIVER_CONFIG path. Set its COM value to the data port ("data port" in
opendiag_config64.exe, "OpenDIAG Diagnostic Data Port" in Device Manager), not the COM3
placeholder or the debug console.

For a custom file, set OPENDIAG_DRIVER_CONFIG to its full path for both the utility
and diagnostic application. The selected custom or shared file must exist before
connecting; missing files or invalid paths cause an error.

Logging is off by default. Enable it in the utility and use Open log folder
to view logs.

APIs
opendiag64.dll: J2534-1 05.00. Use include/j2534.h.
odg40464.dll: J2534-1 04.04 adapter. Use include/j2534_0404.h.
Each header requires j2534_types.h. Do not mix the two API headers in one
translation unit. J2534 scalars (unsigned long) stay 32 bits wide in 64-bit Windows. The
structures are packed to one byte and their pointer members are 8 bytes wide, so a 64-bit
application must compile against these headers, not a copy made for 32-bit code. This is the
existing bounded firmware subset, not a claim of complete J2534 conformance. SCI and
unsupported firmware features remain absent.

Only one cooperating application can own an endpoint in a Windows session.
The driver selects AT VIF PASSTHRU over the data connection. It retries only
the startup capabilities probe; vehicle operations are not automatically replayed.

Uninstall
Close diagnostic applications and the configuration utility, then run
C:\OpenDIAG\uninstall-x64.cmd from an administrator command prompt. The copy in
the extracted ZIP also works. It removes both 64-bit registry entries and the installed
64-bit DLLs, configuration utility, scripts and README. The license files are removed
only when the 32-bit driver is not installed. Settings, logs and unrelated files are
preserved; the installation folder is removed only if empty. Other vendors' registry
entries and files are not modified.
