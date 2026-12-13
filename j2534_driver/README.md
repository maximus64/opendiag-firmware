# OpenDIAG J2534 driver

J2534 host driver for OpenDiag. This target the J2534 **05.00** API, and also provide **04.04** adapter for older programs.

Build from the repository root with GNU Make 4.3 or newer, a C/C++ compiler,
Python 3 with `protobuf`, and `protoc`:

```sh
git submodule update --init --recursive
make -C j2534_driver -j4
make -C j2534_driver test
```

Make uses the native compiler by default. Set `PYTHON` to a protobuf-enabled
interpreter if needed, for example `PYTHON=../.venv/bin/python`.

For line coverage of the host build, add `COVERAGE=1` to the test run and report with gcovr
(`--gcov-executable gcov-14` matches the GCC 14 used here). Pass it on the make command line, not in the
environment: the environment flags reach the test/host CMake build.

```sh
make -C j2534_driver test COVERAGE=1
```

The target reports the total line coverage over the host-testable sources (`driver/`, `common/`,
`legacy/`, `platform/`, `config/`). Neither CI nor the local command enforces a threshold.

Build the Windows DLLs and configuration utility through Docker. One run builds the 32-bit (x86)
and the 64-bit (x64) package:

```sh
mkdir -p build/docker
docker compose run --rm --build j2534-driver
```

Add `--arch x86` or `--arch x64` after `j2534-driver` to build only one package.

For a debug build (`-Og -g`, symbols kept, so a crash in the DLL can be mapped to source lines),
set `OPENDIAG_CONFIG=debug`. The packages are then `build/docker/opendiag-j2534-driver-windows-x86-debug.zip`
and `build/docker/opendiag-j2534-driver-windows-x64-debug.zip`:

```sh
OPENDIAG_CONFIG=debug docker compose run --rm --build j2534-driver
```

The container runs the compatibility-tool tests and the host tests, then builds and checks each
Windows package with its MSVCRT MinGW cross-compiler (i686 for 32-bit, x86_64 for 64-bit). It builds
each package twice from a clean tree and fails if the two ZIPs differ. The archives are:

| Package | Archive | Files | For | Baseline |
| --- | --- | --- | --- | --- |
| 32-bit | `build/docker/opendiag-j2534-driver-windows-x86.zip` | `opendiag32.dll`, `odg40432.dll`, `opendiag_config.exe`, `install.cmd` | 32-bit applications, on 32- or 64-bit Windows (WOW64) | Windows XP SP3 |
| 64-bit | `build/docker/opendiag-j2534-driver-windows-x64.zip` | `opendiag64.dll`, `odg40464.dll`, `opendiag_config64.exe`, `install-x64.cmd` | native 64-bit applications | Windows 7 SP1 x64 |

A program loads only a DLL of its own width, so use the package that matches the application. The
two can be installed together: their file names differ, and each registers in its own registry view
(`install-x64.cmd` writes the native 64-bit view with `reg /reg:64`, `install.cmd` the 32-bit view).
Both read one `opendiag.ini`. The 64-bit sources are the 32-bit ones: J2534 `unsigned long` is 32 bits
in both Windows ABIs, so only the file names, the `.def` export files (undecorated in
`opendiag64.def` and `odg40464.def`, stdcall-decorated in the 32-bit ones) and the loader baseline
differ. The Makefile derives the width from the compiler (`i686` or `x86_64`) and builds in
`build/win32/` or `build/win64/`.

`tools/check_wincompat.py --arch x86|x64` checks each package's binaries before packaging: machine
type, PE32 or PE32+ header, loader version (XP 5.1 or Windows 7 6.1), the imports against the curated
list for that width (`tools/xp-imports.json`, `tools/x64-imports.json`) and the exports. Its tests
are `tests/test_wincompat.py`. These are static checks. They do not run the DLLs; the 64-bit package
has not been run on Windows.

Install both DLLs from the same package; the 04.04 shim uses a private bridge in
the native DLL to preserve its channel semantics.

The ZIP includes `opendiag-cdc-xp.inf` for the diagnostic data and debug console
USB CDC ports on Windows XP SP3 (x86), using Windows' built-in `usbser.sys`.
Follow the hardware wizard instructions in [packaging/README.txt](packaging/README.txt).
The INF source is [packaging/opendiag-cdc-xp.inf](packaging/opendiag-cdc-xp.inf). The 64-bit
package installs no USB driver; its notes are [packaging/README-x64.txt](packaging/README-x64.txt).

Build the Linux driver libraries for x86_64, armhf and arm64 through Docker BuildKit
(`docker buildx`). The x86_64 build runs the host tests. The armhf and arm64 builds
are cross-compiled and linked only, so test them on the target hardware. Run this from
the repository root in any shell:

```sh
docker build -f j2534_driver/Dockerfile.unix --target export \
  --build-arg SOURCE_DATE_EPOCH=$(git log -1 --format=%ct) \
  --output type=local,dest=build/j2534-dist/unix .
```

`SOURCE_DATE_EPOCH` sets the timestamps on the files in each ZIP. Without it they are dated 1980-01-01.

Each architecture writes `opendiag-j2534-linux-<arch>.zip` and a `SHA256SUMS` file to
`build/j2534-dist/unix/linux-<arch>/`. The ZIP holds `libopendiag.so` (05.00 API),
`libopendiag0404.so` (04.04 API), `opendiag.ini` and a `SHA256SUMS` for those three files.
Check the ZIP with `sha256sum --check SHA256SUMS` beside it, then check the extracted files with
the `SHA256SUMS` inside the ZIP.

The Linux `opendiag.ini` sets `COM=/dev/ttyACM0`, which is a placeholder. On Linux `COM` is a
serial device path, not a Windows port name. Set it to the diagnostic data port (see the
comments in the file), then copy the file to `/etc/opendiag/opendiag.ini` or point
`OPENDIAG_DRIVER_CONFIG` at it.

## Configuration and logs

Default locations:

| Platform | System configuration | User log directory |
| --- | --- | --- |
| Windows Vista and later | `%ProgramData%\OpenDIAG\opendiag.ini` | `%LOCALAPPDATA%\OpenDIAG\logs\` |
| Windows XP SP3 | `%ALLUSERSPROFILE%\Application Data\OpenDIAG\opendiag.ini` | `%USERPROFILE%\Local Settings\Application Data\OpenDIAG\logs\` |
| Linux | `/etc/opendiag/opendiag.ini` | `$HOME/.local/state/opendiag/` |
| macOS | `/Library/Application Support/OpenDIAG/opendiag.ini` | `$HOME/Library/Logs/OpenDIAG/` |

On Linux, an absolute `XDG_STATE_HOME` changes the log directory to `$XDG_STATE_HOME/opendiag/`.

The driver reads `OPENDIAG_DRIVER_CONFIG` when set, otherwise the system file.
The selected file must exist. Configuration errors produce an empty scan; a failed
`PassThruOpen` gives the reason through `PassThruGetLastError`.
Use a full path and set it for both the configuration utility and diagnostic application.

The Windows utility saves the override or system file, starting with defaults for a new file.

The config file must exist, and the DLLs must match the firmware. The driver accepts wire
revision 4 (`J2534_PROTOCOL_REVISION` in `main/frontend/j2534/j2534.h`, reported as
`Capabilities.wire_version`) and nothing else; firmware that reports 1 to 3 must be updated. A DLL built for another revision
cannot talk to current firmware, so install DLLs built from the same tree. The protocol is described in `docs/j2534.md`.

Logging is off by default. Enable it in the Windows utility or set `Enabled=1` under `[logging]`.
If the user log directory cannot be created, logs go beside the library.

## Bench tools

The receive and transmit bench tools (`bench_rx.py`, `bench_rx_ble.py`, `bench_can.py`) and their tests now live in the separate `j2534_tools` repository, which tests any J2534 driver and adapter.
For a receive check, the mock ECU's `load <percent> <seconds>` command is the sender: its frames carry a counter and its complement.

## References

The two DLLs follow different revisions of the SAE J2534 specification:

| Header | DLL | Specification |
| --- | --- | --- |
| `include/j2534.h` | `opendiag32.dll` (05.00 API) | SAE J2534-1 Rev 05.00 |
| `include/j2534_0404.h` | `odg40432.dll` (04.04 API) | SAE J2534-1 Rev DEC2004 (base API) |
| `include/j2534_0404.h`, J2534-2 section | `odg40432.dll` | SAE J2534-2 (IDs `0x8000`-`0xFFFF`) |

The 04.04 header's J2534-2 section holds the repeat-message, device-info, protocol-info and
`J1962_PINS` IDs. The 05.00 header defines the same IDs in its own block.

Sources:

- SAE J2534-1 Recommended Practice, Rev DEC2004 (API 04.04): [SAE Mobilus](https://saemobilus.sae.org/standards/j25341_200412-recommended-practice-pass-thru-vehicle-programming).
  A third-party copy was used to check the GET_CONFIG parameter names and IDs: [netcult.ch](https://netcult.ch/elmue/HUD%20ECU%20Hacker/J2534%20PassThrough.pdf).
- SAE J2534-1 Recommended Practice, Rev 05.00 (January 2022): [SAE](https://www.sae.org/standards/content/J2534-1_5_00).
- SAE J2534-2 Optional Pass-Thru Features (December 2020): [SAE Mobilus](https://saemobilus.sae.org/content/j2534-2_202012/).
  The repeat-message, device-info, protocol-info and `J1962_PINS` IDs in the J2534-2 section are not yet checked against this document.
- SAE J2534 Recommended Practice, February 2002 (API 02.02): not referenced by the headers, but the source of the 02.02 `PASSTHRU_MSG` layout that the wrapper project uses.
