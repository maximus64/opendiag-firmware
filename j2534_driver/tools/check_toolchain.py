#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Reject Windows toolchains with the wrong architecture or C runtime."""
import argparse
import subprocess


# The compiler macro that identifies each target, and its name in messages.
TARGETS = {"x86": ("__i386__", "i686"), "x64": ("__x86_64__", "x86_64")}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arch", choices=sorted(TARGETS), default="x86")
    parser.add_argument("--cc", required=True)
    parser.add_argument("--cxx", required=True)
    args = parser.parse_args()
    machine_macro, machine = TARGETS[args.arch]
    for compiler in (args.cc, args.cxx):
        try:
            result = subprocess.run(
                [compiler, "-dM", "-E", "-include", "_mingw.h", "-"], input="",
                text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True)
        except (OSError, subprocess.CalledProcessError) as error:
            raise SystemExit(f"Cannot inspect {compiler}: {error}") from error
        macros = result.stdout
        if f"#define {machine_macro} " not in macros or "#define __MINGW32__ " not in macros:
            raise SystemExit(f"{compiler}: use an {machine} MinGW compiler for the {args.arch} Windows ABI")
        if "#define _UCRT" in macros:
            raise SystemExit(f"{compiler}: UCRT is not the MSVCRT release runtime; use the Compose builder or an MSVCRT toolchain")
    print(f"PASS toolchain: {machine} MinGW / MSVCRT")


if __name__ == "__main__":
    main()
