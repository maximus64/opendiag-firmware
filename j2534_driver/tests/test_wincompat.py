#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the binary gate on synthetic PE files, using only the native host."""
from pathlib import Path
import importlib
import re
import struct
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
check_wincompat = importlib.import_module("check_wincompat")
inspect = check_wincompat.inspect


def image(arch):
    """A minimal valid image: one section, one KERNEL32 import (Sleep) and no exports."""
    x64 = arch == "x64"
    optional_size = 240 if x64 else 224
    directories = 0x98 + (112 if x64 else 96)
    data = bytearray(1536)
    data[:2] = b"MZ"
    struct.pack_into("<I", data, 0x3c, 0x80)
    data[0x80:0x84] = b"PE\0\0"
    struct.pack_into("<HHIIIHH", data, 0x84, 0x8664 if x64 else 0x14c, 1, 0, 0, 0,
                     optional_size, 0x102)
    struct.pack_into("<H", data, 0x98, 0x20b if x64 else 0x10b)
    loader = (6, 1) if x64 else (5, 1)
    struct.pack_into("<HH", data, 0x98 + 40, *loader)
    struct.pack_into("<HH", data, 0x98 + 48, *loader)
    struct.pack_into("<I", data, 0x98 + 60, 512)
    struct.pack_into("<H", data, 0x98 + 68, 2)
    struct.pack_into("<I", data, directories - 4, 16)
    struct.pack_into("<II", data, directories + 8, 0x1000, 40)
    struct.pack_into("<IIII", data, 0x98 + optional_size + 8, 1024, 0x1000, 1024, 512)
    struct.pack_into("<IIIII", data, 512, 0x1040, 0, 0, 0x1060, 0x1050)
    set_thunk(data, arch, 0x1080)
    data[512 + 96:512 + 109] = b"KERNEL32.dll\0"
    data[512 + 130:512 + 136] = b"Sleep\0"
    return data


def set_thunk(data, arch, value):
    struct.pack_into("<Q" if arch == "x64" else "<I", data, 512 + 64, value)


class CompatibilityTests:
    """Every case runs once per architecture; the subclasses set `arch` and its constants."""

    arch = ""
    wrong_machine = 0
    newer_loader = (0, 0)
    review = ""
    ordinal_flag = 0
    bad_magic = 0
    directories = 0

    def inspect(self, data, arch=None):
        arch = arch or self.arch
        name = "opendiag_config64.exe" if arch == "x64" else "opendiag_config.exe"
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / name
            path.write_bytes(data)
            return inspect(path, {"kernel32.dll": ["Sleep"]}, arch)

    def test_allowed_image(self):
        report = self.inspect(image(self.arch))
        self.assertEqual(report["imports"], {"kernel32.dll": ["Sleep"]})
        self.assertEqual(report["architecture"], self.arch)

    def test_reject_wrong_architecture(self):
        data = image(self.arch)
        struct.pack_into("<H", data, 0x84, self.wrong_machine)
        with self.assertRaisesRegex(ValueError, self.arch):
            self.inspect(data)

    def test_reject_other_architectures_image(self):
        other = "x64" if self.arch == "x86" else "x86"
        with self.assertRaisesRegex(ValueError, self.arch):
            self.inspect(image(other))

    def test_reject_wrong_optional_header(self):
        data = image(self.arch)
        struct.pack_into("<H", data, 0x98, self.bad_magic)
        with self.assertRaisesRegex(ValueError, "optional header"):
            self.inspect(data)

    def test_reject_newer_loader(self):
        data = image(self.arch)
        struct.pack_into("<HH", data, 0x98 + 48, *self.newer_loader)
        with self.assertRaisesRegex(ValueError, "loader"):
            self.inspect(data)

    def test_reject_newer_os_version(self):
        data = image(self.arch)
        struct.pack_into("<HH", data, 0x98 + 40, *self.newer_loader)
        with self.assertRaisesRegex(ValueError, "loader"):
            self.inspect(data)

    def test_reject_newer_function(self):
        data = image(self.arch)
        data[512 + 130:512 + 145] = b"GetTickCount64\0"
        with self.assertRaisesRegex(ValueError, f"Imports need {self.review} review"):
            self.inspect(data)

    def test_reject_unapproved_runtime(self):
        data = image(self.arch)
        data[512 + 96:512 + 109] = b"ucrtbase.dll\0"
        with self.assertRaisesRegex(ValueError, "runtime DLL"):
            self.inspect(data)

    def test_reject_ordinal_import(self):
        data = image(self.arch)
        set_thunk(data, self.arch, self.ordinal_flag | 1)
        with self.assertRaisesRegex(ValueError, "Ordinal import"):
            self.inspect(data)

    def test_reject_delay_import(self):
        data = image(self.arch)
        struct.pack_into("<II", data, 0x98 + self.directories + 13 * 8, 0x1100, 32)
        with self.assertRaisesRegex(ValueError, "Delay imports"):
            self.inspect(data)

    def test_reject_unmapped_import(self):
        data = image(self.arch)
        set_thunk(data, self.arch, 0x800000)
        with self.assertRaisesRegex(ValueError, "Unmapped"):
            self.inspect(data)


class X86Tests(CompatibilityTests, unittest.TestCase):
    arch = "x86"
    wrong_machine = 0x8664
    newer_loader = (6, 0)
    review = "XP"
    ordinal_flag = 0x80000000
    bad_magic = 0x20b
    directories = 96


class X64Tests(CompatibilityTests, unittest.TestCase):
    arch = "x64"
    wrong_machine = 0x14c
    newer_loader = (6, 2)
    review = "Windows 7"
    ordinal_flag = 1 << 63
    bad_magic = 0x10b
    directories = 112

    def test_reject_xp_era_subsystem(self):
        # The 64-bit baseline is exact: a subsystem older than 6.1 is also a mismatch.
        data = image("x64")
        struct.pack_into("<HH", data, 0x98 + 48, 5, 2)
        with self.assertRaisesRegex(ValueError, "Windows 7 loader"):
            self.inspect(data)

    def test_32_bit_ordinal_bit_is_not_an_ordinal_in_a_64_bit_thunk(self):
        # Only bit 63 flags an ordinal in a PE32+ thunk, so this is a plain (unmapped) RVA.
        data = image("x64")
        set_thunk(data, "x64", 0x80000001)
        with self.assertRaisesRegex(ValueError, "Unmapped"):
            self.inspect(data)


def parse_definition(path):
    """Names and ordinals from a .def file, ignoring the stdcall decoration of the 32-bit ones."""
    exports = {}
    for line in path.read_text().splitlines()[2:]:
        match = re.fullmatch(r"\s+(\w+)(?:=\w+@\d+)?\s+@(\d+)", line)
        if not match:
            raise AssertionError(f"Unparsed line in {path.name}: {line!r}")
        exports[match.group(1)] = int(match.group(2))
    return exports


class DefinitionTests(unittest.TestCase):
    PAIRS = (("driver/opendiag32.def", "driver/opendiag64.def", "opendiag32.dll", "opendiag64.dll"),
             ("legacy/odg40432.def", "legacy/odg40464.def", "odg40432.dll", "odg40464.dll"))

    def test_definitions_agree(self):
        for narrow, wide, _, _ in self.PAIRS:
            self.assertEqual(parse_definition(ROOT / narrow), parse_definition(ROOT / wide))

    def test_definitions_match_expected_exports(self):
        for narrow, wide, narrow_dll, wide_dll in self.PAIRS:
            self.assertEqual(parse_definition(ROOT / narrow),
                             check_wincompat.EXPORTS["x86"][narrow_dll])
            self.assertEqual(parse_definition(ROOT / wide),
                             check_wincompat.EXPORTS["x64"][wide_dll])

    def test_64_bit_definitions_are_undecorated(self):
        for _, wide, _, _ in self.PAIRS:
            self.assertIsNone(re.search(r"\w@\d", (ROOT / wide).read_text()))


class InstallScriptTests(unittest.TestCase):
    """The 64-bit scripts must only ever address the 64-bit registry view."""

    def script(self, name):
        return (ROOT / "packaging" / name).read_text()

    def test_every_registry_call_selects_the_64_bit_view(self):
        for name in ("install-x64.cmd", "uninstall-x64.cmd"):
            calls = [line for line in self.script(name).splitlines() if '"%REGEXE%"' in line]
            self.assertTrue(calls, name)
            for line in calls:
                self.assertIn("/reg:64", line, f"{name}: {line.strip()}")

    def test_scripts_refuse_other_architectures(self):
        for name in ("install-x64.cmd", "uninstall-x64.cmd"):
            self.assertIn('/I not "%OS_ARCH%"=="AMD64"', self.script(name))

    def test_registered_libraries_are_the_64_bit_files(self):
        install = self.script("install-x64.cmd")
        self.assertIn("call :register 05.00 opendiag64.dll", install)
        self.assertIn("call :register 04.04 odg40464.dll", install)
        self.assertIn("opendiag_config64.exe", install)
        for name in ("opendiag32.dll", "odg40432.dll", "opendiag_config.exe"):
            self.assertNotIn(name, install)

    def test_shipped_files_are_listed_and_exist(self):
        listed = {}
        for name in ("install-x64.cmd", "uninstall-x64.cmd"):
            text = self.script(name)
            files = set()
            for variable in ("PACKAGE_FILES", "SHARED_FILES"):
                match = re.search(rf'set "{variable}=([^"]+)"', text)
                if match:
                    files.update(match.group(1).split())
            listed[name] = files
        self.assertEqual(listed["install-x64.cmd"], listed["uninstall-x64.cmd"])
        shipped = set(check_wincompat.EXPORTS["x64"]) | {
            "install-x64.cmd", "uninstall-x64.cmd", "README-x64.txt", "COPYING",
            "nanopb-LICENSE.txt"}
        self.assertEqual(listed["install-x64.cmd"], shipped)
        for name in ("install-x64.cmd", "uninstall-x64.cmd", "README-x64.txt"):
            self.assertTrue((ROOT / "packaging" / name).is_file(), name)


if __name__ == "__main__":
    unittest.main()
