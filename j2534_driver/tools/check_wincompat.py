#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Check PE architecture, loader requirements, named imports and J2534 exports, per architecture."""
import argparse
import hashlib
import json
from pathlib import Path
import struct

# Each Windows package is checked against its own baseline and import policy. PE32+ differs from
# PE32 only where this checker looks: the optional header (magic, size, where the data
# directories start) and the import thunks (8 bytes, ordinal flag in the top bit).
ARCHITECTURES = {
    "x86": {
        "machine": 0x14c, "magic": 0x10b, "optional_size": 224, "directories": 96,
        "thunk": "I", "baseline": "Windows XP SP3 x86", "label": "XP",
        "loader": (5, 1), "policy": "xp-imports.json", "subsystem": "5.01",
    },
    "x64": {
        "machine": 0x8664, "magic": 0x20b, "optional_size": 240, "directories": 112,
        "thunk": "Q", "baseline": "Windows 7 SP1 x64", "label": "Windows 7",
        "loader": (6, 1), "policy": "x64-imports.json", "subsystem": "6.01",
    },
}


class PE:
    def __init__(self, data, arch="x86"):
        self.data = data
        self.profile = ARCHITECTURES[arch]
        if data[:2] != b"MZ":
            raise ValueError("Missing DOS header")
        pe = self.unpack("I", 0x3c)[0]
        if data[pe:pe + 4] != b"PE\0\0":
            raise ValueError("Missing PE signature")
        machine, count, _, _, _, optional_size, flags = self.unpack("HHIIIHH", pe + 4)
        if machine != self.profile["machine"]:
            raise ValueError(f"Expected an {arch} PE image")
        self.dll = bool(flags & 0x2000)
        optional = pe + 24
        if (optional_size < self.profile["optional_size"] or
                self.unpack("H", optional)[0] != self.profile["magic"]):
            raise ValueError("Expected a PE32+ optional header" if arch == "x64"
                             else "Expected a PE32 optional header")
        self.os_version = self.unpack("HH", optional + 40)
        self.subsystem_version = self.unpack("HH", optional + 48)
        self.subsystem = self.unpack("H", optional + 68)[0]
        self.headers_size = self.unpack("I", optional + 60)[0]
        directories = optional + self.profile["directories"]
        self.directories = [self.unpack("II", directories + index * 8) for index in range(16)]
        self.sections = []
        for index in range(count):
            offset = optional + optional_size + index * 40
            virtual_size, rva, raw_size, raw_offset = self.unpack("IIII", offset + 8)
            self.sections.append((rva, raw_size, raw_offset))

    def unpack(self, pattern, offset):
        if offset < 0:
            raise ValueError("Negative file offset")
        return struct.unpack_from("<" + pattern, self.data, offset)

    def offset(self, rva, size=1):
        if rva < self.headers_size and rva + size <= len(self.data):
            return rva
        for base, length, offset in self.sections:
            if base <= rva and rva + size <= base + length:
                result = offset + rva - base
                if result + size <= len(self.data):
                    return result
        raise ValueError(f"Unmapped RVA 0x{rva:x}")

    def string(self, rva):
        offset = self.offset(rva)
        end = self.data.find(b"\0", offset, offset + 1024)
        if end < 0:
            raise ValueError("Unterminated PE string")
        return self.data[offset:end].decode("ascii")

    def imports(self):
        if self.directories[13] != (0, 0):
            raise ValueError(
                f"Delay imports require a separate {self.profile['label']} compatibility review")
        rva, size = self.directories[1]
        if not rva or size < 20:
            raise ValueError("Missing import directory")
        thunk_pattern = self.profile["thunk"]
        thunk_size = struct.calcsize(thunk_pattern)
        ordinal_flag = 1 << (thunk_size * 8 - 1)
        imports = {}
        for index in range(size // 20):
            entry = self.unpack("IIIII", self.offset(rva + index * 20, 20))
            if entry == (0, 0, 0, 0, 0):
                return imports
            thunk, _, _, name, first_thunk = entry
            library = self.string(name).lower()
            symbols = imports.setdefault(library, set())
            for item in range(4096):
                value = self.unpack(thunk_pattern,
                                    self.offset((thunk or first_thunk) + item * thunk_size,
                                                thunk_size))[0]
                if not value:
                    break
                if value & ordinal_flag:
                    raise ValueError(f"Ordinal import in {library} needs explicit review")
                symbols.add(self.string(value + 2))
            else:
                raise ValueError("Unterminated import thunk table")
        raise ValueError("Unterminated import directory")

    def exports(self):
        rva, size = self.directories[0]
        if not rva:
            return {}, set()
        directory = self.offset(rva, 40)
        base, count, name_count, functions, names, ordinals = self.unpack("IIIIII", directory + 16)
        if count > 4096 or name_count > count:
            raise ValueError("Invalid export counts")
        present = set()
        for index in range(count):
            address = self.unpack("I", self.offset(functions + index * 4, 4))[0]
            if address:
                if rva <= address < rva + size:
                    raise ValueError("Forwarded API exports are not supported")
                self.offset(address)
                present.add(base + index)
        exports = {}
        for index in range(name_count):
            name = self.string(self.unpack("I", self.offset(names + index * 4, 4))[0])
            ordinal = self.unpack("H", self.offset(ordinals + index * 2, 2))[0] + base
            if name in exports or ordinal not in present:
                raise ValueError("Invalid or duplicate named export")
            exports[name] = ordinal
        return exports, present


COMMON_EXPORTS = {
    "PassThruOpen": 1, "PassThruClose": 2, "PassThruConnect": 3,
    "PassThruDisconnect": 4, "PassThruReadMsgs": 5, "PassThruStartPeriodicMsg": 7,
    "PassThruStopPeriodicMsg": 8, "PassThruStartMsgFilter": 9, "PassThruStopMsgFilter": 10,
    "PassThruSetProgrammingVoltage": 11, "PassThruReadVersion": 12,
    "PassThruGetLastError": 13, "PassThruIoctl": 14,
}
NATIVE_EXPORTS = dict(COMMON_EXPORTS, PassThruQueueMsgs=15, PassThruScanForDevices=16,
                      PassThruGetNextDevice=17, PassThruLogicalConnect=18,
                      PassThruLogicalDisconnect=19, PassThruSelect=20,
                      OpenDiagLogicalConnect0404=21, OpenDiagWakeWait0404=22)
LEGACY_EXPORTS = dict(COMMON_EXPORTS, PassThruWriteMsgs=6)
# The binaries each package ships, with the exports each must have.
EXPORTS = {
    "x86": {"opendiag32.dll": NATIVE_EXPORTS, "odg40432.dll": LEGACY_EXPORTS,
            "opendiag_config.exe": {}},
    "x64": {"opendiag64.dll": NATIVE_EXPORTS, "odg40464.dll": LEGACY_EXPORTS,
            "opendiag_config64.exe": {}},
}


def inspect(path, allowed, arch="x86"):
    profile = ARCHITECTURES[arch]
    data = path.read_bytes()
    pe = PE(data, arch)
    if pe.dll != (path.suffix == ".dll"):
        raise ValueError("DLL/executable characteristic mismatch")
    if pe.os_version > profile["loader"] or pe.subsystem_version != profile["loader"]:
        raise ValueError(f"{profile['label']} loader version mismatch: OS {pe.os_version}, "
                         f"subsystem {pe.subsystem_version}")
    if pe.subsystem != 2:
        raise ValueError("Expected the Windows GUI subsystem")
    imports = pe.imports()
    for library, symbols in imports.items():
        if library not in allowed:
            raise ValueError(f"Unapproved runtime DLL: {library}")
        unknown = symbols - set(allowed[library])
        if unknown:
            raise ValueError(f"Imports need {profile['label']} review: {library}: "
                             f"{', '.join(sorted(unknown))}")
    exports, ordinals = pe.exports()
    expected = EXPORTS[arch][path.name]
    if exports != expected or ordinals != set(expected.values()):
        raise ValueError(f"J2534 export names/ordinals differ: {exports}")
    return {"sha256": hashlib.sha256(data).hexdigest(), "architecture": arch,
            "subsystem": profile["subsystem"], "exports": exports,
            "imports": {name: sorted(values) for name, values in sorted(imports.items())}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--arch", choices=sorted(ARCHITECTURES), default="x86")
    args = parser.parse_args()
    profile = ARCHITECTURES[args.arch]
    policy = json.loads(Path(__file__).with_name(profile["policy"]).read_text())
    report = {"baseline": profile["baseline"], "runtime_validated": False, "files": {}}
    try:
        for name in EXPORTS[args.arch]:
            report["files"][name] = inspect(args.directory / name, policy["libraries"], args.arch)
            print(f"PASS {name}: {args.arch}, {profile['label']} loader versions, "
                  "imports and exports")
    except (ValueError, OSError, struct.error) as error:
        raise SystemExit(f"Windows compatibility check failed: {error}") from error
    (args.directory / "wincompat.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
