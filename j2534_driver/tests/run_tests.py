#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Build and run native host contract tests against isolated loopback peers."""
import argparse
import concurrent.futures
import ctypes
import importlib
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest


def add_library_arguments(parser):
    """The Makefile names the built libraries; the tests never guess them."""
    parser.add_argument("--native", type=Path, required=True)
    parser.add_argument("--legacy", type=Path, required=True)


def install_libraries(native, legacy, directory):
    """Copy both libraries side by side, where the 04.04 shim looks for the native one."""
    for library in (native, legacy):
        shutil.copy2(library, directory / library.name)
    return directory / native.name, directory / legacy.name


class Server:
    def __init__(self, peer_type, startup="elm"):
        self.peer_type = peer_type
        self.startup = startup
        self.errors = []
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen()
        self.listener.settimeout(0.1)
        self.port = self.listener.getsockname()[1]
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.serve, daemon=True)

    def serve(self):
        while not self.stop.is_set():
            try:
                connection, _ = self.listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with connection:
                connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                peer = self.peer_type()
                peer.startup_mode = self.startup
                try:
                    peer.serve(connection)
                except (EOFError, ConnectionResetError, BrokenPipeError):
                    pass
                except Exception as error:
                    self.errors.append(error)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *unused):
        self.stop.set()
        self.listener.close()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            raise RuntimeError("Mock peer did not stop")
        if self.errors:
            raise RuntimeError(f"Mock peer failed: {self.errors}")


def configure(directory, port, logging=0):
    (directory / "opendiag.ini").write_text(
        "[device]\nName=OpenDIAG\nTransport=tcp\nHost=127.0.0.1\n"
        f"Port={port}\nRpcTimeout=1000\n[logging]\nEnabled={logging}\nMaxFileKB=64\n")
    # Keep in-process ctypes tests independent of the machine's installed settings.
    os.environ.update(test_environment(directory))


def test_environment(directory):
    return {"OPENDIAG_DRIVER_CONFIG": str(directory / "opendiag.ini"),
            "HOME": str(directory / "user"),
            "XDG_STATE_HOME": str(directory / "state")}


def flatten(suite):
    for item in suite:
        if isinstance(item, unittest.TestSuite):
            yield from flatten(item)
        else:
            yield item


class ShardLoader(unittest.TestLoader):
    """Keep every total'th case, so sibling shards cover the selection exactly once.

    Filtering here rather than in the argument list leaves unittest.main in charge of
    its own options: -v, -q, -f, -b, -c and -k all keep working, including -k, whose
    pattern the base loader has already applied by the time we slice.
    """

    def __init__(self, index, total):
        super().__init__()
        self.index = index
        self.total = total

    def select(self, suite):
        cases = sorted(flatten(suite), key=lambda case: case.id())
        return unittest.TestSuite(case for position, case in enumerate(cases)
                                  if position % self.total == self.index)

    def loadTestsFromModule(self, *args, **kwargs):
        return self.select(super().loadTestsFromModule(*args, **kwargs))

    def loadTestsFromNames(self, *args, **kwargs):
        return self.select(super().loadTestsFromNames(*args, **kwargs))


class CountingRunner:
    """Collect the case count without running anything, honouring -k and test names."""

    def __init__(self):
        self.count = 0

    def run(self, suite):
        self.count = suite.countTestCases()
        return unittest.TestResult()


def count_cases(module, argv):
    runner = CountingRunner()
    unittest.main(module=module, argv=argv, exit=False, testRunner=runner,
                  testLoader=ShardLoader(0, 1))
    return runner.count


def shard_count(module, argv, requested):
    if requested:
        return max(1, requested)
    # Each case spends ~350 ms idle in the frontend handshake, so oversubscribing CPUs
    # still pays; measured flat past ~2x. The cap bounds memory at roughly 30 MB a shard.
    return max(1, min(2 * (os.cpu_count() or 4), 32, count_cases(module, argv)))


def run_shard(module, argv, index, total, verbosity):
    program = unittest.main(module=module, argv=argv, exit=False, verbosity=verbosity,
                            testLoader=ShardLoader(index, total))
    result = program.result
    if total > 1:
        print(f"SHARD ran={result.testsRun} "
              f"bad={len(result.failures) + len(result.errors)}", flush=True)
    return 0 if result.wasSuccessful() else 1


def spawn_shards(script, base, names, jobs):
    """One process per shard: the firmware fixture keeps global state inside its .so."""
    running = []
    for index in range(jobs):
        command = [sys.executable, script, *base,
                   "--shard", str(index), "--shards", str(jobs), *names]
        running.append(subprocess.Popen(command, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True))
    total = bad = status = 0
    for index, process in enumerate(running):
        output = process.communicate()[0]
        for line in output.splitlines():
            if line.startswith("SHARD ran="):
                fields = dict(field.split("=") for field in line.split()[1:])
                total += int(fields["ran"])
                bad += int(fields["bad"])
        if process.returncode:
            status = status or process.returncode
            print(f"--- shard {index + 1}/{jobs} failed ---\n{output}")
    label = Path(script).stem
    print(f"{'OK' if not status else 'FAILED'} {label}: {total} tests over {jobs} shards"
          + (f", {bad} failed" if bad else ""), flush=True)
    return status


def sharded_main(script, base, extra, args, verbosity=1, module=None):
    """Serial when --jobs 1, a single shard when re-executed, else fan out.

    `extra` is whatever argparse left over: unittest's own options and test names,
    passed through untouched for unittest.main to parse.
    """
    module = module or sys.modules["__main__"]
    argv = [script, *extra]
    if args.shard is not None:
        return run_shard(module, argv, args.shard, args.shards, verbosity)
    if {"-f", "--failfast"} & set(extra):
        # Shards cannot stop one another, so honour the flag by not splitting at all.
        return run_shard(module, argv, 0, 1, verbosity)
    jobs = shard_count(module, argv, args.jobs)
    if jobs == 1:
        return run_shard(module, argv, 0, 1, verbosity)
    return spawn_shards(script, base, extra, jobs)


def add_shard_arguments(parser):
    parser.add_argument("--jobs", type=int, default=0, help="0 selects one shard per CPU")
    parser.add_argument("--shard", type=int, help=argparse.SUPPRESS)
    parser.add_argument("--shards", type=int, help=argparse.SUPPRESS)


def test_ownership(native_path, legacy_path, peer):
    entered = threading.Event()
    release = threading.Event()

    class BlockingPeer(peer.Peer):
        def respond(self, request):
            if request.WhichOneof("command") == "version":
                entered.set()
                if not release.wait(3):
                    raise RuntimeError("Concurrent API test did not release the response")
            return super().respond(request)

    with tempfile.TemporaryDirectory(prefix="opendiag-ownership-") as temporary:
        directory = Path(temporary)
        native_path, legacy_path = install_libraries(native_path, legacy_path, directory)
        native = ctypes.CDLL(str(native_path))
        legacy = ctypes.CDLL(str(legacy_path))
        for library in (native, legacy):
            library.PassThruOpen.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint32)]
            library.PassThruOpen.restype = ctypes.c_int32
            library.PassThruClose.argtypes = [ctypes.c_uint32]
            library.PassThruClose.restype = ctypes.c_int32
        native.PassThruReadVersion.argtypes = [ctypes.c_uint32, ctypes.c_char_p,
                                               ctypes.c_char_p, ctypes.c_char_p]
        native.PassThruReadVersion.restype = ctypes.c_int32
        identifier = ctypes.c_uint32()
        unused = ctypes.c_uint32(0x12345678)
        with Server(BlockingPeer) as server:
            configure(directory, server.port, logging=1)
            assert native.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(identifier)) == 0
            assert legacy.PassThruOpen(None, ctypes.byref(unused)) == 0x0e
            assert unused.value == 0x12345678
            assert native.PassThruClose(identifier) == 0
            assert legacy.PassThruOpen(None, ctypes.byref(identifier)) == 0
            assert native.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(unused)) == 0x0e
            assert legacy.PassThruClose(identifier) == 0
            assert native.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(identifier)) == 0
            buffers = [ctypes.create_string_buffer(80) for _ in range(3)]
            statuses = []
            worker = threading.Thread(target=lambda: statuses.append(
                native.PassThruReadVersion(identifier, *buffers)))
            worker.start()
            try:
                assert entered.wait(2), "Version call did not enter the transport"
                assert native.PassThruClose(identifier) == 0x26, "Overlapping API call was accepted"
            finally:
                release.set()
                worker.join(timeout=3)
                native.PassThruClose(identifier)
            assert not worker.is_alive() and statuses == [0]
    print("PASS cross-API ownership and deterministic concurrent-call rejection")


def test_config_override(native_path, legacy_path, peer):
    """Bad configs clear discovery results while open reports the reason."""
    class DeviceInfo(ctypes.Structure):
        _fields_ = [("DeviceName", ctypes.c_char * 80),
                    ("DeviceAvailable", ctypes.c_uint32),
                    ("DeviceDLLFWStatus", ctypes.c_uint32),
                    ("DeviceConnectMedia", ctypes.c_uint32),
                    ("DeviceConnectSpeed", ctypes.c_uint32),
                    ("DeviceSignalQuality", ctypes.c_uint32),
                    ("DeviceSignalStrength", ctypes.c_uint32)]

    with tempfile.TemporaryDirectory(prefix="opendiag-config-") as temporary:
        directory = Path(temporary)
        native_path, legacy_path = install_libraries(native_path, legacy_path, directory)
        native = ctypes.CDLL(str(native_path))
        legacy = ctypes.CDLL(str(legacy_path))
        for library in (native, legacy):
            library.PassThruOpen.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint32)]
            library.PassThruOpen.restype = ctypes.c_int32
            library.PassThruGetLastError.argtypes = [ctypes.c_char_p]
            library.PassThruGetLastError.restype = ctypes.c_int32
        native.PassThruScanForDevices.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
        native.PassThruScanForDevices.restype = ctypes.c_int32
        native.PassThruGetNextDevice.argtypes = [ctypes.POINTER(DeviceInfo)]
        native.PassThruGetNextDevice.restype = ctypes.c_int32

        def scan(expected):
            count = ctypes.c_uint32(0x12345678)
            status = native.PassThruScanForDevices(ctypes.byref(count))
            assert status == 0, f"Scan returned {status:#x}, expected STATUS_NOERROR"
            assert count.value == expected, f"Scan found {count.value}, expected {expected}"

        invalid = directory / "invalid.ini"
        invalid.write_text("[device]\nTransport=invalid\n")
        cases = [(directory / "missing.ini", "OPENDIAG_DRIVER_CONFIG file not found:"),
                 (directory, "OPENDIAG_DRIVER_CONFIG file not found:"),
                 (invalid, "invalid opendiag.ini settings")]
        # Native open reports ERR_OPEN_FAILED, translated to
        # ERR_DEVICE_NOT_CONNECTED by the 04.04 shim.
        operations = [(native, native.PassThruOpen, [b"J2534-1:OpenDIAG"], 0x22),
                      (legacy, legacy.PassThruOpen, [None], 0x08)]
        with Server(peer.Peer) as server:
            configure(directory, server.port, logging=1)
            for path, reason in cases:
                # Clear both an unread result and an already consumed result.
                for consumed in (False, True):
                    os.environ["OPENDIAG_DRIVER_CONFIG"] = str(directory / "opendiag.ini")
                    scan(1)
                    info = DeviceInfo()
                    if consumed:
                        assert native.PassThruGetNextDevice(ctypes.byref(info)) == 0
                        assert info.DeviceName == b"OpenDIAG"
                    os.environ["OPENDIAG_DRIVER_CONFIG"] = str(path)
                    scan(0)
                    ctypes.memset(ctypes.byref(info), 0xa5, ctypes.sizeof(info))
                    unchanged = bytes(info)
                    assert native.PassThruGetNextDevice(ctypes.byref(info)) == 0x10
                    assert bytes(info) == unchanged

                for library, operation, arguments, expected in operations:
                    unchanged = ctypes.c_uint32(0x12345678)
                    actual = operation(*arguments, ctypes.byref(unchanged))
                    assert actual == expected, f"{operation.__name__}: got {actual:#x}, expected {expected:#x}"
                    assert unchanged.value == 0x12345678, operation.__name__
                    text = ctypes.create_string_buffer(80)
                    assert library.PassThruGetLastError(text) == 0
                    reported = text.value.decode()
                    assert reason in reported, reported

            os.environ["OPENDIAG_DRIVER_CONFIG"] = str(directory / "opendiag.ini")
            scan(1)
            assert native.PassThruScanForDevices(None) == 0x04
            info = DeviceInfo()
            assert native.PassThruGetNextDevice(ctypes.byref(info)) == 0
            assert info.DeviceName == b"OpenDIAG"
    print("PASS config errors clear scan results and remain available through both open APIs")


class Packed(ctypes.Structure):
    _pack_ = 1
    _layout_ = "ms"


class Message(Packed):
    _fields_ = [(name, ctypes.c_uint32) for name in (
        "ProtocolID", "MsgHandle", "RxStatus", "TxFlags", "Timestamp", "DataLength",
        "ExtraDataIndex")] + [("DataBuffer", ctypes.POINTER(ctypes.c_ubyte)),
                              ("DataBufferSize", ctypes.c_uint32)]


class Resource(Packed):
    _fields_ = [("Connector", ctypes.c_uint32), ("NumOfResources", ctypes.c_uint32),
                ("ResourceListPtr", ctypes.POINTER(ctypes.c_uint32))]


class ChannelSet(Packed):
    _fields_ = [("ChannelCount", ctypes.c_uint32), ("ChannelThreshold", ctypes.c_uint32),
                ("ChannelList", ctypes.POINTER(ctypes.c_uint32))]


def test_contract_mismatch(native_path, legacy_path, peer):
    """A protocol mismatch must name the offending field instead of failing blind."""
    cases = [({"wire_version": 2}, "wire 2, driver needs 4"),
             ({"wire_version": 5}, "wire 5, driver needs 4"),
             ({"wire_version": 0}, "wire 0, driver needs 4"),
             ({"api_version": 0x404}, "API 0404, driver needs 0500"),
             ({"fragment_bytes": 32}, "fragment 32, driver needs 64 to 4608"),
             ({"rpc_bytes": 2048}, "RPC 2048, driver needs 4608"),
             (None, "firmware reported no capabilities")]

    with tempfile.TemporaryDirectory(prefix="opendiag-contract-") as temporary:
        directory = Path(temporary)
        native_path, legacy_path = install_libraries(native_path, legacy_path, directory)
        native = ctypes.CDLL(str(native_path))
        legacy = ctypes.CDLL(str(legacy_path))
        for library in (native, legacy):
            library.PassThruOpen.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint32)]
            library.PassThruOpen.restype = ctypes.c_int32
            library.PassThruGetLastError.argtypes = [ctypes.c_char_p]
            library.PassThruGetLastError.restype = ctypes.c_int32

        for overrides, expected in cases:
            class MismatchedPeer(peer.Peer):
                def respond(self, request, fields=overrides):
                    response = super().respond(request)
                    if request.WhichOneof("command") == "capabilities":
                        if fields is None:
                            response.ClearField("capabilities")
                        else:
                            for key, value in fields.items():
                                setattr(response.capabilities, key, value)
                    return response

            identifier = ctypes.c_uint32()
            text = ctypes.create_string_buffer(80)
            with Server(MismatchedPeer) as server:
                configure(directory, server.port, logging=1)
                assert native.PassThruOpen(b"J2534-1:OpenDIAG",
                                           ctypes.byref(identifier)) == 0x22, expected
                native.PassThruGetLastError(text)
                reported = text.value.decode()
                assert expected in reported, f"05.00 lost {expected!r}: {reported!r}"
                assert "update one of them" in reported, reported
                # 04.04 reports ERR_DEVICE_NOT_CONNECTED but must forward the reason.
                assert legacy.PassThruOpen(None, ctypes.byref(identifier)) == 0x08, expected
                legacy.PassThruGetLastError(text)
                reported = text.value.decode()
                assert expected in reported, f"04.04 lost {expected!r}: {reported!r}"
    print(f"PASS {len(cases)} protocol-mismatch reports reach both APIs")


def test_only_wire_revision_four_is_spoken(native_path, legacy_path, peer):
    """The driver speaks revision 4 only, and refuses 3 with an update message."""
    with tempfile.TemporaryDirectory(prefix="opendiag-revisions-") as temporary:
        directory = Path(temporary)
        native_path, _ = install_libraries(native_path, legacy_path, directory)
        api = ctypes.CDLL(str(native_path))
        for wire, extra in ((3, False), (4, False), (4, True)):  # 3 is refused below
            class Revision(peer.Peer):
                def __init__(self, wire=wire, extra=extra):
                    super().__init__()
                    self.wire_version = wire
                    self.extra_fields = extra

            with Server(Revision) as server:
                configure(directory, server.port)
                device, channel = ctypes.c_uint32(), ctypes.c_uint32()
                if wire == 3:
                    assert api.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(device)) != 0
                    text = ctypes.create_string_buffer(80)
                    api.PassThruGetLastError(text)
                    assert "driver needs 4; update one of them" in text.value.decode(), text.value
                    continue
                assert api.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(device)) == 0, wire
                pins = (ctypes.c_uint32 * 2)(6, 14)
                assert api.PassThruConnect(device, 5, 0, 500000, Resource(1, 2, pins),
                                           ctypes.byref(channel)) == 0, wire
                # The peer echoes a queued message; with extra fields it also reports the ring
                # granted on Connect, which the driver does not need.
                data = (ctypes.c_ubyte * 5)(0, 0, 7, 0xe0, 0x3e)
                sent = Message(ProtocolID=5, DataLength=5, ExtraDataIndex=5, DataBufferSize=5)
                sent.DataBuffer = ctypes.cast(data, ctypes.POINTER(ctypes.c_ubyte))
                queued = ctypes.c_uint32(1)
                assert api.PassThruQueueMsgs(channel, ctypes.byref(sent), ctypes.byref(queued)) == 0
                storage = (ctypes.c_ubyte * 64)()
                received = Message(DataBufferSize=64)
                received.DataBuffer = ctypes.cast(storage, ctypes.POINTER(ctypes.c_ubyte))
                count = ctypes.c_uint32(1)
                assert api.PassThruReadMsgs(channel, ctypes.byref(received),
                                            ctypes.byref(count), 0) == 0, (wire, extra)
                assert count.value == 1, (wire, extra, count.value)
                assert received.DataLength == 5, (wire, extra, received.DataLength)
                assert bytes(storage[:5]) == bytes(data), (wire, extra)
                assert api.PassThruClose(device) == 0
    print("PASS revision 4 is spoken, revision 3 is refused, and the extra reply fields are ignored")


ERR_BUFFER_EMPTY, ERR_BUFFER_OVERFLOW, ERR_BUFFER_TOO_SMALL, ERR_TIMEOUT = 0x10, 0x12, 0x23, 0x09
BUFFER_OVERFLOW = 0x40
CLEAR_RX_QUEUE = 8
SET_CONFIG, DATA_RATE = 2, 1


class Setting(Packed):
    _fields_ = [("Parameter", ctypes.c_uint32), ("Value", ctypes.c_uint32)]


class Settings(Packed):
    _fields_ = [("NumOfParams", ctypes.c_uint32), ("ConfigPtr", ctypes.POINTER(Setting))]


def test_fetch_ahead(native_path, legacy_path, peer):
    """The driver asks for a whole batch, serves reads from its queue, and applies J2534-1 rules to it."""
    def frames(count, marked=()):
        return [peer.pb.Message(protocol=5, rx_status=BUFFER_OVERFLOW if number in marked else 0,
                                timestamp_us=1000 + number, data=bytes([0, 0, 7, 0xe8, number]),
                                extra_data_index=5) for number in range(count)]

    class Batching(peer.Peer):
        preload = 0
        marked = ()
        lose_after = False
        offered = 32
        # What the device does when asked with nothing left: 0 answers empty, an error status
        # answers with it, and "drop" closes the connection.
        then = 0
        # A frame the device receives when it is asked to select, and the commands it saw.
        late = False
        log = None
        # A CAN channel's DATA_RATE empties the device's ring, as the firmware does on a retime.
        # rate_fault refuses DATA_RATE outright with that status.
        retimes = False
        rate_fault = 0

        def __init__(self):
            super().__init__()
            self.batch_max = self.offered
            self.lost = self.lose_after
            self.cleared = 0

        def respond(self, request):
            name = request.WhichOneof("command")
            if self.log is not None:
                self.log.append(name)
            if name == "select" and self.late:
                self.queue.extend(frames(1))
            if name == "open":
                response = super().respond(request)
                self.queue.extend(frames(self.preload, self.marked))
                return response
            if name == "read" and not self.queue and self.then:
                self.requests += 1
                self.read_asks.append(request.read.max_messages)
                if self.then == "drop":
                    self.fault = 0xff03
                response = peer.pb.Response()
                response.status = 0 if self.then == "drop" else self.then
                return response
            if name == "read" and not self.queue and self.lost:
                # A loss with nothing stored after it: the device says so once, then empty.
                self.lost = False
                self.requests += 1
                self.read_asks.append(request.read.max_messages)
                response = peer.pb.Response()
                response.status = ERR_BUFFER_OVERFLOW
                return response
            if name == "ioctl" and request.ioctl.id == CLEAR_RX_QUEUE:
                self.queue.clear()
                self.requests += 1
                self.cleared += 1
                return peer.pb.Response()
            if name == "ioctl" and request.ioctl.id == SET_CONFIG and any(
                    value.parameter == DATA_RATE for value in request.ioctl.config):
                if self.rate_fault:
                    self.requests += 1
                    response = peer.pb.Response()
                    response.status = self.rate_fault
                    return response
                # The reply lists the items the device applied, which is what the driver checks.
                response = super().respond(request)
                if self.retimes and any(value.parameter == DATA_RATE for value in response.config):
                    self.queue.clear()
                return response
            return super().respond(request)

    def scenario(preload, marked=(), lose_after=False, then=0):
        class Configured(Batching):
            pass
        Configured.preload, Configured.marked, Configured.lose_after = preload, marked, lose_after
        Configured.then = then
        return Configured

    class Reader:
        def __init__(self, api, channel):
            self.api, self.channel = api, channel

        def read(self, count=1, size=64, timeout=0):
            storage = [(ctypes.c_ubyte * size)() for _ in range(count)]
            messages = (Message * count)()
            for message, buffer in zip(messages, storage):
                message.DataBuffer = ctypes.cast(buffer, ctypes.POINTER(ctypes.c_ubyte))
                message.DataBufferSize = size
            got = ctypes.c_uint32(count)
            status = self.api.PassThruReadMsgs(self.channel, messages, ctypes.byref(got), timeout)
            return status, [(messages[i].Timestamp - 1000, messages[i].RxStatus,
                             messages[i].ExtraDataIndex) for i in range(got.value)], messages

        def select(self, timeout=0, threshold=1):
            ids = (ctypes.c_uint32 * 1)(self.channel)
            channels = ChannelSet(1, threshold, ids)
            status = self.api.PassThruSelect(ctypes.byref(channels), 1, timeout)
            return status, channels.ChannelCount

    def opened(directory, server, native_path, protocol=5, rate=500000, pin_numbers=(6, 14)):
        api = ctypes.CDLL(str(native_path))
        configure(directory, server.port)
        device, channel = ctypes.c_uint32(), ctypes.c_uint32()
        assert api.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(device)) == 0
        pins = (ctypes.c_uint32 * len(pin_numbers))(*pin_numbers)
        assert api.PassThruConnect(device, protocol, 0, rate, Resource(1, len(pins), pins),
                                   ctypes.byref(channel)) == 0
        return api, device, Reader(api, channel.value)

    with tempfile.TemporaryDirectory(prefix="opendiag-fetch-") as temporary:
        directory = Path(temporary)
        native_path, _ = install_libraries(native_path, legacy_path, directory)

        # One message at a time costs one device Read per batch, not per frame.
        peer_type = scenario(70)
        with Server(peer_type) as server:
            api, device, reader = opened(directory, server, native_path)
            for number in range(70):
                status, got, _ = reader.read()
                assert (status, got) == (0, [(number, 0, 5)]), (number, status, got)
            status, got, _ = reader.read()
            assert status == ERR_BUFFER_EMPTY and got == [], (status, got)
            assert api.PassThruClose(device) == 0

        # A count above what is queued takes the queue, then the next batch, in order.
        with Server(scenario(40)) as server:
            api, device, reader = opened(directory, server, native_path)
            status, got, _ = reader.read(count=40)
            assert status == 0 and [g[0] for g in got] == list(range(40)), (status, got)
            assert api.PassThruClose(device) == 0

        # With a timeout, fewer than asked is ERR_TIMEOUT but the frames are returned.
        with Server(scenario(3)) as server:
            api, device, reader = opened(directory, server, native_path)
            status, got, _ = reader.read(count=5, timeout=50)
            assert status == ERR_TIMEOUT and [g[0] for g in got] == [0, 1, 2], (status, got)
            status, got, _ = reader.read(count=5)
            assert status == ERR_BUFFER_EMPTY and got == [], (status, got)
            assert api.PassThruClose(device) == 0

        # A frame marked BUFFER_OVERFLOW ends the call; the frames after it stay for the next.
        with Server(scenario(6, marked=(2,))) as server:
            api, device, reader = opened(directory, server, native_path)
            status, got, _ = reader.read(count=10)
            assert status == ERR_BUFFER_OVERFLOW and [g[0] for g in got] == [0, 1, 2], (status, got)
            assert got[2][1] & BUFFER_OVERFLOW
            status, got, _ = reader.read(count=10)
            assert status == 0 and [g[0] for g in got] == [3, 4, 5], (status, got)
            assert api.PassThruClose(device) == 0

        # A loss with nothing stored after it is a bare error: what was collected still returns.
        with Server(scenario(4, lose_after=True)) as server:
            api, device, reader = opened(directory, server, native_path)
            status, got, _ = reader.read(count=10)
            assert status == ERR_BUFFER_OVERFLOW and [g[0] for g in got] == [0, 1, 2, 3], (status, got)
            status, got, _ = reader.read(count=10)
            assert status == ERR_BUFFER_EMPTY and got == [], (status, got)
            assert api.PassThruClose(device) == 0

        # Any other device error after frames were taken: J2534-1 7.3.10 returns messages only with
        # NOERROR, TIMEOUT, BUFFER_OVERFLOW or BUFFER_TOO_SMALL, so the frames come back with the
        # status an empty device would give, and the error with the next call, which has none.
        with Server(scenario(3, then=0x07)) as server:
            api, device, reader = opened(directory, server, native_path)
            status, got, _ = reader.read(count=10)
            assert status == 0 and [g[0] for g in got] == [0, 1, 2], (status, got)
            status, got, _ = reader.read(count=10)
            assert status == 0x07 and got == [], (status, got)
            assert api.PassThruClose(device) == 0

        # The same on a timed read: fewer than asked is ERR_TIMEOUT (Table 38).
        with Server(scenario(3, then=0x07)) as server:
            api, device, reader = opened(directory, server, native_path)
            status, got, _ = reader.read(count=10, timeout=200)
            assert status == ERR_TIMEOUT and [g[0] for g in got] == [0, 1, 2], (status, got)
            status, got, _ = reader.read(count=10, timeout=200)
            assert status == 0x07 and got == [], (status, got)
            assert api.PassThruClose(device) == 0

        # A lost link returns no frames: the session is gone, and the queue with it.
        with Server(scenario(3, then="drop")) as server:
            api, device, reader = opened(directory, server, native_path)
            status, got, _ = reader.read(count=10)
            assert status != 0 and got == [], (status, got)
            status, got, _ = reader.read(count=10)
            assert status != 0 and got == [], (status, got)
            api.PassThruClose(device)  # releases the device lease; the link is already gone

        # A buffer too small for a frame returns that frame cut short, with the frames before it;
        # the frames after it are not lost.
        with Server(scenario(6)) as server:
            api, device, reader = opened(directory, server, native_path)
            status, got, messages = reader.read(count=1)
            assert status == 0
            storage = [(ctypes.c_ubyte * (2 if i == 2 else 64))() for i in range(4)]
            batch = (Message * 4)()
            for i, message in enumerate(batch):
                message.DataBuffer = ctypes.cast(storage[i], ctypes.POINTER(ctypes.c_ubyte))
                message.DataBufferSize = 2 if i == 2 else 64
            got = ctypes.c_uint32(4)
            status = api.PassThruReadMsgs(reader.channel, batch, ctypes.byref(got), 0)
            assert status == ERR_BUFFER_TOO_SMALL and got.value == 3, (status, got.value)
            assert [batch[i].Timestamp - 1000 for i in range(3)] == [1, 2, 3]
            status, got, _ = reader.read(count=5)
            assert status == 0 and [g[0] for g in got] == [4, 5], (status, got)
            assert api.PassThruClose(device) == 0

        # Select counts what is already fetched, without asking the device to wait.
        with Server(scenario(3)) as server:
            api, device, reader = opened(directory, server, native_path)
            assert reader.read()[0] == 0  # fetches all three; two stay queued
            assert reader.select() == (0, 1)
            assert reader.read()[0] == 0 and reader.read()[0] == 0
            assert reader.select() == (ERR_BUFFER_EMPTY, 0)
            assert api.PassThruClose(device) == 0

        # Select with channels: the queued one counts without being asked about, only the other is
        # asked (with the threshold lowered, and no wait once the threshold is met), and the answers
        # come back in the caller's order.
        for threshold, timeout, late, expect in (
                (1, 50, False, (0, 1, 1)),            # met by the queued channel: asked once, without waiting
                (2, 50, False, (ERR_TIMEOUT, 1, 1)),  # the other never becomes readable: one wait
                (2, 50, True, (0, 2, 1))):            # it does, and both are returned
            log = []
            configured = scenario(3)
            configured.late, configured.log = late, log
            with Server(configured) as server:
                api, device, reader = opened(directory, server, native_path)
                assert reader.read()[0] == 0  # fetches all three; two stay queued
                other = ctypes.c_uint32()
                pins = (ctypes.c_uint32 * 1)(7)
                assert api.PassThruConnect(device, 3, 0x1000, 10400, Resource(1, 1, pins),
                                           ctypes.byref(other)) == 0
                log.clear()
                ids = (ctypes.c_uint32 * 2)(reader.channel, other.value)
                channels = ChannelSet(2, threshold, ids)
                started = time.monotonic()
                status = api.PassThruSelect(ctypes.byref(channels), 1, timeout)
                waited = (time.monotonic() - started) * 1000
                assert (waited < timeout * 0.8) == (threshold == 1 or late), (threshold, late, waited)
                got = (status, channels.ChannelCount, log.count("select"))
                assert got == expect, (threshold, late, got)
                assert ids[0] == reader.channel and (expect[1] < 2 or ids[1] == other.value)
                assert api.PassThruClose(device) == 0

        # Clearing the receive queue clears what was fetched ahead as well as the device's.
        with Server(scenario(10)) as server:
            api, device, reader = opened(directory, server, native_path)
            assert reader.read()[0] == 0
            assert api.PassThruIoctl(reader.channel, CLEAR_RX_QUEUE, None, None) == 0
            status, got, _ = reader.read()
            assert status == ERR_BUFFER_EMPTY and got == [], (status, got)
            assert reader.select() == (ERR_BUFFER_EMPTY, 0)
            assert api.PassThruClose(device) == 0

        # Frames fetched for a closed device are not served to the next one.
        with Server(scenario(5)) as server:
            api, device, reader = opened(directory, server, native_path)
            assert reader.read()[0] == 0
            assert api.PassThruDisconnect(reader.channel) == 0
            assert api.PassThruClose(device) == 0
            api, device, reader = opened(directory, server, native_path)
            status, got, _ = reader.read(count=10)
            assert status == 0 and [g[0] for g in got] == [0, 1, 2, 3, 4], (status, got)
            assert api.PassThruClose(device) == 0

        # A data rate change on a CAN channel retimes the device, which empties its ring. The frames
        # fetched ahead were received at the old rate, so they go too.
        def rate_change(api, channel, *settings):
            entries = (Setting * len(settings))(*settings)
            request = Settings(len(settings), ctypes.pointer(entries[0]))
            return api.PassThruIoctl(channel, SET_CONFIG, ctypes.byref(request), None)

        def retiming(**attributes):
            configured = scenario(10)
            configured.offered, configured.retimes = 4, True
            for name, value in attributes.items():
                setattr(configured, name, value)
            return configured

        with Server(retiming()) as server:
            api, device, reader = opened(directory, server, native_path)
            assert reader.read()[0] == 0  # fetches four, one served; three stay queued
            assert rate_change(api, reader.channel, Setting(DATA_RATE, 250000)) == 0
            status, got, _ = reader.read(count=10)
            assert status == ERR_BUFFER_EMPTY and got == [], (status, got)
            assert api.PassThruClose(device) == 0

        # A refused change keeps what was fetched: those frames were received at the rate in force.
        with Server(retiming(rate_fault=0x07)) as server:
            api, device, reader = opened(directory, server, native_path)
            assert reader.read()[0] == 0
            assert rate_change(api, reader.channel, Setting(DATA_RATE, 250000)) == 0x07
            status, got, _ = reader.read(count=3)
            assert status == 0 and [g[0] for g in got] == [1, 2, 3], (status, got)
            assert api.PassThruClose(device) == 0

        # The device applies DATA_RATE, then refuses a later item in the same batch. The rate has
        # changed all the same, so the frames fetched ahead go too.
        with Server(retiming()) as server:
            api, device, reader = opened(directory, server, native_path)
            assert reader.read()[0] == 0
            status = rate_change(api, reader.channel, Setting(DATA_RATE, 250000), Setting(0xffff, 0))
            assert status == 0x1e, status
            status, got, _ = reader.read(count=10)
            assert status == ERR_BUFFER_EMPTY and got == [], (status, got)
            assert api.PassThruClose(device) == 0

        # A K-line channel's data rate change does not empty the device's ring, so nothing is dropped.
        kline = scenario(10)
        kline.offered = 4
        with Server(kline) as server:
            api, device, reader = opened(directory, server, native_path, protocol=3, rate=10400,
                                         pin_numbers=(7, 15))
            assert reader.read()[0] == 0
            assert rate_change(api, reader.channel, Setting(DATA_RATE, 19200)) == 0
            status, got, _ = reader.read(count=3)
            assert status == 0 and [g[0] for g in got] == [1, 2, 3], (status, got)
            assert api.PassThruClose(device) == 0

        # A device that offers no batching is asked for one message each time.
        plain = scenario(3)
        plain.offered = 0
        with Server(plain) as server:
            api, device, reader = opened(directory, server, native_path)
            for number in range(3):
                assert reader.read()[1] == [(number, 0, 5)]
            assert api.PassThruClose(device) == 0
    print("PASS reads are fetched ahead one batch at a time and follow the read, select and clear rules")


def test_device_side_waits(native_path, legacy_path, peer):
    """A timed read or select is one request the device holds, never a polling loop."""
    waits = []

    class RecordingPeer(peer.Peer):
        def respond(self, request):
            name = request.WhichOneof("command")
            if name == "read":
                waits.append(("read", request.read.timeout_ms))
            elif name == "select":
                waits.append(("select", request.select.threshold, request.select.timeout_ms))
            return super().respond(request)

    def messages(count):
        storage = [(ctypes.c_ubyte * 64)() for _ in range(count)]
        array = (Message * count)()
        for item, buffer in zip(array, storage):
            item.DataBuffer = buffer
            item.DataBufferSize = 64
        return array, storage

    def timed(call):
        start = time.monotonic()
        status = call()
        return status, (time.monotonic() - start) * 1000

    with tempfile.TemporaryDirectory(prefix="opendiag-waits-") as temporary:
        directory = Path(temporary)
        native_path, _ = install_libraries(native_path, legacy_path, directory)
        api = ctypes.CDLL(str(native_path))
        with Server(RecordingPeer) as server:
            configure(directory, server.port)
            device, channel = ctypes.c_uint32(), ctypes.c_uint32()
            assert api.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(device)) == 0
            pins = (ctypes.c_uint32 * 2)(6, 14)
            assert api.PassThruConnect(device, 5, 0, 500000, Resource(1, 2, pins),
                                       ctypes.byref(channel)) == 0

            output, keep = messages(2)
            count = ctypes.c_uint32(1)
            status, waited = timed(lambda: api.PassThruReadMsgs(channel, output,
                                                                ctypes.byref(count), 60))
            assert (status, count.value) == (0x10, 0), (status, count.value)
            assert waited >= 55, waited
            assert waits == [("read", 60)], waits

            # One queued message is returned at once; the second read waits out the rest.
            del waits[:]
            data = (ctypes.c_ubyte * 5)(0, 0, 7, 0xe0, 0x3e)
            sent = Message(ProtocolID=5, DataLength=5, ExtraDataIndex=5, DataBufferSize=5)
            sent.DataBuffer = ctypes.cast(data, ctypes.POINTER(ctypes.c_ubyte))
            queued = ctypes.c_uint32(1)
            assert api.PassThruQueueMsgs(channel, ctypes.byref(sent), ctypes.byref(queued)) == 0
            count = ctypes.c_uint32(2)
            status, waited = timed(lambda: api.PassThruReadMsgs(channel, output,
                                                                ctypes.byref(count), 60))
            assert (status, count.value) == (0x09, 1), (status, count.value)
            assert [kind for kind, _ in waits] == ["read", "read"], waits
            assert waits[0][1] == 60 and 0 < waits[1][1] <= 60, waits

            del waits[:]
            listed = (ctypes.c_uint32 * 1)(channel.value)
            selection = ChannelSet(1, 1, listed)
            status, waited = timed(lambda: api.PassThruSelect(ctypes.byref(selection), 1, 60))
            assert status == 0x10, status
            assert waited >= 55, waited
            assert waits == [("select", 1, 60)], waits
            assert api.PassThruClose(device) == 0
            del keep
    print("PASS timed reads and selects wait on the device in one request each")


def test_fragment_size(native_path, legacy_path, peer):
    """The driver sends and accepts fragments as large as the firmware advertises."""
    class Packed(ctypes.Structure):
        _pack_ = 1
        _layout_ = "ms"

    class Message(Packed):
        _fields_ = [(name, ctypes.c_uint32) for name in (
            "ProtocolID", "MsgHandle", "RxStatus", "TxFlags", "Timestamp", "DataLength",
            "ExtraDataIndex")] + [("DataBuffer", ctypes.POINTER(ctypes.c_ubyte)),
                                  ("DataBufferSize", ctypes.c_uint32)]

    class Resource(Packed):
        _fields_ = [("Connector", ctypes.c_uint32), ("NumOfResources", ctypes.c_uint32),
                    ("ResourceListPtr", ctypes.POINTER(ctypes.c_uint32))]

    peers = []

    class LargeFragmentPeer(peer.Peer):
        def __init__(self):
            super().__init__()
            self.fragment_bytes = 1024
            peers.append(self)

    queue_op = peer.pb.Request.DESCRIPTOR.fields_by_name["queue"].number - 1
    read_op = peer.pb.Request.DESCRIPTOR.fields_by_name["read"].number - 1
    with tempfile.TemporaryDirectory(prefix="opendiag-fragment-") as temporary:
        directory = Path(temporary)
        native_path, _ = install_libraries(native_path, legacy_path, directory)
        api = ctypes.CDLL(str(native_path))
        with Server(LargeFragmentPeer) as server:
            configure(directory, server.port)
            device, channel = ctypes.c_uint32(), ctypes.c_uint32()
            assert api.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(device)) == 0
            pins = (ctypes.c_uint32 * 2)(6, 14)
            assert api.PassThruConnect(device, 5, 0, 500000, Resource(1, 2, pins),
                                       ctypes.byref(channel)) == 0
            # A 258-byte flash block behind its CAN identifier.
            data = (ctypes.c_ubyte * 262)(*(i & 0xff for i in range(262)))
            sent = Message(ProtocolID=5, DataLength=262, ExtraDataIndex=262, DataBufferSize=262)
            sent.DataBuffer = ctypes.cast(data, ctypes.POINTER(ctypes.c_ubyte))
            count = ctypes.c_uint32(1)
            assert api.PassThruQueueMsgs(channel, ctypes.byref(sent), ctypes.byref(count)) == 0
            buffer = (ctypes.c_ubyte * 300)()
            received = Message(DataBufferSize=300)
            received.DataBuffer = ctypes.cast(buffer, ctypes.POINTER(ctypes.c_ubyte))
            count = ctypes.c_uint32(1)
            assert api.PassThruReadMsgs(channel, ctypes.byref(received),
                                        ctypes.byref(count), 0) == 0
            assert received.DataLength == 262 and bytes(buffer[:262]) == bytes(data)
            assert api.PassThruClose(device) == 0
    frames = [frame for frame in peers[-1].frames if frame[0] in (queue_op, read_op)]
    assert [(op, flags) for op, flags, _ in frames] == [(queue_op, 0), (read_op, 0)], frames
    assert frames[0][2] > 262, frames
    print("PASS a flash block crosses the wire as one frame each way")


def test_export_refusals(native_path, legacy_path, peer):
    """Every native export refuses an overlapping call while another call holds the API guard.

    A version read holds its response, so the guard stays taken. Each export is then called
    from this thread. Arguments are NULL or zero: the guard check runs before any argument is
    read, so the refusal must not depend on them.
    """
    entered = threading.Event()
    release = threading.Event()

    class HoldingPeer(peer.Peer):
        def respond(self, request):
            if request.WhichOneof("command") == "version":
                entered.set()
                if not release.wait(3):
                    raise RuntimeError("Export refusal test did not release the response")
            return super().respond(request)

    overlapping = [
        ("PassThruScanForDevices", [None]),
        ("PassThruGetNextDevice", [None]),
        ("PassThruOpen", [None, None]),
        ("PassThruClose", [0]),
        ("PassThruConnect", [0, 0, 0, 0, None]),
        ("PassThruDisconnect", [0]),
        ("PassThruLogicalConnect", [0, 0, 0, 0, None]),
        ("PassThruLogicalDisconnect", [0, 0]),
        ("PassThruSelect", [None, 0, None, 0, 0, None]),
        ("PassThruReadMsgs", [0, None, None, 0]),
        ("PassThruQueueMsgs", [0, None, None]),
        ("PassThruStartPeriodicMsg", [0, None, None, 0]),
        ("PassThruStopPeriodicMsg", [0, 0]),
        ("PassThruStartMsgFilter", [0, 0, None, None, None, None]),
        ("PassThruStopMsgFilter", [0, 0]),
        ("PassThruSetProgrammingVoltage", [0, 0]),
        ("PassThruReadVersion", [0, None, None, None]),
        ("PassThruGetLastError", [None]),
        ("PassThruIoctl", [0, 0, None, None]),
    ]
    with tempfile.TemporaryDirectory(prefix="opendiag-exports-") as temporary:
        directory = Path(temporary)
        native_path, legacy_path = install_libraries(native_path, legacy_path, directory)
        native = ctypes.CDLL(str(native_path))
        identifier = ctypes.c_uint32()
        buffers = [ctypes.create_string_buffer(80) for _ in range(3)]
        statuses = []
        with Server(HoldingPeer) as server:
            configure(directory, server.port)
            assert native.PassThruOpen(b"J2534-1:OpenDIAG", ctypes.byref(identifier)) == 0
            worker = threading.Thread(target=lambda: statuses.append(
                native.PassThruReadVersion(identifier, *buffers)))
            worker.start()
            try:
                assert entered.wait(2), "Version call did not enter the transport"
                for name, arguments in overlapping:
                    status = getattr(native, name)(*arguments)
                    assert status == 0x26, f"{name} accepted an overlapping call: {status:#x}"
            finally:
                release.set()
                worker.join(timeout=3)
                native.PassThruClose(identifier)
            assert not worker.is_alive() and statuses == [0]
            # 04.04 callers take turns rather than being refused: a call made while another
            # holds the turnstile waits for it to return, then runs.
            entered.clear()
            release.clear()
            legacy = ctypes.CDLL(str(legacy_path))
            legacy_identifier = ctypes.c_uint32()
            assert legacy.PassThruOpen(None, ctypes.byref(legacy_identifier)) == 0
            results = {}
            worker = threading.Thread(target=lambda: results.update(
                version=legacy.PassThruReadVersion(legacy_identifier, *buffers)))
            worker.start()
            queued = None
            try:
                assert entered.wait(2), "Legacy version call did not enter the transport"
                queued = threading.Thread(target=lambda: results.update(
                    open=legacy.PassThruOpen(None, None)))
                queued.start()
                time.sleep(0.2)
                assert "open" not in results, "A 04.04 call ran while another call held the turnstile"
            finally:
                release.set()
                worker.join(timeout=3)
                if queued:
                    queued.join(timeout=3)
                legacy.PassThruClose(legacy_identifier)
            assert not worker.is_alive() and (queued is None or not queued.is_alive())
            # The read completes; the queued open then runs and reports its NULL argument.
            assert results == {"version": 0, "open": 0x04}, results
    print(f"PASS {len(overlapping)} native exports refuse an overlapping call; "
          "04.04 calls queue behind the held call")


def test_unreachable_devices(native_path):
    """A configured device that cannot be opened is left out of discovery, not an error."""
    class DeviceInfo(ctypes.Structure):
        _fields_ = [("DeviceName", ctypes.c_char * 80),
                    ("DeviceAvailable", ctypes.c_uint32),
                    ("DeviceDLLFWStatus", ctypes.c_uint32),
                    ("DeviceConnectMedia", ctypes.c_uint32),
                    ("DeviceConnectSpeed", ctypes.c_uint32),
                    ("DeviceSignalQuality", ctypes.c_uint32),
                    ("DeviceSignalStrength", ctypes.c_uint32)]

    previous = os.environ.get("OPENDIAG_DRIVER_CONFIG")
    with tempfile.TemporaryDirectory(prefix="opendiag-unreachable-") as temporary:
        directory = Path(temporary)
        shutil.copy2(native_path, directory / native_path.name)
        native = ctypes.CDLL(str(directory / native_path.name))
        native.PassThruScanForDevices.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
        native.PassThruScanForDevices.restype = ctypes.c_int32
        native.PassThruGetNextDevice.argtypes = [ctypes.POINTER(DeviceInfo)]
        native.PassThruGetNextDevice.restype = ctypes.c_int32
        cases = {
            # A serial port that is not there: the open fails after the lease is taken.
            "missing serial port": "[device]\nName=OpenDIAG\nTransport=com\n"
                                   f"COM={directory / 'no-port'}\n",
            # A name outside printable ASCII: the link refuses it before it connects.
            "non-ASCII name": "[device]\nName=OpenDIAGé\nTransport=tcp\nHost=127.0.0.1\n"
                              "Port=1\nRpcTimeout=1000\n",
        }
        for label, text in cases.items():
            config = directory / f"{label.replace(' ', '-')}.ini"
            config.write_text(text, encoding="utf-8")
            os.environ["OPENDIAG_DRIVER_CONFIG"] = str(config)
            count = ctypes.c_uint32(0x12345678)
            status = native.PassThruScanForDevices(ctypes.byref(count))
            assert status == 0, f"{label}: scan returned {status:#x}"
            assert count.value == 0, f"{label}: scan found {count.value} devices"
            info = DeviceInfo()
            assert native.PassThruGetNextDevice(ctypes.byref(info)) == 0x10, label
    if previous is None:
        os.environ.pop("OPENDIAG_DRIVER_CONFIG", None)
    else:
        os.environ["OPENDIAG_DRIVER_CONFIG"] = previous
    print("PASS unreachable configured devices are left out of discovery")


BACKEND_EXPORTS = [
    "PassThruScanForDevices", "PassThruGetNextDevice", "PassThruOpen", "PassThruClose",
    "PassThruConnect", "PassThruDisconnect", "OpenDiagLogicalConnect0404",
    "PassThruLogicalDisconnect", "PassThruSelect", "PassThruReadMsgs", "PassThruQueueMsgs",
    "PassThruStartPeriodicMsg", "PassThruStopPeriodicMsg", "PassThruStartMsgFilter",
    "PassThruStopMsgFilter", "PassThruSetProgrammingVoltage", "PassThruReadVersion",
    "PassThruGetLastError", "PassThruIoctl", "OpenDiagWakeWait0404",
]


def build_backend(directory, name, missing):
    """Build a stand-in native library that exports every backend symbol except one."""
    source = directory / "backend.c"
    source.write_text("".join(f"int {symbol}(void) {{ return 0; }}\n"
                              for symbol in BACKEND_EXPORTS if symbol != missing))
    subprocess.run(["cc", "-shared", "-fPIC", "-o", str(directory / name), str(source)],
                   check=True)


def test_backend_load_failures(native_path, legacy_path):
    """A 04.04 open whose backend cannot load, or lacks one export, fails with ERR_FAILED.

    PassThruGetLastError must then name the cause. Each case gets its own copy of the legacy
    library, so the backend is loaded fresh each time.
    """
    cases = [(None, "Cannot load the adjacent opendiag32.dll backend")]
    cases += [(symbol, f"Missing backend export: {symbol}") for symbol in BACKEND_EXPORTS]
    with tempfile.TemporaryDirectory(prefix="opendiag-backend-") as temporary:
        for index, (missing, message) in enumerate(cases):
            directory = Path(temporary) / str(index)
            directory.mkdir()
            shutil.copy2(legacy_path, directory / legacy_path.name)
            if missing is not None:
                build_backend(directory, native_path.name, missing)
            legacy = ctypes.CDLL(str(directory / legacy_path.name))
            legacy.PassThruOpen.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
            legacy.PassThruOpen.restype = ctypes.c_int32
            legacy.PassThruGetLastError.argtypes = [ctypes.c_char_p]
            legacy.PassThruGetLastError.restype = ctypes.c_int32
            identifier = ctypes.c_uint32()
            status = legacy.PassThruOpen(None, ctypes.byref(identifier))
            assert status == 0x07, f"{message}: status {status:#x}"
            description = ctypes.create_string_buffer(80)
            legacy.PassThruGetLastError(description)
            assert message in description.value.decode(), description.value
    print(f"PASS {len(cases)} 04.04 backend load failures report ERR_FAILED with their cause")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    add_library_arguments(parser)
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[1]
    subprocess.run([sys.executable, str(project / "tests/test_wincompat.py")], check=True)
    build = args.build.resolve()
    tests = build / "tests"
    generated = tests / "protocol"
    generated.mkdir(parents=True, exist_ok=True)
    protocol = project.parent / "protocol"
    try:
        importlib.import_module("google.protobuf")
    except ImportError as error:
        raise SystemExit("Install Python protobuf, or set PYTHON to the repository .venv/bin/python") from error
    subprocess.run(["protoc", f"-I{protocol}", f"--python_out={generated}",
                    str(protocol / "j2534.proto")], check=True)
    os.environ["OPENDIAG_TEST_PROTO_DIR"] = str(generated)
    peer = importlib.import_module("mock_peer")
    configure(tests, 1, logging=1)
    # The Makefile builds the test programs and both ABI headers' objects.
    subprocess.run([str(tests / "platform_test")], check=True, timeout=15)
    subprocess.run([str(tests / "port_classify_test")], check=True, timeout=15)
    cases = [("0500", "selftest", "elm"), ("0500", "contract", "elm"),
             ("0404", "selftest", "elm"), ("0404", "contract", "elm"),
             ("0500", "selftest", "drop-first")]

    # Each case owns a temporary directory, an ephemeral port and its own endpoint lease,
    # so they only ever waited on each other's startup handshakes. Run them together.
    def run_case(case):
        api, mode, startup = case
        with tempfile.TemporaryDirectory(prefix="opendiag-host-") as temporary:
            directory = Path(temporary)
            native, legacy = install_libraries(args.native, args.legacy, directory)
            peer_type = peer.Peer if api == "0500" else peer.LegacyPeer
            with Server(peer_type, startup) as server:
                configure(directory, server.port, logging=1)
                library = native if api == "0500" else legacy
                result = subprocess.run([str(tests / f"api{api}"), str(library), mode],
                                        cwd="/", text=True, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, timeout=180,
                                        env={**os.environ, **test_environment(directory)})
                logs = list(directory.rglob("*.log"))
                logged = bool(logs) and any("END status=" in path.read_text() for path in logs)
        return result.returncode, result.stdout, logged

    def run_legacy():
        return subprocess.run([sys.executable, str(project / "tests/test_legacy_io.py"),
                               "--native", str(args.native), "--legacy", str(args.legacy)],
                              text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              timeout=300)

    with concurrent.futures.ThreadPoolExecutor(max_workers=len(cases) + 1) as pool:
        pending_legacy = pool.submit(run_legacy)
        outcomes = list(pool.map(run_case, cases))
        legacy_result = pending_legacy.result()

    for (api, mode, startup), (code, output, logged) in zip(cases, outcomes):
        print(f"RUN {api} {mode} startup={startup}", flush=True)
        if code:
            print(output)
            raise SystemExit(code)
        for line in output.splitlines():
            if line.startswith("PASS"):
                print(line)
        if not logged:
            raise RuntimeError("API logging produced no return records")
    test_ownership(args.native, args.legacy, peer)
    test_config_override(args.native, args.legacy, peer)
    test_contract_mismatch(args.native, args.legacy, peer)
    test_only_wire_revision_four_is_spoken(args.native, args.legacy, peer)
    test_fetch_ahead(args.native, args.legacy, peer)
    test_device_side_waits(args.native, args.legacy, peer)
    test_fragment_size(args.native, args.legacy, peer)
    test_export_refusals(args.native, args.legacy, peer)
    test_backend_load_failures(args.native, args.legacy)
    test_unreachable_devices(args.native)
    if legacy_result.returncode:
        print(legacy_result.stdout)
        raise SystemExit(legacy_result.returncode)
    for line in legacy_result.stdout.splitlines():
        if line.startswith(("OK ", "FAILED ")):
            print(line)
    print(f"PASS {len(cases)} native API scenarios and both C headers")


if __name__ == "__main__":
    main()
