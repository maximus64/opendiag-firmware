#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""CAN receive bench: the highest bus load at which a J2534 client loses nothing.

Two adapters share one terminated 500 kbit/s bus (OBD pins 6/14 to 6/14). The
sender runs `can load <percent> <seconds>` on its debug console: 8-byte frames
on one id, a 32-bit counter and its inverse, paced by each frame's stuffed
length so the percentage is the share of time the bus is busy. The receiver is
read through the J2534 05.00 library (libopendiag.so) over USB or, through
ble_tcp_bridge.py, over BLE, and every counter has to arrive exactly once.

Each run is checked from both ends:

* the sender must have held the asked load (within 1 percentage point), on
  time, with no send error, and the receiver must have seen no bus errors;
  otherwise the run measures the bench, not the adapter, and the bench stops;
* the receiver passes when it got every counter once, none corrupt, with no
  overflow mark or error from the driver, and its console shows nothing
  dropped: not by the CAN interrupt queue, the J2534 ring, or BLE
  notifications.

Loads 30, 60 and 90% run first. Where one fails, the bench steps down 5% at a
time from it until a level passes, then repeats that level until it has passed
--repeats times. The limit is the highest level that did, with nothing below
it failing. One transport per invocation.

    # USB: the receiver's data port is its first CDC interface
    .venv/bin/python tools/bench_can_load.py --transport usb \\
        --sender-console /dev/ttyACM1 --receiver-console /dev/ttyACM3 \\
        --receiver-data /dev/ttyACM2

    # BLE: start the bridge first, against the receiver
    .venv/bin/python tools/ble_tcp_bridge.py --adapter hci1 &
    .venv/bin/python tools/bench_can_load.py --transport ble \\
        --sender-console /dev/ttyACM1 --receiver-console /dev/ttyACM3

Build the driver from this tree first (`make -C j2534_driver`); it accepts only
firmware of its own wire revision.
"""

from __future__ import annotations

import argparse
import array
import ctypes as c
import os
import re
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import serial

REPO = Path(__file__).resolve().parents[3]

U32 = c.c_uint32
CAN = 5
J1962_CONNECTOR = 1
PASS_FILTER = 1
CAN_29BIT_ID = 0x100
TX_MSG_TYPE = 0x1
BUFFER_OVERFLOW = 0x40
STATUS_NOERROR, ERR_TIMEOUT, ERR_BUFFER_EMPTY, ERR_BUFFER_OVERFLOW = 0, 9, 0x10, 0x12

BATCH = 256        # messages per PassThruReadMsgs; the driver serves its queue
READ_MS = 100      # PassThruReadMsgs timeout
SLOT = 64          # bytes per message buffer; a CAN frame needs 12
QUIET_S = 1.0      # receiver idle this long after the sender ends: done
DRAIN_MAX_S = 15.0


class BenchError(Exception):
    """The bench itself is wrong; no result about the adapter."""


class Packed(c.Structure):
    _pack_ = 1
    _layout_ = "ms"


class Message(Packed):
    _fields_ = [(name, U32) for name in (
        "ProtocolID", "MsgHandle", "RxStatus", "TxFlags", "Timestamp", "DataLength",
        "ExtraDataIndex")] + [("DataBuffer", c.POINTER(c.c_ubyte)), ("DataBufferSize", U32)]


class Resource(Packed):
    _fields_ = [("Connector", U32), ("NumOfResources", U32),
                ("ResourceListPtr", c.POINTER(U32))]


# --------------------------------------------------------------------------- #
# Debug consoles
# --------------------------------------------------------------------------- #

class Console:
    """An adapter's debug shell: a command in, its output up to the prompt."""

    def __init__(self, port: str, label: str):
        self.label = label
        try:
            self.port = serial.Serial(port, 115200, timeout=0.1)
        except serial.SerialException as error:
            raise BenchError(f"{label} console {port}: {error}") from error
        self.port.reset_input_buffer()
        self.port.write(b"\r")
        self._until_prompt(3.0)

    def _until_prompt(self, timeout: float, on_line=None) -> str:
        buffer = b""
        pending = b""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = self.port.read(4096)
            if not chunk:
                continue
            buffer += chunk
            if on_line:
                pending += chunk
                *lines, pending = pending.split(b"\n")
                for line in lines:
                    on_line(line.decode(errors="replace").strip())
            if buffer.endswith(b"\n> "):
                return buffer[:-2].decode(errors="replace")
        raise BenchError(f"{self.label} console: no prompt within {timeout:.0f} s; "
                         f"last output {buffer[-200:]!r}")

    def run(self, command: str, timeout: float = 5.0, on_line=None) -> str:
        self.port.reset_input_buffer()
        self.port.write(command.encode() + b"\r")
        text = self._until_prompt(timeout, on_line)
        # Drop the echoed command line.
        return text.split("\n", 1)[1] if "\n" in text else ""

    def close(self) -> None:
        self.port.close()


def number(pattern: str, text: str, default: int | None = None) -> int:
    found = re.search(pattern, text)
    if not found:
        if default is not None:
            return default
        raise BenchError(f"expected /{pattern}/ in:\n{text}")
    return int(found.group(1))


@dataclass
class ReceiverCounters:
    irq_dropped: int = 0
    ring_dropped: int = 0
    ring_marked: int = 0
    ring_high_water: int = 0
    bus_errors: int = 0
    notify_dropped: int = 0
    notify_retries: int = 0
    longest_poll_us: int = 0
    longest_gap_us: int = 0

    @classmethod
    def read(cls, console: Console) -> "ReceiverCounters":
        stats = console.run("can stats")
        rx = console.run("rxstat")
        comm = console.run("comm")
        rings = re.findall(r"dropped \(ring full\): (\d+), bus reported lost: (\d+)", rx)
        return cls(
            irq_dropped=number(r"interrupt queue: .*dropped (\d+)", rx),
            ring_dropped=sum(int(d) for d, _ in rings),
            ring_marked=sum(int(m) for _, m in rings),
            ring_high_water=max([int(m) for m in re.findall(
                r"high water: \d+ bytes, (\d+) messages", rx)] or [0]),
            bus_errors=number(r"bus_error_count: (\d+)", stats, 0),
            notify_dropped=number(r"notify_dropped:(\d+)", comm, 0),
            notify_retries=number(r"notify_retries:(\d+)", comm, 0),
            longest_poll_us=number(r"longest poll (\d+) us", rx, 0),
            longest_gap_us=number(r"return to poll after work (\d+) us", rx, 0),
        )

    def since(self, before: "ReceiverCounters") -> "ReceiverCounters":
        # High water and timing are marks, not counts: report them as read.
        # Both cover one run: the channel, and its ring, is new for each run,
        # and `rxstat clear` before it zeroes the timing.
        return ReceiverCounters(
            irq_dropped=self.irq_dropped - before.irq_dropped,
            ring_dropped=self.ring_dropped - before.ring_dropped,
            ring_marked=self.ring_marked - before.ring_marked,
            ring_high_water=self.ring_high_water,
            bus_errors=self.bus_errors - before.bus_errors,
            notify_dropped=self.notify_dropped - before.notify_dropped,
            notify_retries=self.notify_retries - before.notify_retries,
            longest_poll_us=self.longest_poll_us,
            longest_gap_us=self.longest_gap_us,
        )


@dataclass
class SenderSummary:
    frames: int
    load_permille: int
    frames_per_s: int
    stopped: str
    send_error: int

    @classmethod
    def parse(cls, text: str) -> "SenderSummary":
        if "can-load" not in text:
            raise BenchError(f"sender gave no summary:\n{text}")
        block = text.split("can-load", 1)[1]
        stopped = re.search(r"stopped\s+(\w+)", block)
        return cls(
            frames=number(r"frames\s+(\d+)", block),
            load_permille=number(r"load-permille\s+(\d+)", block),
            frames_per_s=number(r"frames-per-s\s+(\d+)", block),
            stopped=stopped.group(1) if stopped else "?",
            send_error=number(r"send-error\s+(-?\d+)", block),
        )


# --------------------------------------------------------------------------- #
# The J2534 receiver
# --------------------------------------------------------------------------- #

class WireModel:
    """On-wire bits of a generated frame, as main/bus/can/can_load.c counts them.

    SOF to the end of the CRC with ISO 11898-1 stuffing (a stuff bit counts
    towards the next run), then CRC delimiter, ACK slot and delimiter, EOF and
    the three bit intermission. The id and length are fixed for a run, so the
    header and the CRC register after it are worked out once; the data goes
    through the CRC a byte at a time.
    """

    POLY = 0x4599

    def __init__(self, can_id: int, extended: bool):
        if extended:
            header = ("0" + format(can_id >> 18, "011b") + "11" +
                      format(can_id & 0x3FFFF, "018b") + "0" + "00")
        else:
            header = "0" + format(can_id, "011b") + "0" + "00"
        self.header = header + "1000"  # DLC 8
        crc = 0
        for bit in self.header:
            crc = self._crc_bit(crc, bit == "1")
        self.header_crc = crc
        self.table = []
        for byte in range(256):
            crc = byte << 7
            for _ in range(8):
                crc = ((crc << 1) ^ self.POLY if crc & 0x4000 else crc << 1) & 0x7FFF
            self.table.append(crc)

    @classmethod
    def _crc_bit(cls, crc: int, bit: bool) -> int:
        flip = bit ^ bool(crc & 0x4000)
        crc = (crc << 1) & 0x7FFF
        return crc ^ cls.POLY if flip else crc

    def bits(self, counter: int) -> int:
        data = ((counter & 0xFFFFFFFF) << 32) | (counter ^ 0xFFFFFFFF)
        crc = self.header_crc
        for byte in data.to_bytes(8, "big"):
            crc = ((crc << 8) & 0x7FFF) ^ self.table[((crc >> 7) ^ byte) & 0xFF]
        stream = self.header + format(data, "064b") + format(crc, "015b")
        stuffed, run, last = 0, 0, ""
        for bit in stream:
            if bit == last:
                run += 1
            else:
                last, run = bit, 1
            if run == 5:
                stuffed += 1
                last, run = ("1" if bit == "0" else "0"), 1
        return len(stream) + stuffed + 13


@dataclass
class GapStats:
    """Bus idle between consecutive frames, from the receiver's timestamps.

    The receiver stamps each frame in its RX interrupt, at the same point of
    every frame, so two consecutive frames' stamps are the second frame's wire
    time apart plus whatever idle came before it. Subtracting the wire time
    leaves the idle. Each value carries the receiver's interrupt jitter, a few
    microseconds either way; the median and the total do not.
    """
    pairs: int = 0
    mean_us: float = 0.0
    median_us: float = 0.0
    p99_us: float = 0.0
    max_us: float = 0.0
    over_50us: int = 0
    over_500us: int = 0
    idle_share: float = 0.0  # of the span the pairs cover

    @classmethod
    def from_tally(cls, tally: "Tally", model: WireModel, bitrate: int) -> "GapStats":
        bit_us = 1e6 / bitrate
        gaps = []
        span = 0.0
        counters, stamps = tally.counters, tally.stamps
        for i in range(1, len(counters)):
            if counters[i] != counters[i - 1] + 1:
                continue  # a lost frame in between; its idle is unknowable
            delta = (stamps[i] - stamps[i - 1]) & 0xFFFFFFFF
            gaps.append(delta - model.bits(counters[i]) * bit_us)
            span += delta
        if not gaps:
            return cls()
        ordered = sorted(gaps)
        total = sum(gaps)
        return cls(
            pairs=len(gaps),
            mean_us=total / len(gaps),
            median_us=ordered[len(ordered) // 2],
            p99_us=ordered[min(len(ordered) - 1, int(len(ordered) * 0.99))],
            max_us=ordered[-1],
            over_50us=sum(1 for g in gaps if g > 50),
            over_500us=sum(1 for g in gaps if g > 500),
            idle_share=total / span if span else 0.0,
        )

    def text(self) -> str:
        if not self.pairs:
            return "gap -"
        return (f"gap mean/median/p99/max {self.mean_us:.1f}/{self.median_us:.1f}/"
                f"{self.p99_us:.0f}/{self.max_us:.0f} us  >50us {self.over_50us}  "
                f">500us {self.over_500us}  idle {self.idle_share * 100:.2f}%")


@dataclass
class Tally:
    """Every counter once, in order."""
    can_id: int
    expected: int = 0
    unique: int = 0
    missing: int = 0
    gap_events: int = 0
    backwards: int = 0
    corrupt: int = 0
    foreign: int = 0
    overflow_marks: int = 0
    overflow_errors: int = 0
    reads: int = 0
    error: str | None = None
    last_rx: float = field(default_factory=time.monotonic)
    # Accepted frames in arrival order, for GapStats. Analysed after the run:
    # working out wire lengths here would slow the reader down.
    counters: array.array = field(default_factory=lambda: array.array("L"))
    stamps: array.array = field(default_factory=lambda: array.array("L"))

    def frame(self, status: int, data: bytes, timestamp: int = 0) -> None:
        if status & TX_MSG_TYPE:
            return
        if status & BUFFER_OVERFLOW:
            self.overflow_marks += 1
        if len(data) != 12 or int.from_bytes(data[:4], "big") != self.can_id:
            self.foreign += 1
            return
        counter = int.from_bytes(data[4:8], "big")
        if int.from_bytes(data[8:12], "big") != counter ^ 0xFFFFFFFF:
            self.corrupt += 1
            return
        if counter < self.expected:
            self.backwards += 1
            return
        if counter > self.expected:
            self.gap_events += 1
            self.missing += counter - self.expected
        self.unique += 1
        self.expected = counter + 1
        self.counters.append(counter)
        self.stamps.append(timestamp)


class Receiver:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.device, self.channel = U32(), U32()
        self.extended = args.id > 0x7FF
        self.can_id = args.id
        self.messages = (Message * BATCH)()
        self.buffers = c.create_string_buffer(SLOT * BATCH)
        base = c.addressof(self.buffers)
        for i in range(BATCH):
            self.messages[i].DataBuffer = c.cast(base + i * SLOT, c.POINTER(c.c_ubyte))

        self.config_dir = tempfile.TemporaryDirectory(prefix="bench_can_load_")
        ini = Path(self.config_dir.name) / "opendiag.ini"
        if args.transport == "usb":
            device = f"Transport=com\nCOM={args.receiver_data}\nBaud=115200\n"
        else:
            device = f"Transport=tcp\nHost={args.bridge_host}\nPort={args.bridge_port}\n"
        ini.write_text("[device]\nName=OpenDIAG\n" + device +
                       "RpcTimeout=8000\n[logging]\nEnabled=0\n")
        os.environ["OPENDIAG_DRIVER_CONFIG"] = str(ini)

        self.api = c.CDLL(str(args.driver))
        msg = c.POINTER(Message)
        for name, arguments in {
            "PassThruOpen": [c.c_void_p, c.POINTER(U32)],
            "PassThruClose": [U32],
            "PassThruConnect": [U32, U32, U32, U32, Resource, c.POINTER(U32)],
            "PassThruDisconnect": [U32],
            "PassThruReadVersion": [U32, c.c_char_p, c.c_char_p, c.c_char_p],
            "PassThruGetLastError": [c.c_char_p],
            "PassThruIoctl": [U32, U32, c.c_void_p, c.c_void_p],
            "PassThruReadMsgs": [U32, msg, c.POINTER(U32), U32],
            "PassThruStartMsgFilter": [U32, U32, msg, msg, c.POINTER(U32)],
        }.items():
            function = getattr(self.api, name)
            function.argtypes, function.restype = arguments, c.c_int32

    def last_error(self) -> str:
        text = c.create_string_buffer(80)
        self.api.PassThruGetLastError(text)
        return text.value.decode(errors="replace")

    def call(self, name: str, *arguments) -> None:
        status = getattr(self.api, name)(*arguments)
        if status:
            raise BenchError(f"{name}: 0x{status:02x} {self.last_error()}")

    def open(self) -> str:
        self.call("PassThruOpen", b"J2534-1:", c.byref(self.device))
        firmware, driver, api = (c.create_string_buffer(80) for _ in range(3))
        self.call("PassThruReadVersion", self.device, firmware, driver, api)
        return f"firmware {firmware.value.decode()}, driver {driver.value.decode()}"

    def connect(self) -> None:
        """A new channel, so its ring starts empty and its marks start at zero."""
        pins = (U32 * 2)(6, 14)
        flags = CAN_29BIT_ID if self.extended else 0
        self.call("PassThruConnect", self.device, CAN, flags, self.args.bitrate,
                  Resource(J1962_CONNECTOR, 2, pins), c.byref(self.channel))
        # Mask and pattern of four zero bytes: every id passes.
        zero = c.create_string_buffer(4)
        mask, pattern = Message(), Message()
        for m in (mask, pattern):
            m.ProtocolID, m.TxFlags, m.DataLength = CAN, flags, 4
            m.DataBuffer = c.cast(zero, c.POINTER(c.c_ubyte))
            m.DataBufferSize = 4
        self.call("PassThruStartMsgFilter", self.channel, PASS_FILTER,
                  c.byref(mask), c.byref(pattern), c.byref(U32()))

    def disconnect(self) -> None:
        if self.channel.value:
            channel, self.channel.value = self.channel.value, 0
            self.call("PassThruDisconnect", channel)

    def read_into(self, tally: Tally) -> int:
        for i in range(BATCH):
            self.messages[i].DataBufferSize = SLOT
        count = U32(BATCH)
        status = self.api.PassThruReadMsgs(self.channel, self.messages, c.byref(count),
                                           READ_MS)
        tally.reads += 1
        if status == ERR_BUFFER_OVERFLOW:
            tally.overflow_errors += 1
        elif status not in (STATUS_NOERROR, ERR_TIMEOUT, ERR_BUFFER_EMPTY):
            tally.error = f"PassThruReadMsgs: 0x{status:02x} {self.last_error()}"
        base = c.addressof(self.buffers)
        for i in range(count.value):
            m = self.messages[i]
            tally.frame(m.RxStatus, c.string_at(base + i * SLOT, min(m.DataLength, SLOT)),
                        m.Timestamp)
        if count.value:
            tally.last_rx = time.monotonic()
        return count.value

    def close(self) -> None:
        try:
            self.disconnect()
        finally:
            if self.device.value:
                self.api.PassThruClose(self.device)
            self.config_dir.cleanup()


# --------------------------------------------------------------------------- #
# One run, and the search
# --------------------------------------------------------------------------- #

@dataclass
class Result:
    percent: int
    sender: SenderSummary
    tally: Tally
    counters: ReceiverCounters
    gaps: GapStats = field(default_factory=GapStats)
    invalid: str | None = None

    @property
    def lost(self) -> int:
        return self.sender.frames - self.tally.unique

    @property
    def passed(self) -> bool:
        t, k = self.tally, self.counters
        return (self.lost == 0 and t.backwards == 0 and t.corrupt == 0 and t.foreign == 0
                and t.overflow_marks == 0 and t.overflow_errors == 0 and t.error is None
                and k.irq_dropped == 0 and k.ring_dropped == 0 and k.ring_marked == 0
                and k.notify_dropped == 0)

    def line(self, transport: str) -> str:
        t, k, s = self.tally, self.counters, self.sender
        verdict = "INVALID" if self.invalid else "PASS" if self.passed else "FAIL"
        text = (f"{transport:3} {self.percent:3}% {s.load_permille / 10:5.1f}% "
                f"{s.frames_per_s:5} fps  sent {s.frames:7}  got {t.unique:7}  "
                f"lost {self.lost:6}  dup/back {t.backwards}  corrupt {t.corrupt}  "
                f"ovf-mark {t.overflow_marks}  ovf-err {t.overflow_errors}  "
                f"irq-drop {k.irq_dropped}  ring-drop {k.ring_dropped}  "
                f"ring-hw {k.ring_high_water}  "
                f"link poll/gap {k.longest_poll_us}/{k.longest_gap_us} us")
        if transport == "ble":
            text += f"  notify-drop {k.notify_dropped}  notify-retry {k.notify_retries}"
        text += f"  {verdict}"
        if t.error:
            text += f"  ({t.error})"
        return text + f"\n    {self.gaps.text()}"


class Bench:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.sender = Console(args.sender_console, "sender")
        self.rx_console = Console(args.receiver_console, "receiver")
        self.receiver = Receiver(args)
        self.results: list[Result] = []

    def prepare(self) -> None:
        a = self.args
        self.sender.run("canport obd")
        if "can@" in self.sender.run("ctrl BUS"):
            raise BenchError("the sender already has a CAN claim; close it (`vif`)")
        self.rx_console.run("canport obd")
        print(self.rx_console.run(f"link {a.transport}").strip())
        if a.transport == "ble":
            info = self.rx_console.run("ble")
            if "connected: yes" not in info:
                raise BenchError("BLE has no client: is ble_tcp_bridge.py running?")
            print(info.rstrip())
        print(self.receiver.open())

    def run_once(self, percent: int) -> Result:
        self.receiver.connect()
        try:
            result = self._run_connected(percent)
        except BaseException:
            # The run's own error is the one worth reporting.
            try:
                self.receiver.disconnect()
            except BenchError:
                pass
            raise
        self.receiver.disconnect()
        return result

    def _run_connected(self, percent: int) -> Result:
        a = self.args
        self.rx_console.run("rxstat clear")
        before = ReceiverCounters.read(self.rx_console)

        tally = Tally(can_id=a.id)
        stop = threading.Event()

        def read() -> None:
            while not stop.is_set() and tally.error is None:
                self.receiver.read_into(tally)

        reader = threading.Thread(target=read, daemon=True)
        reader.start()

        def progress(line: str) -> None:
            if line.startswith("can load:"):
                print(f"\r  {line[len('can load: '):]:<60}", end="", flush=True)

        try:
            output = self.sender.run(f"can load {percent} {a.seconds} {a.id:X}",
                                     timeout=a.seconds + 15, on_line=progress)
        finally:
            print("\r" + " " * 64 + "\r", end="")
            sent_done = time.monotonic()
            # Let the receiver catch up with what it has buffered.
            while (time.monotonic() - max(tally.last_rx, sent_done) < QUIET_S and
                   time.monotonic() - sent_done < DRAIN_MAX_S and reader.is_alive()):
                time.sleep(0.05)
            stop.set()
            reader.join(timeout=5)

        summary = SenderSummary.parse(output)
        counters = ReceiverCounters.read(self.rx_console).since(before)

        gaps = GapStats.from_tally(tally, WireModel(a.id, a.id > 0x7FF), a.bitrate)
        problems = []
        if summary.stopped != "time" or summary.send_error:
            problems.append(f"stopped by {summary.stopped}, send error {summary.send_error}")
        if abs(summary.load_permille - percent * 10) > 10:
            problems.append(f"held {summary.load_permille / 10:.1f}% not {percent}%")
        if counters.bus_errors:
            problems.append(f"{counters.bus_errors} bus errors seen by the receiver")
        result = Result(percent, summary, tally, counters, gaps,
                        "; ".join(problems) if problems else None)
        self.results.append(result)
        print(result.line(a.transport), flush=True)
        if problems:
            raise BenchError(f"sender run at {percent}% is not valid: {result.invalid}. "
                             "The receiver's figures above are printed for reference "
                             "only; nothing is concluded from this run.")
        return result

    def level_passes(self, percent: int, passes_needed: int) -> bool:
        """Run a level until it has passed passes_needed times, or once fails."""
        for _ in range(passes_needed):
            if not self.run_once(percent).passed:
                return False
        return True

    def search(self) -> tuple[int | None, int | None]:
        """(limit, first failing level)."""
        a = self.args
        passed, failed = [], []
        for level in a.levels:
            (passed if self.run_once(level).passed else failed).append(level)
        if not failed:
            top = max(passed)
            ok = self.level_passes(top, a.repeats - 1)
            return (top, None) if ok else self.step_down(top, None)
        lowest_fail = min(failed)
        floor = max([p for p in passed if p < lowest_fail], default=0)
        return self.step_down(lowest_fail, floor)

    def step_down(self, failing: int, floor: int | None) -> tuple[int | None, int | None]:
        a = self.args
        level = failing - a.step
        while level > 0:
            if level == floor:
                # Already passed once in the first sweep.
                if self.level_passes(level, a.repeats - 1):
                    return level, failing
            elif self.level_passes(level, a.repeats):
                return level, failing
            failing = level
            level -= a.step
        return None, failing

    def close(self) -> None:
        for close in (self.receiver.close, self.sender.close, self.rx_console.close):
            try:
                close()
            except Exception:  # noqa: BLE001 - best effort on the way out
                pass


def report(bench: Bench, limit: int | None, first_fail: int | None) -> None:
    a = bench.args
    print("\n=== results ===")
    for r in bench.results:
        print(r.line(a.transport))
    print()
    fps = {r.percent: r.sender.frames_per_s for r in bench.results}
    if limit is None:
        print(f"{a.transport.upper()}: frames were lost at every load tried, down to "
              f"{first_fail}%.")
    elif first_fail is None:
        print(f"{a.transport.upper()}: no loss up to {limit}% ({fps[limit]} frames/s, "
              f"{a.repeats} x {a.seconds} s), the highest load tested.")
    else:
        print(f"{a.transport.upper()}: limit {limit}% ({fps[limit]} frames/s): "
              f"{a.repeats} x {a.seconds} s without loss. Loss from {first_fail}% "
              f"({fps.get(first_fail, '?')} frames/s).")
    print(f"8-byte frames, id {a.id:X}, {a.bitrate} bit/s; load counts stuff bits "
          "and the intermission.")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        epilog=__doc__.split("\n\n", 1)[1],
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--transport", choices=("usb", "ble"), required=True)
    parser.add_argument("--sender-console", required=True,
                        help="the sender's debug console (its second CDC port)")
    parser.add_argument("--receiver-console", required=True,
                        help="the receiver's debug console (its second CDC port)")
    parser.add_argument("--receiver-data",
                        help="the receiver's data port (first CDC port); usb only")
    parser.add_argument("--bridge-host", default="127.0.0.1")
    parser.add_argument("--bridge-port", type=int, default=23201)
    parser.add_argument("--driver", type=Path,
                        default=REPO / "j2534_driver/build/linux/release/libopendiag.so")
    parser.add_argument("--levels", default="30,60,90",
                        help="first loads to try, in percent (default 30,60,90)")
    parser.add_argument("--step", type=int, default=5)
    parser.add_argument("--repeats", type=int, default=3,
                        help="passes a level needs to count as the limit")
    parser.add_argument("--seconds", type=int, default=60,
                        help="per run; long enough to fill the receiver's buffers")
    parser.add_argument("--id", type=lambda v: int(v, 16), default=0x123,
                        help="CAN id in hex (default 123; above 7FF is 29-bit)")
    parser.add_argument("--bitrate", type=int, default=500000,
                        help="must match what the sender opens (500000)")
    args = parser.parse_args()
    args.levels = sorted(int(v) for v in args.levels.split(","))
    if args.transport == "usb" and not args.receiver_data:
        parser.error("--receiver-data is required for usb")
    if not args.driver.exists():
        parser.error(f"{args.driver} not found; build it with make -C j2534_driver")
    if not all(1 <= v <= 100 for v in args.levels) or args.step < 1 or args.repeats < 1:
        parser.error("levels 1-100, step and repeats at least 1")

    bench = None
    try:
        bench = Bench(args)
        bench.prepare()
        limit, first_fail = bench.search()
        report(bench, limit, first_fail)
        return 0
    except BenchError as error:
        print(f"\nbench error: {error}", file=sys.stderr)
        if bench and bench.results:
            for r in bench.results:
                print(r.line(args.transport), file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        if bench:
            bench.sender.port.write(b"q")  # any key ends a running `can load`
        print("\ninterrupted", file=sys.stderr)
        return 130
    finally:
        if bench:
            bench.close()


if __name__ == "__main__":
    sys.exit(main())
