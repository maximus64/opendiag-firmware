#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Deterministic wire peer for XP DLL tests. Never connects to a vehicle."""

import argparse
from collections import deque
import importlib
import json
import os
from pathlib import Path
import select
import socket
import struct
import sys
import time
import zlib

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, os.environ.get("OPENDIAG_TEST_PROTO_DIR", str(REPO / "protocol")))
pb = importlib.import_module("j2534_pb2")

HEADER = struct.Struct("<4sBBHIHH")


def wait_out(milliseconds):
    """Nothing arrives later on this peer, so a device-side wait just runs out."""
    time.sleep(milliseconds / 1000)


def exact(connection, size):
    result = bytearray()
    while len(result) < size:
        chunk = connection.recv(size - len(result))
        if not chunk:
            raise EOFError
        result.extend(chunk)
    return bytes(result)


def packet(op, sequence, flags, offset, data):
    header = HEADER.pack(b"J253", 1, op, flags, sequence, offset, len(data))
    return header + data + struct.pack("<I", zlib.crc32(header[4:] + data))


class Peer:
    def __init__(self):
        self.queue = deque()
        self.identifier = 10
        self.requests = 0
        self.fault = 0
        self.select_fault = 0
        self.fragment_bytes = 192
        # (op, flags, size) of every frame received, oldest first.
        self.frames = []
        self.connection = None
        self.sequence = None
        self.wakes = 0
        # The wire revision reported in Capabilities. The driver speaks 4 only; tests set another
        # value to check it is refused.
        self.wire_version = 4
        # Also report the ring granted on Connect, as a revision 4 device does.
        self.extra_fields = False
        # Capabilities.read_batch_max. Above 1 the peer answers a Read that asks for several frames
        # the way the firmware does: a batch of the queued messages that fit the compact frame,
        # ending at one marked BUFFER_OVERFLOW. 0 offers no batching.
        self.batch_max = 0
        # The max_messages of every Read received, oldest first.
        self.read_asks = []

    def hold(self, milliseconds):
        """Wait out a held request's timeout, unless the driver wakes it first."""
        if self.connection is None:
            wait_out(milliseconds)
            return
        deadline = time.monotonic() + milliseconds / 1000
        while True:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.connection], [], [], left)[0]:
                return
            header = exact(self.connection, 16)
            magic, version, op, flags, sequence, offset, size = HEADER.unpack(header)
            exact(self.connection, size + 4)
            self.frames.append((op, flags, size))
            # The driver sends nothing else while a request of its own is outstanding.
            assert flags == 8 and size == 0, (flags, size)
            if sequence == self.sequence:
                self.wakes += 1
                return

    @staticmethod
    def batchable(message):
        """The compact frame keeps no handle or tx flags, 12 data bytes at most, and an
        extra_data_index of the length or zero."""
        return (message.handle == 0 and message.tx_flags == 0 and len(message.data) <= 12
                and message.extra_data_index in (0, len(message.data)))

    def answer_read(self, queue, asked, response):
        """Pops the head of the queue: a batch when asked for several, else one message."""
        limit = min(asked, self.batch_max)
        if limit > 1 and self.batchable(queue[0]):
            while queue and len(response.batch) < limit and self.batchable(queue[0]):
                message = queue.popleft()
                frame = response.batch.add()
                frame.rx_status = message.rx_status
                frame.timestamp_us = message.timestamp_us
                frame.data = message.data
                frame.indication = bool(message.data) and message.extra_data_index == 0
                if message.rx_status & 0x40:  # BUFFER_OVERFLOW ends the batch
                    break
            response.count = len(response.batch)
        else:
            response.message.CopyFrom(queue.popleft())
            response.count = 1

    def respond(self, request):
        self.requests += 1
        name = request.WhichOneof("command")
        response = pb.Response()
        if name == "capabilities":
            # 260 is the firmware's BUS_INIT_MSG_MAX, the largest fast-init request it takes.
            response.capabilities.CopyFrom(pb.Capabilities(
                wire_version=self.wire_version, api_version=0x500, fragment_bytes=self.fragment_bytes,
                rpc_bytes=4608, fast_init_max_data=260, read_batch_max=self.batch_max))
        elif name == "open":
            self.queue.clear()
            response.id = 1
        elif name in ("connect", "logical_connect", "start_filter", "start_periodic"):
            if name == "connect" and request.connect.protocol in (3, 4):
                connect = request.connect
                expected_pins = [7] if connect.flags & 0x1000 else [7, 15]
                print(json.dumps({"protocol": connect.protocol, "flags": connect.flags,
                                  "pins": list(connect.pins)}), flush=True)
                if connect.flags & ~0x1200:
                    response.status = 6
                    return response
                if list(connect.pins) != expected_pins:
                    response.status = 19
                    return response
            self.identifier += 1
            response.id = self.identifier
            if self.extra_fields:
                response.rx_queue_bytes = 65536
        elif name == "queue":
            message = request.queue.message
            if message.handle == 0xf001:
                response.status = 17
            else:
                saved = pb.Message()
                saved.CopyFrom(message)
                saved.timestamp_us = 0xfffffffe
                saved.extra_data_index = len(message.data)
                if message.handle == 0xf002:
                    saved.rx_status = 64
                self.queue.append(saved)
                response.count = 1
        elif name == "read":
            self.read_asks.append(request.read.max_messages)
            if self.queue:
                self.answer_read(self.queue, request.read.max_messages, response)
            else:
                self.hold(request.read.timeout_ms)
                response.status = 16
        elif name == "select":
            channels = request.select.channels
            if self.select_fault == 0xfe01:
                response.channels.extend([channels[0], channels[0]])
            elif self.select_fault == 0xfe02:
                response.channels.extend([channels[-1], channels[-1]])
            elif self.select_fault == 0xfe03:
                response.channels.extend([channels[-1], 0xffffffff])
            elif self.select_fault == 0xfe04:
                response.channels.extend(reversed(channels))
            elif self.queue:
                response.channels.extend(request.select.channels[:1])
            if len(response.channels) < request.select.threshold:
                self.hold(request.select.timeout_ms)
        elif name == "version":
            response.text = "OpenDIAG deterministic test peer"
        elif name == "voltage" and request.voltage.pin == 16:
            response.status = 0x13
        elif name == "fast_init":
            # Echoes the request back on the K-line protocol (ISO 9141). A request with no data gets no reply.
            fast = request.fast_init
            if fast.data and not fast.no_response:
                response.message.CopyFrom(pb.Message(protocol=3, data=fast.data))
        elif name == "ioctl":
            io = request.ioctl
            if io.id in (1, 2):
                for value in io.config:
                    if value.parameter == 0xffff:
                        response.status = 0x1e
                        break
                    if 0xff01 <= value.parameter <= 0xff09:
                        self.fault = value.parameter
                    if 0xfe01 <= value.parameter <= 0xfe04:
                        self.select_fault = value.parameter
                    # Like the firmware: SET_CONFIG (2) echoes each item applied, GET_CONFIG (1)
                    # answers with the value in force.
                    response.config.add(parameter=value.parameter,
                                        value=value.value if io.id == 2 else 500000)
            elif io.id == 8:
                self.queue.clear()
            elif io.id in (3, 14):
                response.millivolts = 12000
        return response

    def serve(self, connection):
        assembled = bytearray()
        outgoing = b""
        response_offset = 0
        connection.settimeout(60)
        while True:
            prefix = exact(connection, 4)
            if prefix == b"AT V":
                assert prefix + exact(connection, 12) == b"AT VIF PASSTHRU\r"
                print("Startup: AT VIF PASSTHRU", flush=True)
                if getattr(self, "startup_mode", "elm") == "elm":
                    connection.sendall(b"AT VIF PASSTHRU\rOK\r\r>")
                prefix = exact(connection, 4)
            header = prefix + exact(connection, 12)
            magic, version, op, flags, sequence, offset, size = HEADER.unpack(header)
            data = exact(connection, size)
            checksum = struct.unpack("<I", exact(connection, 4))[0]
            assert magic == b"J253" and version == 1 and size <= self.fragment_bytes
            self.frames.append((op, flags, size))
            if flags == 8:
                continue  # A wake that arrived after its request was answered.
            assert checksum == zlib.crc32(header[4:] + data)
            drop_startup = getattr(self, "startup_mode", "elm") == "drop-first"
            if drop_startup and not getattr(self, "startup_dropped", False):
                self.startup_dropped = True
                print("Startup: discarded first binary request", flush=True)
                continue
            if flags == 2:
                assert offset == response_offset
            else:
                if offset == 0:
                    assembled.clear()
                assert offset == len(assembled)
                assembled.extend(data)
                if flags & 1:
                    connection.sendall(packet(op, sequence, 132, len(assembled), b""))
                    continue
                request = pb.Request.FromString(assembled)
                field = request.DESCRIPTOR.fields_by_name[request.WhichOneof("command")]
                assert field.number == op + 1
                self.connection, self.sequence = connection, sequence
                response = self.respond(request)
                if self.fault == 0xff07:
                    response.status = 27
                outgoing = response.SerializeToString()
                response_offset = 0
            fragment = outgoing[response_offset:response_offset + self.fragment_bytes]
            more = response_offset + len(fragment) < len(outgoing)
            frame = packet(op, sequence, 129 if more else 128, response_offset, fragment)
            response_offset += len(fragment)
            fault = self.fault
            self.fault = 0
            if fault:
                print(json.dumps({"fault": hex(fault), "requests": self.requests}), flush=True)
            if fault == 0xff01:
                frame = frame[:-1] + bytes([frame[-1] ^ 1])
            elif fault == 0xff02:
                frame = packet(op, sequence + 1, 128, 0, fragment)
            elif fault == 0xff03:
                return
            elif fault == 0xff04:
                frame = packet(op, sequence, 128, 0, bytes(193))
            elif fault == 0xff05:
                continue
            elif fault == 0xff08:
                # Field 1 with wire type 7, which protobuf never defines. The frame is well formed, but the
                # payload cannot be decoded.
                frame = packet(op, sequence, 128, 0, b"\x0f")
            elif fault == 0xff09:
                # A continuation fragment with no data, which the driver must refuse.
                frame = packet(op, sequence, 129, 0, b"")
            # Deliberately split headers and payloads to exercise exact-read loops.
            connection.sendall(frame[:3])
            connection.sendall(frame[3:11])
            connection.sendall(frame[11:])
            if fault == 0xff06:
                return


class LegacyPeer(Peer):
    """Supply completion indications and per-channel queues for the legacy adapter."""

    def __init__(self):
        super().__init__()
        self.channels = {}

    def respond(self, request):
        name = request.WhichOneof("command")
        if name == "open":
            self.channels.clear()
        if name == "queue":
            message = request.queue.message
            response = pb.Response()
            marker = message.data[4] if len(message.data) > 4 else 0
            if marker == 0xe3:
                response.status = 17
                return response
            response.count = 1
            queue = self.channels.setdefault(request.queue.channel, deque())
            if marker != 0xe1:
                queue.append(pb.Message(
                    protocol=message.protocol,
                    handle=message.handle,
                    rx_status=512 if marker == 0xe2 else 8,
                    timestamp_us=123456,
                ))
            if marker not in (0xe1, 0xe2):
                echoed = pb.Message()
                echoed.CopyFrom(message)
                echoed.handle = 0
                echoed.rx_status = message.tx_flags & 0x180
                echoed.timestamp_us = 123457
                echoed.extra_data_index = len(message.data)
                queue.append(echoed)
            return response
        if name == "select":
            response = pb.Response()
            response.channels.extend(channel for channel in request.select.channels
                                     if self.channels.get(channel))
            if len(response.channels) < request.select.threshold:
                self.hold(request.select.timeout_ms)
            return response
        if name == "read":
            response = pb.Response()
            queue = self.channels.setdefault(request.read.id, deque())
            self.read_asks.append(request.read.max_messages)
            if queue:
                self.answer_read(queue, request.read.max_messages, response)
            else:
                self.hold(request.read.timeout_ms)
                response.status = 16
            return response
        if name == "ioctl" and request.ioctl.id == 8:
            self.channels.setdefault(request.ioctl.target, deque()).clear()
        return super().respond(request)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.56.1")
    parser.add_argument("--port", type=int, default=23210)
    parser.add_argument("--legacy", action="store_true")
    parser.add_argument("--startup-mode", choices=("elm", "binary", "drop-first"), default="elm")
    args = parser.parse_args()
    peer = LegacyPeer() if args.legacy else Peer()
    peer.startup_mode = args.startup_mode
    with socket.socket() as listener:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((args.host, args.port))
        listener.listen(4)
        print(f"Mock peer listening on {args.host}:{args.port}", flush=True)
        while True:
            connection, _ = listener.accept()
            with connection:
                connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                try:
                    peer.serve(connection)
                except (EOFError, ConnectionError, socket.timeout):
                    pass


if __name__ == "__main__":
    main()
