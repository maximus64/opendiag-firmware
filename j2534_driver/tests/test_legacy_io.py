#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""04.04 I/O contracts and wire-operation budgets through the actual shared libraries."""
import argparse
from collections import deque
from contextlib import contextmanager
import ctypes as c
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

import mock_peer
from run_tests import (Server, add_library_arguments, add_shard_arguments, configure,
                       install_libraries, sharded_main)

LIBRARIES = None
U32 = c.c_uint32
GET_CONFIG, SET_CONFIG, DATA_RATE = 1, 2, 1


class Message(c.Structure):
    _fields_ = [(name, U32) for name in (
        "ProtocolID", "RxStatus", "TxFlags", "Timestamp", "DataSize", "ExtraDataIndex"
    )] + [("Data", c.c_ubyte * 4128)]


def message(protocol=6, address=0x18DA11F1, payload=b"\x01"):
    result = Message()
    result.ProtocolID = protocol
    result.TxFlags = 0x100 if protocol in (5, 6) else 0
    data = address.to_bytes(4, "big") + payload
    result.DataSize = len(data)
    result.Data[:len(data)] = data
    return result


def filter_message(data, tx_flags):
    result = Message()
    result.ProtocolID = 6
    result.TxFlags = tx_flags
    result.DataSize = len(data)
    result.Data[:len(data)] = data
    return result


class SCONFIG(c.Structure):
    _pack_ = 1
    _fields_ = [("Parameter", U32), ("Value", U32)]


class SCONFIG_LIST(c.Structure):
    _pack_ = 1
    _fields_ = [("NumOfParams", U32), ("ConfigPtr", c.POINTER(SCONFIG))]


class Session:
    def __init__(self, library, protocol, flags=None):
        self.api = c.CDLL(str(library))
        signatures = {
            "PassThruOpen": [c.c_void_p, c.POINTER(U32)],
            "PassThruClose": [U32],
            "PassThruConnect": [U32, U32, U32, U32, c.POINTER(U32)],
            "PassThruReadMsgs": [U32, c.POINTER(Message), c.POINTER(U32), U32],
            "PassThruWriteMsgs": [U32, c.POINTER(Message), c.POINTER(U32), U32],
            "PassThruStartMsgFilter": [
                U32, U32, c.POINTER(Message), c.POINTER(Message), c.POINTER(Message),
                c.POINTER(U32),
            ],
            "PassThruStopMsgFilter": [U32, U32],
            "PassThruStartPeriodicMsg": [U32, c.POINTER(Message), c.POINTER(U32), U32],
            "PassThruIoctl": [U32, U32, c.c_void_p, c.c_void_p],
        }
        for name, types in signatures.items():
            function = getattr(self.api, name)
            function.argtypes = types
            function.restype = c.c_int32
        self.device, self.channel = U32(), U32()
        assert self.api.PassThruOpen(None, c.byref(self.device)) == 0
        if flags is None:
            flags = 0x100 if protocol in (5, 6) else 0x1000 if protocol == 3 else 0
        status = self.api.PassThruConnect(
            self.device, protocol, flags, 500000, c.byref(self.channel))
        assert status == 0

    def flow(self, address=0x18DA11F1):
        mask, pattern, flow = message(), message(address=address + 1), message(address=address)
        for item in (mask, pattern, flow):
            item.DataSize = 4
        mask.Data[:4] = b"\xff" * 4
        status, identifier = self.start_filter(mask, pattern, flow)
        assert status == 0
        return identifier

    def start_filter(self, mask, pattern, flow):
        identifier = U32()
        status = self.api.PassThruStartMsgFilter(self.channel, 3, c.byref(mask), c.byref(pattern),
                                                 c.byref(flow), c.byref(identifier))
        return status, identifier.value

    def start_periodic(self, sent, interval):
        identifier = U32()
        status = self.api.PassThruStartPeriodicMsg(self.channel, c.byref(sent),
                                                   c.byref(identifier), interval)
        return status, identifier.value

    def set_data_rate(self, rate):
        return self.config(SET_CONFIG, rate)[0]

    def get_data_rate(self):
        return self.config(GET_CONFIG)

    def config(self, operation, value=0):
        entry = SCONFIG(DATA_RATE, value)
        request = SCONFIG_LIST(1, c.pointer(entry))
        status = self.api.PassThruIoctl(self.channel, operation, c.byref(request), None)
        return status, entry.Value

    def write(self, sent=None, timeout=1000):
        sent = sent or message()
        count = U32(1)
        status = self.api.PassThruWriteMsgs(self.channel, c.byref(sent), c.byref(count), timeout)
        return status, count.value

    def read(self, count=1, timeout=0):
        output = (Message * count)()
        received = U32(count)
        status = self.api.PassThruReadMsgs(self.channel, output, c.byref(received), timeout)
        return status, list(output)[:received.value]


class LegacyIOTests(unittest.TestCase):
    @contextmanager
    def session(self, protocol=6, customize=None, flags=None, batch=0):
        operations = []

        class Peer(mock_peer.LegacyPeer):
            def __init__(self):
                super().__init__()
                self.batch_max = batch

            def respond(self, request):
                operations.append(request.WhichOneof("command"))
                response = super().respond(request)
                if customize:
                    customize(self, request, response)
                return response

        with tempfile.TemporaryDirectory() as temporary, Server(Peer) as server:
            root = Path(temporary)
            _, legacy = install_libraries(*LIBRARIES, root)
            configure(root, server.port)
            session = Session(legacy, protocol, flags)
            try:
                yield session, operations
            finally:
                session.api.PassThruClose(session.device)

    def test_blocking_isotp_write_stops_at_completion_and_reads_buffered_indication(self):
        with self.session() as (session, operations):
            session.flow()
            operations.clear()
            self.assertEqual(session.write(), (0, 1))
            self.assertEqual(operations, ["queue", "read"])
            operations.clear()
            status, received = session.read()
            self.assertEqual(status, 0)
            self.assertEqual(received[0].RxStatus, 0x109)
            self.assertEqual(operations, [])
            status, received = session.read()
            self.assertEqual(status, 0)
            self.assertEqual(bytes(received[0].Data[:5]), bytes.fromhex("18da11f101"))
            self.assertEqual(operations, ["select", "read"])

    def drain(self, batch):
        """Forty received frames read one at a time: (what was read, device reads, max_messages asked)."""
        asks = []

        def preload(peer, request, response):
            name = request.WhichOneof("command")
            if name == "connect":
                peer.channels[response.id] = deque(
                    mock_peer.pb.Message(protocol=5, timestamp_us=1000 + number,
                                         data=bytes([0, 0, 7, 0xe8, number]), extra_data_index=5)
                    for number in range(40))
            elif name == "read":
                asks.append(request.read.max_messages)

        with self.session(5, flags=0, batch=batch, customize=preload) as (session, operations):
            seen = []
            while True:
                status, received = session.read()
                seen.append((status, [bytes(item.Data[:item.DataSize]) for item in received]))
                if status:
                    break
            return seen, operations.count("read"), asks

    def test_reads_through_the_shim_are_fetched_a_batch_at_a_time(self):
        # The shim reads the native driver one message at a time; the native driver fetches ahead,
        # so a device that batches is asked a few times, not once per frame, and the application
        # sees the same messages either way.
        plain, plain_reads, _ = self.drain(batch=0)
        batched, batched_reads, asks = self.drain(batch=32)
        self.assertEqual(batched, plain)
        self.assertEqual([data for _, data in plain[:-1]],
                         [[bytes([0, 0, 7, 0xe8, number])] for number in range(40)])
        self.assertEqual(plain[-1], (16, []))
        self.assertGreaterEqual(plain_reads, 41)
        self.assertLessEqual(batched_reads, 4)
        self.assertEqual(set(asks), {32})

    def test_flow_filter_accepts_the_identifier_mask_from_appendix_b(self):
        # SAE J2534 04.04 Appendix B.1: 11-bit identifiers, mask 00 00 07 FF selects 0x7FF exactly.
        # The response is 0x641 and the flow control is sent from 0x241.
        with self.session(flags=0) as (session, _):
            mask = filter_message(b"\x00\x00\x07\xff", tx_flags=0)
            pattern = filter_message(b"\x00\x00\x06\x41", tx_flags=0)
            flow = filter_message(b"\x00\x00\x02\x41", tx_flags=0)
            self.assertEqual(session.start_filter(mask, pattern, flow)[0], 0)

    def test_flow_filter_accepts_full_mask_with_extended_address(self):
        with self.session() as (session, _):
            mask = filter_message(b"\xff" * 5, tx_flags=0x180)
            pattern = filter_message(b"\x18\xda\x11\xf1\x01", tx_flags=0x180)
            flow = filter_message(b"\x18\xda\xf1\x11\x02", tx_flags=0x180)
            self.assertEqual(session.start_filter(mask, pattern, flow)[0], 0)

    def test_flow_filter_refuses_masks_that_match_several_identifiers(self):
        cases = (
            ("11-bit low nibble free", 0, b"\x00\x00\x07\xf0"),
            ("11-bit no identifier bits", 0, b"\x00\x00\x00\x00"),
            ("29-bit low nibble free", 0x100, b"\xff\xff\xff\xf0"),
            ("extended address byte free", 0x180, b"\xff\xff\xff\xff\x00"),
        )
        for name, tx_flags, mask_bytes in cases:
            flags = 0x100 if tx_flags & 0x100 else 0
            with self.subTest(name), self.session(flags=flags) as (session, operations):
                size = len(mask_bytes)
                mask = filter_message(mask_bytes, tx_flags)
                pattern = filter_message(bytes(size), tx_flags)
                flow = filter_message(bytes(size), tx_flags)
                operations.clear()
                # ERR_NOT_SUPPORTED; a 05.00 logical channel cannot express several identifiers.
                self.assertEqual(session.start_filter(mask, pattern, flow), (1, 0))
                self.assertEqual(operations, [])

    def rate_peer(self, refuse=False):
        # Tracks what the firmware would hold: open ISO-TP children, and the CAN rate. A rate
        # change with a child open is refused the way the firmware refuses it (ERR_CHANNEL_IN_USE).
        state = {"rate": 500000, "children": set()}

        def customize(peer, request, response):
            name = request.WhichOneof("command")
            if name == "logical_connect":
                state["children"].add(response.id)
            elif name == "logical_disconnect":
                state["children"].discard(request.logical_disconnect.id)
            elif (name == "ioctl" and request.ioctl.config
                    and request.ioctl.config[0].parameter == DATA_RATE):
                if request.ioctl.id == GET_CONFIG:
                    response.config[0].value = state["rate"]
                elif state["children"]:
                    response.status = 0x14
                elif refuse:
                    response.status = 5
                else:
                    state["rate"] = request.ioctl.config[0].value

        return state, customize

    def test_retime_reopens_the_flow_filter_at_the_new_rate(self):
        state, customize = self.rate_peer()
        with self.session(customize=customize) as (session, operations):
            session.flow()
            operations.clear()
            self.assertEqual(session.set_data_rate(250000), 0)
            self.assertEqual(state["rate"], 250000)
            self.assertEqual(session.get_data_rate(), (0, 250000))
            lifecycle = [op for op in operations if op in ("logical_disconnect", "logical_connect")]
            self.assertEqual(lifecycle, ["logical_disconnect", "logical_connect"])
            self.assertEqual(len(state["children"]), 1)
            self.assertEqual(session.write(), (0, 1))

    def test_retime_is_refused_while_an_isotp_periodic_message_runs(self):
        state, customize = self.rate_peer()
        with self.session(customize=customize) as (session, operations):
            session.flow()
            status, _ = session.start_periodic(message(), 100)
            self.assertEqual(status, 0)
            operations.clear()
            self.assertEqual(session.set_data_rate(250000), 0x14)
            self.assertEqual(state["rate"], 500000)
            self.assertNotIn("logical_disconnect", operations)
            self.assertEqual(len(state["children"]), 1)

    def test_a_rate_the_firmware_refuses_keeps_the_old_rate_and_the_flow_filter(self):
        state, customize = self.rate_peer(refuse=True)
        with self.session(customize=customize) as (session, _):
            session.flow()
            self.assertEqual(session.set_data_rate(250000), 5)
            self.assertEqual(state["rate"], 500000)
            self.assertEqual(len(state["children"]), 1)
            self.assertEqual(session.write(), (0, 1))

    def test_physical_can_retime_takes_no_endpoint_work(self):
        state, customize = self.rate_peer()
        with self.session(protocol=5, customize=customize) as (session, operations):
            self.assertEqual(session.set_data_rate(250000), 0)
            self.assertEqual(session.get_data_rate(), (0, 250000))
            self.assertNotIn("logical_disconnect", operations)
            self.assertNotIn("logical_connect", operations)

    def test_single_endpoint_buses_do_not_probe_or_drain_past_requested_message(self):
        for protocol in (1, 2, 3, 5):
            with self.subTest(protocol=protocol), self.session(protocol) as (session, operations):
                operations.clear()
                self.assertEqual(session.write(message(protocol=protocol)), (0, 1))
                status, received = session.read()
                self.assertEqual((status, len(received)), (0, 1))
                self.assertEqual(operations, ["queue", "read", "read"])

    def test_read_combines_buffered_and_device_messages(self):
        with self.session() as (session, operations):
            session.flow()
            self.assertEqual(session.write(), (0, 1))
            operations.clear()
            status, received = session.read(count=2)
            self.assertEqual((status, len(received)), (0, 2))
            self.assertEqual([item.RxStatus for item in received], [0x109, 0x100])
            self.assertEqual(operations, ["select", "read"])

    def test_readable_isotp_endpoints_are_serviced_fairly(self):
        with self.session() as (session, operations):
            session.flow(0x18DA11F1)
            session.flow(0x18DA12F1)
            self.assertEqual(session.write(message(address=0x18DA11F1), timeout=0), (0, 1))
            self.assertEqual(session.write(message(address=0x18DA12F1), timeout=0), (0, 1))
            addresses = []
            for _ in range(4):
                status, received = session.read()
                self.assertEqual((status, len(received)), (0, 1))
                addresses.append(int.from_bytes(received[0].Data[:4], "big"))
            self.assertEqual(addresses, [0x18DA11F1, 0x18DA12F1, 0x18DA11F1, 0x18DA12F1])

    def test_replies_before_completion_remain_buffered(self):
        def reorder(peer, request, response):
            if request.WhichOneof("command") == "queue":
                peer.channels[request.queue.channel].rotate(1)
        with self.session(customize=reorder) as (session, operations):
            session.flow()
            self.assertEqual(session.write(), (0, 1))
            operations.clear()
            status, received = session.read(count=2)
            self.assertEqual((status, len(received)), (0, 2))
            self.assertEqual([item.RxStatus for item in received], [0x100, 0x109])
            self.assertEqual(operations, [])

    def test_async_transmit_failure_is_reported_and_does_not_poison_following_read(self):
        with self.session(5) as (session, operations):
            self.assertEqual(session.write(message(protocol=5, payload=b"\xe2"), timeout=0), (0, 1))
            self.assertEqual(session.read(), (7, []))
            self.assertEqual(session.write(message(protocol=5)), (0, 1))
            status, received = session.read()
            self.assertEqual((status, len(received)), (0, 1))

    def test_device_overflow_is_preserved_with_the_returned_message(self):
        def overflow(peer, request, response):
            if request.WhichOneof("command") == "queue":
                peer.channels[request.queue.channel][-1].rx_status |= 64
        with self.session(5, overflow) as (session, operations):
            self.assertEqual(session.write(message(protocol=5)), (0, 1))
            status, received = session.read()
            self.assertEqual((status, len(received)), (18, 1))
            self.assertEqual(received[0].RxStatus, 0x100)
            self.assertEqual(session.read(), (16, []))

    def test_bounded_host_queue_retains_overflow_until_read(self):
        def flood(peer, request, response):
            if request.WhichOneof("command") == "queue":
                queue = peer.channels[request.queue.channel]
                completion = queue.popleft()
                reply = queue.popleft()
                queue.extend([reply] * 270)
                queue.append(completion)
        with self.session(5, flood) as (session, operations):
            self.assertEqual(session.write(message(protocol=5)), (0, 1))
            status, received = session.read()
            self.assertEqual((status, len(received)), (18, 1))
            self.assertEqual(session.api.PassThruIoctl(session.channel, 8, None, None), 0)
            self.assertEqual(session.read(), (16, []))

    def test_timed_batch_checks_deadline_between_device_reads(self):
        def delayed_batch(peer, request, response):
            if request.WhichOneof("command") == "queue":
                queue = peer.channels[request.queue.channel]
                queue.extend([queue[-1]] * 100)
            elif request.WhichOneof("command") == "read":
                time.sleep(0.01)
        with self.session(5, delayed_batch) as (session, operations):
            self.assertEqual(session.write(message(protocol=5)), (0, 1))
            operations.clear()
            status, received = session.read(count=100, timeout=35)
            self.assertEqual(status, 9)
            self.assertGreater(len(received), 0)
            self.assertLessEqual(len(received), 4)
            self.assertLessEqual(operations.count("read"), 4)

    def test_timed_read_waits_on_the_device_instead_of_polling(self):
        with self.session(5) as (session, operations):
            operations.clear()
            start = time.monotonic()
            status, received = session.read(timeout=60)
            waited = (time.monotonic() - start) * 1000
            self.assertEqual((status, received), (16, []))
            self.assertGreaterEqual(waited, 55)
            self.assertEqual(operations, ["read", "select"])

    def wait_for(self, operations, name):
        deadline = time.monotonic() + 2
        while name not in operations and time.monotonic() < deadline:
            time.sleep(0.001)
        self.assertIn(name, operations)

    def timed(self, outcome, key, call):
        start = time.monotonic()
        outcome[key] = call()
        outcome[key + "_ms"] = (time.monotonic() - start) * 1000

    def test_a_write_from_another_thread_during_a_timed_read_goes_through(self):
        """04.04 lets an application read on one thread and write on another."""
        peers = []
        with self.session(5, lambda peer, request, response: peers.append(peer)) as (
                session, operations):
            operations.clear()
            outcome = {}
            reader = threading.Thread(
                target=self.timed, args=(outcome, "read", lambda: session.read(timeout=500)))
            reader.start()
            self.wait_for(operations, "select")
            self.timed(outcome, "write", lambda: session.write(message(protocol=5), timeout=0))
            reader.join()
            self.assertEqual(outcome["write"], (0, 1))
            # Not held up for the rest of the read's timeout either.
            self.assertLess(outcome["write_ms"], 100)
            self.assertGreaterEqual(peers[-1].wakes, 1)
            # The read still keeps its own deadline, and sees what the write produced.
            self.assertEqual(outcome["read"][0], 0)
            self.assertLess(outcome["read_ms"], 600)

    def test_readers_on_two_threads_share_one_wait_instead_of_waking_each_other(self):
        with self.session(5) as (session, operations):
            second = U32()
            self.assertEqual(session.api.PassThruConnect(session.device, 3, 0x1000, 10400,
                                                         c.byref(second)), 0)
            operations.clear()
            outcome = {}

            def read(channel, key):
                output, count = Message(), U32(1)
                self.timed(outcome, key, lambda: session.api.PassThruReadMsgs(
                    channel, c.byref(output), c.byref(count), 300))

            threads = [threading.Thread(target=read, args=(session.channel.value, "one")),
                       threading.Thread(target=read, args=(second.value, "two"))]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            self.assertEqual((outcome["one"], outcome["two"]), (16, 16))
            for key in ("one", "two"):
                self.assertGreaterEqual(outcome[key + "_ms"], 290)
                self.assertLess(outcome[key + "_ms"], 450)
            # Each read gives way at most a few times; waking each other would be hundreds.
            self.assertLess(len(operations), 20, operations)

    def test_closing_the_device_from_another_thread_ends_a_timed_read(self):
        with self.session(5) as (session, operations):
            operations.clear()
            outcome = {}
            reader = threading.Thread(
                target=self.timed, args=(outcome, "read", lambda: session.read(timeout=2000)))
            reader.start()
            self.wait_for(operations, "select")
            self.assertEqual(session.api.PassThruClose(session.device), 0)
            reader.join()
            self.assertEqual(outcome["read"], (0x02, []))
            # The read's own timeout is 2000 ms. Closing must end it well before that. Under
            # coverage instrumentation the close has been seen at 230 to 1083 ms, so the bound
            # is set to 1500 ms rather than the 200 ms a plain build meets.
            self.assertLess(outcome["read_ms"], 1500)

    def test_stopping_filter_does_not_leave_stale_readiness_state(self):
        with self.session() as (session, operations):
            identifier = session.flow()
            self.assertEqual(session.write(), (0, 1))
            session.read(count=2)
            self.assertEqual(session.api.PassThruStopMsgFilter(session.channel, identifier), 0)
            session.flow(0x18DA12F1)
            self.assertEqual(session.write(message(address=0x18DA12F1)), (0, 1))
            status, received = session.read(count=2)
            self.assertEqual((status, len(received)), (0, 2))
            self.assertEqual(int.from_bytes(received[1].Data[:4], "big"), 0x18DA12F1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    add_library_arguments(parser)
    add_shard_arguments(parser)
    args, remaining = parser.parse_known_args()
    LIBRARIES = args.native.resolve(), args.legacy.resolve()
    libraries = ["--native", str(LIBRARIES[0]), "--legacy", str(LIBRARIES[1])]
    sys.exit(sharded_main(__file__, libraries, remaining, args))
