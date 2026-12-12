#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Carry the OpenDIAG BLE UART over a local TCP socket.

The J2534 driver speaks to a COM port or a TCP socket, and Linux has no tty
for a BLE GATT service, so this joins the two: bytes from the TCP client are
written to the UART write characteristic, and notifications from the UART
read characteristic go back to the client. Point the driver at it with
`Transport=tcp`, `Host=127.0.0.1`, `Port=<--port>`.

The BLE connection stays up for the life of the bridge and serves one TCP
client at a time. Dropping BLE would reset the adapter's link, and the
reconnect takes seconds, so a bench that opens the driver many times reuses
one connection. A TCP client that disconnects therefore does not reach the
adapter: whatever it left open on the link stays open (check `vif` on the
console).

The adapter's characteristics need an encrypted link, so this PC has to be
bonded to it once beforehand: run `ble pair` on the adapter's console, then
`bluetoothctl` -> `select <adapter mac>`, `scan on`, `pair <device mac>`.

Writes go out as write-without-response, which the UART characteristic
allows: a write request costs a round trip per chunk. Notifications arrive
through BlueZ's AcquireNotify file descriptor (bleak's default), not one
D-Bus signal each, so the bridge should not be what limits throughput. It
prints its own byte counts so that can be checked.
"""

from __future__ import annotations

import argparse
import asyncio
import signal
import sys
import time

from bleak import BleakClient, BleakScanner
from bleak.backends.bluezdbus.manager import get_global_bluez_manager
from bleak.backends.device import BLEDevice
from bleak.exc import BleakError

UART_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
UART_WRITE_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
UART_READ_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


def log(text: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] bridge: {text}", flush=True)


class Bridge:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.ble: BleakClient | None = None
        self.write_char = None
        self.chunk = 20
        self.writer: asyncio.StreamWriter | None = None
        self.ble_lost = asyncio.Event()
        self.reset_counts()

    def reset_counts(self) -> None:
        self.to_adapter = 0
        self.from_adapter = 0
        self.notifications = 0
        self.unclaimed = 0
        self.started = time.monotonic()

    async def known(self, address: str):
        """The device as BlueZ already holds it on this adapter, or None.

        A bonded adapter stays in BlueZ's tree whether or not it advertises,
        and one that is already connected (`bluetoothctl pair` leaves it so)
        does not advertise at all, so a scan cannot find it. bleak reuses an
        existing connection rather than calling Connect again.
        """
        manager = await get_global_bluez_manager()
        path = f"/org/bluez/{self.args.adapter}/dev_{address.upper().replace(':', '_')}"
        try:
            name = manager.get_device_name(path)
            connected = manager.is_connected(path)
            paired = manager.is_paired(path)
        except BleakError:
            return None
        log(f"{address} is known to BlueZ on {self.args.adapter}: "
            f"paired {'yes' if paired else 'no'}, connected {'yes' if connected else 'no'}")
        if not paired:
            log("warning: not paired on this adapter; the encrypted characteristics "
                "will refuse it")
        return BLEDevice(address.upper(), name, {"path": path, "props": {}})

    async def find(self):
        if self.args.address:
            device = await self.known(self.args.address)
            if device is not None:
                return device
            device = await BleakScanner.find_device_by_address(
                self.args.address, timeout=self.args.scan_timeout,
                bluez={"adapter": self.args.adapter})
        else:
            def matches(device, adv) -> bool:
                # A locked (bonded-only) adapter puts its name in the scan
                # response, so it can arrive after the first packet.
                return self.args.name in {device.name, adv.local_name}

            device = await BleakScanner.find_device_by_filter(
                matches, timeout=self.args.scan_timeout,
                bluez={"adapter": self.args.adapter})
        if device is None:
            raise RuntimeError(
                f"{self.args.address or self.args.name!r} is not advertising on "
                f"{self.args.adapter}. An adapter that is already connected "
                "does not advertise: pass its --address to use the existing "
                "connection, or `bluetoothctl disconnect` it. Also check that it "
                "is powered and bonded through this adapter.")
        return device

    def on_notify(self, _char, data: bytearray) -> None:
        self.notifications += 1
        self.from_adapter += len(data)
        if self.writer is None or self.writer.is_closing():
            # A reply to a client that has gone. Counted, because a client
            # that reconnects mid-reply will see the tail of it first.
            self.unclaimed += len(data)
            return
        self.writer.write(bytes(data))

    def on_disconnect(self, _client) -> None:
        log("BLE disconnected")
        self.ble_lost.set()
        if self.writer is not None:
            self.writer.close()

    async def connect(self) -> None:
        device = await self.find()
        log(f"connecting to {device.name!r} at {device.address} via "
            f"{self.args.adapter}")
        self.ble = BleakClient(device, disconnected_callback=self.on_disconnect,
                               bluez={"adapter": self.args.adapter})
        await self.ble.connect()
        if self.ble.services.get_service(UART_SERVICE_UUID) is None:
            raise RuntimeError("the UART service is missing; is this OpenDIAG?")
        self.write_char = self.ble.services.get_characteristic(UART_WRITE_UUID)
        read_char = self.ble.services.get_characteristic(UART_READ_UUID)
        if self.write_char is None or read_char is None:
            raise RuntimeError("the UART characteristics are missing")
        if "write-without-response" not in self.write_char.properties:
            raise RuntimeError("the write characteristic does not allow "
                               "write-without-response; old firmware?")
        # MTU - 3, as BlueZ reports it once the exchange has happened.
        self.chunk = max(20, self.write_char.max_write_without_response_size)
        await self.ble.start_notify(read_char, self.on_notify)
        log(f"connected; writes of up to {self.chunk} bytes. Run `ble` on the "
            "adapter's console for the interval and PHY")

    async def serve_client(self, reader: asyncio.StreamReader,
                           writer: asyncio.StreamWriter) -> None:
        peer = writer.get_extra_info("peername")
        if self.writer is not None and not self.writer.is_closing():
            log(f"refusing {peer}: one client at a time")
            writer.close()
            return
        self.writer = writer
        self.reset_counts()
        log(f"client {peer} connected")
        try:
            while not self.ble_lost.is_set():
                data = await reader.read(4096)
                if not data:
                    break
                self.to_adapter += len(data)
                for i in range(0, len(data), self.chunk):
                    await self.ble.write_gatt_char(
                        self.write_char, data[i:i + self.chunk], response=False)
                await writer.drain()
        except (ConnectionError, BleakError) as error:
            log(f"client {peer}: {error}")
        finally:
            seconds = max(time.monotonic() - self.started, 1e-6)
            log(f"client {peer} gone after {seconds:.1f} s: "
                f"{self.to_adapter} bytes to the adapter, "
                f"{self.from_adapter} bytes in {self.notifications} "
                f"notifications from it ({self.from_adapter / seconds / 1024:.1f} "
                f"KiB/s), {self.unclaimed} unclaimed")
            self.writer = None
            writer.close()

    async def run(self) -> int:
        await self.connect()
        server = await asyncio.start_server(self.serve_client, self.args.host,
                                            self.args.port)
        log(f"listening on {self.args.host}:{self.args.port}")
        stop = asyncio.Event()
        loop = asyncio.get_running_loop()
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, stop.set)
        async with server:
            done, _ = await asyncio.wait(
                [asyncio.create_task(stop.wait()),
                 asyncio.create_task(self.ble_lost.wait())],
                return_when=asyncio.FIRST_COMPLETED)
        if self.ble.is_connected:
            await self.ble.disconnect()
        # Losing BLE under a bench is a failure the caller must see.
        return 1 if self.ble_lost.is_set() and not stop.is_set() else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--adapter", default="hci1",
                        help="BlueZ adapter (default hci1)")
    parser.add_argument("--name", default="OpenDIAG",
                        help="advertised name to look for (default OpenDIAG)")
    parser.add_argument("--address",
                        help="device MAC. Uses the adapter as BlueZ already knows it "
                             "(bonded, possibly connected) before scanning; needed "
                             "when more than one OpenDIAG is in range")
    parser.add_argument("--scan-timeout", type=float, default=15.0)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=23201)
    args = parser.parse_args()
    try:
        return asyncio.run(Bridge(args).run())
    except (BleakError, OSError, RuntimeError) as error:
        log(f"error: {error}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
