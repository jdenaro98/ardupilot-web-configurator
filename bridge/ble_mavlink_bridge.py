"""
BLE <-> UDP bridge for the MicoAir743v2 onboard Bluetooth (BLE UART, MAVLink on SERIAL8).

Mission Planner can't open BLE devices, so this connects to the board over BLE and
relays the byte stream to Mission Planner over UDP:

    board (BLE) <-> this script <-> 127.0.0.1:14550 (UDP) <-> Mission Planner

Usage:
    python ble_mavlink_bridge.py              # finds a device whose name contains "MicoAir"
    python ble_mavlink_bridge.py --name XYZ   # other name
    python ble_mavlink_bridge.py --scan       # just list nearby BLE devices

Then in Mission Planner: connection type UDP, Connect, port 14550.
Requires: pip install bleak
"""

import argparse
import asyncio
import socket
import time

from bleak import BleakClient, BleakScanner

# Known BLE "serial port" services: (service, notify/read characteristic, write characteristic)
KNOWN_UARTS = [
    # Nordic UART Service
    ("6e400001-b5a3-f393-e0a9-e50e24dcca9e",
     "6e400003-b5a3-f393-e0a9-e50e24dcca9e",
     "6e400002-b5a3-f393-e0a9-e50e24dcca9e"),
    # HM-10 / CC2541 / many Chinese BLE serial modules
    ("0000ffe0-0000-1000-8000-00805f9b34fb",
     "0000ffe1-0000-1000-8000-00805f9b34fb",
     "0000ffe1-0000-1000-8000-00805f9b34fb"),
    # Another common variant (FFF0 family)
    ("0000fff0-0000-1000-8000-00805f9b34fb",
     "0000fff1-0000-1000-8000-00805f9b34fb",
     "0000fff2-0000-1000-8000-00805f9b34fb"),
]
# Standard services that are never the data channel
SKIP_SERVICES = {"00001800", "00001801", "0000180a", "0000180f"}


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def find_uart(client):
    """Return (notify_char, write_char) for the board's serial data channel."""
    svcs = client.services

    def can_notify(c):
        return "notify" in c.properties or "indicate" in c.properties

    def can_write(c):
        return "write-without-response" in c.properties or "write" in c.properties

    def pick(svc, rx_hint=None, tx_hint=None):
        chars = svc.characteristics
        rx = svcs.get_characteristic(rx_hint) if rx_hint else None
        if rx is None or not can_notify(rx):
            rx = next((c for c in chars if can_notify(c)), None)
        tx = svcs.get_characteristic(tx_hint) if tx_hint else None
        if tx is None or not can_write(tx):
            # prefer write-without-response (faster), then plain write
            tx = (next((c for c in chars if "write-without-response" in c.properties), None)
                  or next((c for c in chars if "write" in c.properties), None))
        return rx, tx

    # Known serial services first, but always check what each characteristic can actually do
    for svc_uuid, rx_uuid, tx_uuid in KNOWN_UARTS:
        svc = svcs.get_service(svc_uuid)
        if svc:
            rx, tx = pick(svc, rx_uuid, tx_uuid)
            if rx and tx:
                return rx, tx
    # Unknown module: first non-standard service with both a notify and a writable characteristic
    for svc in svcs:
        if svc.uuid[:8] in SKIP_SERVICES:
            continue
        rx, tx = pick(svc)
        if rx and tx:
            return rx, tx
    return None, None


async def scan_only():
    log("Scanning 10 s...")
    found = await BleakScanner.discover(timeout=10.0, return_adv=True)
    for addr, (dev, adv) in sorted(found.items(), key=lambda kv: -kv[1][1].rssi):
        name = dev.name or adv.local_name or "(no name)"
        print(f"  {adv.rssi:>4} dBm  {addr}  {name}")


async def run_bridge(args):
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(("127.0.0.1", args.local_port))
    udp.setblocking(False)
    gcs = ("127.0.0.1", args.udp_port)
    loop = asyncio.get_running_loop()
    stats = {"up": 0, "down": 0}

    while True:
        log(f'Looking for a BLE device named like "{args.name}" ... (blue LED on the board = Bluetooth on)')
        dev = await BleakScanner.find_device_by_filter(
            lambda d, a: args.name.lower() in ((d.name or a.local_name or "").lower()),
            timeout=15.0)
        if dev is None:
            log("Not found. Retrying. (If the blue LED is off, hold BOOT ~2 s after power-up.)")
            continue

        disconnected = asyncio.Event()
        log(f"Found {dev.name} ({dev.address}); connecting...")
        try:
            async with BleakClient(dev, disconnected_callback=lambda c: disconnected.set()) as client:
                for s in client.services:
                    if s.uuid[:8] not in SKIP_SERVICES:
                        log(f"  service {s.uuid}: " +
                            ", ".join(f"{c.uuid[4:8]} {c.properties}" for c in s.characteristics))
                rx, tx = find_uart(client)
                if rx is None or tx is None:
                    log("Connected, but no serial data channel found. Services:")
                    for s in client.services:
                        log(f"  {s.uuid}: " + ", ".join(f"{c.uuid} {c.properties}" for c in s.characteristics))
                    return
                no_resp = "write-without-response" in tx.properties
                chunk = max(20, min(args.chunk, client.mtu_size - 3))
                log(f"Connected (mtu {client.mtu_size}). data in={rx.uuid} out={tx.uuid} {tx.properties} chunk={chunk}B "
                    f"{'write-no-response' if no_resp else 'write-with-response'}")
                log(f"Mission Planner: choose UDP, click Connect, port {args.udp_port}")

                def on_notify(_ch, data: bytearray):
                    stats["down"] += len(data)
                    try:
                        udp.sendto(bytes(data), gcs)
                    except OSError:
                        pass  # Mission Planner not listening yet

                await client.start_notify(rx, on_notify)

                state = {"chunk": chunk, "mp": None, "errors": 0}

                async def write_ble(data):
                    i = 0
                    while i < len(data):
                        piece = data[i:i + state["chunk"]]
                        try:
                            await asyncio.wait_for(
                                client.write_gatt_char(tx, piece, response=not no_resp), 2.0)
                        except Exception as e:
                            state["errors"] += 1
                            if state["chunk"] > 20:
                                log(f"BLE write of {len(piece)} B failed ({e!r}); "
                                    f"switching to 20-byte writes")
                                state["chunk"] = 20
                                continue  # retry same data in smaller pieces
                            log(f"BLE write failed ({e!r}); dropping {len(piece)} B")
                        i += len(piece)

                async def udp_to_ble():
                    while not disconnected.is_set():
                        try:
                            data, src = await loop.sock_recvfrom(udp, 4096)
                        except OSError:
                            # Windows reports "port unreachable" here until Mission Planner listens
                            await asyncio.sleep(0.05)
                            continue
                        if state["mp"] != src:
                            state["mp"] = src
                            log(f"Mission Planner is talking to the bridge (from {src[0]}:{src[1]})")
                        await write_ble(data)
                        stats["up"] += len(data)

                async def guarded(coro, name):
                    try:
                        await coro
                    except asyncio.CancelledError:
                        raise
                    except Exception as e:
                        log(f"{name} stopped with error: {e!r}")
                        disconnected.set()

                async def report():
                    last = dict(stats)
                    while not disconnected.is_set():
                        await asyncio.sleep(5)
                        log(f"board->MP {(stats['down'] - last['down']) / 5:6.0f} B/s   "
                            f"MP->board {(stats['up'] - last['up']) / 5:6.0f} B/s")
                        last = dict(stats)

                tasks = [asyncio.create_task(guarded(udp_to_ble(), "MP->board")),
                         asyncio.create_task(guarded(report(), "report"))]
                await disconnected.wait()
                for t in tasks:
                    t.cancel()
                log("Bluetooth link dropped; reconnecting...")
        except Exception as e:  # connection failures: retry
            log(f"Connection error: {e!r}; retrying in 2 s")
            await asyncio.sleep(2)


def main():
    p = argparse.ArgumentParser(description="BLE <-> UDP MAVLink bridge for Mission Planner")
    p.add_argument("--name", default="MicoAir", help='part of the BLE device name (default "MicoAir")')
    p.add_argument("--udp-port", type=int, default=14550, help="Mission Planner UDP port (default 14550)")
    p.add_argument("--local-port", type=int, default=14555, help="local UDP port this bridge uses (default 14555)")
    p.add_argument("--chunk", type=int, default=244, help="max bytes per BLE write (default 244)")
    p.add_argument("--scan", action="store_true", help="only list nearby BLE devices")
    args = p.parse_args()
    try:
        asyncio.run(scan_only() if args.scan else run_bridge(args))
    except KeyboardInterrupt:
        log("Stopped.")


if __name__ == "__main__":
    main()
