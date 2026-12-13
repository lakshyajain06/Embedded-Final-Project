#!/usr/bin/env python3
"""Check two-way communication with SynapSense over Bluetooth LE."""

import argparse
import asyncio
import sys

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

UART_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
UART_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
UART_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


async def find_board(device_id):
    if device_id:
        device = await BleakScanner.find_device_by_address(device_id)
    else:
        device = await BleakScanner.find_device_by_filter(
            lambda device, advert: (advert.local_name or device.name) == "SynapSense"
            and UART_SERVICE in advert.service_uuids,
            service_uuids=[UART_SERVICE],
        )
    if device is None:
        raise RuntimeError("Board not found. Power it on and disconnect any phone BLE app.")
    return device


async def check_ble(device_id):
    device = await find_board(device_id)
    async with BleakClient(device, services=[UART_SERVICE]) as client:
        pong = asyncio.Event()

        def handle_notification(_characteristic, data):
            if data == b"PONG":
                pong.set()

        await client.start_notify(UART_TX, handle_notification)
        for _ in range(3):
            await client.write_gatt_char(UART_RX, b"?", response=True)
            try:
                await asyncio.wait_for(pong.wait(), timeout=1)
            except TimeoutError:
                continue
            print(f"SynapSense ({device.address}) replied PONG over Bluetooth.")
            return
        raise RuntimeError("Connected, but no PONG received. Check that the updated firmware is installed.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", help="BLE device address or macOS device UUID")
    args = parser.parse_args()
    try:
        asyncio.run(check_ble(args.device))
    except (BleakError, OSError, RuntimeError, TimeoutError) as error:
        sys.exit(f"BLE check failed: {error or 'Bluetooth operation timed out.'}")


if __name__ == "__main__":
    main()
