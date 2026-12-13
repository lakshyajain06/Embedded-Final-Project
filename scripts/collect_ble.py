#!/usr/bin/env python3
"""Start a SynapSense collection session over Bluetooth and save an IMU CSV."""

import argparse
import asyncio
import csv
import struct
import sys
from datetime import datetime
from pathlib import Path

from bleak import BleakClient
from bleak.exc import BleakError

from check_ble import UART_RX, UART_SERVICE, UART_TX, find_board

COLLECTION_MODES = {"seizure": (b"s", 5, "red"), "normal": (b"n", 6, "green")}
SAMPLE = struct.Struct("<BBHI6h")
QUALITIES = ("ok", "i2c_error", "clipped")
COLUMNS = (
    "label", "sample_index", "board_ms", "quality", "ax_raw", "ay_raw",
    "az_raw", "gx_raw", "gy_raw", "gz_raw", "event_count", "stage",
)


async def receive_session(messages, writer, mode):
    _, recording_stage, color = COLLECTION_MODES[mode]
    stage = 0
    rows = 0
    previous_index = None
    missing = 0
    while True:
        try:
            data = await asyncio.wait_for(messages.get(), timeout=15)
        except TimeoutError as error:
            raise RuntimeError("Timed out waiting for collection data from the board.") from error
        if data is None:
            raise RuntimeError("The board disconnected during collection.")
        if data.startswith(b"STAGE "):
            _, number, seconds = data.split()
            next_stage = int(number)
            if next_stage in (0, 1) and stage == 0:
                continue  # The initial state can arrive just after subscribing.
            if stage == 0 and next_stage == 4:
                print(f"Ready (blue) for {int(seconds)} seconds.", flush=True)
            elif stage == 4 and next_stage == recording_stage:
                print(f"{mode.capitalize()} ({color}) for {int(seconds)} seconds.", flush=True)
            else:
                raise RuntimeError("Unexpected collection stage from the board.")
            stage = next_stage
        elif data == b"DONE":
            if stage != recording_stage or rows == 0:
                raise RuntimeError("The board finished without sending samples for the requested stage.")
            return rows, missing
        elif data == b"STOPPED":
            raise RuntimeError("The board stopped the collection.")
        elif data == b"IMU ERROR":
            raise RuntimeError("The board reports an IMU startup failure.")
        else:
            header, events, index, board_ms, *axes = SAMPLE.unpack(data)
            sample_stage = ((header >> 2) & 7) + 1
            quality_code = header & 3
            if sample_stage != stage or stage != recording_stage or quality_code >= len(QUALITIES):
                raise RuntimeError("Unexpected sample packet from the board.")
            quality = QUALITIES[quality_code]
            if quality == "i2c_error":
                axes = [""] * 6
            if previous_index is not None:
                gap = (index - previous_index) & 0xffff
                if gap:
                    missing += gap - 1
            previous_index = index
            writer.writerow([mode, index, board_ms, quality, *axes, events, stage])
            rows += 1


async def collect(device_id, output, mode):
    device = await find_board(device_id)
    messages = asyncio.Queue()

    def disconnected(_client):
        messages.put_nowait(None)

    def notified(_characteristic, data):
        is_sample = len(data) == SAMPLE.size and (data[0] & 0xe0) == 0x80
        is_status = data.startswith(b"STAGE ") or data in (b"DONE", b"STOPPED", b"IMU ERROR")
        if is_sample or is_status:
            messages.put_nowait(bytes(data))

    async with BleakClient(device, services=[UART_SERVICE], disconnected_callback=disconnected) as client:
        await client.start_notify(UART_TX, notified)
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("x", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(COLUMNS)
            print(f"Writing to {output}. Press Ctrl+C to stop early.", flush=True)
            command, _, _ = COLLECTION_MODES[mode]
            await client.write_gatt_char(UART_RX, command, response=True)
            # Leaving the client context disconnects and stops an unfinished session.
            rows, missing = await receive_session(messages, writer, mode)
    print(f"Saved {rows} samples to {output}.")
    if missing:
        print(f"Detected {missing} missing samples within collection stages.", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=COLLECTION_MODES, help="Recording mode to start")
    parser.add_argument("--device", help="BLE device address or macOS device UUID")
    parser.add_argument("--output", type=Path, help="New CSV file to write")
    args = parser.parse_args()
    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    output = args.output or Path("logs") / f"{timestamp}-ble-{args.mode}.csv"
    try:
        asyncio.run(collect(args.device, output, args.mode))
    except KeyboardInterrupt:
        print("\nCollection stopped.")
    except (BleakError, OSError, RuntimeError, TimeoutError, ValueError) as error:
        sys.exit(f"BLE collection failed: {error or 'Bluetooth operation timed out.'}")


if __name__ == "__main__":
    main()
