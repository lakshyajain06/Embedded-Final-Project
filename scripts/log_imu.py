#!/usr/bin/env python3
"""Record SynapSense IMU samples over USB when the phone starts a collection."""

import argparse
import csv
import sys
import time
from datetime import datetime
from math import isfinite
from pathlib import Path
from re import fullmatch

from serial import Serial, SerialException
from serial.tools.list_ports import comports

COLUMNS = ("label", "sample_index", "board_ms", "quality", "ax_raw", "ay_raw",
           "az_raw", "gx_raw", "gy_raw", "gz_raw", "event_count")


def wait_for_stream(board, command, expected):
    board.write(command)
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        reply = board.readline().strip()
        if reply == expected:
            return
        if reply == b"IMU init failed":
            raise RuntimeError("The board reports an IMU startup failure.")
    raise RuntimeError("No streaming response. Upload the updated firmware and close other monitors.")


def sample_fields(line):
    if line.endswith(b"\n"):
        fields = line.decode("ascii", errors="replace").strip().split(",")
        if len(fields) == len(COLUMNS) and fields[0] == "I":
            return fields[1:]
    return None


def stop_stream(board):
    try:
        board.write(b"q")
    except (SerialException, OSError):
        pass


def watch(port, output_dir):
    with Serial(port, 115200, timeout=0.25, write_timeout=1, exclusive=True) as board:
        time.sleep(0.3)
        board.write(b"q")
        time.sleep(0.1)
        board.reset_input_buffer()
        file = None
        label = None
        rows = 0

        def finish(partial=False):
            nonlocal file
            if file is not None:
                file.close()
                file = None
                status = "partial recording" if partial else "recording"
                print(f"Saved {status} with {rows} samples to {output}.", flush=True)

        try:
            wait_for_stream(board, b"w", b"IMU COLLECTION 1")
            print("Listening on USB. Send s or n from the phone. Press Ctrl+C to quit.", flush=True)
            while True:
                line = board.readline()
                if not line.endswith(b"\n"):
                    continue
                if line.startswith(b"C,"):
                    _, action, *args = line.decode("ascii").strip().split(",")
                    if action in ("ready", "start") and args in (["seizure"], ["normal"]):
                        finish(partial=True)
                        label = args[0]
                        if action == "ready":
                            print(f"Preparing {label} collection. Wait for the light to change.", flush=True)
                        else:
                            timestamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
                            output = output_dir / f"{timestamp}-usb-{label}.csv"
                            output.parent.mkdir(parents=True, exist_ok=True)
                            file = output.open("x", buffering=1, newline="", encoding="utf-8")
                            writer = csv.writer(file)
                            writer.writerow(COLUMNS)
                            rows = 0
                            print(f"Recording {label} collection to {output}.", flush=True)
                    elif action in ("done", "stopped"):
                        finish(partial=action == "stopped")
                elif file is not None:
                    fields = sample_fields(line)
                    if fields is not None:
                        writer.writerow([label, *fields])
                        rows += 1
        finally:
            finish(partial=True)
            stop_stream(board)


def record(port, output, label, seconds):
    with Serial(port, 115200, timeout=0.25, write_timeout=1, exclusive=True) as board:
        time.sleep(0.3)
        board.write(b"q")
        time.sleep(0.1)
        board.reset_input_buffer()
        rows = 0
        try:
            wait_for_stream(board, b"l", b"IMU STREAM 1")

            output.parent.mkdir(parents=True, exist_ok=True)
            with output.open("x", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                writer.writerow(COLUMNS)
                print(f"Recording {label!r} for {seconds:g} seconds. Ctrl+C stops early.", flush=True)
                deadline = time.monotonic() + seconds
                try:
                    while time.monotonic() < deadline:
                        fields = sample_fields(board.readline())
                        if fields is not None:
                            writer.writerow([label, *fields])
                            rows += 1
                except KeyboardInterrupt:
                    pass
        finally:
            stop_stream(board)
    if rows == 0:
        raise RuntimeError(f"No samples received. Check the board and {output}.")
    print(f"Saved {rows} samples to {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--label", help="Record one manual trial with this label")
    parser.add_argument("--seconds", type=float, help="Manual trial duration (default 20 seconds)")
    parser.add_argument("--port", help="USB serial port (auto-detects one XIAO Sense)")
    parser.add_argument("--output", type=Path, help="New CSV file for a manual trial")
    parser.add_argument("--output-dir", type=Path, default=Path("logs"), help="CSV directory for phone-controlled recordings")
    args = parser.parse_args()
    if args.label is None and (args.seconds is not None or args.output is not None):
        parser.error("--seconds and --output require --label")
    if args.seconds is not None and (not isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds must be positive and finite")
    if args.label is not None and not fullmatch(r"[A-Za-z0-9_-]+", args.label):
        parser.error("--label must contain only letters, numbers, underscores or hyphens")
    port = args.port
    if port is None:
        boards = [p.device for p in comports() if (p.vid, p.pid) == (0x2886, 0x8045)]
        if len(boards) != 1:
            parser.error("Connect one XIAO nRF52840 Sense via USB or specify --port.")
        port = boards[0]
    try:
        if args.label is None:
            watch(port, args.output_dir)
        else:
            timestamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            output = args.output or args.output_dir / f"{timestamp}-{args.label}.csv"
            record(port, output, args.label, args.seconds if args.seconds is not None else 20)
    except KeyboardInterrupt:
        print("\nUSB recorder closed.")
    except (OSError, RuntimeError, SerialException) as error:
        sys.exit(f"IMU logger: {error}")


if __name__ == "__main__":
    main()
