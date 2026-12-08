#!/usr/bin/env python3
"""Record raw bytes from a YDLIDAR T-mini Plus (through its own USB adapter) to a file.

The file becomes the test input for the whole project: the Python golden model reads it,
and the RTL testbench replays it bit by bit, so hardware and model see identical data.

Start-up mirrors the YDLidar-SDK (github.com/YDLIDAR/YDLidar-SDK):
  * YDlidarDriver::startMotor(): DTR high, then wait 500 ms (tri_test enables DTR motor control)
  * LIDAR_CMD_SYNC_BYTE 0xA5 + LIDAR_CMD_SCAN 0x60 = start scan
  * LIDAR_CMD_STOP 0x65 = stop scan

Usage:  python3 scripts/capture_lidar.py --seconds 20 --name wall_1m00 --note "flat wall at 1.00 m, straight ahead"
"""
import argparse
import datetime as dt
import json
import pathlib
import time

import serial  # pyserial

START_SCAN = bytes([0xA5, 0x60])
STOP_SCAN = bytes([0xA5, 0x65])
HEADER = bytes([0xAA, 0x55])  # PH = 0x55AA, sent little-endian


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=230400)
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--name", required=True, help="capture name, e.g. wall_1m00")
    ap.add_argument("--note", default="", help="what was in front of the sensor (distance, angle)")
    args = ap.parse_args()

    out_dir = pathlib.Path(__file__).resolve().parent.parent / "captures"
    out_dir.mkdir(exist_ok=True)
    bin_path = out_dir / f"{args.name}.bin"

    with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
        ser.dtr = True          # motor enable, as startMotor() does
        time.sleep(0.5)
        ser.reset_input_buffer()
        ser.write(START_SCAN)
        data = bytearray()
        t0 = time.monotonic()
        while time.monotonic() - t0 < args.seconds:
            data += ser.read(4096)
        ser.write(STOP_SCAN)
        time.sleep(0.1)
        ser.dtr = False

    bin_path.write_bytes(data)
    meta = {
        "file": bin_path.name,
        "recorded": dt.datetime.now().isoformat(timespec="seconds"),
        "port": args.port,
        "baud": args.baud,
        "seconds": args.seconds,
        "bytes": len(data),
        "header_AA55_count": data.count(HEADER),
        "note": args.note,
    }
    bin_path.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")

    rate = len(data) / args.seconds
    print(f"saved {len(data)} bytes to {bin_path}  ({rate:.0f} B/s; the line carries at most 23040 B/s)")
    print(f"'AA 55' packet headers seen: {meta['header_AA55_count']}")
    print("first 64 bytes:", data[:64].hex(" "))
    if meta["header_AA55_count"] == 0:
        print("WARNING: no packet headers. Check the port, that the motor spins, and the baud rate.")


if __name__ == "__main__":
    main()
