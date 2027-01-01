#!/usr/bin/env python3
"""Recover little-endian BB01 frames from a raw CAT_BSP FlashDB partition.

Example: python3 tools/parse_blackbox.py LOG_RAW.BIN -o flight.csv
Scans raw sector bytes by BB01 frame header (no per-frame CRC) and orders
recovered records by sequence number across wrapped FlashDB sectors.
"""
import argparse
import csv
import math
from pathlib import Path
import struct
import sys

MAGIC = 0x42423031
MARKER = struct.pack("<I", MAGIC)
FRAME = struct.Struct("<IIQHH11f")
HEADER = ["seq", "timestamp_us", "flags", "channel_mask"] + [f"ch{i}" for i in range(11)]
MOD = 1 << 32


def records(data):
    """TSDB appends batches backwards within a sector and recycles sectors."""
    found = {}
    pos = 0
    while (pos := data.find(MARKER, pos)) >= 0:
        if pos + FRAME.size > len(data):
            break
        _, seq, stamp, flags, mask, *values = FRAME.unpack_from(data, pos)
        pos += 1
        if flags & ~0xF or mask & ~0x7FF or stamp >= 1 << 63:
            continue
        if not flags & 8 and (not stamp or not mask):
            continue
        if not all(map(math.isfinite, values)):
            continue
        found.setdefault(seq, (seq, stamp, flags, mask, *values))
        pos += FRAME.size - 1

    # A dump holds far fewer than 2^31 consecutive samples. Rotate after
    # the largest gap to preserve uint32 rollover. Uptime resets on reboot.
    keys = sorted(found)
    if not keys:
        return
    first = max(range(len(keys)), key=lambda i: (keys[i] - keys[i - 1]) % MOD)
    for key in keys[first:] + keys[:first]:
        yield found[key]


def write_csv(data, output):
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(HEADER)
    writer.writerows(records(data))


def self_test():
    def pack(seq, stamp=1, flags=1, mask=1, value=1.25):
        return FRAME.pack(MAGIC, seq, stamp, flags, mask, value, *([0.0] * 10))

    raw = (b"TSL0\xff" + pack(1, 10) + pack(0, 8) + pack(MOD - 1, 90)
           + pack(1, 10) + pack(2, 0, 8, 0) + pack(3, mask=2048)
           + pack(4, flags=16) + pack(5, value=math.inf) + pack(6, value=math.nan)
           + pack(7, 0) + pack(8, mask=0) + pack(9)[:60])
    rows = list(records(raw))
    if (FRAME.size != 64 or [r[0] for r in rows] != [MOD - 1, 0, 1, 2]
            or rows[2][1:5] != (10, 1, 1, 1.25) or list(records(bytes(100)))):
        raise RuntimeError("BB01 recovery failed")
    print("BB01 self-test passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=Path)
    parser.add_argument("-o", "--output", type=Path, help="CSV file (default stdout)")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.input:
        parser.error("provide LOG_RAW.BIN or --self-test")
    data = args.input.read_bytes()
    if args.output:
        if args.output.exists() and args.output.samefile(args.input):
            parser.error("output would overwrite the dump")
        with args.output.open("w", encoding="utf-8", newline="") as output:
            write_csv(data, output)
    else:
        write_csv(data, sys.stdout)


if __name__ == "__main__":
    main()
