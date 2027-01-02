#!/usr/bin/env python3
"""Decode CAT_BSP EV01/EV02 event records. Example: python3 tools/parse_events.py EVENTS.BIN -o events.csv"""
import argparse
import csv
from pathlib import Path
import struct
import sys
import zlib

RECORD = struct.Struct("<QIIIIIf12s8sBBBBI4s")
HEADER = ("seq", "session", "timestamp_us", "kind", "name", "bus", "id", "device_type",
          "previous", "current", "reason_mask", "reasons", "age_ms", "voltage_v", "code", "argument")
KINDS = ("user", "board", "device", "optional", "permission", "info", "warn", "error")
STATES = ("disabled", "starting", "ok", "warn", "offline", "fault", "uninit")
REASONS = ("NO_DATA", "STALE", "SPI", "RECOVERY", "SAMPLE_LOSS", "INVALID_SAMPLE", "TIMESTAMP",
           "FILTER_RESET", "RECOVERING", "ADC", "UNDERVOLTAGE", "DEVICE_FAULT", "INIT_FAILED")


def label(raw):
    name = raw.split(b"\0", 1)[0].decode("utf-8", errors="replace")
    return "'" + name if name.lstrip().startswith(("=", "+", "-", "@")) and name != "-" else name


def decode(data, output, run_filter=None):
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(HEADER)
    def order(pos):
        if pos + 16 > len(data):
            return 0, 0
        seq, run = struct.unpack_from("<II", data, pos+8)
        return run, seq
    for pos in sorted(range(0, len(data), RECORD.size), key=order):
        raw = data[pos:pos + RECORD.size]
        if raw == b"\xff" * RECORD.size:
            continue
        slot = pos // RECORD.size + 1
        if len(raw) != RECORD.size:
            print(f"slot {slot}: truncated", file=sys.stderr)
            break
        stamp, seq, session, dev, code, arg, volts, name, bus, typ, kind, old, new, crc, magic = RECORD.unpack(raw)
        if (magic not in (b"EV01", b"EV02") or not seq or (magic == b"EV01" and seq != slot) or zlib.crc32(raw[:-8]) != crc or kind >= len(KINDS)
                or old >= len(STATES) or new >= len(STATES)):
            print(f"slot {slot}: invalid record", file=sys.stderr)
            continue
        if run_filter is not None and run_filter != session:
            continue
        prefix = (seq, session, stamp, KINDS[kind])
        if kind >= 5:
            if not 0 < typ <= 32:
                print(f"slot {slot}: invalid text", file=sys.stderr)
                continue
            value = struct.unpack_from("<i", raw, 48)[0] if old else ""
            writer.writerow((*prefix, label(raw[16:16+typ]), *[""] * 10, value))
        elif kind == 0:
            writer.writerow((*prefix, *[""] * 10, code, arg))
        elif kind == 4:
            writer.writerow((*prefix, "SYSTEM", "", "", "", old, new, "", "", "", volts, "", ""))
        else:
            reasons = "|".join(text for i, text in enumerate(REASONS) if code & (1 << i))
            writer.writerow((*prefix, label(name), label(bus), dev, typ, STATES[old], STATES[new],
                             hex(code), reasons, "" if arg == 0xffffffff else arg, volts, "", ""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("-o", "--output", type=Path)
    parser.add_argument("--run", type=int, help="only emit this run (0 for startup)")
    args = parser.parse_args()
    data = args.input.read_bytes()
    if args.output is None:
        decode(data, sys.stdout, args.run)
    else:
        if args.output.exists() and args.output.samefile(args.input):
            parser.error("output would overwrite the dump")
        with args.output.open("w", encoding="utf-8", newline="") as output:
            decode(data, output, args.run)


if __name__ == "__main__":
    main()
