#!/usr/bin/env python3
"""Decode BB01 or BB02 wave files and SNP2 snapshot archives to CSV."""
import argparse
import csv
import math
from pathlib import Path
import struct
import sys
import zlib

MAGIC = 0x42423031
MARKER = struct.pack("<I", MAGIC)
FRAME = struct.Struct("<IIQHH11f")
HEADER = ["seq", "timestamp_us", "flags", "channel_mask"] + [f"ch{i}" for i in range(11)]
MOD = 1 << 32


def records(data):
    """Parse legacy BB01 frames (TSDB appends batches backwards within a sector and recycles sectors)."""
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


BB02 = struct.Struct("<4sHHIIQQ")
META = struct.Struct("<4sIII")
TYPES = (None, "B", "b", "B", "h", "H", "i", "I", "f")


def label(raw):
    value = raw.split(b"\0")[0].decode("utf-8", "replace")
    return "'" + value if value.lstrip().startswith(("+", "-", "=", "@")) else value


def checked(data, size):
    return len(data) >= size and zlib.crc32(data[:size-4]) == struct.unpack_from("<I", data, size-4)[0]


def metadata(data):
    runs = {}
    for off in range(0, len(data), 4096):
        m = data[off:off+532]
        if m[:4] != b"RUN2" or not checked(m, 532):
            continue
        _, run, bank, hz = META.unpack_from(m)
        if run and bank <= 1 and 0 < hz <= 1000:
            runs[run] = [struct.unpack_from("<HBBf16s8s", m, 16+32*i) for i in range(16)]
    return runs


def snapshots(data):
    for off in range(0, len(data), 4096):
        header = data[off:off+72]
        if header[:4] != b"SNP2" or not checked(header, 72):
            continue
        _, number, run, pre, post, _, stamp, reason = struct.unpack_from("<4s5IQ36s", header)
        footer = data[off+128:off+168]
        size, partial, count = 0, 1, 0
        if footer[:4] == b"END2" and checked(footer, 40):
            _, tag, length, flag, _, _, blocks = struct.unpack_from("<4sIIIQQI", footer)
            if tag == number and length <= len(data)-1024:
                size, partial, count = length, flag, blocks
        yield number, (run, stamp, label(reason), pre, post, partial, size, off, count)


def read_block(block):
    marker, size, count, run, seq, t0, types = BB02.unpack_from(block)
    if (marker != b"BB02" or not run or not 44 <= size <= 1920 or len(block) != size
            or not 0 < count <= (size-36)//8 or not checked(block, size) or seq+count > MOD):
        raise ValueError("bad block")
    codes = [(types >> (4*i)) & 15 for i in range(16)]
    if max(codes) > 8:
        raise ValueError("bad type")
    pos, last, rows = 32, -1, []
    for n in range(count):
        delta, mask, flags = struct.unpack_from("<IHH", block, pos)
        if flags & ~15 or (not n and delta) or delta <= last or t0+delta >= 1 << 64:
            raise ValueError("bad sample")
        pos, last = pos+8, delta
        values = [""] * 16
        for i, code in enumerate(codes):
            if mask & (1 << i):
                if not code:
                    raise ValueError("unconfigured channel")
                fmt = "<"+TYPES[code]
                value = struct.unpack_from(fmt, block, pos)[0]
                if (code == 1 and value > 1) or not math.isfinite(value):
                    raise ValueError("bad value")
                values[i] = value
                pos += struct.calcsize(fmt)
        rows.append([seq+n, t0+delta, flags, mask, *values])
    if pos != size-4:
        raise ValueError("block size mismatch")
    return run, rows


def blocks(data):
    pos = 0
    while (pos := data.find(b"BB02", pos)) >= 0:
        try:
            size = struct.unpack_from("<H", data, pos+4)[0]
            yield read_block(data[pos:pos+size])
            pos += size
        except (ValueError, struct.error):
            print(f"invalid BB02 at offset {pos}", file=sys.stderr)
            pos += 1


def write_csv(data, output, run=None, meta=None, snapshot=None):
    expected = None
    if snapshot is not None:
        item = dict(snapshots(data)).get(snapshot)
        if not item or not item[6]:
            raise ValueError("snapshot missing or interrupted before commit")
        run, _, _, _, _, partial, size, off, expected = item
        if partial:
            print("partial snapshot", file=sys.stderr)
        meta = data[off+256:off+788]
        data = (data[off:] + data[:off])[1024:1024+size]
    elif data[:4] == b"SNP2" or any(snapshots(data)):
        raise ValueError("use --list-snapshots or --snapshot ID")
    if snapshot is None and run is None and meta is None and (b"BB02" not in data or (MARKER in data and not any(blocks(data)))):
        writer = csv.writer(output, lineterminator="\n")
        writer.writerow(HEADER)
        writer.writerows(records(data))
        return
    found, latest, good = {}, 0, 0
    for number, rows in blocks(data):
        if (run is not None and number != run) or number < latest:
            continue
        if number != latest:
            found.clear()
            latest = number
        good += 1
        for row in rows:
            found[row[0]] = row
    if not found or (expected is not None and expected != good):
        raise ValueError("no valid samples or incomplete snapshot")
    channels = metadata(meta or b"").get(latest)
    labels = [f"ch{i}" for i in range(16)]
    if channels:
        for i, (_, _, _, _, name, unit) in enumerate(channels):
            if label(name):
                labels[i] = f"ch{i}_{label(name)}" + (f" [{label(unit)}]" if label(unit) else "")
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(["run_id", *HEADER[:4], *labels])
    keys = sorted(found)
    start = max(range(len(keys)), key=lambda i: (keys[i]-keys[i-1]) % MOD)
    prev = None
    for seq in keys[start:]+keys[:start]:
        if prev is not None and seq != (prev+1) % MOD:
            print(f"sequence gap after {prev}", file=sys.stderr)
        prev = seq
        row = found[seq]
        if channels:
            for i, (_, _, _, scale, _, _) in enumerate(channels):
                if row[4+i] != "" and scale != 1:
                    row[4+i] *= scale
        writer.writerow([latest, *row])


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
    parser.add_argument("--run", type=int, help="BB02 run ID, default newest in bank")
    parser.add_argument("--meta", type=Path, help="RUN_META.BIN for names, scales and units")
    parser.add_argument("--snapshot", type=int, help="extract snapshot by ID")
    parser.add_argument("--list-snapshots", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.input:
        parser.error("provide a dump file (WAVE_A.BIN, SNAPSHOT.BIN, or LOG_RAW.BIN) or --self-test")
    data = args.input.read_bytes()
    if args.list_snapshots:
        writer = csv.writer(sys.stdout, lineterminator="\n")
        writer.writerow(["id", "run_id", "trigger_us", "reason", "pre_ms", "post_ms", "partial", "bytes"])
        for number, info in sorted(snapshots(data), reverse=True):
            writer.writerow([number, *info[:7]])
        return
    meta = args.meta.read_bytes() if args.meta else None
    if meta and args.run is None and args.snapshot is None:
        path = args.input.name.upper()
        if path in ("WAVE_A.BIN", "WAVE_B.BIN"):
            bank = int(path == "WAVE_B.BIN")
            valid = metadata(meta[bank*4096:(bank+1)*4096])
            if len(valid) != 1:
                parser.error("no valid run for this bank in RUN_META.BIN")
            args.run = next(iter(valid))
    try:
        if args.output:
            if args.output.exists() and any(args.output.samefile(path) for path in (args.input, args.meta) if path):
                parser.error("output would overwrite the dump")
            with args.output.open("w", encoding="utf-8", newline="") as output:
                write_csv(data, output, args.run, meta, args.snapshot)
        else:
            write_csv(data, sys.stdout, args.run, meta, args.snapshot)
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
