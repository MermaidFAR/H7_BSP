"""Read the emitted image using only on-disk geometry, then check the parser."""
import csv
from pathlib import Path
import struct
import subprocess
import sys


def files(image, partial=False):
    bps, spc, reserved, copies, entries, total, media, sectors = struct.unpack_from(
        "<HBHBHHBH", image, 11)
    assert image[510:512] == b"\x55\xaa" and image[54:62] == b"FAT16   "
    assert image[43:54] == b"CAT_BSP    "
    assert bps == 512 and spc == 8 and reserved and copies == 2 and media == 0xf8
    assert partial or len(image) == total * bps
    root = reserved + copies * sectors
    start = root + (entries * 32 + bps - 1) // bps
    count = (total - start) // spc
    assert 4085 <= count < 65525 and sectors * bps >= (count + 2) * 2
    table = image[reserved * bps:(reserved + sectors) * bps]
    assert table == image[(reserved + sectors) * bps:root * bps]
    fat = struct.unpack(f"<{len(table)//2}H", table)
    assert fat[0:2] == (0xfff8, 0xffff)
    result = {}
    used = set()
    label = None
    for pos in range(root * bps, root * bps + entries * 32, 32):
        entry = image[pos:pos + 32]
        if not entry[0]:
            break
        name = entry[:11].decode("ascii")
        if entry[11] == 8:
            label = name
            continue
        assert name not in result and entry[11] == 1
        cluster, size = struct.unpack_from("<HI", entry, 26)
        if partial and name == "LOG_RAW BIN":
            continue
        contents = bytearray()
        while cluster < 0xfff8:
            assert 2 <= cluster < count + 2 and cluster not in used
            used.add(cluster)
            offset = (start + spc * (cluster - 2)) * bps
            contents.extend(image[offset:offset + spc * bps])
            cluster = fat[cluster]
        assert len(contents) - spc * bps < size <= len(contents)
        assert not any(contents[size:])
        result[name] = contents[:size]
    assert label == "CAT_BSP    "
    if not partial:
        assert used == {i for i in range(2, count + 2) if fat[i]}
        assert set(result) == {"HEALTH  TXT", "PARAMS  TXT", "CRASH   TXT", "LOG_RAW BIN"}
    return result


disk = files(Path("disk.img").read_bytes())
slots = "BMI088_VQF CONTROL_LOOP MPC POLICY_NN STORAGE_FLUSH USER_0 USER_1 USER_2".split()
health = ("Health ABI v6 state=0 safe=0\nVoltage=24.125 V\nIMU state=2 reason=0x00000000\n"
          "Flash state=3 reason=0x00000004\nDevices online=7 offline=1\nWCET (us) Last Avg Max Overrun\n")
health += "".join(f"{s} {i} {i+10} {i+20} {i+30}\n" for i, s in enumerate(slots))
assert disk["HEALTH  TXT"] == health.encode()
assert disk["PARAMS  TXT"] == b"rate=500\r\n"
assert disk["CRASH   TXT"] == (
    b"Crash #1 type=3 task=\nLR=00001234 SP=20000000 CFSR=00000000 HFSR=00000000 "
    b"BFAR=00000000 MMFAR=00000000\narm-none-eabi-addr2line -e H7_BSP.elf -afpiC <PCs>\n")
assert len(disk["LOG_RAW BIN"]) == 7936 * 1024
assert disk["LOG_RAW BIN"] == Path("expected.bin").read_bytes()
new = files(Path("remount.img").read_bytes(), True)
assert new["CRASH   TXT"] == b"No crash recorded.\n"
assert new["PARAMS  TXT"] == b"rate=111\r\n"
assert new["HEALTH  TXT"] == health.replace("24.125", "15.000").encode()

Path("LOG_RAW.BIN").write_bytes(disk["LOG_RAW BIN"])
parser = Path(__file__).resolve().parents[2] / "tools/parse_blackbox.py"
subprocess.run([sys.executable, parser, "LOG_RAW.BIN", "-o", "log.csv"], check=True)
with open("log.csv", newline="", encoding="utf-8") as stream:
    rows = list(csv.reader(stream))
assert rows[0] == ["seq", "timestamp_us", "flags", "channel_mask"] + [f"ch{i}" for i in range(11)]
assert len(rows) == 102
for n in range(1, 101):
    assert rows[n] == [str(n), str(n * 2000), str(n % 2), "2047"] + [
        str(n - i / 4) for i in range(11)]
assert rows[-1] == ["101", "210000", "8", "0"] + ["0.0"] * 11
print("FAT16, 4 files, remount and 101 CSV rows verified")
