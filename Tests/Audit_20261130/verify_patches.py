"""Replay boundary assertions on the 2026-11-30 baseline and an isolated patched copy."""

import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile


SUITE = Path(__file__).resolve().parent
ROOT = SUITE.parent.parent
CASES = {
    201: ("storage/ospi_w25q64jv_state_machine", "--strict-recovery"),
    202: ("storage/ospi_w25q64jv_state_machine", "--strict-ownership"),
    301: ("estimators/pid_boundary", "301"),
    302: ("estimators/kalman_ekf_boundary", "302"),
    303: ("estimators/vqf_numerical", "303"),
    304: ("estimators/vqf_numerical", "304"),
    305: ("estimators/pid_boundary", "305"),
    306: ("estimators/vqf_numerical", "306"),
    307: ("estimators/kalman_ekf_boundary", "307"),
    308: ("estimators/vqf_numerical", "308"),
    402: ("devices/motor_protocol_boundary", "--strict-402"),
    403: ("devices/motor_protocol_boundary", "--strict-403"),
}

# Each label is emitted by the assertion that reproduced this defect on the baseline.
BASELINE_FAILURES = {
    201: [
        "failed read is reported once at next service",
        "timeout keeps ownership and initiates one hardware abort",
        "stale status callback cannot end recovery",
    ],
    202: [
        "A receives the byte from its own address",
    ],
    301: [
        "invalid negative interval must not reverse integral",
    ],
    302: [
        "no state model means no usable prediction",
        "incomplete binding must retain initial state",
        "incomplete binding must retain uncertainty",
    ],
    303: [
        "zero mean has no direction for tilt correction",
        "zero-mean observation must preserve finite gyro bias",
        "no nonfinite correction rate",
    ],
    304: [
        "zero quaternion inverse and quotients must expose invalid result",
        "small nonzero quaternion is invertible",
    ],
    305: [
        "invalid cutoff should bypass first-order filter",
        "invalid sample frequency should bypass",
    ],
    306: [
        "invalid periods use the existing fallback",
    ],
    307: [
        "invalid period preserves last valid EKF step",
    ],
    308: [
        "Cartesian imaginary basis component",
        "Cartesian imaginary basis component",
        "Hamilton identity i*j=k",
        "Hamilton identity i*j=k",
    ],
    402: [
        "DM rejects an unimplemented initial mode before registering",
    ],
    403: [
        "DJI preserves the valid single control loop",
        "DJI rejects a composite outer-loop selector during initialization",
    ],
}


def check_contracts(build, expected):
    mismatches = 0
    for number, (target, arg) in CASES.items():
        result = subprocess.run([build / target, arg], capture_output=True, text=True, timeout=30)
        print(f"[{number}] exit={result.returncode}, expected={expected}", flush=True)
        print(result.stdout + result.stderr, end="", flush=True)
        failure_labels = [line[5:].split(", actual ", 1)[0]
                          for line in result.stderr.splitlines() if line.startswith("FAIL ")]
        expected_labels = BASELINE_FAILURES[number] if expected == 1 else []
        if result.returncode != expected or failure_labels != expected_labels:
            mismatches += 1
    return mismatches


def compare(build):
    if check_contracts(build, expected=1):
        raise SystemExit("Baseline differs from the audit snapshot. Use --strict on updated firmware.")
    with tempfile.TemporaryDirectory(prefix="patch-check-", dir=build) as tmp:
        source = Path(tmp) / "source"
        fixed_build = Path(tmp) / "build"
        source.mkdir()
        for name in ("Core", "Drivers", "Middlewares", "Tests", "USB_DEVICE"):
            (source / name).symlink_to(ROOT / name, target_is_directory=True)
        for item in (ROOT / "User_File").rglob("*"):
            if item.is_file() and item.suffix in {".c", ".cpp", ".h", ".hpp"}:
                dest = source / item.relative_to(ROOT)
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(item, dest)
        for number in CASES:
            patch, = (ROOT / "Audit_20261130" / "patches").glob(f"{number}_*.patch")
            subprocess.run(["patch", "--batch", "--forward", "--fuzz=0", "-p1", "-i", patch],
                           cwd=source, check=True)
        subprocess.run(["cmake", "-S", SUITE, "-B", fixed_build, "-G", "Ninja",
                        f"-DBSP_ROOT={source}", "-DAUDIT_PATCH_COMPARISON=OFF"], check=True)
        subprocess.run(["cmake", "--build", fixed_build, "--parallel", "4"], check=True)
        subprocess.run(["ctest", "--test-dir", fixed_build, "--output-on-failure"], check=True)
        if check_contracts(fixed_build, expected=0):
            raise SystemExit("Patched firmware failed strict assertions.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("--strict", action="store_true", help="require every fix in the given build")
    args = parser.parse_args()
    if args.strict:
        raise SystemExit(bool(check_contracts(args.build.resolve(), expected=0)))
    compare(args.build.resolve())
