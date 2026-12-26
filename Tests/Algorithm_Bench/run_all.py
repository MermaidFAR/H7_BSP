"""Run the host regression suite. Exit 0: all criteria met, 1: product findings,
2: build, unexpected test or infrastructure failure. The JSON is saved in all cases.
"""

import argparse
from collections import Counter
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
SUMMARY = HERE / "results" / "benchmark_summary.json"
SUITES = ("test_modern_control", "test_mpc_conic", "test_qp_daqp", "test_mpc_daqp",
          "test_filters_and_shaping", "test_math_and_containers", "test_policy_and_sysid")
REQUIRED_MODULES = set("LQR MPC CBF SMC Fuzzy AlphaBeta IIR Frequency OneEuro Polynomial "
                       "Trajectory Slope Matrix QP Quaternion Complex Basic FSM Queue Pulse Policy SysID".split())


def invoke(args, **kwargs):
    return subprocess.run(args, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, env={**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"},
                          **kwargs)


def stage(report, name, args):
    start = time.perf_counter()
    cmd = invoke(args)
    report["stages"][name] = dict(exit_code=cmd.returncode, seconds=time.perf_counter()-start)
    if cmd.returncode:
        report["stages"][name]["diagnostic"] = cmd.stdout[-5000:]
    print(cmd.stdout, end="", flush=True)
    return cmd


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def check_link(report: dict, build: Path) -> None:
    # Only the exact missing overload is a product finding. Other compiler or linker errors
    # must not be accepted as a successful reproduction.
    target = "quaternion_link_probe"
    start = time.perf_counter()
    cmd = invoke(["cmake", "--build", build, "--target", target])
    result = dict(build_exit_code=cmd.returncode)
    if cmd.returncode:
        diagnostics = [s.strip() for s in cmd.stdout.splitlines() if "undefined reference" in s]
        if (not diagnostics or any("Namespace_ALG_Quaternion::From_Euler_Angle(" not in s
                                   for s in diagnostics) or not re.search(r"collect2: error: ld returned|linker command failed", cmd.stdout)):
            raise RuntimeError("unexpected link probe error\n" + cmd.stdout[-4000:])
        result.update(status="failed", diagnostic=diagnostics[0])
        report["discovered_findings"].append(dict(module="Quaternion", case=target,
            id="QUAT_EULER_UNDEFINED", category="link", source="User_File/Middleware/Algorithm/Quaternion/alg_quaternion.h:271",
            input="Class_Matrix_f32<3,1> zero; Namespace_ALG_Quaternion::From_Euler_Angle(zero);",
            expected="The public overload links against the production algorithm objects.",
            observed=diagnostics[0]))
    else:
        invoke([build / target], check=True)
        result["status"] = "passed"
    result["seconds"] = time.perf_counter()-start
    report["link_probe"] = result
    print(f"{target}: {result['status']}", flush=True)


def aggregate_cpp(report: dict, build: Path) -> None:
    times = {node.attrib["name"]: float(node.attrib["time"])
             for node in ET.parse(build / "ctest.xml").iter("testcase")}
    if set(times) != set(SUITES):
        raise ValueError("incomplete CTest inventory")
    for name in SUITES:
        suite = read_json(build / (name + ".json"))
        if suite["name"] != name or not suite["cases"]:
            raise ValueError(f"empty or mismatched suite {name}")
        suite["seconds"] = times[name]
        suite["case_counts"] = dict(Counter(c["status"] for c in suite["cases"]))
        suite["case_count"] = len(suite["cases"])
        for case in suite["cases"]:
            module = report["modules"].setdefault(case["module"],
                dict(case_counts=dict(passed=0, finding=0, failed=0), metrics=[], timings=[]))
            module["case_counts"][case["status"]] += 1
        # Keep dimensioned measurements with their module and case. A single maximum
        # across unrelated physical units would not describe the module's accuracy.
        for key in ("metrics", "timings"):
            for row in suite.pop(key):
                report["modules"][row.pop("module")][key].append(row)
        report["discovered_findings"].extend(suite.pop("discovered_findings"))
        report["suites"].append(suite)
    if set(report["modules"]) != REQUIRED_MODULES:
        raise ValueError("missing or unexpected modules in test inventory")
    for name, module in report["modules"].items():
        if not module["metrics"] or not module["timings"]:
            raise ValueError(f"{name} has incomplete measurements")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=Path("/tmp/h7_alg_bench_build"))
    build = parser.parse_args().build_dir.resolve()
    start = time.perf_counter()
    report = dict(schema_version=1, generated_utc=datetime.now(timezone.utc).isoformat(),
                  execution_status="incomplete", acceptance_status="incomplete",
                  stages={}, suites=[], modules={}, discovered_findings=[])
    try:
        try:
            import numpy
        except ModuleNotFoundError as exc:
            # The project host's system Python has no NumPy. Use the interpreter specified
            # for this bench when called as "python3 Tests/Algorithm_Bench/run_all.py".
            forklift = Path("/home/far/miniconda3/envs/Forklift/bin/python")
            if exc.name == "numpy" and forklift.is_file() and not forklift.samefile(sys.executable):
                os.execv(forklift, [str(forklift), "-B", str(Path(__file__).resolve()), *sys.argv[1:]])
            raise
        build.mkdir(parents=True, exist_ok=True)
        report["environment"] = dict(platform=platform.platform(), machine=platform.machine(),
            python=sys.version.split()[0], numpy=numpy.__version__, build_type="Release",
            repo_head=invoke(["git", "rev-parse", "HEAD"], check=True).stdout.strip(),
            cmake=invoke(["cmake", "--version"], check=True).stdout.splitlines()[0])
        stage(report, "configure", ["cmake", "-S", HERE, "-B", build, "-DCMAKE_BUILD_TYPE=Release"]).check_returncode()
        report["timing_method"] = ("Steady-clock batch wall time divided by real updates in Release; "
                                   "VQF averages a gyro frame with one accel update every eight frames, excluding CSV.")
        cache = (build / "CMakeCache.txt").read_text()
        compiler = re.search(r"^CMAKE_CXX_COMPILER:[^=]+=(.+)$", cache, re.M)
        if not compiler:
            raise ValueError("CMake compiler missing from configuration")
        compiler = compiler[1]
        report["environment"]["compiler"] = invoke([compiler, "--version"], check=True).stdout.splitlines()[0]

        # A clean build makes warning counts meaningful also on a repeat invocation.
        compiled = stage(report, "build", ["cmake", "--build", build, "--clean-first", "--parallel", "6"])
        warnings = [line.replace(str(ROOT) + "/", "") for line in compiled.stdout.splitlines() if "warning:" in line]
        report["compiler_warnings"] = warnings
        compiled.check_returncode()
        for name in SUITES:
            (build / (name + ".json")).unlink(missing_ok=True)
        ctest = stage(report, "ctest", ["ctest", "--test-dir", build, "--output-on-failure",
                                        "--output-junit", build / "ctest.xml"])
        aggregate_cpp(report, build)
        check_link(report, build)
        vqf_output = build / "vqf.json"
        vqf_output.unlink(missing_ok=True)
        vqf = stage(report, "vqf", [sys.executable, "-B", HERE / "vqf_reference_check.py",
                                    build / "vqf_cli_runner", vqf_output])
        reference = read_json(vqf_output)
        tracks = reference["trajectories"]
        if {t["name"] for t in tracks} != {"static_bias", "tilt_sine", "yaw_spin_rest",
                                           "linear_accel_burst", "initial_tilt_align"} or len(tracks) != 5:
            raise ValueError("incomplete VQF trajectory inventory")
        report["discovered_findings"].extend(reference.pop("discovered_findings"))
        report["vqf"] = reference
        report["coverage_limits"] = [
            "Host CPU and Boundary CMSIS trigonometry stubs; no STM32 cycle, ISR or sensor-bus timing.",
            "Finite test grids, representative matrix sizes and controller horizons; no exhaustive search.",
            "Causal 6D VQF, default parameters, five deterministic synthetic trajectories; no magnetometer, temperature or recorded sensor data.",
        ]
        if ctest.returncode and not any(s["case_counts"].get("failed") for s in report["suites"]):
            ctest.check_returncode()
        vqf_passed = reference["rest_boundary_probe"]["passed"] and all(tr["status"] == "passed" for tr in tracks)
        if vqf.returncode != int(not vqf_passed):
            raise RuntimeError("VQF exit code and recorded checks disagree")
        if any(not s.startswith("User_File/") for s in warnings):
            raise RuntimeError("non-production compiler warning")
        if any("-Wmaybe-uninitialized" in line for line in warnings):
            raise RuntimeError("GCC reported a potentially uninitialized variable")
        report["execution_status"] = "completed"
        met = ctest.returncode == 0 and vqf_passed and not report["discovered_findings"]
        report["acceptance_status"] = "passed" if met else "criteria_not_met"
        code = 0 if met else 1
    except Exception as exc:  # Preserve a diagnostic summary even if a child produces malformed data.
        report["execution_status"] = "failed"
        report["error"] = str(exc)
        print(report["error"], file=sys.stderr)
        code = 2
    report["wall_seconds"] = time.perf_counter() - start
    SUMMARY.parent.mkdir(parents=True, exist_ok=True)
    pending = SUMMARY.with_suffix(".json.tmp")
    pending.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    pending.replace(SUMMARY)
    print(f"{report['execution_status']}, {report['acceptance_status']}, {report['wall_seconds']:.3f} s: {SUMMARY}")
    return code


if __name__ == "__main__":
    sys.exit(main())
