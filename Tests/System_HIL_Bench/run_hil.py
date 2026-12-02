"""在主机上构建测试台，在独立进程中执行六个场景并保存实测结果。"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
DEFAULT_BUILD = Path("/tmp/h7_system_hil_build")
SUMMARY = HERE / "results" / "hil_summary.json"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=DEFAULT_BUILD)
    build = parser.parse_args().build_dir.resolve()
    if build != DEFAULT_BUILD:
        parser.error(f"本测试台使用独立构建目录 {DEFAULT_BUILD}")
    build.mkdir(parents=True, exist_ok=True)
    env = {**os.environ, "LC_ALL": "C", "TMPDIR": str(build)}
    summary = {"schema_version": 1, "status": "error", "control_period_us": 1000,
               "health_period_ms": 50, "scenarios": [], "discovered_findings": []}
    exit_code = 2
    try:
        def run(*args, check=True):
            proc = subprocess.run(args, cwd=ROOT, env=env, text=True, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT)
            if check and proc.returncode:
                raise RuntimeError(proc.stdout.strip() or f"{args[0]} 未成功执行")
            return proc

        summary["git_head"] = run("git", "--no-optional-locks", "rev-parse", "HEAD").stdout.strip()
        print(run("cmake", "-S", HERE, "-B", build, "-DCMAKE_BUILD_TYPE=Debug").stdout, end="")
        log = run("cmake", "--build", build, "--clean-first", "--parallel", "4").stdout
        print(log, end="")
        warnings = [line.strip() for line in log.splitlines() if "warning:" in line]
        summary["build_warnings"] = warnings
        if any(str(HERE) in line for line in warnings):
            raise RuntimeError("测试台自身出现编译警告。")
        objects = json.loads((build / "compile_commands.json").read_text())
        summary["production_sources"] = sorted(str(Path(o["file"]).relative_to(ROOT))
                                               for o in objects if Path(o["file"]).is_relative_to(ROOT / "User_File"))
        tests = json.loads(run("ctest", "--test-dir", build, "--show-only=json-v1").stdout)["tests"]
        names = [t["name"] for t in tests]
        if len(set(names)) != 6 or len(names) != 6:
            raise RuntimeError("CTest 必须登记六个独立场景。")
        for name in names:
            (build / "reports" / f"{name}.json").unlink(missing_ok=True)
        result = run("ctest", "--test-dir", build, "--output-on-failure", check=False)
        print(result.stdout, end="")
        summary["ctest_exit_code"] = result.returncode
        for name in names:
            case = json.loads((build / "reports" / f"{name}.json").read_text())
            if case["name"] != name or case["assertion_count"] == 0:
                raise RuntimeError(f"{name} 缺少有效的断言结果。")
            summary["scenarios"].append(case)
            summary["discovered_findings"].extend(case["discovered_findings"])
        cases = summary["scenarios"]
        summary["passed_scenarios"] = sum(case["status"] == "passed" for case in cases)
        summary["assertion_count"] = sum(case["assertion_count"] for case in cases)
        summary["failed_assertions"] = sum(case["failed_assertions"] for case in cases)
        failed = summary["passed_scenarios"] != len(cases)
        if bool(result.returncode) != failed:
            raise RuntimeError("CTest 退出状态与场景报告不一致。")
        if any(case["status"] == "error" for case in summary["scenarios"]):
            raise RuntimeError("至少一个场景在执行时异常中止。")
        summary["status"] = "failed" if failed else "passed"
        exit_code = int(failed)
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        summary["error"] = str(error)
        print(error, file=sys.stderr)
    SUMMARY.parent.mkdir(exist_ok=True)
    pending = SUMMARY.with_suffix(".tmp")
    pending.write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    pending.replace(SUMMARY)
    print(f"结果已写入 {SUMMARY}", flush=True)
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
