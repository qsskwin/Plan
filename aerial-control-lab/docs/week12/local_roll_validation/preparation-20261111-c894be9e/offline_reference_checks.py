"""Codex G 离线数学与验收器自检；不调用 C++、CMake 或 CTest。

SciPy 只用于参考作者的交叉检查；正式轨迹验收脚本仅依赖标准库。
生成的全部 fixture 是数学合成数据，不能当作本人侧 C++ 验收证据。
"""

import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm


HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[3]
sys.path.insert(0, str(PROJECT / "python"))
import analyze_roll_rate_local_trajectory as verifier


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sample(index, state, raw, held, external, bias):
    return dict(zip(verifier.FIELDS, (
        index * 0.001, 0.5, float(state[0]), float(state[0]) + bias,
        float(state[1]), raw, held, external, bias,
        int(index < 6000 and index % 20 == 0),
    )))


def dop853_fixture(external, bias):
    state = np.zeros(2)
    rows = []
    for cycle in range(300):
        raw = 0.08 * (0.5 - (float(state[0]) + bias))
        held = max(-0.1, min(0.1, raw))

        def derivative(_time, evaluation):
            return [(evaluation[1] + external) / 0.04,
                    (held - evaluation[1]) / 0.05]

        solution = solve_ivp(derivative, (0.0, 0.02), state, method="DOP853",
                             t_eval=np.arange(21) * 0.001, rtol=3e-14, atol=1e-15)
        require(solution.success and solution.y.shape == (2, 21), "DOP853 integration failed")
        for offset in range(20):
            rows.append(sample(cycle * 20 + offset, solution.y[:, offset], raw, held, external, bias))
        state = solution.y[:, -1].copy()
    rows.append(sample(6000, state, raw, held, external, bias))
    return rows


def augmented_expm_fixture(external, bias):
    # 状态 [omega, M, 恒定请求, 恒定外扰]，从连续标量方程独立建立。
    generator = np.zeros((4, 4))
    generator[0, 1] = 25.0
    generator[0, 3] = 25.0
    generator[1, 1] = -20.0
    generator[1, 2] = 20.0
    transition = expm(generator * 0.001)
    state = np.zeros(2)
    raw = held = 0.0
    rows = []
    for index in range(6001):
        if index < 6000 and index % 20 == 0:
            raw = 0.08 * (0.5 - (float(state[0]) + bias))
            held = max(-0.1, min(0.1, raw))
        rows.append(sample(index, state, raw, held, external, bias))
        if index < 6000:
            state = (transition @ np.array([state[0], state[1], held, external]))[:2]
    return rows


def max_state_errors(first, second):
    return {
        field: max(abs(a[field] - b[field]) for a, b in zip(first, second))
        for field in ("true_rate_radps", "actual_moment_x_nm")
    }


def expect_rejected(action, expected_text):
    try:
        action()
    except ValueError as error:
        require(expected_text in str(error), f"wrong rejection: {error}")
        return str(error)
    raise ValueError(f"corrupted fixture was accepted: {expected_text}")


def main():
    work = HERE / f"offline-check-{uuid4().hex[:8]}"
    fixture_dir = work / "synthetic_dop853_fixtures"
    fixture_dir.mkdir(parents=True, exist_ok=False)
    report = {"validation": "FAIL", "executor": "Codex offline Python/SciPy (G)",
              "cpp_executable_invoked": False, "cmake_or_ctest_executed": False,
              "evidence_kind": "synthetic mathematical fixtures and verifier self-checks",
              "reference_cross_checks": {}, "rejected_corruptions": {}}
    try:
        cases = {"baseline": (0.0, 0.0), "constant_disturbance": (0.001, 0.0),
                 "measurement_bias": (0.0, 0.02)}
        fixtures = {}
        for name, (external, bias) in cases.items():
            reference = verifier.independent_reference(name)
            dop853 = dop853_fixture(external, bias)
            matrix = augmented_expm_fixture(external, bias)
            require(len(reference) == len(dop853) == len(matrix) == 6001, "wrong reference count")
            dop_errors = max_state_errors(reference, dop853)
            matrix_errors = max_state_errors(reference, matrix)
            require(max(dop_errors.values()) <= 1e-11, f"{name}: DOP853 disagreement")
            require(max(matrix_errors.values()) <= 1e-11, f"{name}: matrix exponential disagreement")
            verifier.validate_samples(name, dop853, reference)
            verifier.write_reference(fixture_dir / f"{name}.csv", dop853)
            fixtures[name] = dop853
            report["reference_cross_checks"][name] = {
                "samples": 6001, "vs_independent_DOP853": dop_errors,
                "vs_augmented_matrix_exponential": matrix_errors,
            }
        (fixture_dir / "FIXTURE_PROVENANCE.json").write_text(json.dumps({
            "source": "Codex G synthetic DOP853 data; NOT C++ output",
            "cpp_executable_invoked": False,
        }, indent=2) + "\n", encoding="utf-8")

        baseline = fixtures["baseline"]
        exact = verifier.independent_reference("baseline")
        changes = {
            "extra_terminal_update": (6000, "control_updated", 1, "control update flag"),
            "request_changes_inside_hold": (7, "held_moment_request_nm", 0.039, "held_moment_request_nm"),
            "wrong_moment_trajectory": (2000, "actual_moment_x_nm", 0.002, "actual_moment_x_nm"),
            "wrong_measurement": (1000, "measured_rate_radps", 0.2, "measured_rate_radps"),
        }
        for name, (index, field, value, expected_message) in changes.items():
            modified = list(baseline)
            modified[index] = {**modified[index], field: value}
            report["rejected_corruptions"][name] = expect_rejected(
                lambda rows=modified: verifier.validate_samples("baseline", rows, exact), expected_message)
        report["rejected_corruptions"]["missing_endpoint"] = expect_rejected(
            lambda: verifier.validate_samples("baseline", baseline[:-1], exact), "sample count")
        nan_rows = list(baseline)
        nan_rows[0] = {**nan_rows[0], "actual_moment_x_nm": math.nan}
        nan_path = work / "invalid_nonfinite.csv"
        verifier.write_reference(nan_path, nan_rows)
        report["rejected_corruptions"]["nonfinite_csv"] = expect_rejected(
            lambda: verifier.parse_csv(nan_path), "non-finite")
        schema_path = work / "invalid_schema.csv"
        with schema_path.open("x", newline="", encoding="utf-8") as stream:
            csv.writer(stream).writerow(("time_s", "wrong_column"))
        report["rejected_corruptions"]["wrong_csv_schema"] = expect_rejected(
            lambda: verifier.parse_csv(schema_path), "unexpected CSV fields")

        # 只调用 Python 的只读 CSV 入口；绝不传 --binary，也不运行 C++。
        result = subprocess.run([
            sys.executable, "-B", str(PROJECT / "python/analyze_roll_rate_local_trajectory.py"),
            "--csv-dir", str(fixture_dir), "--output-dir", str(work / "verifier_results"),
        ], capture_output=True, timeout=60, check=False)
        (work / "verifier.stdout.txt").write_bytes(result.stdout)
        (work / "verifier.stderr.txt").write_bytes(result.stderr)
        require(result.returncode == 0, f"read-only verifier CLI failed: {result.stderr!r}")
        cli_reports = list((work / "verifier_results").glob("run-*/local_roll_analysis.json"))
        require(len(cli_reports) == 1, "missing or duplicate verifier report")
        cli_report = json.loads(cli_reports[0].read_text(encoding="utf-8"))
        require(cli_report["validation"] == "PASS" and cli_report["total_samples_checked"] == 18003,
                "wrong read-only CLI result")
        require(cli_report["cpp_executable_invoked"] is False, "unexpected C++ invocation flag")
        report["read_only_cli_report"] = str(cli_reports[0])

        preflight = json.loads((HERE / "preflight.json").read_text(encoding="utf-8"))
        for relative, expected_hash in preflight["protected_sha256"].items():
            actual_hash = hashlib.sha256((PROJECT.parent / relative).read_bytes()).hexdigest()
            require(actual_hash.upper() == expected_hash, f"protected file changed: {relative}")
        before = (HERE / "roll_rate_local_demo.before.cpp").read_text(encoding="utf-8")
        after = (PROJECT / "cpp/New_apps/apps/roll_rate_local_demo.cpp").read_text(encoding="utf-8")
        require(before[:before.index("} // namespace")] == after[:after.index("  // 周六普通验收")],
                "original model, loop or exporter changed")
        cli_marker = '    std::string caseName = "baseline";'
        require(before[before.index(cli_marker):] == after[after.index(cli_marker):],
                "original CLI case/export behavior changed")
        report["original_model_loop_export_cli_preserved"] = True
        report["protected_file_hashes_unchanged"] = True
        report["validation"] = "PASS"
    except (ValueError, OSError, subprocess.SubprocessError) as error:
        report["reason"] = str(error)
    path = work / "offline_math_checks.json"
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"offline_math_report={path}")
    return 0 if report["validation"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
