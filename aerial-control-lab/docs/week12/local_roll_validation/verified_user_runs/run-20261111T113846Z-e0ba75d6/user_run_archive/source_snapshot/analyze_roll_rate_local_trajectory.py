"""验收两状态局部滚转轨迹；实现与独立参考由 Codex 提供（G）。

--binary 仅由本人或 CTest 显式执行时调用 C++，导出三个固定工况。
--csv-dir 只读取已有 baseline.csv、constant_disturbance.csv、measurement_bias.csv。
仅依赖标准库；每次新建结果子目录，保留原 CSV、日志和报告。
"""

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
from uuid import uuid4


FIELDS = (
    "time_s", "reference_rate_radps", "true_rate_radps", "measured_rate_radps",
    "actual_moment_x_nm", "held_raw_moment_request_nm", "held_moment_request_nm",
    "external_moment_nm", "measurement_bias_radps", "control_updated",
)
CASES = {
    "baseline": (0.0, 0.0),
    "constant_disturbance": (0.001, 0.0),
    "measurement_bias": (0.0, 0.02),
}
DT_S = 0.001
NUM_STEPS = 6000
CONTROL_INTERVAL = 20
JX = 0.04
TAU_S = 0.05
KP = 0.08
MOMENT_LIMIT_NM = 0.1
REFERENCE_RADPS = 0.5
RATE_LIMIT_RADPS = 1e-7
MOMENT_ERROR_LIMIT_NM = 1e-8
DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parents[1] / "docs/week12/local_roll_validation"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def clipped_request(raw_request):
    return max(-MOMENT_LIMIT_NM, min(MOMENT_LIMIT_NM, raw_request))


def independent_reference(case_name):
    """精确推进恒定输入区间；反馈和限幅使用参考自身状态，不读 C++ 命令。

    在每个 1 ms 记录点计算同一保持输入下的精确状态推进，20 ms 才更新反馈。
    因而参考既包含全部记录点，也保留与 C++ 相同的采样保持规则，没有使用 RK4。
    """
    external_moment, measurement_bias = CASES[case_name]
    one_minus_decay = -math.expm1(-DT_S / TAU_S)
    moment_coefficient = TAU_S * one_minus_decay / JX
    request_coefficient = (DT_S - TAU_S * one_minus_decay) / JX
    true_rate = actual_moment = raw_request = held_request = 0.0
    samples = []
    for index in range(NUM_STEPS + 1):
        control_updated = index < NUM_STEPS and index % CONTROL_INTERVAL == 0
        if control_updated:
            raw_request = KP * (REFERENCE_RADPS - (true_rate + measurement_bias))
            held_request = clipped_request(raw_request)
        samples.append(dict(zip(FIELDS, (
            index * DT_S, REFERENCE_RADPS, true_rate, true_rate + measurement_bias,
            actual_moment, raw_request, held_request, external_moment,
            measurement_bias, int(control_updated),
        ))))
        if index < NUM_STEPS:
            next_rate = (true_rate + moment_coefficient * actual_moment
                         + request_coefficient * held_request + DT_S * external_moment / JX)
            actual_moment += one_minus_decay * (held_request - actual_moment)
            true_rate = next_rate
    return samples


def parse_csv(path):
    samples = []
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        require(tuple(reader.fieldnames or ()) == FIELDS,
                f"{path.name}: unexpected CSV fields: {reader.fieldnames}")
        for row_number, row in enumerate(reader, start=2):
            require(None not in row and all(value is not None for value in row.values()),
                    f"{path.name}: row {row_number}: wrong field count")
            sample = {}
            for field in FIELDS:
                try:
                    value = int(row[field]) if field == "control_updated" else float(row[field])
                except (ValueError, OverflowError) as error:
                    raise ValueError(f"{path.name}: row {row_number}: invalid {field}") from error
                require(math.isfinite(value), f"{path.name}: row {row_number}: non-finite {field}")
                sample[field] = value
            require(sample["control_updated"] in (0, 1),
                    f"{path.name}: row {row_number}: control flag must be 0 or 1")
            samples.append(sample)
    require(len(samples) == NUM_STEPS + 1,
            f"{path.name}: expected {NUM_STEPS + 1} samples, got {len(samples)}")
    return samples


def last_second_means(samples):
    tail = [sample for sample in samples if sample["time_s"] >= 5.0]
    require(len(tail) == 1001, f"expected 1001 last-second samples, got {len(tail)}")
    return {
        "last_second_samples": len(tail),
        "last_second_mean_true_rate_radps": math.fsum(s["true_rate_radps"] for s in tail) / len(tail),
        "last_second_mean_measured_rate_radps": math.fsum(s["measured_rate_radps"] for s in tail) / len(tail),
        "last_second_mean_actual_moment_x_nm": math.fsum(s["actual_moment_x_nm"] for s in tail) / len(tail),
        "last_second_mean_net_moment_x_nm": math.fsum(
            s["actual_moment_x_nm"] + s["external_moment_nm"] for s in tail) / len(tail),
    }


def validate_samples(case_name, samples, reference):
    external_moment, measurement_bias = CASES[case_name]
    errors = {field: 0.0 for field in FIELDS if field != "control_updated"}
    tolerances = {field: 1e-14 for field in errors}
    tolerances.update({
        "time_s": 1e-12,
        "true_rate_radps": RATE_LIMIT_RADPS,
        "measured_rate_radps": RATE_LIMIT_RADPS,
        "actual_moment_x_nm": MOMENT_ERROR_LIMIT_NM,
        "held_raw_moment_request_nm": MOMENT_ERROR_LIMIT_NM,
        "held_moment_request_nm": MOMENT_ERROR_LIMIT_NM,
    })
    require(len(samples) == len(reference) == NUM_STEPS + 1, f"{case_name}: wrong sample count")
    limited_updates = 0
    for index, (sample, expected) in enumerate(zip(samples, reference)):
        location = f"{case_name}: sample {index} t={index * DT_S:.3f}"
        require(sample["control_updated"] == expected["control_updated"],
                f"{location}: incorrect control update flag")
        if index:
            require(sample["time_s"] > samples[index - 1]["time_s"],
                    f"{location}: time must strictly increase")
        for field in errors:
            error = abs(sample[field] - expected[field])
            require(math.isfinite(error) and error <= tolerances[field],
                    f"{location}: {field} error {error:.12g} exceeds {tolerances[field]:.12g}")
            errors[field] = max(errors[field], error)
        require(abs(sample["measured_rate_radps"] - sample["true_rate_radps"] - measurement_bias) <= 1e-14,
                f"{location}: measurement does not equal true rate plus bias")
        raw = sample["held_raw_moment_request_nm"]
        held = sample["held_moment_request_nm"]
        require(abs(held) <= MOMENT_LIMIT_NM + 1e-14, f"{location}: request exceeds limit")
        if sample["control_updated"]:
            expected_raw = KP * (REFERENCE_RADPS - sample["measured_rate_radps"])
            require(abs(raw - expected_raw) <= 1e-14, f"{location}: wrong P request at update")
            require(abs(held - clipped_request(raw)) <= 1e-14, f"{location}: wrong clipped request")
            limited_updates += int(raw != held)
        elif index:
            for field in ("held_raw_moment_request_nm", "held_moment_request_nm"):
                require(sample[field] == samples[index - 1][field],
                        f"{location}: {field} changed inside hold interval or at endpoint")
    updates = sum(sample["control_updated"] for sample in samples)
    require(updates == 300 and samples[-1]["control_updated"] == 0,
            f"{case_name}: wrong update count or extra terminal update")
    require(limited_updates == 0, f"{case_name}: fixed case unexpectedly clipped")
    means = last_second_means(samples)
    steady_rate = REFERENCE_RADPS + external_moment / KP - measurement_bias
    steady_rate_error = abs(means["last_second_mean_true_rate_radps"] - steady_rate)
    require(steady_rate_error <= 1e-4, f"{case_name}: steady true-rate error exceeds 1e-4 rad/s")
    require(abs(means["last_second_mean_measured_rate_radps"] - (steady_rate + measurement_bias)) <= 1e-4,
            f"{case_name}: steady measured-rate error exceeds 1e-4 rad/s")
    require(abs(means["last_second_mean_net_moment_x_nm"]) <= 1e-6,
            f"{case_name}: mean net moment exceeds 1e-6 N*m")
    return {
        "validation": "PASS", "samples": len(samples), "control_updates": updates,
        "limited_control_updates": limited_updates, "terminal_control_updated": 0,
        "first_control_time_s": 0.0, "last_control_time_s": 5.98,
        "max_absolute_errors": errors, "steady_true_rate_reference_radps": steady_rate,
        "steady_true_rate_error_radps": steady_rate_error, **means,
        "final_true_rate_radps": samples[-1]["true_rate_radps"],
        "final_actual_moment_x_nm": samples[-1]["actual_moment_x_nm"],
    }


def validate_stdout(text, samples, case_name, csv_path):
    actual = {}
    for line in text.splitlines():
        if not line.strip():
            continue
        key, separator, value = line.partition("=")
        require(separator and key not in actual, f"{case_name}: malformed or duplicate summary line: {line!r}")
        actual[key] = value
    first, final = samples[0], samples[-1]
    expected = {
        "case": case_name, "state_dimension": 2, "integration_step_s": DT_S,
        "control_period_s": CONTROL_INTERVAL * DT_S, "integration_steps": NUM_STEPS,
        "samples": len(samples), "control_updates": sum(s["control_updated"] for s in samples),
        "limited_control_updates": sum(s["control_updated"] and
                                       s["held_raw_moment_request_nm"] != s["held_moment_request_nm"]
                                       for s in samples),
        "initial_held_moment_request_nm": first["held_moment_request_nm"],
        "initial_actual_moment_x_nm": first["actual_moment_x_nm"],
        "external_moment_nm": first["external_moment_nm"],
        "measurement_bias_radps": first["measurement_bias_radps"],
        "initial_roll_acceleration_radps2": (first["actual_moment_x_nm"] + first["external_moment_nm"]) / JX,
        "initial_moment_derivative_nm_per_s": (first["held_moment_request_nm"] - first["actual_moment_x_nm"]) / TAU_S,
        "true_rate_at_2s_radps": samples[2000]["true_rate_radps"],
        "final_time_s": final["time_s"], "final_true_rate_radps": final["true_rate_radps"],
        "final_measured_rate_radps": final["measured_rate_radps"],
        "final_held_moment_request_nm": final["held_moment_request_nm"],
        "final_actual_moment_x_nm": final["actual_moment_x_nm"], **last_second_means(samples),
    }
    require(set(actual) == set(expected) | {"trajectory_csv"}, f"{case_name}: unexpected summary fields")
    require(Path(actual["trajectory_csv"]).resolve() == csv_path.resolve(), f"{case_name}: CSV path mismatch")
    for key, value in expected.items():
        if isinstance(value, str):
            require(actual[key] == value, f"{case_name}: summary {key} mismatch")
        else:
            observed = int(actual[key]) if isinstance(value, int) else float(actual[key])
            require(math.isfinite(observed) and abs(observed - value) <= 1e-12,
                    f"{case_name}: summary {key} disagrees with CSV/physics")
    return len(expected)


def write_reference(path, samples):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(samples)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--binary", type=Path, help="由本人/CTest 显式调用该 C++ 演示，保存三工况 CSV 与日志")
    source.add_argument("--csv-dir", type=Path, help="只读取该目录内三个固定工况 CSV，不调用 C++")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR, help="每次新建子目录的结果根目录")
    args = parser.parse_args()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    output_dir = args.output_dir.resolve() / f"run-{stamp}-{uuid4().hex[:8]}"
    output_dir.mkdir(parents=True, exist_ok=False)
    report = {
        "validation": "FAIL", "analysis_author": "Codex (G)",
        "cpp_execution_requested": args.binary is not None,
        "cpp_executable_invoked": False,
        "execution_provenance": "record actual caller and plugin logs separately",
        "full_ctest_result": "not_collected_by_this_script",
        "reference": "independent exact held-input propagation with feedback and clipping from reference state",
        "model": {"state_dimension": 2, "Jx_kg_m2": JX, "tau_m_s": TAU_S,
                  "Kp_nm_per_radps": KP, "moment_limit_nm": MOMENT_LIMIT_NM,
                  "integration_grid_s": DT_S, "control_period_s": CONTROL_INTERVAL * DT_S},
        "limits": {"max_rate_error_radps": RATE_LIMIT_RADPS,
                   "max_moment_error_nm": MOMENT_ERROR_LIMIT_NM,
                   "last_second_rate_error_radps": 1e-4, "last_second_mean_net_moment_nm": 1e-6},
        "cases": {},
    }
    try:
        if args.binary is not None:
            binary = args.binary.resolve(strict=True)
            require(binary.is_file(), "--binary must be a file")
            report.update({"binary": str(binary), "binary_sha256": sha256(binary)})
        for name in CASES:
            csv_path = (output_dir if args.binary is not None else args.csv_dir.resolve()) / f"{name}.csv"
            metrics = {"validation": "FAIL", "input_csv": str(csv_path)}
            report["cases"][name] = metrics
            try:
                stdout_path = output_dir / f"{name}.stdout.txt"
                if args.binary is not None:
                    try:
                        result = subprocess.run(
                            [str(binary), "--case", name, "--trajectory-csv", str(csv_path)],
                            capture_output=True, timeout=60, check=False,
                        )
                    except subprocess.TimeoutExpired as error:
                        report["cpp_executable_invoked"] = True
                        metrics["cpp_timed_out"] = True
                        stdout_path.write_bytes(error.stdout or b"")
                        (output_dir / f"{name}.stderr.txt").write_bytes(error.stderr or b"")
                        raise
                    report["cpp_executable_invoked"] = True
                    stdout_path.write_bytes(result.stdout)
                    (output_dir / f"{name}.stderr.txt").write_bytes(result.stderr)
                    metrics["cpp_exit_code"] = result.returncode
                    require(result.returncode == 0, f"{name}: C++ exited with {result.returncode}; see saved logs")
                else:
                    stdout_path = args.csv_dir.resolve() / f"{name}.stdout.txt"
                metrics["input_sha256"] = sha256(csv_path)
                samples = parse_csv(csv_path)
                reference = independent_reference(name)
                reference_path = output_dir / f"{name}.independent_reference.csv"
                write_reference(reference_path, reference)
                metrics["independent_reference_csv"] = str(reference_path)
                metrics["independent_reference_sha256"] = sha256(reference_path)
                checked = validate_samples(name, samples, reference)
                if stdout_path.is_file():
                    metrics["summary_fields_checked"] = validate_stdout(
                        stdout_path.read_text(encoding="utf-8-sig"), samples, name, csv_path)
                    metrics["summary_stdout"] = str(stdout_path)
                else:
                    metrics["summary_fields_checked"] = 0
                metrics.update(checked)
                errors = metrics["max_absolute_errors"]
                print(f"[PASS] {name} samples={len(samples)} control_updates=300 "
                      f"max_rate_error_radps={errors['true_rate_radps']:.12g} "
                      f"max_moment_error_nm={errors['actual_moment_x_nm']:.12g}")
            except (ValueError, OSError, OverflowError, subprocess.SubprocessError) as error:
                metrics["reason"] = str(error)
                print(f"[FAIL] {name}: {error}", file=sys.stderr)
        passed = all(metrics["validation"] == "PASS" for metrics in report["cases"].values())
        report["validation"] = "PASS" if passed else "FAIL"
        report["total_samples_checked"] = sum(metrics.get("samples", 0) for metrics in report["cases"].values())
    except (ValueError, OSError) as error:
        report["reason"] = str(error)
        print(f"[FAIL] local roll analysis: {error}", file=sys.stderr)
    report_path = output_dir / "local_roll_analysis.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"local_roll_csv_validation={report['validation']}")
    print(f"analysis_json={report_path}")
    print("Full CTest result and personal I/H/G evidence must be recorded separately.")
    return 0 if report["validation"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
