"""Run the Week13 C++ demos and compare with independent exact-ZOH feedback."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
import scipy
from scipy.linalg import expm, solve_discrete_are


def run_demo(binary, *options):
    result = subprocess.run(
        [str(binary.resolve()), *options], capture_output=True, text=True, check=True
    )
    fields = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
    if fields.get("validation") != "PASS":
        raise ValueError(result.stdout)
    return fields, result.stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)

    inertia, motor_tau = 0.04, 0.05
    control_period, integration_step = 0.02, 0.001
    limit = 0.1
    augmented = np.array([[0, 1 / inertia, 0], [0, -1 / motor_tau, 1 / motor_tau], [0, 0, 0]])
    transition = expm(control_period * augmented)
    ad, bd = transition[:2, :2], transition[:2, 2:]
    sx, su = np.diag([0.2, 0.04]), 0.04
    fn = np.linalg.solve(sx, ad @ sx)
    gn = np.linalg.solve(sx, bd * su)
    q = np.diag([1.0, 0.1])

    gains = {"p_legacy": np.array([0.08, 0.0])}
    designs = {}
    for name, weight in (("lqr_nominal", 1), ("lqr_effort4", 4)):
        r = np.array([[weight]])
        p = solve_discrete_are(fn, gn, q, r)
        kn = np.linalg.solve(r + gn.T @ p @ gn, gn.T @ p @ fn)
        gain = (su * kn @ np.linalg.inv(sx)).ravel()
        gains[name] = gain
        designs[name] = {"R": weight, "normalized_gain": kn.ravel().tolist()}
    gains["p_matched"] = np.array([gains["lqr_nominal"][0], 0.0])

    keys = ("time_s", "reference_rate_radps", "rate_radps", "actual_moment_nm", "raw_moment_nm", "held_moment_nm")
    tolerances = np.array([1e-12, 1e-12, 1e-8, 1e-8, 1e-8, 1e-8])
    model_fields, model_stdout = run_demo(args.binary, "--case", "zoh_one_interval", "--validate")
    ad_lines = model_stdout.splitlines()
    ad_row = ad_lines.index("discrete_a:") + 1
    cpp_ad = np.array([[float(value) for value in row.split()] for row in ad_lines[ad_row:ad_row + 2]])
    cpp_bd = np.array([float(value) for value in model_fields["discrete_b"].strip("[]").split()])
    ad_error = float(np.max(np.abs(cpp_ad - ad)))
    bd_error = float(np.max(np.abs(cpp_bd - bd[:, 0])))
    _, controller_stdout = run_demo(args.binary, "--case", "controller_sample", "--validate")
    (args.output_dir / "single_cases.txt").write_text(model_stdout + "\n" + controller_stdout, encoding="utf-8")

    cases = {}
    for name, gain in gains.items():
        path = args.output_dir / f"{name}.json"
        metrics, stdout = run_demo(args.binary, "--case", name, "--validate", "--report-json", str(path))
        (args.output_dir / f"{name}.txt").write_text(stdout, encoding="utf-8")
        payload = json.loads(path.read_text(encoding="utf-8"))
        samples = payload["samples"]
        if payload["case"] != name or len(samples) != 301:
            raise ValueError(f"{name}: incorrect case or number of samples")

        state = np.zeros(2)
        expected = []
        for k, row in enumerate(samples):
            updated = k < 300
            if row["step"] != k * 20 or row["control_updated"] is not updated:
                raise ValueError(f"{name}: incorrect integration index or update flag at sample {k}")
            reference = 0.2 if k >= 50 else 0.0
            if updated:
                raw = float(-gain @ (state - [reference, 0.0]))
                held = float(np.clip(raw, -limit, limit))
            expected.append([k * control_period, reference, *state, raw, held])
            if updated:
                state = ad @ state + bd[:, 0] * held

        actual = np.array([[row[key] for key in keys] for row in samples], dtype=float)
        expected = np.array(expected)
        error = np.max(np.abs(actual - expected), axis=0)
        cpp_gain = np.array([float(value) for value in metrics["physical_feedback_gain"].strip("[]").split()])
        gain_error = float(np.max(np.abs(cpp_gain - gain)))
        final_request_held = np.array_equal(actual[-1, -2:], actual[-2, -2:])
        passed = (
            np.isfinite(actual).all() and np.all(error <= tolerances)
            and gain_error <= 1e-10 and final_request_held
            and metrics["integration_steps"] == "6000" and metrics["state_samples"] == "6001"
            and metrics["control_updates"] == "300" and metrics["saturation_control_updates"] == "0"
        )
        poles = np.linalg.eigvals(ad - bd @ gain.reshape(1, 2))
        cases[name] = {
            "sample_count": len(samples),
            "physical_gain_reference": gain.tolist(),
            "physical_gain_max_abs_error": gain_error,
            "closed_loop_poles": [[float(pole.real), float(pole.imag)] for pole in poles],
            "design": designs.get(name),
            "max_abs_error": dict(zip(keys, error.tolist())),
            "final_request_held": bool(final_request_held),
            "cpp_summary": metrics,
            "cpp_report_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "passed": bool(passed),
        }
        print(f"{name}: passed={passed}, max_abs_error={error.tolist()}")

    passed = ad_error <= 1e-12 and bd_error <= 1e-12 and all(case["passed"] for case in cases.values())
    report = {
        "executor": "Codex (G), MinGW C++ execution and independent SciPy comparison",
        "binary_sha256": hashlib.sha256(args.binary.read_bytes()).hexdigest(),
        "numpy_version": np.__version__,
        "scipy_version": scipy.__version__,
        "parameters": {"inertia_kg_m2": inertia, "motor_tau_s": motor_tau, "control_period_s": control_period,
                       "integration_step_s": integration_step, "limit_nm": limit},
        "reference_Ad": ad.tolist(), "reference_Bd": bd.tolist(),
        "Ad_max_abs_error": ad_error, "Bd_max_abs_error": bd_error,
        "state_scales": sx.diagonal().tolist(), "input_scale": su, "Q": q.tolist(),
        "trajectory_tolerances": dict(zip(keys, tolerances.tolist())),
        "cases": cases,
        "passed": passed,
    }
    (args.output_dir / "comparison.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
