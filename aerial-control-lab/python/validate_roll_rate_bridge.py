"""Week 15 independent single-axis analytic reference, provided by Codex (G)."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys


MASS_KG = 1.5
GRAVITY_MPS2 = 9.80665
INERTIA_KGM2 = 0.04
MOTOR_TIME_CONSTANT_S = 0.05
ARM_M = 0.2 / math.sqrt(2)
THRUST_COEFFICIENT = 1e-5
STEP_S = 0.001
CONTROL_STEPS = 20
CONTROL_PERIOD_S = STEP_S * CONTROL_STEPS
CONTROL_COUNT = 150
MOMENT_LIMIT_NM = 0.1
RECOVERY_BAND_RADPS = 0.005


def exact_rotor_interval(speed, target, duration_s):
    """Return final speed and the exact time integral of speed squared."""
    difference = speed - target
    decay = math.exp(-duration_s / MOTOR_TIME_CONSTANT_S)
    squared_speed_integral = (
        target**2 * duration_s
        + 2 * target * difference * MOTOR_TIME_CONSTANT_S * (1 - decay)
        + difference**2 * MOTOR_TIME_CONSTANT_S / 2 * (1 - decay**2)
    )
    return target + difference * decay, squared_speed_integral


def independent_reference(case_name):
    """Compute requests from the reference's own state, then integrate motors exactly.

    Symmetric rotor pairs produce pure roll with zero pitch/yaw rates for this
    fixed initial condition. Jx * roll_acceleration therefore equals roll moment.
    """
    hover_thrust_n = MASS_KG * GRAVITY_MPS2 / 4
    right = left = math.sqrt(hover_thrust_n / THRUST_COEFFICIENT)
    rate = integral = 0.0
    samples, states = [], []
    controller_limits = allocation_clips = 0

    for control in range(CONTROL_COUNT):
        step = control * CONTROL_STEPS
        reference = 0.1 if 500 <= step < 1500 else 0.0
        moment = 2 * ARM_M * THRUST_COEFFICIENT * (left**2 - right**2)
        error = reference - rate
        if case_name == "pi":
            raw = 0.24 * error + integral
        else:
            raw = 0.18971815698197847 * error - 0.24795732884363408 * moment
        limited = max(-MOMENT_LIMIT_NM, min(MOMENT_LIMIT_NM, raw))

        # Solve the symmetric single-axis allocation independently of C++ LU.
        right_thrust = hover_thrust_n - limited / (4 * ARM_M)
        left_thrust = hover_thrust_n + limited / (4 * ARM_M)
        thrust_limit_n = THRUST_COEFFICIENT * 1000**2
        limited_right = max(0.0, min(thrust_limit_n, right_thrust))
        limited_left = max(0.0, min(thrust_limit_n, left_thrust))
        target_right = math.sqrt(limited_right / THRUST_COEFFICIENT)
        target_left = math.sqrt(limited_left / THRUST_COEFFICIENT)
        static_moment = 2 * ARM_M * (limited_left - limited_right)
        controller_limits += raw != limited
        allocation_clips += (right_thrust != limited_right or left_thrust != limited_left)
        samples.append({
            "step": step, "time_s": step * STEP_S, "reference_radps": reference,
            "roll_rate_radps": rate, "actual_roll_moment_nm": moment,
            "actual_rotor_speeds_radps": [right, right, left, left],
            "raw_request_nm": raw, "limited_request_nm": limited,
            "static_roll_moment_nm": static_moment,
        })

        if case_name == "pi":
            increment = 0.12 * error * CONTROL_PERIOD_S
            gap = raw - static_moment
            freeze = (gap > 1e-10 and increment > 0) or (gap < -1e-10 and increment < 0)
            if not freeze:
                integral = max(-0.5, min(0.5, integral + increment))

        for substep in range(CONTROL_STEPS):
            _, right_integral = exact_rotor_interval(right, target_right, substep * STEP_S)
            _, left_integral = exact_rotor_interval(left, target_left, substep * STEP_S)
            instantaneous_rate = rate + (
                2 * ARM_M * THRUST_COEFFICIENT / INERTIA_KGM2
                * (left_integral - right_integral)
            )
            states.append(instantaneous_rate)

        right, right_integral = exact_rotor_interval(right, target_right, CONTROL_PERIOD_S)
        left, left_integral = exact_rotor_interval(left, target_left, CONTROL_PERIOD_S)
        rate += 2 * ARM_M * THRUST_COEFFICIENT / INERTIA_KGM2 * (left_integral - right_integral)

    states.append(rate)
    samples.append({
        "step": 3000, "time_s": 3.0, "reference_radps": 0.0,
        "roll_rate_radps": rate,
        "actual_roll_moment_nm": 2 * ARM_M * THRUST_COEFFICIENT * (left**2 - right**2),
        "actual_rotor_speeds_radps": [right, right, left, left],
    })
    last_outside = max(
        (step for step in range(1500, 3001) if abs(states[step]) > RECOVERY_BAND_RADPS),
        default=1499,
    )
    metrics = {
        "integration_steps": 3000, "state_count": len(states), "control_updates": CONTROL_COUNT,
        "first_pulse_actual_nm": samples[25]["actual_roll_moment_nm"],
        "first_pulse_raw_nm": samples[25]["raw_request_nm"],
        "first_pulse_limited_nm": samples[25]["limited_request_nm"],
        "first_pulse_static_nm": samples[25]["static_roll_moment_nm"],
        "next_actual_nm": samples[26]["actual_roll_moment_nm"],
        "pulse_rmse_radps": math.sqrt(sum((0.1-s["roll_rate_radps"])**2 for s in samples[25:75]) / 50),
        "overshoot_radps": max(0.0, max(states[500:1500]) - 0.1),
        "recovery_s": (last_outside + 1 - 1500) * STEP_S if last_outside < 3000 else None,
        "final_roll_rate_radps": rate,
        "final_window_peak_radps": max(abs(value) for value in states[2800:]),
        "raw_request_peak_nm": max(abs(s["raw_request_nm"]) for s in samples[:-1]),
        "request_square_integral_nm2_s": sum(s["limited_request_nm"]**2 * CONTROL_PERIOD_S for s in samples[:-1]),
        "controller_limits": controller_limits, "allocation_clips": allocation_clips,
    }
    return samples, metrics


def compare_case(run, summary):
    case_name = run["case"]
    reference, reference_metrics = independent_reference(case_name)
    observed = run["samples"]
    if len(observed) != len(reference):
        raise ValueError(f"{case_name}: expected 151 grid samples")
    limits = {
        "roll_rate_radps": 1e-7, "actual_roll_moment_nm": 1e-7,
        "actual_rotor_speeds_radps": 1e-6,
        "raw_request_nm": 1e-7, "limited_request_nm": 1e-7, "static_roll_moment_nm": 1e-7,
    }
    errors = dict.fromkeys(limits, 0.0)
    for actual, expected in zip(observed, reference, strict=True):
        if (actual["step"], actual["time_s"], actual["reference_radps"]) != (
            expected["step"], expected["time_s"], expected["reference_radps"]
        ):
            raise ValueError(f"{case_name}: control grid or reference mismatch")
        if actual.keys() != expected.keys():
            raise ValueError(f"{case_name}: unexpected fields or terminal control update")
        for field, limit in limits.items():
            if field not in expected:
                continue
            actual_values = actual[field] if isinstance(actual[field], list) else [actual[field]]
            expected_values = expected[field] if isinstance(expected[field], list) else [expected[field]]
            for a, b in zip(actual_values, expected_values, strict=True):
                if not math.isfinite(a) or abs(a - b) > limit:
                    raise ValueError(f"{case_name}: {field} mismatch at step {actual['step']}")
                errors[field] = max(errors[field], abs(a - b))

    metric_errors = {}
    for field, expected in reference_metrics.items():
        actual = float(summary[field])
        if expected is None or not math.isfinite(actual) or abs(actual - expected) > 1e-8:
            raise ValueError(f"{case_name}: summary {field} mismatch")
        metric_errors[field] = abs(actual - expected)
    return {
        "case": case_name, "passed": True, "samples_compared": len(observed),
        "maximum_absolute_errors": errors, "error_limits": limits,
        "cpp_metrics": {key: float(value) for key, value in summary.items() if key != "case"},
        "reference_metrics": reference_metrics, "metric_absolute_errors": metric_errors,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--report-json", type=Path, required=True)
    args = parser.parse_args()
    binary = args.binary.resolve()
    samples = json.loads(subprocess.check_output(
        [str(binary), "--validate", "--report-json"], text=True,
    ))
    summaries = subprocess.check_output([str(binary), "--validate"], text=True)
    by_case = {}
    for line in summaries.splitlines():
        fields = dict(item.split("=", 1) for item in line.split())
        by_case[fields["case"]] = fields
    if [run["case"] for run in samples] != ["pi", "lqr"] or set(by_case) != {"pi", "lqr"}:
        raise ValueError("expected both pi and lqr cases")
    results = [compare_case(run, by_case[run["case"]]) for run in samples]

    project = Path(__file__).resolve().parents[1]
    sources = [Path(__file__).resolve(), project / "CMakeLists.txt"]
    sources += sorted((project / "cpp/src").glob("*.cpp"))
    sources += sorted((project / "cpp/New_apps/src").glob("*.cpp"))
    sources += [project / "cpp/New_apps/apps/roll_rate_bridge_demo.cpp"]
    report = {
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "executor": "Codex (G)", "python": sys.version, "binary": str(binary),
        "reference": "independent symmetric allocation and exact rotor response; requests from reference state",
        "parameters": {
            "mass_kg": MASS_KG, "gravity_mps2": GRAVITY_MPS2, "inertia_x_kg_m2": INERTIA_KGM2,
            "motor_time_constant_s": MOTOR_TIME_CONSTANT_S, "arm_length_m": 0.2,
            "thrust_coefficient": THRUST_COEFFICIENT, "integration_step_s": STEP_S,
            "control_period_s": CONTROL_PERIOD_S, "duration_s": 3.0,
            "pulse_interval_s": [0.5, 1.5], "pulse_rate_radps": 0.1,
            "pi_kp": 0.24, "pi_ki": 0.12, "lqr_gain": [0.18971815698197847, 0.24795732884363408],
            "request_limit_nm": MOMENT_LIMIT_NM, "rotor_speed_limit_radps": 1000.0,
        },
        "source_sha256": {
            str(path.relative_to(project)): hashlib.sha256(path.read_bytes()).hexdigest() for path in sources
        },
        "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
        "passed": True, "cases": results,
    }
    args.report_json.parent.mkdir(parents=True, exist_ok=True)
    args.report_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for result in results:
        print(result["case"], "PASS", result["maximum_absolute_errors"])
    print(f"Saved validation to {args.report_json}")


if __name__ == "__main__":
    main()
