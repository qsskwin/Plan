"""G: input-only analytic checks for Week11's two symmetric open-loop cases.

Reads an existing C++ CSV. Never builds or executes C++, and does not implement
the later general 22-state numerical reference or closed-loop validation.
"""

import argparse
import csv
import hashlib
import io
import json
import math
from datetime import datetime, timezone
from decimal import Decimal, localcontext
from pathlib import Path
from uuid import uuid4

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


CASES = ("hover_hold", "zero_speed_startup")
PARAMETERS = {
    "dt_s": 0.001, "mass_kg": 1.5,
    "inertia_x_kg_m2": 0.04, "inertia_y_kg_m2": 0.03,
    "inertia_z_kg_m2": 0.04, "gravity_mps2": 9.80665,
    "tau_m_s": 0.05, "arm_length_m": 0.2,
    "k_f_n_per_radps_squared": 1e-5,
    "k_q_nm_per_radps_squared": 2e-7, "max_command_radps": 1000.0,
}
STATE_COLUMNS = (
    "p_n_m p_e_m p_d_m v_n_mps v_e_mps v_d_mps q_w q_x q_y q_z "
    "omega_x_radps omega_y_radps omega_z_radps "
    "rotor_1_radps rotor_2_radps rotor_3_radps rotor_4_radps"
).split()
WRENCH_SUFFIXES = "thrust_n mx_nm my_nm mz_nm".split()
HEADER = ["case_name", "time_s", *PARAMETERS, *STATE_COLUMNS]
HEADER += [f"command_{i}_radps" for i in range(1, 5)]
HEADER += [f"{kind}_{suffix}" for kind in ("request", "static", "actual")
           for suffix in WRENCH_SUFFIXES]
HEADER += [f"{kind}_f{i}_n" for kind in ("raw", "limited") for i in range(1, 5)]
HEADER += ["allocation_feasible"]
HEADER += [f"{kind}_{suffix}" for kind in ("allocation", "lag")
           for suffix in ("thrust_residual_n", "mx_residual_nm", "my_residual_nm", "mz_residual_nm")]
HEADER += ("raw_quaternion_norm_error quaternion_norm_error reference_rate_radps "
           "raw_roll_moment_request_nm limited_roll_moment_request_nm "
           "control_updated num_control_updates").split()
NUMERIC_COLUMNS = HEADER[1:]
G, TAU = PARAMETERS["gravity_mps2"], PARAMETERS["tau_m_s"]
MG = PARAMETERS["mass_kg"] * G
HOVER_SPEED = math.sqrt(MG / (4 * PARAMETERS["k_f_n_per_radps_squared"]))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_trajectory(payload):
    reader = csv.reader(io.StringIO(payload.decode("utf-8-sig"), newline=""))
    require(next(reader, None) == HEADER, "CSV must match the dedicated 70-column schema")
    names, values = [], []
    for line, row in enumerate(reader, start=2):
        require(len(row) == len(HEADER), f"line {line}: wrong field count")
        names.append(row[0])
        values.append([float(value) for value in row[1:]])
    expected_names = [name for name in CASES for _ in range(2001)]
    require(names == expected_names, "expected two ordered cases with 2001 rows each")
    matrix = np.asarray(values, dtype=float)
    require(np.isfinite(matrix).all(), "CSV contains nonfinite numeric data")
    return {name: {column: matrix[i * 2001:(i + 1) * 2001, j].copy()
                   for j, column in enumerate(NUMERIC_COLUMNS)}
            for i, name in enumerate(CASES)}


def columns(data, names):
    return np.column_stack([data[name] for name in names])


def analytic_reference(name, time):
    """Expected commands come from the planned mg and kF, never logged commands."""
    state = np.zeros((len(time), 17))
    state[:, 6] = 1.0
    thrust = np.full(len(time), MG)
    acceleration = np.zeros(len(time))
    if name == "hover_hold":
        state[:, 13:] = HOVER_SPEED
    else:
        one_minus_e = -np.expm1(-time / TAU)
        one_minus_e2 = -np.expm1(-2 * time / TAU)
        state[:, 13:] = (HOVER_SPEED * one_minus_e)[:, None]
        thrust = MG * one_minus_e**2
        acceleration = G * (2 * np.exp(-time / TAU) - np.exp(-2 * time / TAU))
        state[:, 5] = G * TAU * (2 * one_minus_e - 0.5 * one_minus_e2)
        state[:, 2] = G * TAU * (1.5 * time - 2 * TAU * one_minus_e
                                + 0.25 * TAU * one_minus_e2)
    return {"state": state, "thrust_n": thrust, "down_acceleration_mps2": acceleration}


def rotation_matrices(quaternions):
    # A separate norm check rejects invalid quaternions before this conversion.
    q = quaternions / np.linalg.norm(quaternions, axis=1)[:, None]
    w, x, y, z = q.T
    return np.stack((1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y),
                     2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x),
                     2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y)),
                    axis=1).reshape(-1, 3, 3)


def verify(groups):
    require(tuple(groups) == CASES, "unsupported cases or case order")
    checks, references, summaries = [], {}, {}

    def check(case, name, error, limit, unit):
        error = np.abs(np.asarray(error))
        require(np.isfinite(error).all() and error.size > 0, f"{case}/{name}: invalid error")
        location = np.unravel_index(int(np.argmax(error)), error.shape)
        checks.append({"case": case, "check": name, "max_error": float(error[location]),
                       "limit": limit, "unit": unit, "row_index": int(location[0]),
                       "time_s": float(groups[case]["time_s"][location[0]]),
                       "component_index": int(location[1]) if len(location) > 1 else None,
                       "pass": bool(error[location] <= limit)})

    for name, data in groups.items():
        require(set(data) == set(NUMERIC_COLUMNS), f"{name}: wrong fields")
        require(all(value.shape == (2001,) and np.isfinite(value).all()
                    for value in data.values()), f"{name}: wrong sample count or nonfinite values")
        time = data["time_s"]
        require(np.max(np.abs(time - np.arange(2001) * 0.001)) <= 1e-14,
                f"{name}: invalid time grid")
        for field, expected in PARAMETERS.items():
            require(np.all(np.abs(data[field] - expected) <= 1e-14 * max(abs(expected), 1e-10)),
                    f"{name}: unexpected parameter {field}")
        state = columns(data, STATE_COLUMNS)
        command = columns(data, [f"command_{i}_radps" for i in range(1, 5)])
        require(np.all(state[:, 13:] >= 0), f"{name}: negative actual speed")
        require(np.all((command >= 0) & (command <= 1000)), f"{name}: command out of bounds")
        for field in ("reference_rate_radps", "raw_roll_moment_request_nm",
                      "limited_roll_moment_request_nm", "control_updated", "num_control_updates"):
            require(np.all(data[field] == 0), f"{name}: unexpected open-loop field {field}")
        require(np.all(data["allocation_feasible"] == 1), f"{name}: unexpected infeasible allocation")
        require(np.all(data["raw_quaternion_norm_error"] >= 0), f"{name}: negative raw norm error")
        q_norm_error = np.abs(np.linalg.norm(state[:, 6:10], axis=1) - 1)
        require(np.max(q_norm_error) <= 1e-12, f"{name}: invalid quaternion norm")
        reference = analytic_reference(name, time)
        references[name] = reference
        expected = reference["state"]
        check(name, "actual_rotor_speed_vs_analytic", state[:, 13:] - expected[:, 13:], 1e-6, "rad/s")
        check(name, "position_vs_analytic", state[:, :3] - expected[:, :3], 1e-6, "m")
        check(name, "velocity_vs_analytic", state[:, 3:6] - expected[:, 3:6], 1e-6, "m/s")
        check(name, "body_rate_vs_analytic", state[:, 10:13], 1e-7, "rad/s")
        rotations = rotation_matrices(state[:, 6:10])
        check(name, "rotation_vs_identity", np.linalg.norm(rotations - np.eye(3), axis=(1, 2)), 1e-7, "Frobenius")
        check(name, "quaternion_norm", q_norm_error, 1e-12, "1")
        check(name, "logged_quaternion_norm_error", data["quaternion_norm_error"] - q_norm_error, 1e-14, "1")
        check(name, "held_command_vs_planned_hover", command - HOVER_SPEED, 1e-10, "rad/s")
        # 1e-7 N is an explicitly chosen auxiliary force-trajectory threshold.
        check(name, "actual_thrust_vs_analytic", data["actual_thrust_n"] - reference["thrust_n"], 1e-7, "N")
        check(name, "actual_moment_vs_zero", columns(data, [f"actual_m{axis}_nm" for axis in "xyz"]), 1e-10, "N m")
        wrench = {kind: columns(data, [f"{kind}_{suffix}" for suffix in WRENCH_SUFFIXES])
                  for kind in ("request", "static", "actual")}
        for kind in ("request", "static"):
            check(name, f"{kind}_thrust_vs_planned", wrench[kind][:, 0] - MG, 1e-10, "N")
            check(name, f"{kind}_moments_vs_zero", wrench[kind][:, 1:], 1e-10, "N m")
        for kind in ("raw", "limited"):
            check(name, f"{kind}_rotor_thrust_vs_symmetric_allocation",
                  columns(data, [f"{kind}_f{i}_n" for i in range(1, 5)]) - MG/4, 1e-10, "N")
        # Independent geometry mapping, separate from the analytic time response.
        squared_speed = state[:, 13:]**2
        force = 1e-5 * squared_speed
        a = 0.2 / math.sqrt(2)
        mapped = np.column_stack((force.sum(axis=1),
                                 a * (-force[:, 0] - force[:, 1] + force[:, 2] + force[:, 3]),
                                 a * (force[:, 0] - force[:, 1] - force[:, 2] + force[:, 3]),
                                 2e-7 * (squared_speed[:, 0] - squared_speed[:, 1]
                                         + squared_speed[:, 2] - squared_speed[:, 3])))
        check(name, "actual_thrust_mapping", wrench["actual"][:, 0] - mapped[:, 0], 1e-10, "N")
        check(name, "actual_moment_mapping", wrench["actual"][:, 1:] - mapped[:, 1:], 1e-10, "N m")
        for kind, difference in (("allocation", wrench["request"] - wrench["static"]),
                                 ("lag", wrench["static"] - wrench["actual"])):
            check(name, f"{kind}_thrust_residual", data[f"{kind}_thrust_residual_n"] - difference[:, 0], 1e-10, "N")
            check(name, f"{kind}_moment_residual", columns(data, [f"{kind}_m{axis}_residual_nm" for axis in "xyz"])
                  - difference[:, 1:], 1e-10, "N m")
        if name == "hover_hold":
            check(name, "hover_position_drift", state[:, :3] - state[0, :3], 1e-10, "m")
            check(name, "hover_velocity", state[:, 3:6], 1e-10, "m/s")
        actual_acceleration = G - wrench["actual"][:, 0] / 1.5
        check(name, "force_derived_down_acceleration_vs_analytic",
              actual_acceleration - reference["down_acceleration_mps2"], 1e-7, "m/s^2")
        # Acceleration is reconstructed from logged force, not a measured CSV column.
        summaries[name] = {
            "samples": len(time), "final_time_s": float(time[-1]),
            "final_down_position_m": float(state[-1, 2]),
            "analytic_final_down_position_m": float(expected[-1, 2]),
            "final_down_velocity_mps": float(state[-1, 5]),
            "analytic_final_down_velocity_mps": float(expected[-1, 5]),
            "initial_force_derived_down_acceleration_mps2": float(actual_acceleration[0]),
            "final_actual_thrust_n": float(wrench["actual"][-1, 0]),
        }
    return {"pass": all(item["pass"] for item in checks), "checks": checks,
            "cases": summaries}, references


def reference_precision_check(time, reference):
    """Check every analytic sample against 50-digit arithmetic, not an ODE solver."""
    high_precision = []
    with localcontext() as context:
        context.prec = 50
        g, tau, mass, kf = map(Decimal, ("9.80665", "0.05", "1.5", "0.00001"))
        speed = (mass * g / (4 * kf)).sqrt()
        for value in time:
            t = Decimal(str(float(value)))
            e, e2 = (-t/tau).exp(), (-2*t/tau).exp()
            high_precision.append([float(speed * (1-e)), float(mass*g*(1-e)**2),
                                   float(g*tau*(2*(1-e)-(1-e2)/2)),
                                   float(g*tau*(Decimal("1.5")*t - 2*tau*(1-e) + tau*(1-e2)/4))])
    actual = np.column_stack((reference["state"][:, 13], reference["thrust_n"],
                              reference["state"][:, 5], reference["state"][:, 2]))
    maxima = np.max(np.abs(actual - np.asarray(high_precision)), axis=0)
    limits = np.asarray([1e-8, 1e-9, 1e-8, 1e-8])
    return {"method": "closed forms vs Decimal precision=50 at all 2001 saved timestamps",
            "fields": ["rotor_speed_radps", "thrust_n", "down_velocity_mps", "down_position_m"],
            "max_abs_errors": maxima.tolist(), "limits": limits.tolist(),
            "pass": bool(np.all(maxima <= limits))}


def analyzer_guard_checks(groups):
    results = []
    for label, field, index, delta in (
            ("wrong_actual_speed", "rotor_1_radps", 50, 0.001),
            ("static_thrust_used_as_actual_at_start", "actual_thrust_n", 0, MG),
            ("wrong_down_velocity_sign", "v_d_mps", 2000, -2*groups[CASES[1]]["v_d_mps"][-1]),
            ("shifted_timestamp", "time_s", 50, 0.001),
            ("wrong_held_command", "command_1_radps", 0, 1.0)):
        mutated = {case: {key: value.copy() for key, value in data.items()}
                   for case, data in groups.items()}
        mutated[CASES[1]][field][index] += delta
        try:
            result, _ = verify(mutated)
            rejected = not result["pass"]
        except ValueError:
            rejected = True
        results.append({"in_memory_mutation": label, "rejected": rejected})
    flipped = {case: {key: (-value if key in ("q_w", "q_x", "q_y", "q_z") else value.copy())
                      for key, value in data.items()} for case, data in groups.items()}
    result, _ = verify(flipped)
    results.append({"in_memory_mutation": "q_sign_flip_same_orientation", "accepted": result["pass"]})
    return {"purpose": "check analyzer sensitivity and q/-q invariance; not C++ tests",
            "checks": results,
            "pass": all(item.get("rejected", item.get("accepted", False)) for item in results)}


def save_artifacts(output, payload, groups, references, report):
    (output / "input_trajectory.csv").write_bytes(payload)
    (output / "analyzer_snapshot.py").write_bytes(Path(__file__).read_bytes())
    with (output / "analytic_reference.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["case_name", "time_s", *STATE_COLUMNS, "thrust_n", "down_acceleration_mps2"])
        for name in CASES:
            ref = references[name]
            for i, time in enumerate(groups[name]["time_s"]):
                writer.writerow([name, time, *ref["state"][i], ref["thrust_n"][i], ref["down_acceleration_mps2"][i]])
    (output / "verification.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    for name, color in zip(CASES, ("#3072ad", "#c66422")):
        data, ref = groups[name], references[name]
        for axis, actual, expected in (
                (axes[0, 0], data["rotor_1_radps"], ref["state"][:, 13]),
                (axes[0, 1], data["actual_thrust_n"], ref["thrust_n"]),
                (axes[1, 0], data["v_d_mps"], ref["state"][:, 5]),
                (axes[1, 1], data["p_d_m"], ref["state"][:, 2])):
            axis.plot(data["time_s"], actual, color=color, label=name + " C++", linewidth=2)
            axis.plot(data["time_s"], expected, color=color, linestyle="--", linewidth=1,
                      marker="o", markersize=3, markevery=100, markerfacecolor="white",
                      label=name + " analytic")
    labels = (("Rotor 1 actual speed (all four equal)", "rad/s"),
              ("Actual total thrust", "N"), ("Down velocity", "m/s"), ("Down position", "m"))
    for axis, (title, unit) in zip(axes.flat, labels):
        axis.set(title=title, xlabel="Time (s)", ylabel=unit)
        axis.grid(alpha=0.25)
    axes[0, 0].set_xlim(0, 0.3)
    axes[0, 1].set_xlim(0, 0.3)
    axes[0, 1].axhline(MG, color="gray", linewidth=0.8, linestyle=":")
    axes[1, 0].axhline(1.5*G*TAU, color="gray", linewidth=0.8, linestyle=":")
    axes[1, 0].text(0.65, 0.65, "limit = 0.73549875 m/s", fontsize=9)
    axes[1, 1].legend(fontsize=8, loc="upper left")
    fig.suptitle("Week11 symmetric open-loop cases: positive Down; fixed hover command")
    fig.savefig(output / "analytic_comparison.png", dpi=180)
    fig.savefig(output / "analytic_comparison.svg")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory_csv", type=Path)
    parser.add_argument("--output-root", type=Path)
    args = parser.parse_args()
    source = args.trajectory_csv.resolve(strict=True)
    payload = source.read_bytes()
    groups = read_trajectory(payload)
    verification, references = verify(groups)
    precision = reference_precision_check(groups[CASES[1]]["time_s"], references[CASES[1]])
    guards = analyzer_guard_checks(groups)
    output_root = args.output_root or Path(__file__).resolve().parents[1] / "docs/week11/actuated_analysis"
    output_root.mkdir(parents=True, exist_ok=True)
    output = output_root / (datetime.now(timezone.utc).strftime("run-%Y%m%dT%H%M%SZ-") + uuid4().hex[:8])
    output.mkdir(exist_ok=False)
    report = {
        "executor": "Codex Python offline analysis (G)",
        "cpp_execution": "user-supplied run; no C++/CMake/CTest executed by this analyzer",
        "scope": "two symmetric open-loop cases only; analytic full-trajectory checks",
        "not_covered": "general 22-state DOP853 reference, roll step, closed loop, full CTest, real hardware",
        "source_csv": str(source), "source_bytes": len(payload),
        "source_sha256": hashlib.sha256(payload).hexdigest(),
        "analyzer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "columns": len(HEADER), "total_samples": 4002,
        "reference_precision_check": precision, "analyzer_guard_checks": guards,
        **verification,
    }
    report["pass"] = verification["pass"] and precision["pass"] and guards["pass"]
    save_artifacts(output, payload, groups, references, report)
    require(source.read_bytes() == payload, "source CSV changed during analysis")
    print(json.dumps({"pass": report["pass"], "output_directory": str(output),
                      "case_summaries": verification["cases"],
                      "failed_checks": [item for item in verification["checks"] if not item["pass"]]}, indent=2))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
