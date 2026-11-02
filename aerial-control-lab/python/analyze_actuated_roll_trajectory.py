"""G: read-only verification of the three Week11 open-loop CSV cases.

The symmetric cases retain their existing analytic checks. The fixed-roll case
uses an independent 22-element rotation-matrix DOP853 reference, with commands
derived from the planned request rather than copied from the C++ log.
--self-check exercises only the reference/checker, never C++ or CMake/CTest.
"""

import argparse
import csv
import hashlib
import io
import json
import math
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

import numpy as np
import scipy
from scipy.integrate import solve_ivp

import analyze_actuated_open_loop_trajectory as symmetric


ROLL_CASE = "open_loop_roll"
CASES = (*symmetric.CASES, ROLL_CASE)
TIME = np.arange(2001) * 0.001
MASS, GRAVITY, TAU = 1.5, 9.80665, 0.05
KF, KQ = 1e-5, 2e-7
MG, MX = MASS * GRAVITY, 0.04
HOVER_SPEED = math.sqrt(MG / (4 * KF))
ARM = 0.2 / math.sqrt(2)
INERTIA = np.array([0.04, 0.03, 0.04])
POSITIONS = np.array([[ARM, ARM, 0], [-ARM, ARM, 0],
                      [-ARM, -ARM, 0], [ARM, -ARM, 0]])
REACTION_SIGNS = np.array([1, -1, 1, -1])
# Independent symmetric allocation for the planned pure-roll request.
TARGET_THRUST = MG / 4 + MX / (4 * ARM) * np.array([-1, -1, 1, 1])
COMMAND = np.sqrt(TARGET_THRUST / KF)
REQUEST = np.array([MG, MX, 0, 0])
REFERENCE_SETTINGS = {"rtol": 1e-11, "atol": 1e-13, "max_step": 0.002}
STRICT_SETTINGS = {"rtol": 1e-12, "atol": 1e-14, "max_step": 0.001}
require = symmetric.require
columns = symmetric.columns


def geometry_wrench(speed):
    """r cross F plus body reaction torque; no production allocation matrix."""
    squared = np.asarray(speed)**2
    forces = np.zeros((*squared.shape, 3))
    forces[..., 2] = -KF * squared
    moments = np.cross(POSITIONS, forces).sum(axis=-2)
    moments[..., 2] += KQ * np.sum(squared * REACTION_SIGNS, axis=-1)
    return np.concatenate(((KF * squared.sum(axis=-1))[..., None], moments), axis=-1)


def reference_derivative(_time, state):
    rotation = state[6:15].reshape(3, 3)
    wx, wy, wz = state[15:18]
    speed = state[18:22]
    thrust, mx, my, mz = geometry_wrench(speed)
    jx, jy, jz = INERTIA
    acceleration = np.array([0.0, 0.0, GRAVITY]) - thrust / MASS * rotation[:, 2]
    angular_acceleration = np.array([
        (mx - (jz - jy) * wy * wz) / jx,
        (my - (jx - jz) * wz * wx) / jy,
        (mz - (jy - jx) * wx * wy) / jz,
    ])
    skew_rate = np.array([[0.0, -wz, wy], [wz, 0.0, -wx], [-wy, wx, 0.0]])
    return np.concatenate((state[3:6], acceleration, (rotation @ skew_rate).ravel(),
                           angular_acceleration, (COMMAND - speed) / TAU))


def solve_reference(time, strict=False):
    initial = np.zeros(22)
    initial[6:15] = np.eye(3).ravel()
    initial[18:] = HOVER_SPEED
    solution = solve_ivp(reference_derivative, (0.0, 2.0), initial,
                         method="DOP853", t_eval=time,
                         **(STRICT_SETTINGS if strict else REFERENCE_SETTINGS))
    require(solution.success and solution.y.shape == (22, len(time)),
            "independent reference integration failed")
    require(np.isfinite(solution.y).all(), "nonfinite independent reference")
    return solution.y.T


def closed_roll_reference(time):
    """Exact motors, roll rate and roll attitude for this symmetric open loop."""
    difference = HOVER_SPEED - COMMAND
    speed = COMMAND + np.exp(-time[:, None] / TAU) * difference
    weights = -KF * POSITIONS[:, 1]
    constant = weights @ COMMAND**2
    first = weights @ (2 * COMMAND * difference)
    second = weights @ difference**2
    one_minus_e = -np.expm1(-time / TAU)
    one_minus_e2 = -np.expm1(-2 * time / TAU)
    rate = (constant*time + first*TAU*one_minus_e
            + second*TAU/2*one_minus_e2) / INERTIA[0]
    angle = (constant*time**2/2 + first*TAU*(time - TAU*one_minus_e)
             + second*TAU/2*(time - TAU/2*one_minus_e2)) / INERTIA[0]
    rotation = np.zeros((len(time), 3, 3))
    rotation[:, 0, 0] = 1
    rotation[:, 1, 1] = rotation[:, 2, 2] = np.cos(angle)
    rotation[:, 1, 2] = -np.sin(angle)
    rotation[:, 2, 1] = np.sin(angle)
    return speed, rate, angle, rotation


def error_record(name, error, limit, unit, time):
    absolute = np.abs(np.asarray(error))
    require(absolute.size > 0 and np.isfinite(absolute).all(), name + ": invalid error")
    index = np.unravel_index(int(np.argmax(absolute)), absolute.shape)
    return {"check": name, "max_error": float(absolute[index]), "limit": limit,
            "unit": unit, "row_index": int(index[0]), "time_s": float(time[index[0]]),
            "component_index": list(map(int, index[1:])),
            "pass": bool(absolute[index] <= limit)}


def reference_precision_check(reference, strict, time):
    checks = []

    def check(name, error, limit, unit):
        checks.append(error_record(name, error, limit, unit, time))

    # At least ten times tighter than the corresponding C++ trajectory limits.
    for label, indices, limit, unit in (
            ("position", slice(0, 3), 1e-7, "m"),
            ("velocity", slice(3, 6), 1e-7, "m/s"),
            ("angular_rate", slice(15, 18), 1e-8, "rad/s"),
            ("rotor_speed", slice(18, 22), 1e-7, "rad/s")):
        check("base_vs_strict_" + label, reference[:, indices] - strict[:, indices], limit, unit)
    rotations = reference[:, 6:15].reshape(-1, 3, 3)
    strict_rotations = strict[:, 6:15].reshape(-1, 3, 3)
    check("base_vs_strict_rotation", np.linalg.norm(rotations - strict_rotations, axis=(1, 2)),
          1e-8, "Frobenius")
    for label, matrices in (("base", rotations), ("strict", strict_rotations)):
        check(label + "_orthogonality",
              np.linalg.norm(matrices.transpose(0, 2, 1) @ matrices - np.eye(3), axis=(1, 2)),
              1e-10, "Frobenius")
        check(label + "_determinant", np.linalg.det(matrices) - 1, 1e-10, "1")
    speed, rate, _angle, exact_rotation = closed_roll_reference(time)
    check("motor_vs_closed_form", reference[:, 18:22] - speed, 1e-7, "rad/s")
    check("roll_rate_vs_closed_form", reference[:, 15] - rate, 1e-8, "rad/s")
    check("rotation_vs_closed_form", np.linalg.norm(rotations - exact_rotation, axis=(1, 2)),
          1e-8, "Frobenius")
    return {"method": "22-element DOP853 base/strict plus exact pure-roll motor/rate/attitude",
            "base_settings": REFERENCE_SETTINGS, "strict_settings": STRICT_SETTINGS,
            "rotation_projection": False, "checks": checks,
            "pass": all(item["pass"] for item in checks)}


def read_trajectory(payload):
    reader = csv.reader(io.StringIO(payload.decode("utf-8-sig"), newline=""))
    require(next(reader, None) == symmetric.HEADER, "expected the existing 70-column schema")
    names, values = [], []
    for line_number, row in enumerate(reader, 2):
        require(len(row) == len(symmetric.HEADER), f"line {line_number}: wrong field count")
        names.append(row[0])
        values.append([float(value) for value in row[1:]])
    require(names == [name for name in CASES for _ in TIME],
            "expected hover_hold, zero_speed_startup, open_loop_roll, 2001 rows each")
    matrix = np.asarray(values)
    require(np.isfinite(matrix).all(), "nonfinite CSV data")
    return {name: {column: matrix[i*2001:(i+1)*2001, j].copy()
                   for j, column in enumerate(symmetric.NUMERIC_COLUMNS)}
            for i, name in enumerate(CASES)}


def verify_roll(data, reference):
    require(set(data) == set(symmetric.NUMERIC_COLUMNS), "roll: wrong fields")
    require(all(value.shape == (2001,) and np.isfinite(value).all() for value in data.values()),
            "roll: invalid samples")
    time = data["time_s"]
    require(np.max(np.abs(time - TIME)) <= 1e-14, "roll: wrong time grid")
    for field, expected in symmetric.PARAMETERS.items():
        require(np.all(np.abs(data[field] - expected) <= 1e-14 * max(abs(expected), 1e-10)),
                "roll: unexpected parameter " + field)
    state = columns(data, symmetric.STATE_COLUMNS)
    command = columns(data, [f"command_{i}_radps" for i in range(1, 5)])
    require(np.all(state[:, 13:] >= 0), "roll: negative actual speed")
    require(np.all((command >= 0) & (command <= 1000)), "roll: command out of bounds")
    for field in ("control_updated", "num_control_updates", "reference_rate_radps"):
        require(np.all(data[field] == 0), "roll: unexpected open-loop field " + field)
    require(np.all(data["allocation_feasible"] == 1), "roll: infeasible allocation")
    require(np.all(data["raw_quaternion_norm_error"] >= 0), "roll: negative raw norm error")
    checks = []

    def check(name, error, limit, unit):
        checks.append({"case": ROLL_CASE, **error_record(name, error, limit, unit, time)})

    expected_initial = np.zeros(17)
    expected_initial[6], expected_initial[13:] = 1, HOVER_SPEED
    # Orientation is compared as a matrix, allowing equivalent q and -q.
    check("initial_position", state[:1, :3], 1e-10, "m")
    check("initial_velocity", state[:1, 3:6], 1e-10, "m/s")
    check("initial_rate_speed", state[:1, 10:] - expected_initial[10:], 1e-10,
          "rad/s per component")
    check("held_command_vs_independent_allocation", command - COMMAND, 1e-10, "rad/s")
    for field in ("raw_roll_moment_request_nm", "limited_roll_moment_request_nm"):
        check(field, data[field] - MX, 1e-12, "N m")
    for kind in ("raw", "limited"):
        check(kind + "_target_thrust", columns(data, [f"{kind}_f{i}_n" for i in range(1, 5)])
              - TARGET_THRUST, 1e-10, "N")
    wrench = {kind: columns(data, [f"{kind}_{suffix}" for suffix in symmetric.WRENCH_SUFFIXES])
              for kind in ("request", "static", "actual")}
    for kind in ("request", "static"):
        check(kind + "_thrust", wrench[kind][:, 0] - REQUEST[0], 1e-10, "N")
        check(kind + "_moments", wrench[kind][:, 1:] - REQUEST[1:], 1e-10, "N m")
    mapped = geometry_wrench(state[:, 13:])
    check("actual_thrust_mapping", wrench["actual"][:, 0] - mapped[:, 0], 1e-10, "N")
    check("actual_moment_mapping", wrench["actual"][:, 1:] - mapped[:, 1:], 1e-10, "N m")
    for kind, difference in (("allocation", wrench["request"] - wrench["static"]),
                             ("lag", wrench["static"] - wrench["actual"])):
        check(kind + "_thrust_residual", data[kind + "_thrust_residual_n"] - difference[:, 0],
              1e-10, "N")
        check(kind + "_moment_residual", columns(data, [f"{kind}_m{axis}_residual_nm" for axis in "xyz"])
              - difference[:, 1:], 1e-10, "N m")
    for label, actual, expected, limit, unit in (
            ("position_vs_reference", state[:, :3], reference[:, :3], 1e-6, "m"),
            ("velocity_vs_reference", state[:, 3:6], reference[:, 3:6], 1e-6, "m/s"),
            ("body_rate_vs_reference", state[:, 10:13], reference[:, 15:18], 1e-7, "rad/s"),
            ("rotor_speed_vs_reference", state[:, 13:], reference[:, 18:], 1e-6, "rad/s")):
        check(label, actual - expected, limit, unit)
    norm_error = np.abs(np.linalg.norm(state[:, 6:10], axis=1) - 1)
    check("quaternion_norm", norm_error, 1e-12, "1")
    require(np.max(norm_error) <= 1e-12, "roll: invalid quaternion norm")
    check("logged_quaternion_norm_error", data["quaternion_norm_error"] - norm_error, 1e-14, "1")
    rotations = symmetric.rotation_matrices(state[:, 6:10])
    check("rotation_vs_reference", np.linalg.norm(rotations - reference[:, 6:15].reshape(-1, 3, 3),
                                                 axis=(1, 2)), 1e-7, "Frobenius")
    expected_wrench = geometry_wrench(reference[:, 18:])
    check("actual_thrust_vs_reference", wrench["actual"][:, 0] - expected_wrench[:, 0], 1e-7, "N")
    check("actual_moment_vs_reference", wrench["actual"][:, 1:] - expected_wrench[:, 1:], 1e-8, "N m")
    early = 10  # 0.010 s, not a substitute for the full-trajectory checks above.
    summary = {"samples": len(time), "final_time_s": float(time[-1]),
               "initial_actual_mx_nm": float(wrench["actual"][0, 1]),
               "initial_roll_acceleration_from_logged_wrench_radps2": float(
                   (wrench["actual"][0, 1] - (INERTIA[2] - INERTIA[1])
                    * state[0, 11] * state[0, 12]) / INERTIA[0]),
               "acceleration_source": "reconstructed from logged wrench/state, not a CSV measurement",
               "final_omega_x_radps": float(state[-1, 10]),
               "final_down_position_m": float(state[-1, 2]),
               "final_down_velocity_mps": float(state[-1, 5]),
               "early_sample": {"time_s": float(time[early]),
                                "command_radps": command[early].tolist(),
                                "actual_speed_radps": state[early, 13:].tolist(),
                                "request_wrench": wrench["request"][early].tolist(),
                                "static_wrench": wrench["static"][early].tolist(),
                                "actual_wrench": wrench["actual"][early].tolist(),
                                "allocation_residual": (wrench["request"] - wrench["static"])[early].tolist(),
                                "lag_deviation": (wrench["static"] - wrench["actual"])[early].tolist(),
                                "wrench_order_units": "T (N), Mx/My/Mz (N m)"}}
    return {"pass": all(item["pass"] for item in checks), "checks": checks, "summary": summary}


def checker_self_check(reference):
    """Synthetic reference fixtures exercise the checker; never C++ evidence."""
    data = {key: np.zeros(len(TIME)) for key in symmetric.NUMERIC_COLUMNS}
    for key, value in symmetric.PARAMETERS.items():
        data[key][:] = value
    data["time_s"] = TIME.copy()
    state = np.zeros((len(TIME), 17))
    state[:, :6], state[:, 10:13], state[:, 13:] = reference[:, :6], reference[:, 15:18], reference[:, 18:]
    _speed, _rate, angle, _rotation = closed_roll_reference(TIME)
    state[:, 6], state[:, 7] = np.cos(angle/2), np.sin(angle/2)
    for index, field in enumerate(symmetric.STATE_COLUMNS):
        data[field] = state[:, index].copy()
    for index in range(4):
        data[f"command_{index+1}_radps"][:] = COMMAND[index]
        for kind in ("raw", "limited"):
            data[f"{kind}_f{index+1}_n"][:] = TARGET_THRUST[index]
    actual = geometry_wrench(state[:, 13:])
    for index, suffix in enumerate(symmetric.WRENCH_SUFFIXES):
        for kind in ("request", "static"):
            data[f"{kind}_{suffix}"][:] = REQUEST[index]
        data[f"actual_{suffix}"] = actual[:, index].copy()
    for index, suffix in enumerate(("thrust_residual_n", "mx_residual_nm", "my_residual_nm", "mz_residual_nm")):
        data[f"lag_{suffix}"] = REQUEST[index] - actual[:, index]
    data["allocation_feasible"][:] = 1
    data["raw_roll_moment_request_nm"][:] = data["limited_roll_moment_request_nm"][:] = MX
    data["quaternion_norm_error"] = np.abs(np.linalg.norm(state[:, 6:10], axis=1) - 1)
    results = [{"fixture": "independent_reference_only", "accepted": verify_roll(data, reference)["pass"]}]
    for label, field, row, delta in (
            ("wrong_command", "command_1_radps", 0, 1.0),
            ("static_moment_used_as_actual", "actual_mx_nm", 0, MX),
            ("wrong_roll_rate", "omega_x_radps", 100, 0.001),
            ("wrong_down_velocity", "v_d_mps", 2000, 0.001),
            ("shifted_time", "time_s", 10, 0.001),
            ("extra_control_update", "control_updated", 20, 1.0)):
        mutated = {key: value.copy() for key, value in data.items()}
        mutated[field][row] += delta
        try:
            rejected = not verify_roll(mutated, reference)["pass"]
        except ValueError:
            rejected = True
        results.append({"mutation": label, "rejected": rejected})
    flipped = {key: (-value if key in ("q_w", "q_x", "q_y", "q_z") else value.copy())
               for key, value in data.items()}
    results.append({"mutation": "q_sign_flip_same_orientation", "accepted": verify_roll(flipped, reference)["pass"]})
    return {"scope": "reference-only synthetic fixtures; no C++ execution or CTest",
            "checks": results,
            "pass": all(item.get("rejected", item.get("accepted", False)) for item in results)}


def new_output(root, prefix):
    root.mkdir(parents=True, exist_ok=True)
    output = root / (datetime.now(timezone.utc).strftime(prefix + "-%Y%m%dT%H%M%SZ-") + uuid4().hex[:8])
    output.mkdir(exist_ok=False)
    return output


def save_report(output, report):
    (output / "verification.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for path in (Path(__file__), Path(symmetric.__file__)):
        (output / path.name).write_bytes(path.read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory_csv", type=Path, nargs="?")
    parser.add_argument("--self-check", action="store_true")
    parser.add_argument("--output-root", type=Path)
    args = parser.parse_args()
    if args.self_check == (args.trajectory_csv is not None):
        parser.error("provide either an existing three-case CSV or --self-check")
    source = args.trajectory_csv.resolve(strict=True) if args.trajectory_csv else None
    payload = source.read_bytes() if source else None
    groups = read_trajectory(payload) if payload is not None else None
    reference = solve_reference(TIME)
    strict = solve_reference(TIME, strict=True)
    precision = reference_precision_check(reference, strict, TIME)
    guards = checker_self_check(strict)
    report = {"executor": "Codex Python offline reference/analysis (G)",
              "scope": "reference/checker self-check only" if args.self_check else "three open-loop cases only",
              "cpp_execution": "this script never executes C++, CMake or CTest",
              "not_covered": "closed loops, general three-axis case coverage, full CTest, real motors/flight",
              "numpy_version": np.__version__, "scipy_version": scipy.__version__,
              "analyzer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "symmetric_analyzer_sha256": hashlib.sha256(Path(symmetric.__file__).read_bytes()).hexdigest(),
              "reference_precision_check": precision, "checker_self_check": guards,
              "pass": precision["pass"] and guards["pass"]}
    root = args.output_root or Path(__file__).resolve().parents[1] / "docs/week11/actuated_roll_analysis"
    output = new_output(root, "reference-check" if args.self_check else "run")
    # Never report C++ trajectory acceptance unless the independent reference passes.
    if groups is not None and report["pass"]:
        legacy_groups = {name: groups[name] for name in symmetric.CASES}
        legacy_result, legacy_references = symmetric.verify(legacy_groups)
        legacy_precision = symmetric.reference_precision_check(
            groups["zero_speed_startup"]["time_s"], legacy_references["zero_speed_startup"])
        roll_result = verify_roll(groups[ROLL_CASE], reference)
        report.update({"source_csv": str(source), "source_sha256": hashlib.sha256(payload).hexdigest(),
                       "source_bytes": len(payload), "columns": len(symmetric.HEADER), "total_samples": 6003,
                       "symmetric_checks": legacy_result,
                       "symmetric_reference_precision": legacy_precision,
                       "roll_checks": roll_result})
        report["pass"] = legacy_result["pass"] and legacy_precision["pass"] and roll_result["pass"]
        (output / "input_trajectory.csv").write_bytes(payload)
        with (output / "roll_reference.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_s", "p_n_m", "p_e_m", "p_d_m", "v_n_mps", "v_e_mps", "v_d_mps",
                             *[f"r_{i}{j}" for i in range(3) for j in range(3)],
                             "omega_x_radps", "omega_y_radps", "omega_z_radps",
                             *[f"rotor_{i}_radps" for i in range(1, 5)], "thrust_n", "mx_nm", "my_nm", "mz_nm"])
            for time, state in zip(TIME, reference):
                writer.writerow([time, *state, *geometry_wrench(state[18:])])
        require(source.read_bytes() == payload, "source CSV changed during analysis")
    elif groups is not None:
        report["trajectory_validation"] = "not performed: reference/checker preflight failed"
    save_report(output, report)
    print(json.dumps({"pass": report["pass"], "scope": report["scope"],
                      "output_directory": str(output),
                      "roll_summary": report.get("roll_checks", {}).get("summary")}, indent=2))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
