"""G: verify the Week11 four-case CSV without executing C++, CMake or CTest.

The unchanged 6003 open-loop samples reuse their byte-identical accepted evidence.
The new baseline uses independent sampled control/allocation and a piecewise
22-element rotation-matrix DOP853 reference. Logged commands never drive it.
"""

import argparse
import csv
import hashlib
import io
import json
from pathlib import Path

import numpy as np
import scipy
from scipy.integrate import solve_ivp

import analyze_actuated_roll_trajectory as roll

symmetric = roll.symmetric
require = symmetric.require
columns = symmetric.columns
TIME = np.arange(2001) * 0.001
BASELINE = "roll_rate_p_baseline"
CASES = (*roll.CASES, BASELINE)
REFERENCE_RATE, GAIN, MOMENT_LIMIT = 0.5, 0.08, 0.1
CONTROL_STEPS = 20
PAIR_SIGNS = np.array([-1.0, -1.0, 1.0, 1.0])
PROJECT = Path(__file__).resolve().parents[1]
PRIOR_REPORT = PROJECT / "docs/week11/actuated_roll_analysis/run-20261030T074458Z-dbfd71f5/verification.json"


def sha256(payload):
    return hashlib.sha256(payload).hexdigest()


def read_trajectory(payload):
    reader = csv.reader(io.StringIO(payload.decode("utf-8-sig"), newline=""))
    require(next(reader, None) == symmetric.HEADER, "expected the existing 70-column schema")
    names, rows = [], []
    for line, row in enumerate(reader, 2):
        require(len(row) == len(symmetric.HEADER), f"line {line}: wrong field count")
        names.append(row[0])
        rows.append([float(value) for value in row[1:]])
    require(names == [name for name in CASES for _ in TIME],
            "expected the four ordered cases, 2001 samples each")
    matrix = np.asarray(rows)
    require(np.isfinite(matrix).all(), "nonfinite CSV value")
    return {name: {field: matrix[i*2001:(i+1)*2001, j].copy()
                   for j, field in enumerate(symmetric.NUMERIC_COLUMNS)}
            for i, name in enumerate(CASES)}


def reuse_open_loop_evidence(payload, report_path):
    prior_payload = report_path.read_bytes()
    prior = json.loads(prior_payload)
    accepted_payload = (report_path.parent / "input_trajectory.csv").read_bytes()
    require(prior["pass"] and prior["total_samples"] == 6003, "prior acceptance missing")
    require(prior["reference_precision_check"]["pass"] and
            prior["symmetric_reference_precision"]["pass"] and
            prior["symmetric_checks"]["pass"] and prior["roll_checks"]["pass"],
            "prior trajectory/reference checks did not pass")
    require(sha256(accepted_payload) == prior["source_sha256"], "prior input hash mismatch")
    require(payload.startswith(accepted_payload), "open-loop samples differ from accepted evidence")
    return {"pass": True, "method": "byte-identical CSV prefix; reuse prior acceptance, no rerun",
            "samples": 6003, "cases": list(roll.CASES), "prior_report": str(report_path),
            "prior_report_sha256": sha256(prior_payload),
            "accepted_csv_sha256": sha256(accepted_payload),
            "prefix_bytes": len(accepted_payload)}


def independent_control(rate):
    """Pure-roll symmetric allocation from plan parameters, not production LU."""
    raw_moment = GAIN * (REFERENCE_RATE - float(rate))
    limited_moment = float(np.clip(raw_moment, -MOMENT_LIMIT, MOMENT_LIMIT))
    raw_thrust = roll.MG / 4 + limited_moment / (4 * roll.ARM) * PAIR_SIGNS
    limited_thrust = np.clip(raw_thrust, 0, roll.KF * 1000.0**2)
    command = np.sqrt(limited_thrust / roll.KF)
    return {"raw_moment": raw_moment, "limited_moment": limited_moment,
            "raw_thrust": raw_thrust, "limited_thrust": limited_thrust,
            "command": command, "request": np.array([roll.MG, limited_moment, 0.0, 0.0]),
            "static": roll.geometry_wrench(command)}


def matrix_derivative(_time, state, command):
    rotation = state[6:15].reshape(3, 3)
    wx, wy, wz = state[15:18]
    thrust, mx, my, mz = roll.geometry_wrench(state[18:22])
    jx, jy, jz = roll.INERTIA
    acceleration = np.array([0.0, 0.0, roll.GRAVITY]) - thrust / roll.MASS * rotation[:, 2]
    angular_acceleration = np.array([
        (mx - (jz - jy) * wy * wz) / jx,
        (my - (jx - jz) * wz * wx) / jy,
        (mz - (jy - jx) * wx * wy) / jz,
    ])
    skew = np.array([[0.0, -wz, wy], [wz, 0.0, -wx], [-wy, wx, 0.0]])
    return np.concatenate((state[3:6], acceleration, (rotation @ skew).ravel(),
                           angular_acceleration, (command - state[18:22]) / roll.TAU))


def solve_matrix_reference(strict=False):
    result = {"state": np.empty((2001, 22))}
    for field in ("command", "raw_thrust", "limited_thrust", "request", "static"):
        result[field] = np.empty((2001, 4))
    for field in ("raw_moment", "limited_moment"):
        result[field] = np.empty(2001)
    state = np.zeros(22)
    state[6:15], state[18:22] = np.eye(3).ravel(), roll.HOVER_SPEED
    settings = roll.STRICT_SETTINGS if strict else roll.REFERENCE_SETTINGS
    for start in range(0, 2000, CONTROL_STEPS):
        stop = start + CONTROL_STEPS
        control = independent_control(state[15])
        # Both endpoints store continuous state; the next segment overwrites the
        # boundary command with its new value. The terminal keeps the last one.
        for field, value in control.items():
            result[field][start:stop+1] = value
        solution = solve_ivp(matrix_derivative, (TIME[start], TIME[stop]), state,
                             args=(control["command"],), method="DOP853",
                             t_eval=TIME[start:stop+1], **settings)
        require(solution.success and solution.y.shape == (22, CONTROL_STEPS + 1),
                "piecewise matrix reference integration failed")
        result["state"][start:stop+1] = solution.y.T
        state = solution.y[:, -1].copy()
    require(all(np.isfinite(value).all() for value in result.values()), "nonfinite reference")
    return result


def exact_segmented_roll():
    """Independent exact motor/rate/angle propagation, recomputing its own feedback."""
    result = {"speed": np.empty((2001, 4)), "rate": np.empty(2001),
              "angle": np.empty(2001), "command": np.empty((2001, 4))}
    speed, rate, angle = np.full(4, roll.HOVER_SPEED), 0.0, 0.0
    weights = -roll.KF * roll.POSITIONS[:, 1]
    tau, jx = roll.TAU, roll.INERTIA[0]
    for start in range(0, 2000, CONTROL_STEPS):
        stop = start + CONTROL_STEPS
        elapsed = TIME[start:stop+1] - TIME[start]
        command = independent_control(rate)["command"]
        difference = speed - command
        c0 = weights @ command**2
        c1 = weights @ (2 * command * difference)
        c2 = weights @ difference**2
        first = -np.expm1(-elapsed / tau)
        second = -np.expm1(-2 * elapsed / tau)
        segment_speed = command + np.exp(-elapsed[:, None] / tau) * difference
        segment_rate = rate + (c0*elapsed + c1*tau*first + c2*tau/2*second) / jx
        segment_angle = angle + rate*elapsed + (
            c0*elapsed**2/2 + c1*tau*(elapsed - tau*first)
            + c2*tau/2*(elapsed - tau/2*second)) / jx
        for field, value in (("speed", segment_speed), ("rate", segment_rate),
                             ("angle", segment_angle), ("command", command)):
            result[field][start:stop+1] = value
        speed, rate, angle = segment_speed[-1], segment_rate[-1], segment_angle[-1]
    matrices = np.zeros((2001, 3, 3))
    matrices[:, 0, 0] = 1
    matrices[:, 1, 1] = matrices[:, 2, 2] = np.cos(result["angle"])
    matrices[:, 1, 2], matrices[:, 2, 1] = -np.sin(result["angle"]), np.sin(result["angle"])
    result["rotation"] = matrices
    return result


def reference_precision(base, strict, exact):
    checks = []
    def check(name, error, limit, unit):
        checks.append(roll.error_record(name, error, limit, unit, TIME))
    for name, indices, limit, unit in (
            ("position", slice(0, 3), 1e-7, "m"),
            ("velocity", slice(3, 6), 1e-7, "m/s"),
            ("body_rate", slice(15, 18), 1e-8, "rad/s"),
            ("rotor_speed", slice(18, 22), 1e-7, "rad/s")):
        check("base_vs_strict_" + name, base["state"][:, indices] - strict["state"][:, indices], limit, unit)
    rotations = base["state"][:, 6:15].reshape(-1, 3, 3)
    strict_rotations = strict["state"][:, 6:15].reshape(-1, 3, 3)
    check("base_vs_strict_rotation", np.linalg.norm(rotations - strict_rotations, axis=(1, 2)), 1e-8, "Frobenius")
    check("base_vs_strict_command", base["command"] - strict["command"], 1e-9, "rad/s")
    for name, matrices in (("base", rotations), ("strict", strict_rotations)):
        check(name + "_orthogonality", np.linalg.norm(matrices.transpose(0, 2, 1) @ matrices - np.eye(3), axis=(1, 2)), 1e-10, "Frobenius")
        check(name + "_determinant", np.linalg.det(matrices) - 1, 1e-10, "1")
    check("motor_vs_exact_segments", base["state"][:, 18:22] - exact["speed"], 1e-7, "rad/s")
    check("roll_rate_vs_exact_segments", base["state"][:, 15] - exact["rate"], 1e-8, "rad/s")
    check("rotation_vs_exact_segments", np.linalg.norm(rotations - exact["rotation"], axis=(1, 2)), 1e-8, "Frobenius")
    check("command_vs_exact_segments", base["command"] - exact["command"], 1e-9, "rad/s")
    return {"pass": all(item["pass"] for item in checks), "checks": checks,
            "base_settings": roll.REFERENCE_SETTINGS, "strict_settings": roll.STRICT_SETTINGS,
            "control_segments": 100, "rotation_projection": False,
            "method": "piecewise 22-element DOP853 base/strict plus exact motor/roll-rate/roll-angle segments"}


def update_flags():
    flags = np.arange(2001) % CONTROL_STEPS == 0
    flags[-1] = False
    return flags


def verify_baseline(data, reference):
    require(set(data) == set(symmetric.NUMERIC_COLUMNS), "baseline: wrong fields")
    require(all(value.shape == (2001,) and np.isfinite(value).all() for value in data.values()), "baseline: invalid samples")
    require(np.max(np.abs(data["time_s"] - TIME)) <= 1e-14, "baseline: wrong time grid")
    for field, expected in symmetric.PARAMETERS.items():
        require(np.all(np.abs(data[field] - expected) <= 1e-14 * max(abs(expected), 1e-10)), "baseline: wrong parameter " + field)
    flags = update_flags()
    require(np.array_equal(data["control_updated"], flags.astype(float)), "baseline: wrong update instants or terminal update")
    require(np.array_equal(data["num_control_updates"], np.cumsum(flags)), "baseline: wrong update count")
    require(np.all(data["reference_rate_radps"] == REFERENCE_RATE), "baseline: wrong reference")
    state = columns(data, symmetric.STATE_COLUMNS)
    command = columns(data, [f"command_{i}_radps" for i in range(1, 5)])
    require(np.all(state[:, 13:] >= 0), "baseline: negative actual speed")
    require(np.all((command >= 0) & (command <= 1000)), "baseline: command out of bounds")
    hold_rows = np.flatnonzero(~flags)
    require(np.array_equal(command[hold_rows], command[hold_rows-1]), "baseline: command changed between updates")
    norm_error = np.abs(np.linalg.norm(state[:, 6:10], axis=1) - 1)
    require(np.max(norm_error) <= 1e-12, "baseline: invalid quaternion norm")
    require(np.all(data["raw_quaternion_norm_error"] >= 0), "baseline: negative raw norm error")
    checks = []
    def check(name, error, limit, unit, time=TIME):
        checks.append({"case": BASELINE, **roll.error_record(name, error, limit, unit, time)})
    check("initial_position", state[:1, :3], 1e-10, "m")
    check("initial_velocity", state[:1, 3:6], 1e-10, "m/s")
    check("initial_body_rate", state[:1, 10:13], 1e-10, "rad/s")
    check("initial_rotor_speed", state[:1, 13:] - roll.HOVER_SPEED, 1e-10, "rad/s")
    check("held_command_vs_independent_feedback_allocation", command - reference["command"], 1e-8, "rad/s")
    for kind in ("raw", "limited"):
        check(kind + "_moment_vs_independent_feedback", data[kind + "_roll_moment_request_nm"] - reference[kind + "_moment"], 1e-10, "N m")
        check(kind + "_target_thrust", columns(data, [f"{kind}_f{i}_n" for i in range(1, 5)]) - reference[kind + "_thrust"], 1e-9, "N")
    observed_raw = GAIN * (REFERENCE_RATE - state[flags, 10])
    check("raw_controller_from_observed_feedback", data["raw_roll_moment_request_nm"][flags] - observed_raw, 1e-12, "N m", TIME[flags])
    check("controller_clamp", data["limited_roll_moment_request_nm"][flags] - np.clip(observed_raw, -MOMENT_LIMIT, MOMENT_LIMIT), 1e-12, "N m", TIME[flags])
    wrench = {kind: columns(data, [f"{kind}_{suffix}" for suffix in symmetric.WRENCH_SUFFIXES]) for kind in ("request", "static", "actual")}
    for kind in ("request", "static"):
        check(kind + "_thrust", wrench[kind][:, 0] - reference[kind][:, 0], 1e-10, "N")
        check(kind + "_moments", wrench[kind][:, 1:] - reference[kind][:, 1:], 1e-10, "N m")
    expected_feasible = np.all(np.abs(reference["request"] - reference["static"]) <= 1e-10, axis=1)
    require(np.array_equal(data["allocation_feasible"], expected_feasible.astype(float)), "baseline: wrong feasibility flags")
    mapped = roll.geometry_wrench(state[:, 13:])
    check("actual_thrust_mapping", wrench["actual"][:, 0] - mapped[:, 0], 1e-10, "N")
    check("actual_moment_mapping", wrench["actual"][:, 1:] - mapped[:, 1:], 1e-10, "N m")
    for kind, difference in (("allocation", wrench["request"] - wrench["static"]), ("lag", wrench["static"] - wrench["actual"])):
        check(kind + "_thrust_residual", data[kind + "_thrust_residual_n"] - difference[:, 0], 1e-10, "N")
        check(kind + "_moment_residual", columns(data, [f"{kind}_m{axis}_residual_nm" for axis in "xyz"]) - difference[:, 1:], 1e-10, "N m")
    for name, actual, expected, limit, unit in (
            ("position_vs_reference", state[:, :3], reference["state"][:, :3], 1e-6, "m"),
            ("velocity_vs_reference", state[:, 3:6], reference["state"][:, 3:6], 1e-6, "m/s"),
            ("body_rate_vs_reference", state[:, 10:13], reference["state"][:, 15:18], 1e-7, "rad/s"),
            ("rotor_speed_vs_reference", state[:, 13:], reference["state"][:, 18:22], 1e-6, "rad/s")):
        check(name, actual - expected, limit, unit)
    rotations = symmetric.rotation_matrices(state[:, 6:10])
    check("initial_orientation", np.linalg.norm(rotations[:1] - np.eye(3), axis=(1, 2)), 1e-10, "Frobenius")
    check("rotation_vs_reference", np.linalg.norm(rotations - reference["state"][:, 6:15].reshape(-1, 3, 3), axis=(1, 2)), 1e-7, "Frobenius")
    check("quaternion_norm", norm_error, 1e-12, "1")
    check("logged_quaternion_norm_error", data["quaternion_norm_error"] - norm_error, 1e-14, "1")
    expected_wrench = roll.geometry_wrench(reference["state"][:, 18:22])
    check("actual_thrust_vs_reference", wrench["actual"][:, 0] - expected_wrench[:, 0], 1e-7, "N")
    check("actual_moments_vs_reference", wrench["actual"][:, 1:] - expected_wrench[:, 1:], 1e-8, "N m")
    final_error = REFERENCE_RATE - state[-1, 10]
    check("terminal_tracking_error", np.array([final_error]), 0.01, "rad/s", TIME[-1:])
    require(abs(final_error) < 0.01, "baseline: terminal tracking requirement failed")
    controller_limited = int(np.count_nonzero(np.abs(data["raw_roll_moment_request_nm"][flags] - data["limited_roll_moment_request_nm"][flags]) > 1e-12))
    allocation_clipped = int(np.count_nonzero(np.any(np.abs(columns(data, [f"raw_f{i}_n" for i in range(1, 5)])[flags] - columns(data, [f"limited_f{i}_n" for i in range(1, 5)])[flags]) > 1e-12, axis=1)))
    expected_controller_limited = int(np.count_nonzero(np.abs(reference["raw_moment"][flags] - reference["limited_moment"][flags]) > 1e-12))
    expected_allocation_clipped = int(np.count_nonzero(np.any(np.abs(reference["raw_thrust"][flags] - reference["limited_thrust"][flags]) > 1e-12, axis=1)))
    require((controller_limited, allocation_clipped) == (expected_controller_limited, expected_allocation_clipped), "baseline: clipping count mismatch")
    return {"pass": all(item["pass"] for item in checks), "checks": checks,
            "summary": {"samples": 2001, "control_updates": int(flags.sum()),
                        "controller_limited_updates": controller_limited, "allocation_clipped_updates": allocation_clipped,
                        "initial_actual_mx_nm": float(wrench["actual"][0, 1]),
                        "final_omega_x_radps": float(state[-1, 10]),
                        "reference_final_omega_x_radps": float(reference["state"][-1, 15]),
                        "final_rate_error_radps": float(final_error),
                        "final_down_position_m": float(state[-1, 2]),
                        "final_down_velocity_mps": float(state[-1, 5])}}


def reference_fixture(reference):
    data = {field: np.zeros(2001) for field in symmetric.NUMERIC_COLUMNS}
    for field, value in symmetric.PARAMETERS.items():
        data[field][:] = value
    data["time_s"] = TIME.copy()
    state = np.zeros((2001, 17))
    state[:, :6], state[:, 10:13], state[:, 13:] = reference["state"][:, :6], reference["state"][:, 15:18], reference["state"][:, 18:22]
    angle = np.unwrap(np.arctan2(reference["state"][:, 13], reference["state"][:, 14]))
    state[:, 6], state[:, 7] = np.cos(angle/2), np.sin(angle/2)
    for i, field in enumerate(symmetric.STATE_COLUMNS):
        data[field] = state[:, i].copy()
    for i in range(4):
        data[f"command_{i+1}_radps"] = reference["command"][:, i].copy()
        for kind in ("raw", "limited"):
            data[f"{kind}_f{i+1}_n"] = reference[kind + "_thrust"][:, i].copy()
    wrench = {"request": reference["request"], "static": reference["static"],
              "actual": roll.geometry_wrench(reference["state"][:, 18:22])}
    for kind, value in wrench.items():
        for i, suffix in enumerate(symmetric.WRENCH_SUFFIXES):
            data[kind + "_" + suffix] = value[:, i].copy()
    for kind, difference in (("allocation", wrench["request"] - wrench["static"]), ("lag", wrench["static"] - wrench["actual"])):
        for i, suffix in enumerate(("thrust_residual_n", "mx_residual_nm", "my_residual_nm", "mz_residual_nm")):
            data[kind + "_" + suffix] = difference[:, i].copy()
    data["allocation_feasible"] = np.all(np.abs(wrench["request"] - wrench["static"]) <= 1e-10, axis=1).astype(float)
    data["reference_rate_radps"][:] = REFERENCE_RATE
    data["raw_roll_moment_request_nm"], data["limited_roll_moment_request_nm"] = reference["raw_moment"].copy(), reference["limited_moment"].copy()
    data["control_updated"], data["num_control_updates"] = update_flags().astype(float), np.cumsum(update_flags()).astype(float)
    data["quaternion_norm_error"] = np.abs(np.linalg.norm(state[:, 6:10], axis=1) - 1)
    return data


def checker_self_check(reference):
    fixture = reference_fixture(reference)
    results = [{"fixture": "independent_reference_only", "accepted": verify_baseline(fixture, reference)["pass"]}]
    for label, field, index, delta in (
            ("wrong_command", "command_1_radps", 20, 1.0),
            ("command_changed_during_hold", "command_3_radps", 21, 1.0),
            ("static_moment_used_as_actual", "actual_mx_nm", 0, 0.04),
            ("wrong_actual_speed", "rotor_1_radps", 50, 0.001),
            ("wrong_feedback_rate", "omega_x_radps", 100, 0.001),
            ("wrong_down_velocity", "v_d_mps", 2000, 0.001),
            ("shifted_time", "time_s", 10, 0.001),
            ("missing_initial_update", "control_updated", 0, -1.0),
            ("extra_terminal_update", "control_updated", 2000, 1.0),
            ("wrong_update_count", "num_control_updates", 20, 1.0),
            ("wrong_held_request", "raw_roll_moment_request_nm", 25, 0.001)):
        mutated = {field: value.copy() for field, value in fixture.items()}
        mutated[field][index] += delta
        try:
            rejected = not verify_baseline(mutated, reference)["pass"]
        except ValueError:
            rejected = True
        results.append({"mutation": label, "rejected": rejected})
    flipped = {field: (-value if field in ("q_w", "q_x", "q_y", "q_z") else value.copy()) for field, value in fixture.items()}
    results.append({"mutation": "q_sign_flip_same_orientation", "accepted": verify_baseline(flipped, reference)["pass"]})
    return {"scope": "independent synthetic fixtures only, not C++ tests or user mastery",
            "checks": results, "pass": all(item.get("rejected", item.get("accepted", False)) for item in results)}


def save_reference(output, reference):
    with (output / "baseline_reference.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", "p_n_m", "p_e_m", "p_d_m", "v_n_mps", "v_e_mps", "v_d_mps",
                         *[f"r_{i}{j}" for i in range(3) for j in range(3)],
                         "omega_x_radps", "omega_y_radps", "omega_z_radps",
                         *[f"rotor_{i}_radps" for i in range(1, 5)],
                         *[f"command_{i}_radps" for i in range(1, 5)],
                         "raw_mx_nm", "limited_mx_nm", "actual_thrust_n", "actual_mx_nm", "actual_my_nm", "actual_mz_nm"])
        for i, time in enumerate(TIME):
            writer.writerow([time, *reference["state"][i], *reference["command"][i],
                             reference["raw_moment"][i], reference["limited_moment"][i],
                             *roll.geometry_wrench(reference["state"][i, 18:22])])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory_csv", type=Path)
    parser.add_argument("--prior-report", type=Path, default=PRIOR_REPORT)
    parser.add_argument("--output-root", type=Path, default=PROJECT / "docs/week11/actuated_closed_loop_analysis")
    args = parser.parse_args()
    source = args.trajectory_csv.resolve(strict=True)
    payload = source.read_bytes()
    groups = read_trajectory(payload)
    output = roll.new_output(args.output_root, "run")
    snapshots = [Path(__file__), Path(roll.__file__), Path(symmetric.__file__)]
    report = {"pass": False, "executor": "Codex Python offline reference/analysis (G)",
              "scope": "baseline 2001-sample independent trajectory plus byte-identical prior 6003-sample acceptance",
              "not_covered": "tau=0.10 comparison, arbitrary three-axis scenarios, full CTest, real motors/flight, user mastery",
              "cpp_execution": "user-supplied run; this analyzer never executes C++, CMake or CTest",
              "source_csv": str(source), "source_sha256": sha256(payload), "source_bytes": len(payload),
              "columns": 70, "total_samples": 8004, "numpy_version": np.__version__, "scipy_version": scipy.__version__,
              "analyzer_snapshots": {path.name: sha256(path.read_bytes()) for path in snapshots}}
    try:
        report["reused_open_loop_evidence"] = reuse_open_loop_evidence(payload, args.prior_report)
        base = solve_matrix_reference()
        strict = solve_matrix_reference(strict=True)
        precision = reference_precision(base, strict, exact_segmented_roll())
        report["reference_precision_check"] = precision
        require(precision["pass"], "independent reference precision check failed")
        guards = checker_self_check(strict)
        report["checker_self_check"] = guards
        require(guards["pass"], "checker synthetic self-check failed")
        report["baseline_checks"] = verify_baseline(groups[BASELINE], base)
        report["pass"] = report["baseline_checks"]["pass"]
        save_reference(output, base)
    except ValueError as error:
        report["failure"] = str(error)
    if source.read_bytes() != payload:
        report["pass"], report["failure"] = False, "source CSV changed during analysis"
    (output / "input_trajectory.csv").write_bytes(payload)
    (output / "reused_open_loop_verification.json").write_bytes(args.prior_report.read_bytes())
    for path in snapshots:
        (output / path.name).write_bytes(path.read_bytes())
    (output / "verification.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"pass": report["pass"], "scope": report["scope"], "output_directory": str(output),
                      "failure": report.get("failure"), "baseline_summary": report.get("baseline_checks", {}).get("summary"),
                      "failed_checks": [item for item in report.get("baseline_checks", {}).get("checks", []) if not item["pass"]]}, indent=2))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
