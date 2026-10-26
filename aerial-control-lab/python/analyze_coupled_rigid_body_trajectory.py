"""第十周一般三轴轨迹的独立辅助参考与 CSV 验收，来源 G。

参考为位置3、速度3、按行存储的 R_NB 矩阵9、机体系角速度3。
仅使用 NumPy/SciPy 和标准库，不导入项目动力学、四元数或 RK4。
--reference-only 只检查参考自身；--input 读取已有 CSV；--binary 供本人/CTest 执行。
每次输出至新建的独立子目录，参考数据始终单独命名，不伪装成 C++ 输出。
"""

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import io
import json
import math
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

import numpy as np
import scipy
from scipy.integrate import solve_ivp


FIELDS = (
    "case", "time_s", "integration_step_s", "integration_steps", "mass_kg",
    "inertia_x_kg_m2", "inertia_y_kg_m2", "inertia_z_kg_m2",
    "p_n_m", "p_e_m", "p_d_m", "v_n_mps", "v_e_mps", "v_d_mps",
    "q_w", "q_x", "q_y", "q_z", "omega_x_radps", "omega_y_radps", "omega_z_radps",
    "total_thrust_n", "held_moment_x_nm", "held_moment_y_nm", "held_moment_z_nm",
    "raw_quaternion_norm_error",
)
CASE_SPECS = {
    "coupled_dt_0p01": (0.01, 200),
    "coupled_dt_0p005": (0.005, 400),
    "coupled_dt_0p0025": (0.0025, 800),
}
MASS_KG = 1.5
GRAVITY_MPS2 = 9.80665
INERTIA = np.array([0.02, 0.03, 0.04])
THRUST_N = 0.8 * MASS_KG * GRAVITY_MPS2
MOMENT_NM = np.zeros(3)
POSITION_0 = np.array([1.0, -2.0, 0.5])
VELOCITY_0 = np.array([0.4, -0.3, 0.2])
OMEGA_0 = np.array([1.0, 2.0, 3.0])
DURATION_S = 2.0
TIME_TOLERANCE_S = 1e-12
BASE_SETTINGS = {"rtol": 1e-11, "atol": 1e-13, "max_step": 0.02}
STRICT_SETTINGS = {"rtol": 1e-13, "atol": 1e-15, "max_step": 0.005}
TRAJECTORY_LIMITS = {
    "position_m": 1e-6, "velocity_mps": 1e-6,
    "rotation_frobenius": 1e-7, "angular_rate_radps": 1e-7,
}
# 参考自身的数值保护限，比 C++ 轨迹阈值严格；不是额外的模型精度宣称。
REFERENCE_LIMITS = {
    "position_m": 1e-9, "velocity_mps": 1e-9,
    "rotation_frobenius": 1e-10, "angular_rate_radps": 1e-10,
}
DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parents[1] / "docs" / "week10" / "coupled"
REFERENCE_FIELDS = (
    "source_kind", "case", "time_s", "p_n_m", "p_e_m", "p_d_m",
    "v_n_mps", "v_e_mps", "v_d_mps",
    *(f"r_nb_{row}{column}" for row in range(3) for column in range(3)),
    "omega_x_radps", "omega_y_radps", "omega_z_radps",
)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def initial_rotation():
    """从三个基本旋转矩阵独立构造 B→N，完全不使用四元数。"""
    roll, pitch, yaw = np.deg2rad([20.0, -15.0, 30.0])
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def initial_reference_state():
    return np.concatenate((POSITION_0, VELOCITY_0, initial_rotation().ravel(), OMEGA_0))


def reference_derivative(time_s, state):
    """同一理想物理模型的独立分量方程，不执行正交化或矩阵投影。"""
    rotation = state[6:15].reshape(3, 3)
    wx, wy, wz = state[15:18]
    skew = np.array([[0.0, -wz, wy], [wz, 0.0, -wx], [-wy, wx, 0.0]])
    acceleration = -THRUST_N / MASS_KG * rotation[:, 2]
    acceleration[2] += GRAVITY_MPS2
    jx, jy, jz = INERTIA
    mx, my, mz = MOMENT_NM
    angular_acceleration = np.array([
        (mx + (jy - jz) * wy * wz) / jx,
        (my + (jz - jx) * wz * wx) / jy,
        (mz + (jx - jy) * wx * wy) / jz,
    ])
    return np.concatenate((state[3:6], acceleration, (rotation @ skew).ravel(), angular_acceleration))


def cpp_quaternions_to_matrices(quaternions):
    """只转换待检查的 CSV 姿态，不参与独立参考的生成；先验收范数再转换。"""
    quaternions = np.asarray(quaternions, dtype=float)
    require(quaternions.ndim == 2 and quaternions.shape[1] == 4, "expected an N by 4 wxyz array")
    require(np.isfinite(quaternions).all(), "non-finite saved quaternion")
    norms = np.linalg.norm(quaternions, axis=1)
    require(np.all(np.abs(norms - 1.0) <= 1e-12), "saved quaternion norm error exceeds 1e-12")
    # 仅消除已通过阈值检查的舍入误差，不能用归一化掩盖输入范数失败。
    w, x, y, z = (quaternions / norms[:, None]).T
    return np.stack((
        1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y),
        2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x),
        2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y),
    ), axis=1).reshape(-1, 3, 3)


def parse_csv(csv_text):
    """精确核对独立 26 列格式、工况块、数值和整数；空行也拒绝。"""
    reader = csv.reader(io.StringIO(csv_text.lstrip("\ufeff")), strict=True)
    require(tuple(next(reader, ())) == FIELDS, "unexpected CSV header (requires the coupled 26-column schema)")
    groups = {name: [] for name in CASE_SPECS}
    encountered = []
    for row in reader:
        line = reader.line_num
        require(len(row) == len(FIELDS), f"CSV line {line}: expected exactly 26 fields")
        name = row[0]
        require(name in groups, f"CSV line {line}: unknown case {name!r}")
        if not encountered or encountered[-1] != name:
            encountered.append(name)
        try:
            sample = {field: (int(value) if field == "integration_steps" else float(value))
                      for field, value in zip(FIELDS[1:], row[1:])}
        except (ValueError, OverflowError) as error:
            raise ValueError(f"CSV line {line}: invalid numeric field: {error}") from error
        require(all(math.isfinite(value) for value in sample.values()), f"CSV line {line}: non-finite value")
        groups[name].append(sample)
    require(encountered == list(CASE_SPECS), f"unexpected case blocks/order: {encountered}")
    return groups


def column(samples, fields):
    return np.array([[sample[field] for field in fields] for sample in samples])


def validate_csv_groups(groups):
    """固定参数不从 CSV 反推，防止两边一起接受错误的初态、参数或输入。"""
    require(tuple(groups) == tuple(CASE_SPECS), "unexpected cases")
    trajectories = {}
    constants = dict(zip(FIELDS[4:8], (MASS_KG, *INERTIA)))
    constants.update(dict(zip(FIELDS[21:25], (THRUST_N, *MOMENT_NM))))
    for name, (dt_s, steps) in CASE_SPECS.items():
        samples = groups[name]
        require(len(samples) == steps + 1, f"{name}: expected {steps + 1} samples, got {len(samples)}")
        times = np.array([sample["time_s"] for sample in samples])
        require(np.isfinite(times).all(), f"{name}: non-finite times")
        require(times[0] == 0.0 and times[-1] == DURATION_S, f"{name}: endpoints must be exactly 0 and 2 s")
        require(np.all(np.diff(times) > 0.0), f"{name}: times must strictly increase")
        require(np.all(np.abs(times - np.arange(steps + 1) * dt_s) <= TIME_TOLERANCE_S),
                f"{name}: unexpected saved time grid")
        for index, sample in enumerate(samples):
            label = f"{name}, t={times[index]:.17g}"
            require(all(math.isfinite(sample[field]) for field in FIELDS[1:]), f"{label}: non-finite value")
            require(sample["integration_steps"] == steps, f"{label}: wrong integration_steps")
            require(abs(sample["integration_step_s"] - dt_s) <= 1e-15, f"{label}: wrong integration_step_s")
            for field, expected in constants.items():
                require(abs(sample[field] - expected) <= 1e-12, f"{label}: wrong/changed {field}")
            require(sample["raw_quaternion_norm_error"] >= 0.0, f"{label}: negative raw quaternion norm error")
        state = column(samples, FIELDS[8:21])
        rotations = cpp_quaternions_to_matrices(state[:, 6:10])
        expected_initial = np.concatenate((POSITION_0, VELOCITY_0, OMEGA_0))
        require(np.max(np.abs(np.concatenate((state[0, :6], state[0, 10:13])) - expected_initial)) <= 1e-12,
                f"{name}: initial position/velocity/angular rate differs from the plan")
        require(np.linalg.norm(rotations[0] - initial_rotation(), ord="fro") <= 1e-12,
                f"{name}: initial R_NB differs from Rz(30) Ry(-15) Rx(20)")
        # 统一比较表示，不将 C++ 四元数送入参考的初态或方程。
        comparison_state = np.column_stack((state[:, :6], rotations.reshape(-1, 9), state[:, 10:13]))
        trajectories[name] = {"times": times, "state": comparison_state, "samples": samples}
    return trajectories


def maximum_metric(errors, times, limit=None):
    """最大分量或已算好的范数；保存首次最大值的时刻及分量索引。"""
    errors = np.asarray(errors)
    require(errors.shape[0] == len(times) and np.isfinite(errors).all(), "invalid metric samples")
    index = np.unravel_index(int(np.argmax(errors)), errors.shape)
    metric = {"value": float(errors[index]), "time_s": float(times[index[0]])}
    if errors.ndim > 1:
        metric["component_index"] = [int(component) for component in index[1:]]
    if limit is not None:
        metric.update(limit=limit, passed=bool(metric["value"] <= limit))
    return metric


def trajectory_difference(left, right, times, limits=None):
    limits = limits or {}
    differences = {
        "position_m": np.abs(left[:, :3] - right[:, :3]),
        "velocity_mps": np.abs(left[:, 3:6] - right[:, 3:6]),
        "rotation_frobenius": np.linalg.norm((left[:, 6:15] - right[:, 6:15]).reshape(-1, 3, 3), axis=(1, 2)),
        "angular_rate_radps": np.abs(left[:, 15:18] - right[:, 15:18]),
    }
    return {key: maximum_metric(error, times, limits.get(key)) for key, error in differences.items()}


def conservation_metrics(states, times, limit):
    omega = states[:, 15:18]
    energy = 0.5 * np.sum(INERTIA * omega**2, axis=1)
    rotations = states[:, 6:15].reshape(-1, 3, 3)
    momentum = np.einsum("nij,nj->ni", rotations, INERTIA * omega)
    require(energy[0] > 0.0 and np.linalg.norm(momentum[0]) > 0.0, "zero conservation baseline")
    return {
        "rotational_energy_relative_drift": maximum_metric(np.abs(energy - energy[0]) / energy[0], times, limit),
        "inertial_angular_momentum_vector_relative_drift": maximum_metric(
            np.linalg.norm(momentum - momentum[0], axis=1) / np.linalg.norm(momentum[0]), times, limit),
    }


def metrics_passed(metrics):
    return all(metric["passed"] for metric in metrics.values())


def evaluate_reference(solution, times):
    times = np.asarray(times)
    require(times.ndim == 1 and len(times) > 0 and np.isfinite(times).all(), "invalid reference times")
    require(np.all(np.diff(times) > 0.0) and times[0] >= 0.0 and times[-1] <= DURATION_S,
            "reference times must increase within [0, 2]")
    states = solution.sol(times).T
    require(states.shape == (len(times), 18) and np.isfinite(states).all(), "invalid reference output")
    return states


def build_checked_reference(requested_times):
    solutions = {}
    for label, settings in (("baseline", BASE_SETTINGS), ("strict", STRICT_SETTINGS)):
        result = solve_ivp(reference_derivative, (0.0, DURATION_S), initial_reference_state(),
                           method="DOP853", dense_output=True, **settings)
        require(result.success and result.status == 0 and result.t[-1] == DURATION_S,
                f"{label} reference integration failed: {result.message}")
        require(result.sol is not None and np.isfinite(result.y).all(), f"{label}: invalid solution")
        solutions[label] = result
    # 除实际保存时刻外，覆盖两个求解器的步点及 4001 点监测网格，不做事后正交化。
    monitor_times = np.unique(np.concatenate((requested_times, np.linspace(0.0, DURATION_S, 4001),
                                               solutions["baseline"].t, solutions["strict"].t)))
    evaluated = {label: evaluate_reference(result, monitor_times) for label, result in solutions.items()}
    differences = trajectory_difference(evaluated["baseline"], evaluated["strict"], monitor_times, REFERENCE_LIMITS)
    health = {}
    for label, states in evaluated.items():
        rotation = states[:, 6:15].reshape(-1, 3, 3)
        checks = {
            "orthogonality_frobenius": maximum_metric(
                np.linalg.norm(rotation.transpose(0, 2, 1) @ rotation - np.eye(3), axis=(1, 2)), monitor_times, 1e-10),
            "determinant_error": maximum_metric(np.abs(np.linalg.det(rotation) - 1.0), monitor_times, 1e-10),
            **conservation_metrics(states, monitor_times, 1e-10),
        }
        health[label] = {"settings": BASE_SETTINGS if label == "baseline" else STRICT_SETTINGS,
                         "nfev": int(solutions[label].nfev), "accepted_steps": len(solutions[label].t) - 1,
                         "checks": checks, "passed": metrics_passed(checks)}
    report = {"method": "DOP853", "state_dimension": 18, "matrix_storage": "row_major",
              "monitor_samples": len(monitor_times), "baseline_vs_strict": differences, "solutions": health,
              "passed": metrics_passed(differences) and all(item["passed"] for item in health.values()),
              "orthogonalization_applied": False}
    if not report["passed"]:
        raise ValueError("independent reference self-check failed: " + json.dumps(report, allow_nan=False))
    # 正式对照仍使用计划规定的基准参考，严格参考只用于自身复核。
    return solutions["baseline"], report


def match_common_times(available, requested):
    """按时间查找最近样本并验收；不按不同步长的行号配对或插值 C++ 轨迹。"""
    insertion = np.searchsorted(available, requested)
    left = np.clip(insertion - 1, 0, len(available) - 1)
    right = np.clip(insertion, 0, len(available) - 1)
    indices = np.where(np.abs(available[left] - requested) <= np.abs(available[right] - requested), left, right)
    require(np.all(np.abs(available[indices] - requested) <= TIME_TOLERANCE_S), "missing common saved time")
    require(len(np.unique(indices)) == len(requested), "common-time alignment reused a sample")
    return indices


def convergence_metrics(trajectories, reference_report):
    names = list(CASE_SPECS)
    times = trajectories[names[0]]["times"]
    aligned = [trajectories[name]["state"][match_common_times(trajectories[name]["times"], times)] for name in names]
    coarse = trajectory_difference(aligned[0], aligned[1], times)
    fine = trajectory_difference(aligned[1], aligned[2], times)
    result = {}
    for key in TRAJECTORY_LIMITS:
        first, second = coarse[key]["value"], fine[key]["value"]
        floor = max(1e-12, 10.0 * reference_report["baseline_vs_strict"][key]["value"])
        at_floor = first <= floor and second <= floor
        ratio = first / second if second > 0.0 else None
        order = math.log2(ratio) if ratio is not None and ratio > 0.0 else None
        result[key] = {
            "dt_0p01_vs_0p005": coarse[key], "dt_0p005_vs_0p0025": fine[key],
            "difference_ratio": ratio, "observed_order": order, "numerical_floor": floor,
            "trend": "numerical_floor" if at_floor else ("decreasing" if second < first else "not_decreasing"),
            "passed": bool(at_floor or second < first),
            "fourth_order_interpretation": "pending_review_of_observed_order_and_error_floor",
        }
    return {"common_samples": len(times), "time_matching_tolerance_s": TIME_TOLERANCE_S,
            "metrics": result, "trend_passed": all(item["passed"] for item in result.values())}


def analyze_trajectories(trajectories, solution, reference_report):
    cases = {}
    reference_samples = {}
    for name, trajectory in trajectories.items():
        times, state = trajectory["times"], trajectory["state"]
        reference = evaluate_reference(solution, times)
        reference_samples[name] = (times, reference)
        comparisons = trajectory_difference(state, reference, times, TRAJECTORY_LIMITS)
        conservation = conservation_metrics(state, times, 1e-6)
        samples = trajectory["samples"]
        q_norm_error = np.abs(np.linalg.norm(column(samples, FIELDS[14:18]), axis=1) - 1.0)
        cases[name] = {
            "samples": len(times), "integration_step_s": CASE_SPECS[name][0],
            "trajectory_errors": comparisons, "conservation": conservation,
            "saved_quaternion_norm_error": maximum_metric(q_norm_error, times, 1e-12),
            "raw_quaternion_norm_error_before_normalization": maximum_metric(
                np.array([sample["raw_quaternion_norm_error"] for sample in samples]), times),
            "passed": metrics_passed(comparisons) and metrics_passed(conservation),
        }
    convergence = convergence_metrics(trajectories, reference_report)
    return {"cases": cases, "convergence": convergence,
            "passed": all(case["passed"] for case in cases.values()) and convergence["trend_passed"]}, reference_samples


def write_reference_csv(path, samples):
    with path.open("x", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(REFERENCE_FIELDS)
        for name, (times, states) in samples.items():
            for time_s, state in zip(times, states):
                writer.writerow(("independent_dop853_reference", name, format(time_s, ".17g"),
                                 *(format(value, ".17g") for value in state)))


def write_json(path, value):
    with path.open("x", encoding="utf-8") as output:
        json.dump(value, output, ensure_ascii=False, indent=2, allow_nan=False)
        output.write("\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--reference-only", action="store_true", help="只复核独立参考，不读取或生成 C++ 数据")
    source.add_argument("--input", type=Path, help="读取已有 26 列 CSV，记录来源但不自动证明其由 C++ 生成")
    source.add_argument("--binary", type=Path, help="由本人/CTest 显式调用该程序的 --coupled-trajectory-csv")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR, help="输出根目录；每次创建新的子目录")
    args = parser.parse_args(argv)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    mode = "reference_selfcheck" if args.reference_only else "trajectory_analysis"
    output_dir = args.output_dir.resolve() / f"{mode}-{stamp}-{uuid4().hex[:8]}"
    summary = {
        "mode": mode, "validation": "FAIL", "cpp_validation": "NOT_RUN",
        "full_ctest_result": "not_collected_by_this_script",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "environment": {"python_executable": sys.executable, "python": sys.version,
                        "numpy": np.__version__, "scipy": scipy.__version__},
        "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "model": {"frames": "NED/FRD; R_NB maps B to N; column vectors; SI units",
                  "mass_kg": MASS_KG, "inertia_kg_m2": INERTIA.tolist(), "gravity_mps2": GRAVITY_MPS2,
                  "total_thrust_n": THRUST_N, "moment_body_nm": MOMENT_NM.tolist(),
                  "initial_reference_state": initial_reference_state().tolist(), "duration_s": DURATION_S,
                  "scope": "ideal rigid body; thrust at center of mass; no drag or actuator dynamics"},
        "trajectory_limits": TRAJECTORY_LIMITS,
    }
    try:
        output_dir.mkdir(parents=True, exist_ok=False)
        trajectories = None
        if not args.reference_only:
            if args.binary is not None:
                binary = args.binary.resolve(strict=True)
                command = [str(binary), "--coupled-trajectory-csv"]
                summary["source"] = {"kind": "cpp_process_stdout", "command": command,
                                     "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest()}
                result = subprocess.run(command, capture_output=True, check=False, timeout=120)
                csv_bytes = result.stdout
                summary["source"]["returncode"] = result.returncode
                (output_dir / "cpp_process_stderr.txt").write_bytes(result.stderr)
                (output_dir / "cpp_coupled_trajectory.csv").write_bytes(csv_bytes)
                require(result.returncode == 0, f"C++ export failed with exit code {result.returncode}")
            else:
                input_path = args.input.resolve(strict=True)
                csv_bytes = input_path.read_bytes()
                summary["source"] = {"kind": "supplied_csv_origin_unverified", "input_csv": str(input_path)}
                # 原样另存，文件名保留“输入副本”含义，不将来源未核实的文件称作 C++ 输出。
                (output_dir / "input_trajectory_copy.csv").write_bytes(csv_bytes)
            summary["source"].update(input_sha256=hashlib.sha256(csv_bytes).hexdigest(), fields=list(FIELDS))
            trajectories = validate_csv_groups(parse_csv(csv_bytes.decode("utf-8-sig")))
            requested_times = np.unique(np.concatenate([case["times"] for case in trajectories.values()]))
        else:
            summary["source"] = {"kind": "planned_monitor_grid_only", "cpp_executable_invoked": False}
            requested_times = np.linspace(0.0, DURATION_S, 801)
        solution, reference_report = build_checked_reference(requested_times)
        summary["reference_selfcheck"] = reference_report
        if trajectories is None:
            reference_samples = {"reference_only_planned_grid": (requested_times, evaluate_reference(solution, requested_times))}
            summary["validation"] = "REFERENCE_SELF_CHECK_PASS"
            summary["cpp_validation"] = "NOT_RUN_NO_CPP_SAMPLES"
        else:
            analysis, reference_samples = analyze_trajectories(trajectories, solution, reference_report)
            summary["analysis"] = analysis
            summary["total_samples"] = sum(len(case["times"]) for case in trajectories.values())
            summary["cpp_validation"] = "CSV_NUMERICAL_CHECKS_PASS" if analysis["passed"] else "CSV_NUMERICAL_CHECKS_FAIL"
            summary["validation"] = "PASS" if analysis["passed"] else "FAIL"
        write_reference_csv(output_dir / "independent_reference_18state.csv", reference_samples)
        write_json(output_dir / "analysis.json", summary)
        print(f"[{summary['validation']}] {summary['cpp_validation']}")
        print(output_dir / "analysis.json")
        return 0 if summary["validation"] != "FAIL" else 1
    except (ValueError, OSError, UnicodeError, csv.Error, subprocess.SubprocessError) as error:
        summary["validation"] = "FAIL"
        summary["failure_reason"] = str(error)
        summary["cpp_validation"] = "NOT_ACCEPTED"
        failure_path = output_dir / "failure.json"
        if output_dir.is_dir():
            write_json(failure_path, summary)
        print(f"[FAIL] coupled reference/CSV: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
