"""复核第十周五个固定静态分配工况，仅读取 CSV，不执行 C++。"""

import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import sys


EXPECTED_FIELDS = [
    "case_name", "arm_length_m", "thrust_coefficient_n_per_radps_squared",
    "torque_coefficient_nm_per_radps_squared", "max_rotor_speed_radps",
    "requested_thrust_n", *[f"requested_moment_{axis}_nm" for axis in "xyz"],
    *[f"raw_thrust_{rotor}_n" for rotor in range(1, 5)],
    *[f"limited_thrust_{rotor}_n" for rotor in range(1, 5)],
    *[f"command_{rotor}_radps" for rotor in range(1, 5)],
    "reconstructed_thrust_n", *[f"reconstructed_moment_{axis}_nm" for axis in "xyz"],
    "thrust_residual_n", *[f"moment_residual_{axis}_nm" for axis in "xyz"],
    "is_feasible",
]
PARAMETERS = {
    "arm_length_m": 0.2,
    "thrust_coefficient_n_per_radps_squared": 1e-5,
    "torque_coefficient_nm_per_radps_squared": 2e-7,
    "max_rotor_speed_radps": 1000.0,
}
THRUST_TOLERANCE_N = 1e-10
MOMENT_TOLERANCE_NM = 1e-10
SPEED_REFERENCE_TOLERANCE_RADPS = 1e-9


def require(condition, message):
    if not condition:
        raise ValueError(message)


def require_near(actual, expected, tolerance, description):
    difference = abs(actual - expected)
    require(difference <= tolerance, f"{description}: difference {difference} exceeds {tolerance}")
    return difference


def fixed_references():
    # 按对称性和已推导的各轴关系独立手算，不调用生产矩阵、线性求解或正向函数。
    a = 0.2 / math.sqrt(2.0)
    gamma = 2e-7 / 1e-5
    hover = 14.709975 / 4.0
    roll_pitch_delta = 0.1 / (4.0 * a)
    yaw_delta = 0.02 / (4.0 * gamma)
    infeasible_delta = 1.0 / (4.0 * a)
    return [
        ("hover", [14.709975, 0.0, 0.0, 0.0], [hover] * 4),
        ("roll", [14.709975, 0.1, 0.0, 0.0],
         [hover - roll_pitch_delta, hover - roll_pitch_delta,
          hover + roll_pitch_delta, hover + roll_pitch_delta]),
        ("pitch", [14.709975, 0.0, 0.1, 0.0],
         [hover + roll_pitch_delta, hover - roll_pitch_delta,
          hover - roll_pitch_delta, hover + roll_pitch_delta]),
        ("yaw", [14.709975, 0.0, 0.0, 0.02],
         [hover + yaw_delta, hover - yaw_delta, hover + yaw_delta, hover - yaw_delta]),
        ("infeasible_roll", [4.0, 1.0, 0.0, 0.0],
         [1.0 - infeasible_delta, 1.0 - infeasible_delta,
          1.0 + infeasible_delta, 1.0 + infeasible_delta]),
    ]


def geometry_wrench(thrusts_n):
    # 从独立位置坐标与向上推力计算力臂力矩，再加入机体偏航反扭矩。
    a = 0.2 / math.sqrt(2.0)
    positions_xy_m = [(a, a), (-a, a), (-a, -a), (a, -a)]
    reaction_signs = [1.0, -1.0, 1.0, -1.0]
    gamma = 2e-7 / 1e-5
    return [
        math.fsum(thrusts_n),
        math.fsum(-position[1] * thrust for position, thrust in zip(positions_xy_m, thrusts_n)),
        math.fsum(position[0] * thrust for position, thrust in zip(positions_xy_m, thrusts_n)),
        math.fsum(sign * gamma * thrust for sign, thrust in zip(reaction_signs, thrusts_n)),
    ]


def verify_text(raw_text):
    reader = csv.DictReader(io.StringIO(raw_text))
    require(reader.fieldnames == EXPECTED_FIELDS, "unexpected CSV columns or column order")
    rows = list(reader)
    references = fixed_references()
    require(len(rows) == len(references), "expected exactly five fixed cases")
    cases = []
    for raw_row, (name, requested, expected_raw) in zip(rows, references):
        require(set(raw_row) == set(EXPECTED_FIELDS), "incorrect CSV row width")
        require(all(value is not None for value in raw_row.values()), "missing CSV value")
        require(raw_row["case_name"] == name, "unexpected case name or order")
        require(raw_row["is_feasible"] in ("0", "1"), "feasibility flag must be 0 or 1")
        row = {key: float(value) for key, value in raw_row.items()
               if key not in ("case_name", "is_feasible")}
        require(all(math.isfinite(value) for value in row.values()), "non-finite CSV value")
        for key, value in PARAMETERS.items():
            require(row[key] == value, f"{name}: unexpected parameter {key}")

        actual_request = [row["requested_thrust_n"],
                          *[row[f"requested_moment_{axis}_nm"] for axis in "xyz"]]
        tolerances = [THRUST_TOLERANCE_N, *([MOMENT_TOLERANCE_NM] * 3)]
        for actual, expected, tolerance in zip(actual_request, requested, tolerances):
            require_near(actual, expected, tolerance, f"{name}: fixed request")

        raw = [row[f"raw_thrust_{rotor}_n"] for rotor in range(1, 5)]
        limited = [row[f"limited_thrust_{rotor}_n"] for rotor in range(1, 5)]
        commands = [row[f"command_{rotor}_radps"] for rotor in range(1, 5)]
        expected_limited = [min(10.0, max(0.0, thrust)) for thrust in expected_raw]
        raw_errors = []
        limited_errors = []
        speed_errors = []
        speed_thrust_errors = []
        for index in range(4):
            require(0.0 <= limited[index] <= 10.0, f"{name}: limited thrust outside bounds")
            require(0.0 <= commands[index] <= 1000.0, f"{name}: command speed outside bounds")
            raw_errors.append(require_near(raw[index], expected_raw[index], THRUST_TOLERANCE_N,
                                           f"{name}: independent raw thrust"))
            limited_errors.append(require_near(limited[index], expected_limited[index], THRUST_TOLERANCE_N,
                                               f"{name}: limited thrust"))
            speed_errors.append(require_near(commands[index], math.sqrt(expected_limited[index] / 1e-5),
                                             SPEED_REFERENCE_TOLERANCE_RADPS, f"{name}: command speed"))
            speed_thrust_errors.append(require_near(1e-5 * commands[index] ** 2, limited[index],
                                                    THRUST_TOLERANCE_N, f"{name}: command thrust relation"))

        expected_reconstructed = geometry_wrench(expected_limited)
        reconstructed = [row["reconstructed_thrust_n"],
                         *[row[f"reconstructed_moment_{axis}_nm"] for axis in "xyz"]]
        residuals = [row["thrust_residual_n"],
                     *[row[f"moment_residual_{axis}_nm"] for axis in "xyz"]]
        reconstruction_errors = []
        residual_errors = []
        for index, tolerance in enumerate(tolerances):
            reconstruction_errors.append(require_near(reconstructed[index], expected_reconstructed[index],
                                                      tolerance, f"{name}: independent geometric reconstruction"))
            residual_errors.append(require_near(residuals[index], requested[index] - expected_reconstructed[index],
                                               tolerance, f"{name}: independent residual"))
            require_near(residuals[index], actual_request[index] - reconstructed[index], tolerance,
                         f"{name}: residual sign and saved fields")

        is_feasible = raw_row["is_feasible"] == "1"
        within_tolerance = all(abs(value) <= tolerance for value, tolerance in zip(residuals, tolerances))
        require(is_feasible == within_tolerance, f"{name}: flag disagrees with componentwise residuals")
        require(is_feasible == (name != "infeasible_roll"), f"{name}: unexpected feasibility")
        cases.append({
            "case_name": name,
            "requested_wrench": {"thrust_n": actual_request[0], "moment_body_nm": actual_request[1:]},
            "raw_rotor_thrust_n": raw,
            "limited_rotor_thrust_n": limited,
            "command_rotor_speed_radps": commands,
            "clipped_rotors": [index + 1 for index in range(4) if raw[index] < 0.0 or raw[index] > 10.0],
            "reconstructed_wrench": {"thrust_n": reconstructed[0], "moment_body_nm": reconstructed[1:]},
            "thrust_residual_n": residuals[0],
            "moment_residual_nm": residuals[1:],
            "is_feasible": is_feasible,
            "max_raw_thrust_error_n": max(raw_errors),
            "max_limited_thrust_error_n": max(limited_errors),
            "max_command_speed_error_radps": max(speed_errors),
            "max_command_thrust_relation_error_n": max(speed_thrust_errors),
            "reconstruction_thrust_error_n": reconstruction_errors[0],
            "max_reconstruction_moment_error_nm": max(reconstruction_errors[1:]),
            "residual_thrust_error_n": residual_errors[0],
            "max_residual_moment_error_nm": max(residual_errors[1:]),
            "passed": True,
        })
    feasible_cases = [case for case in cases if case["is_feasible"]]
    return {
        "validation": "PASS",
        "columns": EXPECTED_FIELDS,
        "total_cases": len(cases),
        "tolerances": {"thrust_n": THRUST_TOLERANCE_N, "moment_per_axis_nm": MOMENT_TOLERANCE_NM,
                       "auxiliary_command_speed_radps": SPEED_REFERENCE_TOLERANCE_RADPS},
        "cases": cases,
        "max_feasible_abs_thrust_residual_n": max(abs(case["thrust_residual_n"]) for case in feasible_cases),
        "max_feasible_abs_moment_residual_nm": max(abs(value) for case in feasible_cases
                                                 for value in case["moment_residual_nm"]),
        "verification_method": "fixed independent symmetry references and position/force geometry; Python stdlib only",
        "scope": "Five fixed static requests; no motor integration, C++ execution, full CTest, or flight evidence",
    }


def verify_guards(raw_text):
    # 只在内存中修改原始 CSV 的副本，与真实样本和 C++ 测试数量分开记录。
    original_rows = list(csv.DictReader(io.StringIO(raw_text)))
    mutations = [
        ("wrong_column", None, None, None),
        ("missing_case", None, None, None),
        ("nonfinite_value", 0, "command_1_radps", "nan"),
        ("wrong_raw_thrust", 1, "raw_thrust_1_n", "4"),
        ("out_of_bounds_limited_thrust", 0, "limited_thrust_1_n", "-1"),
        ("wrong_command_speed", 0, "command_1_radps", "700"),
        ("wrong_residual_sign", 4, "thrust_residual_n", "1.5355339059327378"),
        ("wrong_feasibility_flag", 4, "is_feasible", "1"),
    ]
    checks = []
    for name, row_index, key, value in mutations:
        rows = [dict(row) for row in original_rows]
        fields = list(EXPECTED_FIELDS)
        if name == "wrong_column":
            fields[0] = "wrong_case_name"
        elif name == "missing_case":
            rows.pop()
        else:
            rows[row_index][key] = value
        stream = io.StringIO()
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore", lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
        try:
            verify_text(stream.getvalue())
        except ValueError as error:
            checks.append({"name": name, "rejected": True, "reason": str(error)})
        else:
            raise ValueError(f"guard accepted malformed input: {name}")
    return {"validation": "PASS", "kind": "in_memory_synthetic_mutations",
            "cpp_execution": False, "guard_count": len(checks), "checks": checks}


def write_new_json(path, report):
    with path.open("x", encoding="utf-8", newline="\n") as output:
        json.dump(report, output, ensure_ascii=False, allow_nan=False, indent=2)
        output.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--guard-output", type=Path)
    parser.add_argument("--binary-artifact", type=Path, help="Only record an existing binary hash; never execute it")
    args = parser.parse_args()
    try:
        require(not args.output.exists(), "verification output already exists")
        require(args.guard_output is None or not args.guard_output.exists(), "guard output already exists")
        require(args.guard_output is None or args.output.resolve() != args.guard_output.resolve(),
                "verification and guard output paths must differ")
        raw_bytes = args.input.read_bytes()
        raw_text = raw_bytes.decode("utf-8")
        report = verify_text(raw_text)
        report["source"] = {
            "kind": "existing_cpp_csv_path_supplied_by_user",
            "csv_path": str(args.input.resolve()),
            "csv_sha256": hashlib.sha256(raw_bytes).hexdigest(),
            "cpp_execution_in_this_verification": False,
        }
        report["verifier_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        if args.binary_artifact is not None:
            report["source"]["binary_artifact_path"] = str(args.binary_artifact.resolve())
            report["source"]["binary_artifact_sha256"] = hashlib.sha256(args.binary_artifact.read_bytes()).hexdigest()
        guard_report = verify_guards(raw_text) if args.guard_output is not None else None
        write_new_json(args.output, report)
        if guard_report is not None:
            write_new_json(args.guard_output, guard_report)
        print(f"PASS: {report['total_cases']} static cases, {len(EXPECTED_FIELDS)} columns")
        for case in report["cases"]:
            print(f"{case['case_name']}: feasible={case['is_feasible']} "
                  f"thrust_residual_n={case['thrust_residual_n']:.15g} "
                  f"moment_residual_nm={case['moment_residual_nm']}")
        if guard_report is not None:
            print(f"PASS: {guard_report['guard_count']} malformed-input guards")
        return 0
    except (OSError, ValueError, TypeError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
