"""Compare nine fixed Week12 common vectors with independent references (G).

Reads actual --common-vectors JSON produced by the user's C++ run. This module
does not build or execute C++, and it does not simulate a trajectory. Its scope
is acceleration conversion, attitude error, three-axis moment requests and one
saturated integral update with anti-windup on/off. Earlier three/six-case files
remain supported; a smaller legacy PASS does not complete the nine-case task.
"""

import argparse
import json
import math
from pathlib import Path
import sys


ABS_TOLERANCE = 1e-9
GRAVITY_MPS2 = 9.80665
EXPECTED_INPUTS = {
    "acceleration_hover": [0.0, 0.0, 0.0],
    "acceleration_east": [0.0, 1.0, 0.0],
    "acceleration_up": [0.0, 0.0, -1.0],
}
ATTITUDE_NAMES = (
    "attitude_yaw90_body_roll8",
    "attitude_yaw90_neg_actual",
    "attitude_yaw90_neg_reference",
)
RATE_INTEGRAL_NAMES = ("rate_mixed_request", "integral_saturation_on", "integral_saturation_off")


def require_keys(value, expected, label):
    if not isinstance(value, dict) or set(value) != set(expected):
        raise ValueError(f"{label}: expected exactly {sorted(expected)}")
    return value


def finite_number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label}: expected a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{label}: expected a finite number")
    return result


def vector3(value, label):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{label}: expected three components")
    return [finite_number(item, f"{label}[{i}]") for i, item in enumerate(value)]


def fixed_number(value, expected, label):
    result = finite_number(value, label)
    if abs(result - expected) > 1e-12:
        raise ValueError(f"{label}: input/configuration differs from the fixed common vectors")
    return result


def analytic_reference(acceleration, mass_kg):
    """Closed-form zero-yaw, pure-roll reference, independent of C++ construction.

    The supported inputs have zero North acceleration and do not activate any
    limiter. Roll is atan2(a_E, g-a_D). Build its rotation matrix with sin/cos;
    no cross-product frame construction or quaternion conversion is copied.
    """
    if acceleration[0] != 0.0:
        raise ValueError("the first reference batch requires zero North acceleration")
    vertical_specific_force = GRAVITY_MPS2 - acceleration[2]
    roll_rad = math.atan2(acceleration[1], vertical_specific_force)
    if abs(roll_rad) > math.radians(15.0):
        raise ValueError("the first reference batch must not activate the tilt limit")
    sine, cosine = math.sin(roll_rad), math.cos(roll_rad)
    return {
        "limited_acceleration_ned_mps2": list(acceleration),
        "total_thrust_n": mass_kg * math.hypot(acceleration[1], vertical_specific_force),
        "rotation_nb": [
            [1.0, 0.0, 0.0],
            [0.0, cosine, -sine],
            [0.0, sine, cosine],
        ],
    }


def compare_acceleration_document(document):
    require_keys(document, {"schema_version", "scope", "gravity_mps2", "limits", "cases"}, "document")
    if type(document["schema_version"]) is not int or document["schema_version"] != 1:
        raise ValueError("unsupported common-vector schema_version")
    if document["scope"] != "acceleration_only":
        raise ValueError("this checker covers only the first acceleration batch")
    fixed_number(document["gravity_mps2"], GRAVITY_MPS2, "gravity_mps2")
    expected_limits = {
        "max_horizontal_acceleration_mps2": 2.0,
        "max_abs_down_acceleration_mps2": 2.0,
        "max_tilt_rad": math.radians(15.0),
    }
    limits = require_keys(document["limits"], expected_limits, "limits")
    for key, expected in expected_limits.items():
        fixed_number(limits[key], expected, f"limits.{key}")
    cases = document["cases"]
    if not isinstance(cases, list) or len(cases) != len(EXPECTED_INPUTS):
        raise ValueError("expected exactly three common-vector cases")
    by_name = {}
    for case in cases:
        require_keys(case, {"name", "input", "output"}, "case")
        name = case["name"]
        if not isinstance(name, str) or name not in EXPECTED_INPUTS or name in by_name:
            raise ValueError("case names must match the three fixed names without duplicates")
        by_name[name] = case

    comparisons = []
    for name, expected_acceleration in EXPECTED_INPUTS.items():
        case = by_name[name]
        inputs = require_keys(case["input"], {"requested_acceleration_ned_mps2", "yaw_ref_rad", "mass_kg"}, f"{name}.input")
        acceleration = vector3(inputs["requested_acceleration_ned_mps2"], f"{name}.input.acceleration")
        # Pin the input set before computing a reference: altered inputs cannot
        # silently turn this into a different experiment that also returns PASS.
        if acceleration != expected_acceleration:
            raise ValueError(f"{name}: requested acceleration differs from the fixed input")
        fixed_number(inputs["yaw_ref_rad"], 0.0, f"{name}.yaw_ref_rad")
        mass_kg = fixed_number(inputs["mass_kg"], 1.5, f"{name}.mass_kg")
        reference = analytic_reference(acceleration, mass_kg)
        outputs = require_keys(case["output"], {"limited_acceleration_ned_mps2", "total_thrust_n", "rotation_nb"}, f"{name}.output")
        actual_acceleration = vector3(outputs["limited_acceleration_ned_mps2"], f"{name}.output.acceleration")
        thrust_n = finite_number(outputs["total_thrust_n"], f"{name}.output.total_thrust_n")
        rows = outputs["rotation_nb"]
        if not isinstance(rows, list) or len(rows) != 3:
            raise ValueError(f"{name}.rotation_nb: expected a 3 by 3 row-major matrix")
        rotation = [vector3(row, f"{name}.rotation_nb[{i}]") for i, row in enumerate(rows)]
        acceleration_error = max(abs(a - b) for a, b in zip(actual_acceleration, reference["limited_acceleration_ned_mps2"]))
        thrust_error = abs(thrust_n - reference["total_thrust_n"])
        rotation_error = max(abs(rotation[i][j] - reference["rotation_nb"][i][j]) for i in range(3) for j in range(3))
        comparisons.append({
            "name": name,
            "max_acceleration_error_mps2": acceleration_error,
            "thrust_error_n": thrust_error,
            "max_rotation_matrix_error": rotation_error,
            "passed": max(acceleration_error, thrust_error, rotation_error) <= ABS_TOLERANCE,
        })
    return comparisons


def matrix3(value, label):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{label}: expected a 3 by 3 row-major matrix")
    return [vector3(row, f"{label}[{i}]") for i, row in enumerate(value)]


def quaternion4(value, label):
    if not isinstance(value, list) or len(value) != 4:
        raise ValueError(f"{label}: expected four w/x/y/z components")
    quaternion = [finite_number(item, f"{label}[{i}]") for i, item in enumerate(value)]
    norm = math.hypot(*quaternion)
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError(f"{label}: quaternion must have a positive finite norm")
    return quaternion, norm


def quaternion_matrix(quaternion, norm):
    """Convert the reported rotation independently of Eigen; check norm separately."""
    w, x, y, z = [component / norm for component in quaternion]
    return [
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ]


def compare_attitude_cases(cases, parameters):
    require_keys(parameters, {"kp_per_s", "max_abs_reference_rate_radps"}, "attitude_parameters")
    for key, expected in [("kp_per_s", [2.0, 2.0, 1.5]), ("max_abs_reference_rate_radps", [0.8, 0.8, 0.6])]:
        values = vector3(parameters[key], f"attitude_parameters.{key}")
        for i, (value, target) in enumerate(zip(values, expected)):
            fixed_number(value, target, f"attitude_parameters.{key}[{i}]")

    # Pin the prescribed input quaternions analytically. No quaternion error
    # multiplication or hemisphere-selection algorithm is copied from C++.
    half_yaw = math.radians(45.0)
    half_roll = math.radians(4.0)
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    cr, sr = math.cos(half_roll), math.sin(half_roll)
    actual = [cy, 0.0, 0.0, sy]
    target = [cy*cr, cy*sr, sy*sr, sy*cr]
    angle = math.radians(8.0)
    sine, cosine = math.sin(angle), math.cos(angle)
    expected_rotation = [[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]]
    expected_rate = [4.0 * sr, 0.0, 0.0]  # 2*Kx*sin(8deg/2); no limiting here.
    comparisons = []
    for case in cases:
        name = case["name"]
        inputs = require_keys(case["input"], {"q_nb_wxyz", "q_nb_ref_wxyz"}, f"{name}.input")
        expected_actual = [-v for v in actual] if name == ATTITUDE_NAMES[1] else actual
        expected_target = [-v for v in target] if name == ATTITUDE_NAMES[2] else target
        for key, expected in [("q_nb_wxyz", expected_actual), ("q_nb_ref_wxyz", expected_target)]:
            values, _ = quaternion4(inputs[key], f"{name}.{key}")
            for i, (value, target_value) in enumerate(zip(values, expected)):
                fixed_number(value, target_value, f"{name}.{key}[{i}]")

        outputs = require_keys(case["output"], {"error_quaternion_wxyz", "error_rotation_body", "raw_reference_rate_radps", "limited_reference_rate_radps"}, f"{name}.output")
        error_q, error_norm = quaternion4(outputs["error_quaternion_wxyz"], f"{name}.error_quaternion")
        error_rotation = matrix3(outputs["error_rotation_body"], f"{name}.error_rotation_body")
        rotation_from_q = quaternion_matrix(error_q, error_norm)
        rotation_error = max(
            abs(matrix[i][j] - expected_rotation[i][j])
            for matrix in (error_rotation, rotation_from_q) for i in range(3) for j in range(3)
        )
        raw_rate = vector3(outputs["raw_reference_rate_radps"], f"{name}.raw_reference_rate_radps")
        limited_rate = vector3(outputs["limited_reference_rate_radps"], f"{name}.limited_reference_rate_radps")
        raw_error = max(abs(a-b) for a, b in zip(raw_rate, expected_rate))
        limited_error = max(abs(a-b) for a, b in zip(limited_rate, expected_rate))
        norm_error = abs(error_norm - 1.0)
        canonical = error_q[0] >= 0.0
        comparisons.append({
            "name": name,
            "max_raw_rate_error_radps": raw_error,
            "max_limited_rate_error_radps": limited_error,
            "max_error_rotation_matrix_error": rotation_error,
            "error_quaternion_norm_error": norm_error,
            "canonical_error_sign_ok": canonical,
            "passed": canonical and max(raw_error, limited_error, rotation_error, norm_error) <= ABS_TOLERANCE,
        })
    return comparisons


def vector4(value, label):
    if not isinstance(value, list) or len(value) != 4:
        raise ValueError(f"{label}: expected four rotor components")
    return [finite_number(item, f"{label}[{i}]") for i, item in enumerate(value)]


def max_vector_error(actual, expected):
    return max(abs(a-b) for a, b in zip(actual, expected))


def check_rate_parameters(value, saturated, anti_windup, label):
    expected_vectors = {
        "kp_nm_per_radps": [0.24, 0.18, 0.24],
        "ki_nm_per_rad": [0.12, 0.09, 0.12],
        "max_abs_moment_nm": [0.15, 0.15, 0.035 if saturated else 0.10],
        "max_abs_integral_moment_nm": [0.5, 0.5, 0.5],
    }
    require_keys(value, set(expected_vectors) | {"moment_gap_tolerance_nm", "enable_anti_windup"}, label)
    for key, expected in expected_vectors.items():
        actual = vector3(value[key], f"{label}.{key}")
        for i, (a, b) in enumerate(zip(actual, expected)):
            fixed_number(a, b, f"{label}.{key}[{i}]")
    fixed_number(value["moment_gap_tolerance_nm"], 1e-10, f"{label}.moment_gap_tolerance_nm")
    if type(value["enable_anti_windup"]) is not bool or value["enable_anti_windup"] != anti_windup:
        raise ValueError(f"{label}: unexpected anti-windup switch")


def compare_rate_integral_cases(cases):
    comparisons = []
    for case in cases:
        name = case["name"]
        saturated = name != "rate_mixed_request"
        anti_windup = name != "integral_saturation_off"
        input_keys = {"reference_rate_radps", "measured_rate_radps", "controller_parameters"}
        output_keys = {"rate_error_radps", "raw_moment_nm", "limited_moment_nm", "integral_before_nm", "integral_after_compute_nm"}
        if saturated:
            input_keys |= {"control_period_s", "mass_kg", "requested_total_thrust_n", "actuator_parameters"}
            output_keys |= {"integral_after_update_nm", "raw_rotor_thrust_n", "limited_rotor_thrust_n", "command_rotor_speed_radps", "reconstructed_total_thrust_n", "reconstructed_moment_nm", "allocation_is_feasible"}
        inputs = require_keys(case["input"], input_keys, f"{name}.input")
        outputs = require_keys(case["output"], output_keys, f"{name}.output")
        expected_reference = [0.0, 0.0, 1.8] if saturated else [0.18, -0.14, 0.10]
        expected_measurement = [0.0, 0.0, 0.0] if saturated else [0.02, -0.04, 0.01]
        for key, expected in [("reference_rate_radps", expected_reference), ("measured_rate_radps", expected_measurement)]:
            if vector3(inputs[key], f"{name}.{key}") != expected:
                raise ValueError(f"{name}.{key}: differs from the fixed common input")
        check_rate_parameters(inputs["controller_parameters"], saturated, anti_windup, f"{name}.controller_parameters")
        # These fixed references were derived before the C++ export. They do not
        # reconstruct a controller trajectory or reuse the reported outputs.
        expected_error = [0.0, 0.0, 1.8] if saturated else [0.16, -0.10, 0.09]
        expected_raw = [0.0, 0.0, 0.432] if saturated else [0.0384, -0.018, 0.0216]
        expected_limited = [0.0, 0.0, 0.035] if saturated else expected_raw
        error = vector3(outputs["rate_error_radps"], f"{name}.rate_error_radps")
        raw = vector3(outputs["raw_moment_nm"], f"{name}.raw_moment_nm")
        limited = vector3(outputs["limited_moment_nm"], f"{name}.limited_moment_nm")
        before = vector3(outputs["integral_before_nm"], f"{name}.integral_before_nm")
        after_compute = vector3(outputs["integral_after_compute_nm"], f"{name}.integral_after_compute_nm")
        item = {
            "name": name,
            "max_rate_error_radps": max_vector_error(error, expected_error),
            "max_raw_moment_error_nm": max_vector_error(raw, expected_raw),
            "max_limited_moment_error_nm": max_vector_error(limited, expected_limited),
            "max_integral_error_nm": max(max_vector_error(before, [0.0]*3), max_vector_error(after_compute, [0.0]*3)),
        }
        numerical_keys = [key for key in item if key != "name"]
        if saturated:
            fixed_number(inputs["control_period_s"], 0.020, f"{name}.control_period_s")
            fixed_number(inputs["mass_kg"], 1.5, f"{name}.mass_kg")
            requested_thrust = fixed_number(inputs["requested_total_thrust_n"], 1.5*GRAVITY_MPS2, f"{name}.requested_total_thrust_n")
            expected_actuator = {
                "arm_length_m": 0.2,
                "thrust_coefficient_n_per_radps_squared": 1e-5,
                "torque_coefficient_nm_per_radps_squared": 2e-7,
                "max_rotor_speed_radps": 610.0,
            }
            actuator = require_keys(inputs["actuator_parameters"], expected_actuator, f"{name}.actuator_parameters")
            for key, expected in expected_actuator.items():
                fixed_number(actuator[key], expected, f"{name}.actuator_parameters.{key}")

            # Independent pure-yaw balance: f+/- = T/4 +/- Mz/(4*gamma).
            # Rotor reaction signs are [+,-,+,-]; no 4x4 LU solve is copied.
            kf, gamma, speed_limit = 1e-5, 2e-7/1e-5, 610.0
            offset = 0.035 / (4.0*gamma)
            expected_rotor_raw = [requested_thrust/4.0 + sign*offset for sign in (1, -1, 1, -1)]
            force_limit = kf*speed_limit**2
            expected_rotor_limited = [min(force_limit, max(0.0, f)) for f in expected_rotor_raw]
            expected_speed = [math.sqrt(f/kf) for f in expected_rotor_limited]
            expected_static_moment = [0.0, 0.0, gamma*sum(sign*f for sign, f in zip((1, -1, 1, -1), expected_rotor_limited))]
            after_update = vector3(outputs["integral_after_update_nm"], f"{name}.integral_after_update_nm")
            expected_integral = [0.0, 0.0, 0.0 if anti_windup else 0.00432]
            item["max_integral_error_nm"] = max(item["max_integral_error_nm"], max_vector_error(after_update, expected_integral))
            rotor_raw = vector4(outputs["raw_rotor_thrust_n"], f"{name}.raw_rotor_thrust_n")
            rotor_limited = vector4(outputs["limited_rotor_thrust_n"], f"{name}.limited_rotor_thrust_n")
            speed = vector4(outputs["command_rotor_speed_radps"], f"{name}.command_rotor_speed_radps")
            static_moment = vector3(outputs["reconstructed_moment_nm"], f"{name}.reconstructed_moment_nm")
            static_thrust = finite_number(outputs["reconstructed_total_thrust_n"], f"{name}.reconstructed_total_thrust_n")
            feasible = outputs["allocation_is_feasible"]
            if type(feasible) is not bool:
                raise ValueError(f"{name}.allocation_is_feasible: expected a boolean")
            item.update(
                max_rotor_thrust_error_n=max(max_vector_error(rotor_raw, expected_rotor_raw), max_vector_error(rotor_limited, expected_rotor_limited)),
                max_rotor_speed_error_radps=max_vector_error(speed, expected_speed),
                max_reconstructed_moment_error_nm=max_vector_error(static_moment, expected_static_moment),
                reconstructed_thrust_error_n=abs(static_thrust-sum(expected_rotor_limited)),
            )
            numerical_keys += ["max_rotor_thrust_error_n", "max_rotor_speed_error_radps", "max_reconstructed_moment_error_nm", "reconstructed_thrust_error_n"]
            item["controller_limited_observed"] = max_vector_error(raw, limited) > 1e-10
            item["allocation_saturation_observed"] = not feasible and max_vector_error(rotor_raw, rotor_limited) > 1e-10
            item["saturation_direction_ok"] = raw[2]-static_moment[2] > 1e-10
        item["passed"] = all(item[key] <= ABS_TOLERANCE for key in numerical_keys) and all(
            item.get(key, True) for key in ("controller_limited_observed", "allocation_saturation_observed", "saturation_direction_ok")
        )
        comparisons.append(item)
    return comparisons


def compare_document(document):
    if not isinstance(document, dict) or type(document.get("schema_version")) is not int:
        raise ValueError("expected an integer common-vector schema_version")
    if document["schema_version"] == 1:
        return compare_acceleration_document(document)
    require_keys(document, {"schema_version", "scope", "gravity_mps2", "limits", "attitude_parameters", "cases"}, "document")
    version = document["schema_version"]
    expected_scopes = {2: "acceleration_and_attitude", 3: "cascade_common_vectors"}
    if version not in expected_scopes or document["scope"] != expected_scopes[version]:
        raise ValueError("unsupported common-vector schema/scope")
    expected_names = tuple(EXPECTED_INPUTS) + ATTITUDE_NAMES + (RATE_INTEGRAL_NAMES if version == 3 else ())
    cases = document["cases"]
    if not isinstance(cases, list) or len(cases) != len(expected_names):
        raise ValueError(f"expected exactly {len(expected_names)} common-vector cases")
    by_name = {}
    for case in cases:
        require_keys(case, {"name", "input", "output"}, "case")
        name = case["name"]
        if not isinstance(name, str) or name not in expected_names or name in by_name:
            raise ValueError("case names must match the fixed names without duplicates")
        by_name[name] = case
    legacy_document = {key: document[key] for key in ("gravity_mps2", "limits")}
    legacy_document.update(schema_version=1, scope="acceleration_only", cases=[by_name[name] for name in EXPECTED_INPUTS])
    comparisons = compare_acceleration_document(legacy_document) + compare_attitude_cases(
        [by_name[name] for name in ATTITUDE_NAMES], document["attitude_parameters"]
    )
    if version == 3:
        comparisons += compare_rate_integral_cases([by_name[name] for name in RATE_INTEGRAL_NAMES])
    return comparisons


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cpp-results", required=True, type=Path, help="actual C++ --common-vectors JSON file")
    args = parser.parse_args(argv)
    try:
        with args.cpp_results.open(encoding="utf-8") as stream:
            document = json.load(stream, object_pairs_hook=unique_object)
        comparisons = compare_document(document)
    except (OSError, ValueError, TypeError, OverflowError) as error:
        print(f"compare_cascade_common_vectors: {error}", file=sys.stderr)
        return 1
    for item in comparisons:
        if "max_raw_moment_error_nm" in item:
            numeric_keys = ["max_rate_error_radps", "max_raw_moment_error_nm", "max_limited_moment_error_nm", "max_integral_error_nm"]
            flag_keys = []
            if "max_rotor_thrust_error_n" in item:
                numeric_keys += ["max_rotor_thrust_error_n", "max_rotor_speed_error_radps", "max_reconstructed_moment_error_nm", "reconstructed_thrust_error_n"]
                flag_keys = ["controller_limited_observed", "allocation_saturation_observed", "saturation_direction_ok"]
            fields = [f"common_vector={item['name']}"]
            fields += [f"{key}={item[key]:.12g}" for key in numeric_keys]
            fields += [f"{key}={str(item[key]).lower()}" for key in flag_keys]
            fields.append(f"validation={'PASS' if item['passed'] else 'FAIL'}")
            print(" ".join(fields))
            continue
        if "max_raw_rate_error_radps" in item:
            print(
                f"common_vector={item['name']} "
                f"max_raw_rate_error_radps={item['max_raw_rate_error_radps']:.12g} "
                f"max_limited_rate_error_radps={item['max_limited_rate_error_radps']:.12g} "
                f"max_error_rotation_matrix_error={item['max_error_rotation_matrix_error']:.12g} "
                f"error_quaternion_norm_error={item['error_quaternion_norm_error']:.12g} "
                f"canonical_error_sign_ok={str(item['canonical_error_sign_ok']).lower()} "
                f"validation={'PASS' if item['passed'] else 'FAIL'}"
            )
            continue
        print(
            f"common_vector={item['name']} "
            f"max_acceleration_error_mps2={item['max_acceleration_error_mps2']:.12g} "
            f"thrust_error_n={item['thrust_error_n']:.12g} "
            f"max_rotation_matrix_error={item['max_rotation_matrix_error']:.12g} "
            f"validation={'PASS' if item['passed'] else 'FAIL'}"
        )
    passed = all(item["passed"] for item in comparisons)
    comparison_name = "acceleration_common_vectors" if document["schema_version"] == 1 else "cascade_common_vectors"
    print(
        f"comparison={comparison_name} cases={len(comparisons)} "
        f"absolute_tolerance={ABS_TOLERANCE:g} validation={'PASS' if passed else 'FAIL'}"
    )
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
