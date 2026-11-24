"""Week13 Monday B: offline check of the actual-speed-to-wrench Jacobian (G)."""

import json
from pathlib import Path

import numpy as np


mass_kg = 1.5
gravity_mps2 = 9.80665
arm_length_m = 0.2
thrust_coefficient = 1e-5
reaction_torque_coefficient = 2e-7
speed_perturbation_radps = 0.1
row_tolerance = 1e-8

arm_projection_m = arm_length_m / np.sqrt(2.0)
hover_speed_radps = np.sqrt(mass_kg * gravity_mps2 / (4.0 * thrust_coefficient))
hover_speeds_radps = np.full(4, hover_speed_radps)

# Analytic Jacobian: rows [T, Mx, My, Mz], columns [Omega1, ..., Omega4].
# This is the derivative of the existing X-geometry mapping at equal hover speeds.
analytic_jacobian = 2.0 * hover_speed_radps * np.array(
    [
        [thrust_coefficient] * 4,
        [-arm_projection_m * thrust_coefficient] * 2
        + [arm_projection_m * thrust_coefficient] * 2,
        [arm_projection_m * thrust_coefficient,
         -arm_projection_m * thrust_coefficient,
         -arm_projection_m * thrust_coefficient,
         arm_projection_m * thrust_coefficient],
        [reaction_torque_coefficient, -reaction_torque_coefficient,
         reaction_torque_coefficient, -reaction_torque_coefficient],
    ]
)


def wrench_from_geometry(actual_speeds_radps):
    """Independent evaluation using r cross F plus signed rotor reaction torque."""
    a = arm_projection_m
    rotor_positions_m = np.array([[a, a, 0.0], [-a, a, 0.0],
                                  [-a, -a, 0.0], [a, -a, 0.0]])
    rotor_thrusts_n = thrust_coefficient * np.square(actual_speeds_radps)
    rotor_forces_n = np.zeros((4, 3))
    rotor_forces_n[:, 2] = -rotor_thrusts_n
    body_moment_nm = np.cross(rotor_positions_m, rotor_forces_n).sum(axis=0)
    reaction_signs = np.array([1.0, -1.0, 1.0, -1.0])
    body_moment_nm[2] += reaction_torque_coefficient * np.dot(
        reaction_signs, np.square(actual_speeds_radps)
    )
    return np.concatenate(([rotor_thrusts_n.sum()], body_moment_nm))


central_difference = np.empty((4, 4))
for rotor_index in range(4):
    speed_offset_radps = np.zeros(4)
    speed_offset_radps[rotor_index] = speed_perturbation_radps
    central_difference[:, rotor_index] = (
        wrench_from_geometry(hover_speeds_radps + speed_offset_radps)
        - wrench_from_geometry(hover_speeds_radps - speed_offset_radps)
    ) / (2.0 * speed_perturbation_radps)

max_error_per_row = np.max(np.abs(analytic_jacobian - central_difference), axis=1)
finite = bool(np.isfinite(analytic_jacobian).all()
              and np.isfinite(central_difference).all())
passed = finite and bool(np.all(max_error_per_row <= row_tolerance))

first_rotor_offset_radps = np.array([speed_perturbation_radps, 0.0, 0.0, 0.0])
hover_wrench = wrench_from_geometry(hover_speeds_radps)
exact_wrench_change = (
    wrench_from_geometry(hover_speeds_radps + first_rotor_offset_radps) - hover_wrench
)
linear_wrench_change = analytic_jacobian @ first_rotor_offset_radps
quadratic_remainder = speed_perturbation_radps**2 * np.array(
    [thrust_coefficient, -arm_projection_m * thrust_coefficient,
     arm_projection_m * thrust_coefficient, reaction_torque_coefficient]
)

result = {
    "executor": "Codex offline Python; no C++ execution or CTest",
    "scope": "actual rotor speed to thrust/body moment mapping at hover",
    "parameters": {
        "mass_kg": mass_kg, "gravity_mps2": gravity_mps2,
        "arm_length_m": arm_length_m, "thrust_coefficient": thrust_coefficient,
        "reaction_torque_coefficient": reaction_torque_coefficient,
    },
    "row_order": ["T", "Mx", "My", "Mz"],
    "column_order": ["Omega1", "Omega2", "Omega3", "Omega4"],
    "row_units": ["N/(rad/s)"] + ["N*m/(rad/s)"] * 3,
    "hover_speed_radps": float(hover_speed_radps),
    "hover_wrench": hover_wrench.tolist(),
    "analytic_jacobian": analytic_jacobian.tolist(),
    "central_difference_jacobian": central_difference.tolist(),
    "central_difference_step_radps": speed_perturbation_radps,
    "max_absolute_error_per_row": max_error_per_row.tolist(),
    "absolute_tolerance_per_row": [row_tolerance] * 4,
    "first_rotor_plus_0_1_radps": {
        "linear_wrench_change": linear_wrench_change.tolist(),
        "exact_wrench_change": exact_wrench_change.tolist(),
        "quadratic_remainder": quadratic_remainder.tolist(),
    },
    "passed": passed,
}
output_path = Path(__file__).with_name("verification.json")
output_path.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
                       + "\n", encoding="utf-8")
print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
if not passed:
    raise SystemExit("hover Jacobian check failed")
