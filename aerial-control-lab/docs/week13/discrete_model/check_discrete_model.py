"""Offline closed-form vs augmented matrix exponential check for Week13 (G).

This checks the mathematical formulas used in C++; it does not compile or run C++.
"""

import hashlib
import json
from pathlib import Path

import numpy as np
import scipy
from scipy.linalg import expm


inertia_kg_m2 = 0.04
time_constant_s = 0.05
control_period_s = 0.02
absolute_tolerance = 1e-12

continuous_a = np.array([[0.0, 1.0 / inertia_kg_m2],
                         [0.0, -1.0 / time_constant_s]])
continuous_b = np.array([0.0, 1.0 / time_constant_s])

# Closed-form expressions corresponding to makeRollRateLinearModel.
decay = np.exp(-control_period_s / time_constant_s)
one_minus_decay = 1.0 - decay
decay_integral_s = time_constant_s * one_minus_decay
closed_form_a = np.array([[1.0, decay_integral_s / inertia_kg_m2], [0.0, decay]])
closed_form_b = np.array([(control_period_s - decay_integral_s) / inertia_kg_m2,
                          one_minus_decay])

# Independent ZOH calculation: augment the state with a constant held input.
# exp([[A, B], [0, 0]] * Tc) contains Ad in its top-left block and Bd on the right.
# This avoids inverting A, which is singular for this model.
augmented_generator = np.zeros((3, 3))
augmented_generator[:2, :2] = continuous_a
augmented_generator[:2, 2] = continuous_b
augmented_transition = expm(augmented_generator * control_period_s)
reference_a = augmented_transition[:2, :2]
reference_b = augmented_transition[:2, 2]

a_error = float(np.max(np.abs(closed_form_a - reference_a)))
b_error = float(np.max(np.abs(closed_form_b - reference_b)))
passed = bool(a_error <= absolute_tolerance and b_error <= absolute_tolerance)

# Reuse the teaching example to distinguish derivative from endpoint state.
initial_state = np.array([0.10, 0.004])
held_request_nm = 0.020
initial_derivative = continuous_a @ initial_state + continuous_b * held_request_nm
reference_endpoint = reference_a @ initial_state + reference_b * held_request_nm

cpp_source = Path(__file__).resolve().parents[3] / "cpp/New_apps/src/roll_rate_lqr.cpp"
result = {
    "executor": "Codex offline Python",
    "scope": "closed-form formulas vs independent augmented matrix exponential",
    "cpp_executed": False,
    "cpp_source_sha256": hashlib.sha256(cpp_source.read_bytes()).hexdigest(),
    "scipy_version": scipy.__version__,
    "parameters": {
        "inertia_kg_m2": inertia_kg_m2,
        "time_constant_s": time_constant_s,
        "control_period_s": control_period_s,
    },
    "continuous_a": continuous_a.tolist(),
    "continuous_b": continuous_b.tolist(),
    "closed_form_discrete_a": closed_form_a.tolist(),
    "closed_form_discrete_b": closed_form_b.tolist(),
    "matrix_exponential_discrete_a": reference_a.tolist(),
    "matrix_exponential_discrete_b": reference_b.tolist(),
    "max_absolute_error_a": a_error,
    "max_absolute_error_b": b_error,
    "absolute_tolerance": absolute_tolerance,
    "example": {
        "initial_state": initial_state.tolist(),
        "held_request_nm": held_request_nm,
        "initial_derivative": initial_derivative.tolist(),
        "reference_endpoint_after_0_02_s": reference_endpoint.tolist(),
        "state_component_units": ["rad/s", "N*m"],
        "derivative_component_units": ["rad/s^2", "N*m/s"],
    },
    "passed": passed,
}
Path(__file__).with_name("verification.json").write_text(
    json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
    encoding="utf-8",
)
print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
if not passed:
    raise SystemExit("discrete model formula check failed")
