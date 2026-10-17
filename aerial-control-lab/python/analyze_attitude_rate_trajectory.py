"""Validate and summarize the seven-state attitude-rate trajectory CSV.

This auxiliary analysis is Codex-generated (G). It reads samples produced by
the C++ executable and does not integrate the dynamics independently.
"""

import argparse
import csv
import io
import math
import os
import subprocess
from pathlib import Path


PROJECT_DIR = Path(__file__).resolve().parents[1]
BUILD_PRESET = "windows-mingw-gcc-debug" if os.name == "nt" else "ubuntu-gcc-debug"
EXECUTABLE = "attitude_rate_demo.exe" if os.name == "nt" else "attitude_rate_demo"
DEFAULT_BINARY = PROJECT_DIR / "build" / BUILD_PRESET / EXECUTABLE

FIELDS = (
    "case",
    "time_s",
    "q_w",
    "q_x",
    "q_y",
    "q_z",
    "omega_x_radps",
    "omega_y_radps",
    "omega_z_radps",
    "raw_quaternion_norm_error",
)
NUMERIC_FIELDS = FIELDS[1:]
EXPECTED_CASES = (
    "stationary",
    "initial yaw 90 then body roll",
    "constant negative roll moment",
    "torque-free three-axis coupling",
)
TORQUE_FREE_CASE = EXPECTED_CASES[-1]
INERTIA_KG_M2 = (0.02, 0.03, 0.04)
EXPECTED_SAMPLES_PER_CASE = 201
DT_S = 0.01
TIME_TOLERANCE_S = 1e-12
NORMALIZED_QUATERNION_NORM_ERROR_LIMIT = 1e-12
RELATIVE_CONSERVATION_LIMIT = 1e-6


def read_csv_text(input_path, binary):
    if input_path is not None:
        return input_path.read_text(encoding="utf-8-sig"), input_path

    result = subprocess.run(
        [str(binary), "--trajectory-csv"],
        check=True,
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    return result.stdout, binary


def parse_and_validate(csv_text):
    reader = csv.DictReader(io.StringIO(csv_text))
    if tuple(reader.fieldnames or ()) != FIELDS:
        raise ValueError(f"unexpected CSV fields: {reader.fieldnames}")

    samples_by_case = {case_name: [] for case_name in EXPECTED_CASES}
    encountered_case_order = []
    for row_number, row in enumerate(reader, start=2):
        if None in row or any(value is None for value in row.values()):
            raise ValueError(f"row {row_number} does not contain exactly {len(FIELDS)} fields")

        case_name = row["case"]
        if case_name not in samples_by_case:
            raise ValueError(f"row {row_number} has unknown case: {case_name!r}")
        if not encountered_case_order or encountered_case_order[-1] != case_name:
            encountered_case_order.append(case_name)

        try:
            numeric = {field: float(row[field]) for field in NUMERIC_FIELDS}
        except ValueError as error:
            raise ValueError(f"row {row_number} contains a nonnumeric value") from error
        if not all(math.isfinite(value) for value in numeric.values()):
            raise ValueError(f"row {row_number} contains a nonfinite value")
        if numeric["raw_quaternion_norm_error"] < 0.0:
            raise ValueError(f"row {row_number} has a negative raw quaternion norm error")
        samples_by_case[case_name].append(numeric)

    if encountered_case_order != list(EXPECTED_CASES):
        raise ValueError(f"unexpected case order: {encountered_case_order}")

    total_samples = sum(len(samples) for samples in samples_by_case.values())
    expected_total_samples = len(EXPECTED_CASES) * EXPECTED_SAMPLES_PER_CASE
    if total_samples != expected_total_samples:
        raise ValueError(f"expected {expected_total_samples} data rows, got {total_samples}")

    case_metrics = {}
    for case_name, samples in samples_by_case.items():
        if len(samples) != EXPECTED_SAMPLES_PER_CASE:
            raise ValueError(
                f"expected {EXPECTED_SAMPLES_PER_CASE} samples for {case_name}, got {len(samples)}"
            )

        max_raw_norm_error = 0.0
        max_normalized_norm_error = 0.0
        for sample_index, sample in enumerate(samples):
            expected_time_s = sample_index * DT_S
            if abs(sample["time_s"] - expected_time_s) > TIME_TOLERANCE_S:
                raise ValueError(
                    f"{case_name} sample {sample_index} has time {sample['time_s']}, "
                    f"expected {expected_time_s}"
                )

            quaternion_norm = math.sqrt(
                math.fsum(sample[field] ** 2 for field in ("q_w", "q_x", "q_y", "q_z"))
            )
            normalized_norm_error = abs(quaternion_norm - 1.0)
            if normalized_norm_error > NORMALIZED_QUATERNION_NORM_ERROR_LIMIT:
                raise ValueError(
                    f"{case_name} sample {sample_index} quaternion norm error "
                    f"{normalized_norm_error} exceeds the limit"
                )
            max_raw_norm_error = max(
                max_raw_norm_error, sample["raw_quaternion_norm_error"]
            )
            max_normalized_norm_error = max(
                max_normalized_norm_error, normalized_norm_error
            )

        case_metrics[case_name] = {
            "max_raw_quaternion_norm_error": max_raw_norm_error,
            "max_normalized_quaternion_norm_error": max_normalized_norm_error,
        }

    return samples_by_case, case_metrics


def cross(left, right):
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def rotate_body_to_ned(sample, vector_body):
    quaternion_vector = (sample["q_x"], sample["q_y"], sample["q_z"])
    twice_cross = tuple(2.0 * value for value in cross(quaternion_vector, vector_body))
    second_cross = cross(quaternion_vector, twice_cross)
    return tuple(
        vector_body[index]
        + sample["q_w"] * twice_cross[index]
        + second_cross[index]
        for index in range(3)
    )


def summarize_torque_free_conservation(samples):
    energies = []
    angular_momenta_ned = []
    for sample in samples:
        angular_rate_body = (
            sample["omega_x_radps"],
            sample["omega_y_radps"],
            sample["omega_z_radps"],
        )
        angular_momentum_body = tuple(
            inertia * angular_rate
            for inertia, angular_rate in zip(INERTIA_KG_M2, angular_rate_body)
        )
        energies.append(
            0.5
            * math.fsum(
                angular_rate * angular_momentum
                for angular_rate, angular_momentum in zip(
                    angular_rate_body, angular_momentum_body
                )
            )
        )
        angular_momenta_ned.append(rotate_body_to_ned(sample, angular_momentum_body))

    initial_energy = energies[0]
    initial_angular_momentum_ned = angular_momenta_ned[0]
    initial_angular_momentum_norm = math.sqrt(
        math.fsum(value * value for value in initial_angular_momentum_ned)
    )
    if initial_energy == 0.0 or initial_angular_momentum_norm == 0.0:
        raise ValueError("relative conservation metrics require nonzero initial references")

    max_relative_energy_change = max(
        abs(energy - initial_energy) / initial_energy for energy in energies
    )
    max_relative_angular_momentum_change = max(
        math.sqrt(
            math.fsum(
                (value - initial_value) ** 2
                for value, initial_value in zip(
                    angular_momentum_ned, initial_angular_momentum_ned
                )
            )
        )
        / initial_angular_momentum_norm
        for angular_momentum_ned in angular_momenta_ned
    )

    if max_relative_energy_change > RELATIVE_CONSERVATION_LIMIT:
        raise ValueError("torque-free relative energy change exceeds the limit")
    if max_relative_angular_momentum_change > RELATIVE_CONSERVATION_LIMIT:
        raise ValueError("torque-free inertial angular-momentum vector change exceeds the limit")

    return {
        "initial_energy_j": initial_energy,
        "initial_angular_momentum_ned_kg_m2ps": initial_angular_momentum_ned,
        "max_relative_energy_change": max_relative_energy_change,
        "max_relative_angular_momentum_ned_vector_change": (
            max_relative_angular_momentum_change
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, help="saved attitude_rate_demo trajectory CSV")
    parser.add_argument("--binary", type=Path, default=DEFAULT_BINARY)
    args = parser.parse_args()

    csv_text, source = read_csv_text(args.input, args.binary)
    samples_by_case, case_metrics = parse_and_validate(csv_text)
    conservation = summarize_torque_free_conservation(samples_by_case[TORQUE_FREE_CASE])

    print(f"source={source}")
    print(f"data_rows={sum(len(samples) for samples in samples_by_case.values())}")
    for case_name in EXPECTED_CASES:
        metrics = case_metrics[case_name]
        print(
            f"case={case_name},samples={len(samples_by_case[case_name])},"
            f"max_raw_quaternion_norm_error="
            f"{metrics['max_raw_quaternion_norm_error']:.17g},"
            f"max_normalized_quaternion_norm_error="
            f"{metrics['max_normalized_quaternion_norm_error']:.17g}"
        )
    print(f"initial_energy_j={conservation['initial_energy_j']:.17g}")
    print(
        "initial_angular_momentum_NED_kg_m2ps="
        + ",".join(
            f"{value:.17g}"
            for value in conservation["initial_angular_momentum_ned_kg_m2ps"]
        )
    )
    print(
        "max_relative_energy_change="
        f"{conservation['max_relative_energy_change']:.17g}"
    )
    print(
        "max_relative_angular_momentum_NED_vector_change="
        f"{conservation['max_relative_angular_momentum_ned_vector_change']:.17g}"
    )
    print("validation=PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
