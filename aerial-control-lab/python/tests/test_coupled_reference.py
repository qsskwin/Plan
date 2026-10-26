"""第十周辅助验证器的定向保护测试，来源 G。

所有 CSV 样本均为内存中的合成测试夹具，不是 C++ 运行输出。
冻结状态夹具只用于检查格式和保护条件，必须不能通过实际动力学轨迹对照。
"""

import copy
from contextlib import redirect_stderr, redirect_stdout
import csv
import io
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import analyze_coupled_rigid_body_trajectory as reference


def synthetic_groups():
    # SciPy 的 intrinsic ZYX 只用于合成夹具和转换单测，不参与 18 维参考求解。
    xyzw = Rotation.from_euler("ZYX", [30.0, -15.0, 20.0], degrees=True).as_quat()
    state = [*reference.POSITION_0, *reference.VELOCITY_0, *xyzw[[3, 0, 1, 2]], *reference.OMEGA_0]
    groups = {}
    for name, (dt_s, steps) in reference.CASE_SPECS.items():
        samples = []
        for index in range(steps + 1):
            sample = dict.fromkeys(reference.FIELDS[1:], 0.0)
            sample.update(zip(reference.FIELDS[8:21], state))
            sample.update(zip(reference.FIELDS[5:8], reference.INERTIA))
            sample.update(time_s=index * dt_s, integration_step_s=dt_s, integration_steps=steps,
                          mass_kg=reference.MASS_KG, total_thrust_n=reference.THRUST_N)
            samples.append(sample)
        groups[name] = samples
    return groups


def encode_fixture(groups, header=reference.FIELDS):
    output = io.StringIO(newline="")
    writer = csv.writer(output)
    writer.writerow(header)
    for name, samples in groups.items():
        for sample in samples:
            writer.writerow([name, *(sample[field] for field in reference.FIELDS[1:])])
    return output.getvalue()


class CoupledReferenceChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fixture = synthetic_groups()
        cls.solution, cls.reference_report = reference.build_checked_reference(np.linspace(0.0, 2.0, 801))

    def test_independent_initial_matrix_and_physical_derivative(self):
        expected = Rotation.from_euler("ZYX", [30.0, -15.0, 20.0], degrees=True).as_matrix()
        np.testing.assert_allclose(reference.initial_rotation(), expected, rtol=0.0, atol=4e-16)
        initial = reference.initial_reference_state()
        derivative = reference.reference_derivative(0.0, initial)
        np.testing.assert_allclose(derivative[:3], [0.4, -0.3, 0.2], rtol=0.0, atol=0.0)
        np.testing.assert_allclose(derivative[3:6], [0.3108022928, 3.2778006336, 2.6856619475], rtol=0.0, atol=1e-10)
        np.testing.assert_allclose(derivative[15:18], [-3.0, 2.0, -0.5], rtol=0.0, atol=1e-14)
        # 叉乘方向用小转角的右乘外部旋转核对，不复写待测 Rdot 实现。
        epsilon = 1e-7
        advanced = expected @ Rotation.from_rotvec(reference.OMEGA_0 * epsilon).as_matrix()
        np.testing.assert_allclose((advanced - expected) / epsilon,
                                   derivative[6:15].reshape(3, 3), rtol=0.0, atol=7e-7)

    def test_reference_selfcheck_and_json_serialization(self):
        self.assertTrue(self.reference_report["passed"])
        self.assertGreaterEqual(self.reference_report["monitor_samples"], 4001)
        json.dumps(self.reference_report, allow_nan=False)
        np.testing.assert_array_equal(reference.evaluate_reference(self.solution, np.array([0.0]))[0],
                                       reference.initial_reference_state())
        for times in ([-0.1, 1.0], [0.0, 2.1], [0.0, 0.0], [1.0, 0.0], [float("nan")]):
            with self.subTest(times=times), self.assertRaises(ValueError):
                reference.evaluate_reference(self.solution, np.array(times))

    def test_quaternion_conversion_is_sign_invariant_and_checks_norm_first(self):
        xyzw = Rotation.from_euler("ZYX", [30.0, -15.0, 20.0], degrees=True).as_quat()
        q = xyzw[[3, 0, 1, 2]]
        matrices = reference.cpp_quaternions_to_matrices(np.array([q, -q]))
        np.testing.assert_allclose(matrices, [reference.initial_rotation()] * 2, rtol=0.0, atol=4e-16)
        for invalid in (q * 2.0, np.zeros(4), np.array([np.nan, 0, 0, 0])):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                reference.cpp_quaternions_to_matrices(np.array([invalid]))

    def test_exact_csv_schema_order_counts_and_nonfinite_protection(self):
        valid_text = encode_fixture(self.fixture)
        self.assertEqual(sum(len(items) for items in reference.parse_csv(valid_text).values()), 1403)
        bad_headers = [reference.FIELDS[:-1], (*reference.FIELDS[:-1], "time_s"),
                       ("time_s", "case", *reference.FIELDS[2:])]
        for header in bad_headers:
            with self.subTest(header=header), self.assertRaises(ValueError):
                reference.parse_csv(encode_fixture(self.fixture, header))
        rows = list(csv.reader(io.StringIO(valid_text)))
        for field, value in (("integration_steps", "200.0"), ("q_w", "nan"), ("p_n_m", "inf"), ("mass_kg", "")):
            changed = copy.deepcopy(rows)
            changed[1][reference.FIELDS.index(field)] = value
            buffer = io.StringIO()
            csv.writer(buffer).writerows(changed)
            with self.subTest(field=field), self.assertRaises(ValueError):
                reference.parse_csv(buffer.getvalue())
        for bad_text in (valid_text + "\n", valid_text + valid_text.splitlines()[1] + "\n"):
            with self.subTest(case="blank_or_repeated_block"), self.assertRaises(ValueError):
                reference.parse_csv(bad_text)
        groups = copy.deepcopy(self.fixture)
        groups[next(iter(groups))].pop()
        with self.assertRaises(ValueError):
            reference.validate_csv_groups(reference.parse_csv(encode_fixture(groups)))

    def test_csv_guards_cover_every_parameter_input_initial_state_and_time(self):
        # 分别污染中途样本，确认不是只检查首行。
        corruptions = [(field, 1, 0.1) for field in (
            "integration_step_s", "integration_steps", "mass_kg", "inertia_x_kg_m2", "inertia_y_kg_m2",
            "inertia_z_kg_m2", "total_thrust_n", "held_moment_x_nm", "held_moment_y_nm", "held_moment_z_nm",
        )]
        corruptions += [(field, 0, 0.1) for field in (*reference.FIELDS[8:14], *reference.FIELDS[18:21])]
        corruptions += [("time_s", 1, 0.001), ("q_w", 1, 0.01), ("raw_quaternion_norm_error", 1, -0.1)]
        for field, index, offset in corruptions:
            groups = copy.deepcopy(self.fixture)
            groups[next(iter(groups))][index][field] += offset
            with self.subTest(field=field), self.assertRaises(ValueError):
                reference.validate_csv_groups(groups)
        # 单位范数仍然正确但初始姿态错误，以及重复时刻，都必须被拒绝。
        for kind in ("wrong_initial_rotation", "duplicate_time"):
            groups = copy.deepcopy(self.fixture)
            samples = groups[next(iter(groups))]
            if kind == "wrong_initial_rotation":
                samples[0].update(zip(reference.FIELDS[14:18], [1.0, 0.0, 0.0, 0.0]))
            else:
                samples[1]["time_s"] = 0.0
            with self.subTest(kind=kind), self.assertRaises(ValueError):
                reference.validate_csv_groups(groups)

    def test_frozen_synthetic_fixture_cannot_pass_dynamics_comparison(self):
        trajectories = reference.validate_csv_groups(reference.parse_csv(encode_fixture(self.fixture)))
        analysis, _ = reference.analyze_trajectories(trajectories, self.solution, self.reference_report)
        self.assertFalse(analysis["passed"])
        for case in analysis["cases"].values():
            self.assertFalse(case["trajectory_errors"]["position_m"]["passed"])
            self.assertFalse(case["trajectory_errors"]["rotation_frobenius"]["passed"])
        json.dumps(analysis, allow_nan=False)

    def test_common_times_match_by_time_and_reject_missing_interior_samples(self):
        available = np.array([0.0, 0.005, 0.01, 0.015, 0.02])
        np.testing.assert_array_equal(reference.match_common_times(available, np.array([0.0, 0.01, 0.02])), [0, 2, 4])
        with self.assertRaises(ValueError):
            reference.match_common_times(available, np.array([0.0, 0.012, 0.02]))

    def test_vector_momentum_guard_detects_direction_change_with_constant_magnitude(self):
        states = np.tile(reference.initial_reference_state(), (2, 1))
        states[1, 6:15] = (Rotation.from_rotvec([0.0, 0.0, 0.5]).as_matrix() @ reference.initial_rotation()).ravel()
        momentum_norms = [np.linalg.norm(state[6:15].reshape(3, 3) @ (reference.INERTIA * state[15:18])) for state in states]
        self.assertAlmostEqual(*momentum_norms, places=14)
        metrics = reference.conservation_metrics(states, np.array([0.0, 1.0]), 1e-6)
        self.assertTrue(metrics["rotational_energy_relative_drift"]["passed"])
        self.assertFalse(metrics["inertial_angular_momentum_vector_relative_drift"]["passed"])
        self.assertEqual(metrics["inertial_angular_momentum_vector_relative_drift"]["time_s"], 1.0)

    def test_cli_preserves_sources_and_keeps_synthetic_input_provenance(self):
        with TemporaryDirectory(prefix="week10-validator-test-") as directory:
            root = Path(directory)
            fixture_path = root / "synthetic_fixture.csv"
            original_bytes = encode_fixture(self.fixture).encode("utf-8")
            fixture_path.write_bytes(original_bytes)
            sentinel = root / "existing_result.txt"
            sentinel.write_text("preserve me", encoding="utf-8")
            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                exit_code = reference.main(["--input", str(fixture_path), "--output-dir", str(root)])
            self.assertEqual(exit_code, 1)
            results = list(root.glob("trajectory_analysis-*/analysis.json"))
            self.assertEqual(len(results), 1)
            report = json.loads(results[0].read_text(encoding="utf-8"))
            self.assertEqual(report["source"]["kind"], "supplied_csv_origin_unverified")
            self.assertEqual(report["cpp_validation"], "CSV_NUMERICAL_CHECKS_FAIL")
            self.assertEqual(fixture_path.read_bytes(), original_bytes)
            self.assertEqual(sentinel.read_text(encoding="utf-8"), "preserve me")
            self.assertFalse(list(root.rglob("cpp_coupled_trajectory.csv")))
            invalid = root / "synthetic_bad_header.csv"
            invalid.write_text("not,the,coupled,schema\n", encoding="utf-8")
            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                exit_code = reference.main(["--input", str(invalid), "--output-dir", str(root)])
            self.assertEqual(exit_code, 1)
            self.assertEqual(len(list(root.glob("trajectory_analysis-*"))), 2)
            failures = list(root.glob("trajectory_analysis-*/failure.json"))
            self.assertEqual(len(failures), 1)
            self.assertIn("header", json.loads(failures[0].read_text(encoding="utf-8"))["failure_reason"])


if __name__ == "__main__":
    unittest.main()
