"""G: review saved acceptance files; never run C++, CTest or integration."""

import csv
import hashlib
import io
import json
from collections import Counter
from pathlib import Path


ROOT = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parent
closed_path = ROOT / "docs/week11/actuated_closed_loop_analysis/run-20261102T071545Z-ea094b41/verification.json"
closed_bytes = closed_path.read_bytes()
closed = json.loads(closed_bytes)
prior_path = Path(closed["reused_open_loop_evidence"]["prior_report"])
prior_bytes = prior_path.read_bytes()
prior = json.loads(prior_bytes)
csv_path = Path(closed["source_csv"])
payload = csv_path.read_bytes()
accepted = (prior_path.parent / "input_trajectory.csv").read_bytes()
checks = []


def digest(data):
    return hashlib.sha256(data).hexdigest()


def check(name, condition, detail):
    checks.append({"check": name, "pass": bool(condition), "detail": detail})


def all_saved_pass(value):
    if isinstance(value, dict):
        return all((v is True if k == "pass" else all_saved_pass(v)) for k, v in value.items())
    if isinstance(value, list):
        return all(all_saved_pass(v) for v in value)
    return True


check("current_csv_hash", digest(payload) == closed["source_sha256"] == "6ef7887aba615588886e659ac83495e0806cd90e44400e300287972ebd19a7c4", digest(payload))
check("current_csv_size", len(payload) == closed["source_bytes"], len(payload))
check("closed_input_copy", payload == (closed_path.parent / "input_trajectory.csv").read_bytes(), "byte comparison")
check("prior_report_hash", digest(prior_bytes) == closed["reused_open_loop_evidence"]["prior_report_sha256"], digest(prior_bytes))
check("prior_report_copy", prior_bytes == (closed_path.parent / "reused_open_loop_verification.json").read_bytes(), "byte comparison")
check("prior_csv_hash", digest(accepted) == prior["source_sha256"] == closed["reused_open_loop_evidence"]["accepted_csv_sha256"], digest(accepted))
check("prior_source_copy", Path(prior["source_csv"]).read_bytes() == accepted, "byte comparison")
check("unchanged_open_loop_prefix", payload.startswith(accepted) and len(accepted) == closed["reused_open_loop_evidence"]["prefix_bytes"], len(accepted))
check("closed_saved_results", closed["pass"] and all_saved_pass(closed), "saved results, not recomputed")
check("prior_saved_results", prior["pass"] and all_saved_pass(prior), "saved results, not recomputed")
for name, expected in closed["analyzer_snapshots"].items():
    check("closed_snapshot_" + name, digest((closed_path.parent / name).read_bytes()) == expected, expected)
    check("current_analyzer_" + name, digest((ROOT / "python" / name).read_bytes()) == expected, expected)
for name, key in [("analyze_actuated_roll_trajectory.py", "analyzer_sha256"), ("analyze_actuated_open_loop_trajectory.py", "symmetric_analyzer_sha256")]:
    check("prior_snapshot_" + name, digest((prior_path.parent / name).read_bytes()) == prior[key], prior[key])

reader = csv.DictReader(io.StringIO(payload.decode("utf-8-sig"), newline=""))
rows = list(reader)
names = ["hover_hold", "zero_speed_startup", "open_loop_roll", "roll_rate_p_baseline"]
counts = Counter(row["case_name"] for row in rows)
check("csv_shape_and_order", len(reader.fieldnames) == len(set(reader.fieldnames)) == 70 and len(rows) == 8004 and [r["case_name"] for r in rows] == [n for n in names for _ in range(2001)], dict(counts))
parameters = {"dt_s": 0.001, "mass_kg": 1.5, "inertia_x_kg_m2": 0.04, "inertia_y_kg_m2": 0.03, "inertia_z_kg_m2": 0.04, "gravity_mps2": 9.80665, "tau_m_s": 0.05, "arm_length_m": 0.2, "k_f_n_per_radps_squared": 1e-5, "k_q_nm_per_radps_squared": 2e-7, "max_command_radps": 1000.0}
check("csv_fixed_parameters", all(float(r[k]) == v for r in rows for k, v in parameters.items()), parameters)
check("csv_time_grid", all(abs(float(rows[c * 2001 + i]["time_s"]) - i * 0.001) < 1e-12 for c in range(4) for i in range(2001)), "each case: 0 to 2 s, dt=0.001 s")
summaries = {}
for c, name in enumerate(names):
    group = rows[c * 2001:(c + 1) * 2001]
    a, b = group[0], group[-1]
    summaries[name] = {"samples": len(group), "initial_actual_thrust_n": float(a["actual_thrust_n"]), "initial_request_mx_nm": float(a["request_mx_nm"]), "initial_actual_mx_nm": float(a["actual_mx_nm"]), "final_actual_thrust_n": float(b["actual_thrust_n"]), "final_actual_mx_nm": float(b["actual_mx_nm"]), "final_omega_x_radps": float(b["omega_x_radps"]), "final_down_position_m": float(b["p_d_m"]), "final_down_velocity_mps": float(b["v_d_mps"]), "control_updates_in_saved_csv": sum(int(r["control_updated"]) for r in group)}

protected = [ROOT.parent / "\u603b\u4f53\u89c4\u5212.md", next((ROOT.parent / "week_plan/week11").glob("*2026-10-19*.md"))]
protected += [ROOT / p for p in ["CMakeLists.txt", "CMakePresets.json", "cpp/New_apps/apps/actuated_rigid_body_demo.cpp", "cpp/New_apps/include/core/roll_rate_p.hpp", "cpp/New_apps/src/roll_rate_p.cpp", "cpp/New_apps/src/quadrotor_actuator.cpp", "cpp/New_apps/src/motor_lag.cpp", "cpp/New_apps/src/actuated_rigid_body_dynamics.cpp", "cpp/New_apps/tests/actuated_rigid_body_dynamics_test.cpp", "cpp/src/integrators.cpp", "python/analyze_actuated_closed_loop_trajectory.py", "python/analyze_actuated_roll_trajectory.py", "python/analyze_actuated_open_loop_trajectory.py"]]
file_hashes = {str(p): digest(p.read_bytes()) for p in protected}
references = [closed_path.parent / "baseline_reference.csv", prior_path.parent / "roll_reference.csv"]
check("saved_references_present", all(p.is_file() and p.stat().st_size > 0 for p in references), "presence only; precision results reused from saved reports")
review = {
    "executor": "Codex Python evidence review (G)",
    "original_task_date": "2026-10-24",
    "actual_execution_date": "2026-11-04",
    "scope": "file hashes, archived acceptance, CSV metadata and result extraction; no reference integration or C++/CTest execution",
    "pass": all(c["pass"] for c in checks),
    "checks": checks,
    "input_csv": str(csv_path.relative_to(ROOT)),
    "input_sha256": digest(payload),
    "closed_report": str(closed_path.relative_to(ROOT)),
    "closed_report_sha256": digest(closed_bytes),
    "prior_report": str(prior_path.relative_to(ROOT)),
    "prior_report_sha256": digest(prior_bytes),
    "saved_check_counts_not_new_runs": {"baseline_trajectory_diagnostics": len(closed["baseline_checks"]["checks"]), "baseline_reference_precision": len(closed["reference_precision_check"]["checks"]), "baseline_checker_self_check": len(closed["checker_self_check"]["checks"]), "prior_symmetric": len(prior["symmetric_checks"]["checks"]), "prior_roll": len(prior["roll_checks"]["checks"])},
    "case_summaries": summaries,
    "baseline_saved_summary": closed["baseline_checks"]["summary"],
    "baseline_saved_checks": closed["baseline_checks"]["checks"],
    "protected_files_sha256": file_hashes,
    "reference_files_current_sha256": {str(p.relative_to(ROOT)): digest(p.read_bytes()) for p in references},
    "status": {"task_a_user_result_review": "pending", "task_b_integration_ctest": "pending user plugin execution", "task_c_explanation_and_weekly_report": "not started", "friday_tau_0_10_case": "explicitly skipped; do not reopen", "ratings_102_543_98": "not provided"},
}
if not review["pass"]:
    raise RuntimeError(json.dumps([c for c in checks if not c["pass"]]))
result = OUT / "evidence_review.json"
with result.open("x", encoding="utf-8", newline="\n") as handle:
    json.dump(review, handle, ensure_ascii=False, indent=2)
    handle.write("\n")
assert json.loads(result.read_text(encoding="utf-8")) == review
assert all(digest(Path(p).read_bytes()) == h for p, h in file_hashes.items())
print(json.dumps({"review": str(result.relative_to(ROOT)), "pass": review["pass"], "file_and_metadata_checks": len(checks), "cases": summaries, "baseline_saved_summary": review["baseline_saved_summary"]}, indent=2))
