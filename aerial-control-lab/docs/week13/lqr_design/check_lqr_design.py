"""Week13 offline LQR design and residual checks, supplied by Codex (G).

Uses the existing exact two-state model. This does not execute C++ or validate
sampled RK4 trajectories, clipping, state estimation, or a full aircraft.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import scipy
from scipy.linalg import solve_discrete_are


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--model-source", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(f"Preserve existing result: {args.output}")
    model_source = args.model_source or (
        Path(__file__).resolve().parents[3]
        / "cpp/New_apps/src/roll_rate_lqr.cpp"
    )

    # Fixed teaching model and scales from the Week13 plan; no tuning sweep.
    inertia = 0.04  # kg*m^2
    motor_tau = 0.05  # s
    control_period = 0.02  # s
    rho = np.exp(-control_period / motor_tau)
    ad = np.array([[1.0, motor_tau * (1.0 - rho) / inertia], [0.0, rho]])
    bd = np.array([
        [(control_period - motor_tau * (1.0 - rho)) / inertia],
        [1.0 - rho],
    ])
    sx = np.diag([0.2, 0.04])  # state units: rad/s, N*m
    su = 0.04  # N*m
    fn = np.linalg.solve(sx, ad @ sx)
    gn = np.linalg.solve(sx, bd * su)
    q = np.diag([1.0, 0.1])
    tolerance = 1e-10
    planned_gains = {
        1: np.array([[0.189718156982, 0.247957328844]]),
        4: np.array([[0.097454920933, 0.124922151533]]),
    }
    designs = []
    for r_value in (1, 4):
        r = np.array([[float(r_value)]])
        p = solve_discrete_are(fn, gn, q, r)
        gain_denominator = r + gn.T @ p @ gn
        kn = np.linalg.solve(gain_denominator, gn.T @ p @ fn)
        # u = Su*nu, z = Sx^-1*delta_x; K has physical input/output units.
        k = su * np.linalg.solve(sx.T, kn.T).T
        closed_normalized = fn - gn @ kn
        closed_physical = ad - bd @ k

        # Substitute into the defining DARE rather than trusting solver return.
        dare_residual = (
            fn.T @ p @ fn - p
            - (fn.T @ p @ gn)
            @ np.linalg.solve(gain_denominator, gn.T @ p @ fn)
            + q
        )
        lyapunov_residual = (
            closed_normalized.T @ p @ closed_normalized - p
            + q + kn.T @ r @ kn
        )
        p_eigenvalues = np.linalg.eigvalsh(p)
        poles = np.linalg.eigvals(closed_normalized)
        checks = {
            "all_finite": bool(all(np.isfinite(a).all() for a in (p, kn, k, poles))),
            "P_symmetric_fro": float(np.linalg.norm(p - p.T, ord="fro")),
            "P_min_eigenvalue": float(p_eigenvalues.min()),
            "DARE_residual_fro": float(np.linalg.norm(dare_residual, ord="fro")),
            "Lyapunov_residual_fro": float(np.linalg.norm(lyapunov_residual, ord="fro")),
            "max_pole_modulus": float(np.abs(poles).max()),
            "gain_vs_rounded_plan_max_abs": float(np.abs(k - planned_gains[r_value]).max()),
            "physical_vs_normalized_poles_max_abs": float(np.abs(
                np.sort_complex(np.linalg.eigvals(closed_physical))
                - np.sort_complex(poles)
            ).max()),
        }
        passed = (
            checks["all_finite"]
            and checks["P_symmetric_fro"] <= tolerance
            and checks["P_min_eigenvalue"] > 0.0
            and checks["DARE_residual_fro"] <= tolerance
            and checks["Lyapunov_residual_fro"] <= tolerance
            and checks["max_pole_modulus"] < 1.0
            and checks["gain_vs_rounded_plan_max_abs"] <= tolerance
            and checks["physical_vs_normalized_poles_max_abs"] <= tolerance
        )
        designs.append({
            "R": r_value,
            "P_normalized": p.tolist(),
            "K_normalized": kn.tolist(),
            "K_physical": k.tolist(),
            "closed_loop_poles": [
                {"real": float(v.real), "imag": float(v.imag)} for v in poles
            ],
            "checks": checks,
            "passed": bool(passed),
        })
        print(f"R={r_value} P={p.tolist()} K={k.tolist()}")
        print(f"checks={json.dumps(checks)} passed={passed}")

    summary = {
        "executed_at_utc": datetime.now(timezone.utc).isoformat(),
        "executor": "Codex offline Python (G)",
        "provenance": "G: script, design, checks, and report; no learner mastery inferred",
        "python_executable": sys.executable,
        "numpy_version": np.__version__,
        "scipy_version": scipy.__version__,
        "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "model_source": str(model_source.resolve()),
        "model_source_sha256": hashlib.sha256(model_source.read_bytes()).hexdigest(),
        "parameters": {"Jx_kg_m2": inertia, "tau_m_s": motor_tau, "Tc_s": control_period},
        "state_order": ["omega_x_rad_s", "Mx_actual_N_m"],
        "reference": "[omega_ref, 0], fixed during the design interval",
        "deviation": "actual minus reference",
        "state_scales": [0.2, 0.04],
        "input_scale_N_m": su,
        "Ad": ad.tolist(), "Bd": bd.tolist(),
        "Fn": fn.tolist(), "Gn": gn.tolist(), "Q": q.tolist(),
        "residual_tolerance_fro": tolerance,
        "K_physical_units": ["N*m/(rad/s)", "dimensionless"],
        "scope": "Fixed-reference unconstrained two-state linear model with exact ZOH and full-state feedback; no C++ execution, clipping or trajectory validation.",
        "designs": designs,
        "passed": all(d["passed"] for d in designs),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
