"""Reproduce the 2026-11-05 local roll-loop analysis (Codex G).

Scope: declared two-state linear roll/moment model; not the nonlinear
17-state C++ program, CTest, archived trajectory acceptance, or hardware.
All output goes to a new directory; existing results are never overwritten.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import uuid

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import scipy
from scipy import linalg, optimize, signal

J = 0.04
TAU = 0.05
KP = 0.08
REFERENCE = 0.5
CONTROL_PERIOD = 0.02


def calculate():
    k = KP / J
    den = np.array([J * TAU, J, KP])
    poles = np.roots(den)
    a, b = sorted((-poles).tolist())
    coef = np.array([REFERENCE,
                     -REFERENCE * b / (b - a),
                     REFERENCE * a / (b - a)])

    def rate(t):
        t = np.asarray(t)
        return coef[0] + coef[1] * np.exp(-a * t) + coef[2] * np.exp(-b * t)

    def rate_dot(t):
        return -a * coef[1] * np.exp(-a * t) - b * coef[2] * np.exp(-b * t)

    def channels(nu):
        s = 1j * np.asarray(nu)
        d = J * TAU * s**2 + J * s + KP
        loop = KP / (J * s * (1 + TAU * s))
        tracking = KP / d
        sensitivity = J * s * (1 + TAU * s) / d
        return {
            "L": loop, "T": tracking, "S": sensitivity,
            "Gd_actual": (1 + TAU * s) / d,
            "Gd_command": 1 / d, "CS": KP * sensitivity,
        }

    nu_gc = math.sqrt(
        2 * k * k / (1 + math.sqrt(1 + 4 * TAU * TAU * k * k))
    )
    pm_deg = 90 - math.degrees(math.atan(TAU * nu_gc))
    nu_bw = optimize.brentq(
        lambda nu: abs(channels(nu)["T"]) - 10 ** (-3 / 20), 1e-6, 1000
    )
    root_gc = optimize.brentq(
        lambda nu: abs(channels(nu)["L"]) - 1, 1e-6, 1000
    )
    peak = optimize.minimize_scalar(
        lambda lognu: -abs(channels(math.exp(lognu))["S"]),
        bounds=(-12, 12), method="bounded",
        options={"xatol": 1e-12},
    )
    nu_ms = math.exp(peak.x)
    x_roots = np.roots([
        -2 * TAU**3 * k, 2 * TAU**2 * k**2, k**2
    ])
    nu_ms_algebraic = math.sqrt(
        float(next(x.real for x in x_roots if abs(x.imag) < 1e-10 and x.real > 0))
    )

    def crossing(fraction):
        return float(optimize.brentq(
            lambda t: float(rate(t)) - fraction * REFERENCE, 0, 20
        ))

    t10, t90 = crossing(0.1), crossing(0.9)
    t_moment_peak = math.log(b / a) / (b - a)
    steady_disturbance = 0.001 / KP

    A = np.array([[0.0, 1 / J], [0.0, -1 / TAU]])
    B = np.array([[0.0], [1 / TAU]])
    C = np.array([[1.0, 0.0]])
    q = math.exp(-CONTROL_PERIOD / TAU)
    Ad = np.array([[1.0, TAU * (1 - q) / J], [0.0, q]])
    Bd = np.array([[(CONTROL_PERIOD - TAU * (1 - q)) / J], [1 - q]])
    Acl_d = Ad - Bd @ (KP * C)
    augmented = np.zeros((3, 3))
    augmented[:2, :2] = A
    augmented[:2, 2:3] = B
    exponential = linalg.expm(augmented * CONTROL_PERIOD)
    sampled_poles = np.linalg.eigvals(Acl_d)
    controllability = np.column_stack([B, A @ B])
    observability = np.row_stack([C, C @ A])

    nu = np.geomspace(0.01, 1000, 2500)
    response = channels(nu)
    tf = {
        "L": signal.TransferFunction([KP], [J * TAU, J, 0]),
        "T": signal.TransferFunction([KP], den),
        "S": signal.TransferFunction([J * TAU, J, 0], den),
        "Gd_actual": signal.TransferFunction([TAU, 1], den),
        "Gd_command": signal.TransferFunction([1], den),
        "CS": signal.TransferFunction([KP * J * TAU, KP * J, 0], den),
    }
    tf_errors = {}
    for name, model in tf.items():
        _, numeric = signal.freqresp(model, w=nu)
        tf_errors[name] = float(np.max(
            np.abs(numeric - response[name]) /
            np.maximum(np.abs(response[name]), 1e-14)
        ))

    times = np.linspace(0, 4, 2001)
    _, step_unit = signal.step(tf["T"], T=times)
    _, disturbance_unit = signal.step(tf["Gd_actual"], T=times)
    rate_values = rate(times)
    sampled_times = np.arange(201) * CONTROL_PERIOD
    sampled_rate = []
    state = np.zeros(2)
    for index in range(len(sampled_times)):
        sampled_rate.append(float(state[0]))
        command = KP * (REFERENCE - state[0])
        if index + 1 < len(sampled_times):
            state = Ad @ state + Bd[:, 0] * command

    checks = {
        "frequency_formula_vs_scipy_max_relative_error": max(tf_errors.values()),
        "sensitivity_identity_max_error": float(np.max(
            np.abs(response["S"] + response["T"] - 1)
        )),
        "gain_crossover_formula_vs_root": abs(nu_gc - root_gc),
        "sensitivity_peak_frequency_dual_method_error": abs(nu_ms - nu_ms_algebraic),
        "analytic_step_vs_scipy_max_error_radps": float(np.max(
            np.abs(rate_values - REFERENCE * step_unit)
        )),
        "zoh_transition_vs_matrix_exponential_max_error": float(np.max(
            np.abs(Ad - exponential[:2, :2])
        )),
        "zoh_input_vs_matrix_exponential_max_error": float(np.max(
            np.abs(Bd - exponential[:2, 2:3])
        )),
    }
    assert checks["frequency_formula_vs_scipy_max_relative_error"] < 1e-11
    assert checks["sensitivity_identity_max_error"] < 1e-12
    assert checks["gain_crossover_formula_vs_root"] < 1e-10
    assert checks["sensitivity_peak_frequency_dual_method_error"] < 1e-4
    assert checks["analytic_step_vs_scipy_max_error_radps"] < 1e-11
    assert checks["zoh_transition_vs_matrix_exponential_max_error"] < 1e-12
    assert checks["zoh_input_vs_matrix_exponential_max_error"] < 1e-12

    frequency_rows = []
    for x in [0.1, 1.0, 2.0, 10.0, 20.0, 100.0]:
        values = channels(x)
        frequency_rows.append({
            "frequency_radps": x,
            "frequency_hz": x / (2 * math.pi),
            "loop_gain_db": float(20 * np.log10(abs(values["L"]))),
            "loop_phase_deg": float(np.degrees(np.angle(values["L"]))),
            "tracking_gain": float(abs(values["T"])),
            "tracking_phase_deg": float(np.degrees(np.angle(values["T"]))),
            "physical_torque_disturbance_gain": float(abs(values["Gd_actual"])),
            "measurement_noise_to_true_rate_gain": float(abs(values["T"])),
            "reference_to_requested_torque_gain": float(abs(values["CS"])),
        })

    lever = 0.2 / math.sqrt(2)
    hover_thrust = 1.5 * 9.80665 / 4
    initial_request = KP * REFERENCE
    thrust_delta = initial_request / (4 * lever)
    target_thrusts = [hover_thrust - thrust_delta] * 2 + [hover_thrust + thrust_delta] * 2
    command_speeds = [math.sqrt(thrust / 1e-5) for thrust in target_thrusts]

    result = {
        "documented_on_local_date": "2026-11-05",
        "provenance": "Codex G: analytic/numerical local-model analysis",
        "scope": "Declared local linear model, not nonlinear C++/CTest/trajectory/hardware validation",
        "parameters": {
            "J_kg_m2": J, "motor_tau_s": TAU, "Kp_Nm_per_radps": KP,
            "reference_step_radps": REFERENCE, "control_period_s": CONTROL_PERIOD,
        },
        "continuous": {
            "closed_loop_poles_per_s": poles.tolist(),
            "finite_closed_loop_zeros": [],
            "relative_degree": 2,
            "natural_frequency_radps": math.sqrt(KP / (J * TAU)),
            "damping_ratio": 0.5 * math.sqrt(J / (KP * TAU)),
            "motor_corner_radps": 1 / TAU,
            "gain_crossover_radps": nu_gc,
            "gain_crossover_hz": nu_gc / (2 * math.pi),
            "phase_margin_deg": pm_deg,
            "gain_margin": "infinite: no finite -180 degree phase crossover",
            "additional_pure_delay_margin_s": math.radians(pm_deg) / nu_gc,
            "closed_bandwidth_exact_minus3db_radps": nu_bw,
            "closed_bandwidth_hz": nu_bw / (2 * math.pi),
            "bandwidth_amplitude_ratio": 10 ** (-3 / 20),
            "maximum_sensitivity": -peak.fun,
            "maximum_sensitivity_frequency_radps": nu_ms,
            "maximum_complementary_sensitivity": 1.0,
            "critical_damping_Kp": J / (4 * TAU),
            "resonance_threshold_Kp": J / (2 * TAU),
        },
        "step": {
            "t10_s": t10, "t90_s": t90, "rise_time_10_90_s": t90 - t10,
            "settling_time_2percent_s": crossing(0.98),
            "settling_time_5percent_s": crossing(0.95),
            "overshoot_percent": 0.0,
            "finite_peak_time": None,
            "final_rate_radps": REFERENCE,
            "rate_at_2s_radps": float(rate(2)),
            "initial_requested_torque_Nm": initial_request,
            "initial_actual_torque_Nm": 0.0,
            "peak_actual_torque_Nm": float(J * rate_dot(t_moment_peak)),
            "peak_actual_torque_time_s": t_moment_peak,
        },
        "steady_examples": {
            "ramp_reference_slope_radps2": 0.01,
            "ramp_reference_error_radps": J / KP * 0.01,
            "physical_torque_disturbance_Nm": 0.001,
            "physical_torque_disturbance_rate_offset_radps": steady_disturbance,
            "sensor_bias_radps": 0.02,
            "true_rate_with_reference_and_bias_radps": REFERENCE - 0.02,
            "constant_torque_for_0p01_rate_error_Nm": KP * 0.01,
        },
        "actuator_initial_static": {
            "request_limit_Nm": 0.1,
            "request_limit_reference_error_radps": 0.1 / KP,
            "lever_projection_m": lever,
            "hover_thrust_per_rotor_N": hover_thrust,
            "target_thrusts_N": target_thrusts,
            "command_speeds_radps": command_speeds,
            "maximum_command_radps": 1000.0,
            "maximum_single_rotor_thrust_N": 10.0,
        },
        "local_state_space": {
            "A": A.tolist(), "B": B.tolist(), "C": C.tolist(),
            "controllability_rank": int(np.linalg.matrix_rank(controllability)),
            "observability_rank": int(np.linalg.matrix_rank(observability)),
            "Ad": Ad.tolist(), "Bd": Bd.tolist(), "Acl_d": Acl_d.tolist(),
            "sampled_closed_loop_poles": [
                {"real": float(np.real(x)), "imag": float(np.imag(x))}
                for x in sampled_poles
            ],
            "sampled_spectral_radius": float(np.max(np.abs(sampled_poles))),
            "sampled_local_rate_at_2s_radps": sampled_rate[100],
        },
        "frequency_examples": frequency_rows,
        "cross_checks": checks,
        "versions": {
            "numpy": np.__version__, "scipy": scipy.__version__,
            "matplotlib": matplotlib.__version__,
        },
    }
    data = {
        "nu": nu, "frequency": response, "times": times, "rate": rate_values,
        "rate_dot": rate_dot(times), "disturbance": 0.001 * disturbance_unit,
        "noise_true_rate": -0.02 * step_unit,
        "sampled_times": sampled_times, "sampled_rate": np.array(sampled_rate),
    }
    return result, data


def save_figures(out, result, data):
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.25})
    nu = data["nu"]
    fig, axes = plt.subplots(2, 1, figsize=(10, 7.5), sharex=True)
    colors = {"L": "#3267a8", "T": "#d45b33", "S": "#438a56"}
    for name in ["L", "T", "S"]:
        response = data["frequency"][name]
        axes[0].semilogx(nu, 20 * np.log10(np.abs(response)),
                         label=name, color=colors[name], linewidth=1.7)
        axes[1].semilogx(nu, np.degrees(np.angle(response)),
                         label=name, color=colors[name], linewidth=1.7)
    continuous = result["continuous"]
    for axis in axes:
        axis.axvline(continuous["gain_crossover_radps"], color="#555555",
                     linestyle="--", linewidth=1, label="loop crossover")
        axis.axvline(continuous["closed_bandwidth_exact_minus3db_radps"],
                     color="#8b65a2", linestyle=":", linewidth=1, label="closed -3 dB")
        axis.axvline(1 / TAU, color="#a08a45", linestyle="-.",
                     linewidth=1, label="motor corner")
    axes[0].axhline(0, color="black", linewidth=0.7)
    axes[0].axhline(-3, color="#8b65a2", linewidth=0.7, linestyle=":")
    axes[1].axhline(-180, color="black", linewidth=0.7, linestyle=":")
    axes[0].set(ylabel="Magnitude (dB)", ylim=(-100, 55),
                title="Continuous local roll-rate model: three different channels")
    axes[1].set(ylabel="Phase (deg)", xlabel="Signal angular frequency (rad/s)",
                ylim=(-190, 100), xlim=(0.01, 1000))
    axes[0].legend(ncol=3, fontsize=9)
    fig.tight_layout()
    fig.savefig(out / "frequency_response.png", dpi=190)
    fig.savefig(out / "frequency_response.svg")
    plt.close(fig)

    t = data["times"]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.5), sharex=True)
    axes[0, 0].plot(t, data["rate"], label="true roll rate", color="#3267a8")
    axes[0, 0].axhline(REFERENCE, color="black", linestyle="--", label="reference")
    axes[0, 0].axhspan(REFERENCE * .98, REFERENCE * 1.02, color="#438a56", alpha=.12)
    axes[0, 0].set(title="Reference step: 0.5 rad/s", ylabel="Rate (rad/s)")
    axes[0, 0].legend(fontsize=9)
    axes[0, 1].plot(t, data["disturbance"], color="#d45b33")
    axes[0, 1].axhline(0.001 / KP, color="black", linestyle="--")
    axes[0, 1].set(title="Physical torque step: +0.001 N m",
                   ylabel="Rate offset (rad/s)")
    request = KP * (REFERENCE - data["rate"])
    actual_moment = J * data["rate_dot"]
    axes[1, 0].plot(t, request, label="requested torque", color="#3267a8")
    axes[1, 0].plot(t, actual_moment, label="actual motor torque", color="#d45b33")
    axes[1, 0].set(title="Torques during the reference step",
                   ylabel="Torque (N m)", xlabel="Time (s)")
    axes[1, 0].legend(fontsize=9)
    axes[1, 1].plot(t, data["noise_true_rate"], label="true rate offset",
                    color="#3267a8")
    axes[1, 1].plot(t, data["noise_true_rate"] + .02,
                    label="measured rate offset", color="#438a56")
    axes[1, 1].set(title="Measurement bias step: +0.02 rad/s",
                   ylabel="Rate offset (rad/s)", xlabel="Time (s)")
    axes[1, 1].legend(fontsize=9)
    fig.suptitle("Separate theoretical inputs; zero initial perturbations", fontsize=12)
    fig.tight_layout()
    fig.savefig(out / "time_and_disturbances.png", dpi=190)
    fig.savefig(out / "time_and_disturbances.svg")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    out = args.output_dir or Path(__file__).resolve().parent / ("run-" + uuid.uuid4().hex[:8])
    out = out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    result, data = calculate()
    save_figures(out, result, data)
    result["script_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    result["artifacts"] = {
        filename: hashlib.sha256((out / filename).read_bytes()).hexdigest()
        for filename in ["frequency_response.png", "frequency_response.svg",
                         "time_and_disturbances.png", "time_and_disturbances.svg"]
    }
    with (out / "analysis_results.json").open("x", encoding="utf-8", newline="\n") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps({"output_dir": str(out), "metrics": result}, ensure_ascii=False))


if __name__ == "__main__":
    main()

