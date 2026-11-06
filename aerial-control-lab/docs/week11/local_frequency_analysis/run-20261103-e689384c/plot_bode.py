"""Plot the already-derived local continuous roll-rate loop (Codex G)."""
from pathlib import Path
import csv
import hashlib
import json
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parent
JX = 0.04
GAIN = 0.08
TAU = 0.05
FREQUENCY = np.logspace(-1.0, 2.0, 801)
CORNER = 1.0 / TAU

def response(nu, motor):
    value = (GAIN / JX) / (1j * np.asarray(nu))
    return value / (1.0 + 1j * TAU * np.asarray(nu)) if motor else value

def describe(nu, motor):
    value = complex(response(nu, motor))
    return {
        "frequency_radps": float(nu),
        "magnitude_ratio": abs(value),
        "magnitude_db": 20.0 * math.log10(abs(value)),
        "phase_deg": math.degrees(math.atan2(value.imag, value.real)),
    }

ideal = response(FREQUENCY, False)
actuated = response(FREQUENCY, True)
ideal_db = 20.0 * np.log10(np.abs(ideal))
actuated_db = 20.0 * np.log10(np.abs(actuated))
ideal_phase = np.rad2deg(np.angle(ideal))
actuated_phase = np.rad2deg(np.angle(actuated))

scalar_magnitude = (GAIN / JX) / (
    FREQUENCY * np.sqrt(1.0 + (TAU * FREQUENCY) ** 2)
)
scalar_phase = -90.0 - np.rad2deg(np.arctan(TAU * FREQUENCY))
magnitude_error = float(np.max(np.abs(np.abs(actuated) - scalar_magnitude)))
phase_error = float(np.max(np.abs(actuated_phase - scalar_phase)))
corner_ideal = describe(CORNER, False)
corner_actuated = describe(CORNER, True)
checks = {
    "complex_vs_scalar_magnitude_max_abs_error": magnitude_error,
    "complex_vs_scalar_phase_max_abs_error_deg": phase_error,
    "corner_ideal_phase_deg": corner_ideal["phase_deg"],
    "corner_actuated_phase_deg": corner_actuated["phase_deg"],
    "corner_extra_magnitude_db":
        corner_actuated["magnitude_db"] - corner_ideal["magnitude_db"],
}
if not (
    magnitude_error < 1e-12
    and phase_error < 1e-10
    and abs(corner_ideal["phase_deg"] + 90.0) < 1e-10
    and abs(corner_actuated["phase_deg"] + 135.0) < 1e-10
    and abs(checks["corner_extra_magnitude_db"] + 10 * math.log10(2)) < 1e-10
):
    raise RuntimeError("Frequency-response formula cross-check failed")

csv_path = OUT / "bode_samples.csv"
png_path = OUT / "bode_comparison.png"
svg_path = OUT / "bode_comparison.svg"
metadata_path = OUT / "model_and_scope.json"
for path in (csv_path, png_path, svg_path, metadata_path):
    if path.exists():
        raise FileExistsError(f"Existing artifact must not be overwritten: {path}")

with csv_path.open("x", encoding="utf-8", newline="") as stream:
    writer = csv.writer(stream)
    writer.writerow([
        "signal_frequency_radps", "signal_frequency_hz",
        "ideal_magnitude_ratio", "ideal_magnitude_db", "ideal_phase_deg",
        "motor_magnitude_ratio", "motor_magnitude_db", "motor_phase_deg",
    ])
    for index, nu in enumerate(FREQUENCY):
        writer.writerow([
            float(nu), float(nu / (2 * np.pi)), float(abs(ideal[index])),
            float(ideal_db[index]), float(ideal_phase[index]),
            float(abs(actuated[index])), float(actuated_db[index]),
            float(actuated_phase[index]),
        ])

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 11,
    "axes.spines.top": False, "axes.spines.right": False,
    "svg.fonttype": "none",
})
fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.5), sharex=True)
blue, orange = "#2864a5", "#c55d16"
axes[0].semilogx(
    FREQUENCY, ideal_db, color=blue, linewidth=2.3,
    label=r"Ideal torque: $L_0(s)=2/s$",
)
axes[0].semilogx(
    FREQUENCY, actuated_db, color=orange, linewidth=2.3,
    label=r"With motor lag: $L(s)=2/[s(1+0.05s)]$",
)
axes[1].semilogx(FREQUENCY, ideal_phase, color=blue, linewidth=2.3)
axes[1].semilogx(FREQUENCY, actuated_phase, color=orange, linewidth=2.3)
for axis in axes:
    axis.axvline(CORNER, color="#747474", linestyle="--", linewidth=1.1)
    axis.grid(True, which="major", alpha=0.25)
    axis.grid(True, which="minor", alpha=0.09)
    axis.set_xlim(FREQUENCY[0], FREQUENCY[-1])
axes[0].set_ylim(-53, 32)
axes[0].set_ylabel("Loop magnitude (dB)")
axes[0].legend(loc="lower left", frameon=False)
axes[0].text(
    CORNER * 0.92, 28, r"Motor corner: $\nu=20$ rad/s",
    ha="right", va="top", fontsize=10, color="#555555",
)
axes[0].scatter(
    [CORNER, CORNER],
    [corner_ideal["magnitude_db"], corner_actuated["magnitude_db"]],
    color=[blue, orange], zorder=5,
)
axes[0].annotate(
    "-23.01 dB", xy=(CORNER, corner_actuated["magnitude_db"]),
    xytext=(32, -35), color=orange,
    arrowprops={"arrowstyle": "-", "color": orange}, fontsize=10,
)
axes[1].set_ylim(-185, -77)
axes[1].set_yticks([-180, -135, -90])
axes[1].set_ylabel("Loop phase (deg)")
axes[1].set_xlabel(
    r"Signal angular frequency $\nu$ (rad/s), logarithmic scale"
)
for point, color, xytext in (
    (corner_ideal, blue, (28, -103)),
    (corner_actuated, orange, (28, -148)),
):
    axes[1].scatter(CORNER, point["phase_deg"], color=color, zorder=5)
    axes[1].annotate(
        f'{point["phase_deg"]:.0f} deg',
        xy=(CORNER, point["phase_deg"]), xytext=xytext, color=color,
        arrowprops={"arrowstyle": "-", "color": color}, fontsize=10,
    )
fig.suptitle("Local roll-rate loop: ideal torque vs motor lag", fontsize=15)
fig.text(
    0.5, 0.017,
    "Jx = 0.04 kg m^2; P gain = 0.08 N m/(rad/s); motor tau = 0.05 s.\n"
    "Analytic local continuous model (Codex G); not a new C++ run or a sampled-system validation.",
    ha="center", fontsize=9, color="#555555",
)
fig.tight_layout(rect=(0, 0.065, 1, 0.95))
fig.savefig(png_path, dpi=160, facecolor="white")
fig.savefig(svg_path, facecolor="white")
plt.close(fig)

def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

metadata = {
    "executor": "Codex offline analytic calculation and plotting (G)",
    "client_execution_date": "2026-11-03",
    "original_task": "2026-10-23 Friday B",
    "scope": "Bode plot of already-derived local continuous loop; no trajectory acceptance",
    "production_csv_read": False,
    "cpp_cmake_ctest_executed": False,
    "model": {
        "Jx_kg_m2": JX, "p_gain_nm_per_radps": GAIN, "motor_tau_s": TAU,
        "ideal_loop": "2/s", "actuated_loop": "2/[s*(1+0.05*s)]",
        "input": "perturbation signal at the error port with the loop opened for analysis",
        "output": "body roll-rate perturbation returned by the forward path",
        "feedback": "unity negative feedback when connected",
    },
    "frequency_axis": {
        "quantity": "input signal angular frequency; not rotor speed or body roll rate",
        "unit": "rad/s", "min": float(FREQUENCY[0]),
        "max": float(FREQUENCY[-1]), "samples": len(FREQUENCY),
        "motor_corner_radps": CORNER,
    },
    "assumptions": [
        "local small actual and commanded rotor-speed deviations about hover",
        "common first-order motor time constant and fixed rotor geometry",
        "no saturation and continuous control for this interpretation model",
        "initial-condition responses are separate from the transfer function",
    ],
    "not_covered": [
        "20 ms sampled-loop stability or margins",
        "full nonlinear 17-state validation",
        "tau=0.10 production case or five-case acceptance",
        "real motors, flight readiness, or user mastery",
    ],
    "anchors": [
        {"ideal": describe(1.0, False), "with_motor": describe(1.0, True)},
        {"ideal": corner_ideal, "with_motor": corner_actuated},
    ],
    "formula_cross_check": checks,
    "artifacts_sha256": {
        path.name: sha256(path)
        for path in (Path(__file__).resolve(), csv_path, png_path, svg_path)
    },
}
with metadata_path.open("x", encoding="utf-8", newline="\n") as stream:
    json.dump(metadata, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
print(json.dumps({
    "output_directory": str(OUT), "png": str(png_path),
    "formula_cross_check": checks,
}, ensure_ascii=False))

