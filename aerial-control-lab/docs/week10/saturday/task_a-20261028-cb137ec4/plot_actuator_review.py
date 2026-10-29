"""Plot existing actuator CSVs for Week10 Saturday A (Codex G); never run C++."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_rows(path):
    with path.open(encoding="utf-8", newline="") as source:
        return list(csv.DictReader(source))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motor-csv", type=Path, required=True)
    parser.add_argument("--static-csv", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    output_paths = [args.output_dir / f"actuator_review.{suffix}" for suffix in ("png", "svg")]
    if any(path.exists() for path in output_paths):
        raise FileExistsError("Plot outputs already exist; select a new output directory.")

    motor_rows = read_rows(args.motor_csv)
    static_rows = read_rows(args.static_csv)
    # The already-verified experiment has four identical channels. Check this
    # before using rotor 1 as their representative in the two trajectory panels.
    for row in motor_rows:
        for rotor in range(2, 5):
            for quantity in ("rotor_speed", "thrust"):
                suffix = "radps" if quantity == "rotor_speed" else "n"
                if float(row[f"{quantity}_{rotor}_{suffix}"]) != float(row[f"{quantity}_1_{suffix}"]):
                    raise ValueError("The four channels differ; this representative plot does not apply.")

    fig, axes = plt.subplots(2, 2, figsize=(12, 8.5), constrained_layout=True)
    colors = ("#0072B2", "#D55E00")
    for tau, color in zip((0.05, 0.10), colors):
        case = [row for row in motor_rows if float(row["time_constant_s"]) == tau]
        times = [float(row["time_s"]) for row in case]
        speeds = [float(row["rotor_speed_1_radps"]) for row in case]
        thrusts = [float(row["thrust_1_n"]) for row in case]
        label = f"CSV actual, tau = {tau:.2f} s"
        axes[0, 0].plot(times, speeds, color=color, label=label)
        axes[0, 1].plot(times, thrusts, color=color, label=label)
    axes[0, 0].axhline(600, color="#555555", linestyle="--", label="Held command: 600 rad/s")
    axes[0, 1].axhline(3.6, color="#555555", linestyle="--", label="Steady reference: 3.6 N")
    axes[0, 0].set(title="Motor speed: rotor 1 (all four coincide)", xlabel="Time (s)", ylabel="Actual speed (rad/s)")
    axes[0, 1].set(title="Motor thrust from actual speed", xlabel="Time (s)", ylabel="Actual thrust per rotor (N)")

    limited_case = next(row for row in static_rows if row["case_name"] == "infeasible_roll")
    rotor_positions = np.arange(4)
    raw = [float(limited_case[f"raw_thrust_{rotor}_n"]) for rotor in range(1, 5)]
    limited = [float(limited_case[f"limited_thrust_{rotor}_n"]) for rotor in range(1, 5)]
    axes[1, 0].bar(rotor_positions - 0.18, raw, width=0.36, color=colors[0], label="Unconstrained solution")
    axes[1, 0].bar(rotor_positions + 0.18, limited, width=0.36, color=colors[1], label="Limited thrust")
    axes[1, 0].axhline(0, color="#555555", linewidth=0.8)
    axes[1, 0].set(xticks=rotor_positions, xticklabels=["1", "2", "3", "4"],
                   title="Infeasible roll: per-rotor clipping", xlabel="Rotor number", ylabel="Rotor thrust (N)")

    names = [row["case_name"] for row in static_rows]
    case_positions = np.arange(len(names))
    requested = [float(row["requested_thrust_n"]) for row in static_rows]
    reconstructed = [float(row["reconstructed_thrust_n"]) for row in static_rows]
    axes[1, 1].bar(case_positions - 0.18, requested, width=0.36, color=colors[0], label="Requested")
    axes[1, 1].bar(case_positions + 0.18, reconstructed, width=0.36, color=colors[1], label="Static reconstruction")
    axes[1, 1].set(xticks=case_positions, xticklabels=["Hover", "Roll", "Pitch", "Yaw", "Infeasible\nroll"],
                   title="Total thrust: request and static reconstruction", ylabel="Total thrust (N)")
    requested_mx = float(limited_case["requested_moment_x_nm"])
    reconstructed_mx = float(limited_case["reconstructed_moment_x_nm"])
    axes[1, 1].text(0.02, 0.05, f"Infeasible roll: Mx {requested_mx:.6f} -> {reconstructed_mx:.6f} N m",
                    transform=axes[1, 1].transAxes, fontsize=9,
                    bbox={"facecolor": "white", "edgecolor": "#CCCCCC", "alpha": 0.95})

    for axis in axes.flat:
        axis.set_axisbelow(True)
        axis.grid(axis="y", alpha=0.25)
        axis.legend(fontsize=8)
    fig.suptitle("Week10 Saturday A: existing C++ actuator CSVs\nMotor dynamics and static allocation are separate experiments", fontsize=13)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for path in output_paths:
        fig.savefig(path, dpi=160)
        print(path.resolve())
    plt.close(fig)


if __name__ == "__main__":
    main()
