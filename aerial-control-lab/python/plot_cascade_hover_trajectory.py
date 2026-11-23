"""Plot the user's actual 30 s C++ hover trajectory; plotting/diagnostics are G.

Reads CSV only. It never executes C++, re-simulates the plant, or reconstructs a
trajectory from summary values. Solid curves are actual states; dashed curves
are the references held at the same sample timestamp.
"""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.ticker import MaxNLocator
import numpy as np


AXES_NED = ("n", "e", "d")
COLORS = ("#2563A6", "#D87624", "#2D8A63")
STATE_FIELDS = (
    [f"position_{a}_m" for a in AXES_NED]
    + [f"velocity_{a}_mps" for a in AXES_NED]
    + [f"q_{a}" for a in "wxyz"]
    + [f"rate_{a}_radps" for a in "xyz"]
    + [f"rotor_{i}_radps" for i in range(1, 5)]
)
REFERENCE_FIELDS = (
    [f"reference_position_{a}_m" for a in AXES_NED]
    + [f"reference_velocity_{a}_mps" for a in AXES_NED]
    + [f"reference_q_{a}" for a in "wxyz"]
    + [f"reference_rate_{a}_radps" for a in "xyz"]
)
NUMERIC_FIELDS = (
    ["time_s"] + STATE_FIELDS + REFERENCE_FIELDS
    + [f"command_rotor_{i}_radps" for i in range(1, 5)]
    + ["requested_thrust_n", "actual_thrust_n"]
)


def configure_style():
    installed = {entry.name for entry in font_manager.fontManager.ttflist}
    for candidate in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC"):
        if candidate in installed:
            plt.rcParams["font.family"] = candidate
            break
    plt.rcParams.update({
        "font.size": 10, "axes.titlesize": 12, "axes.unicode_minus": False,
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.alpha": 0.18, "svg.fonttype": "path",
        "savefig.facecolor": "white", "figure.facecolor": "white",
    })


def columns(data, names):
    return np.column_stack([data[name] for name in names])


def euler_zyx_deg(quaternion_wxyz):
    """Return [roll, pitch, yaw] in degrees, using B->N and ZYX."""
    q = quaternion_wxyz / np.linalg.norm(quaternion_wxyz, axis=1)[:, None]
    w, x, y, z = q.T
    return np.degrees(np.column_stack((
        np.arctan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)),
        np.arcsin(np.clip(2 * (w*y - z*x), -1.0, 1.0)),
        np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z)),
    )))


def load_hover_csv(path):
    data = {name: [] for name in NUMERIC_FIELDS}
    with path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        required = {"case_name", *NUMERIC_FIELDS}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(f"Missing CSV columns: {sorted(required - set(reader.fieldnames or []))}")
        for row_number, row in enumerate(reader, start=2):
            if row.get("case_name") != "hover_recovery" or None in row:
                raise ValueError(f"Unexpected case or malformed row at CSV line {row_number}")
            try:
                for name in NUMERIC_FIELDS:
                    data[name].append(float(row[name]))
            except (TypeError, ValueError) as error:
                raise ValueError(f"Invalid number at CSV line {row_number}") from error
    data = {name: np.asarray(values, dtype=float) for name, values in data.items()}
    if len(data["time_s"]) != 30001 or not all(np.isfinite(a).all() for a in data.values()):
        raise ValueError("Expected 30001 finite C++ samples")
    if not np.allclose(data["time_s"], np.arange(30001) * 0.001, rtol=0, atol=1e-12):
        raise ValueError("Expected the complete 0..30 s grid at 1 ms spacing")
    data["position"] = columns(data, [f"position_{a}_m" for a in AXES_NED])
    data["velocity"] = columns(data, [f"velocity_{a}_mps" for a in AXES_NED])
    data["reference_position"] = columns(data, [f"reference_position_{a}_m" for a in AXES_NED])
    data["reference_velocity"] = columns(data, [f"reference_velocity_{a}_mps" for a in AXES_NED])
    data["rates"] = columns(data, [f"rate_{a}_radps" for a in "xyz"])
    data["reference_rates"] = columns(data, [f"reference_rate_{a}_radps" for a in "xyz"])
    actual_q = columns(data, [f"q_{a}" for a in "wxyz"])
    reference_q = columns(data, [f"reference_q_{a}" for a in "wxyz"])
    for q in (actual_q, reference_q):
        if np.max(np.abs(np.linalg.norm(q, axis=1) - 1.0)) > 1e-12:
            raise ValueError("Quaternion norm differs from one by more than 1e-12")
    data["euler"] = euler_zyx_deg(actual_q)
    data["reference_euler"] = euler_zyx_deg(reference_q)
    if not (np.allclose(data["position"][0], [0.2, -0.15, -0.1], rtol=0, atol=1e-12)
            and np.allclose(data["velocity"][0], [0.05, 0, 0], rtol=0, atol=1e-12)
            and np.allclose(data["euler"][0], [4, -3, 0], rtol=0, atol=1e-8)
            and np.max(np.abs(data["reference_position"])) <= 1e-12):
        raise ValueError("CSV initial conditions or fixed origin reference differ from this hover case")
    data["position_error"] = np.linalg.norm(data["reference_position"] - data["position"], axis=1)
    data["speed"] = np.linalg.norm(data["velocity"], axis=1)
    # atan2 preserves small-angle information that acos(dot(q, q_ref)) can lose.
    w, v = actual_q[:, 0], actual_q[:, 1:]
    wr, vr = reference_q[:, 0], reference_q[:, 1:]
    error_vector = w[:, None]*vr - wr[:, None]*v - np.cross(v, vr)
    error_scalar = w*wr + np.sum(v*vr, axis=1)
    data["attitude_error_deg"] = np.degrees(2*np.arctan2(np.linalg.norm(v, axis=1), np.abs(w)))
    data["attitude_tracking_error_deg"] = np.degrees(2*np.arctan2(np.linalg.norm(error_vector, axis=1), np.abs(error_scalar)))
    return data


def trajectory_metrics(data):
    t = data["time_s"]
    tail = t >= 28.0
    peak_index = int(np.argmax(data["position_error"]))
    inside = ((data["position_error"] <= 0.05) & (data["speed"] <= 0.05)
              & (data["attitude_error_deg"] <= 2.0))
    outside_indices = np.flatnonzero(~inside)
    settling_index = int(outside_indices[-1] + 1) if len(outside_indices) else 0
    return {
        "samples": len(t), "tail_samples": int(np.sum(tail)),
        "peak_position_error_m": float(data["position_error"][peak_index]),
        "peak_position_error_time_s": float(t[peak_index]),
        "max_tail_position_error_m": float(np.max(data["position_error"][tail])),
        "max_tail_velocity_norm_mps": float(np.max(data["speed"][tail])),
        "max_tail_attitude_error_deg": float(np.max(data["attitude_error_deg"][tail])),
        "max_tail_attitude_tracking_error_deg": float(np.max(data["attitude_tracking_error_deg"][tail])),
        "first_sample_time_staying_in_all_three_bands_s": float(t[settling_index]) if settling_index < len(t) else None,
    }


def save_figure(fig, output_dir, stem):
    for suffix in ("png", "svg"):
        fig.savefig(output_dir / f"{stem}.{suffix}", dpi=170, bbox_inches="tight")
    plt.close(fig)


def plot_transient(data, output_dir, end_s, source_label):
    selected = data["time_s"] <= end_s
    t = data["time_s"][selected]
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
    panels = (
        ("euler", "reference_euler", ("roll", "pitch", "yaw"), "ZYX 姿态", "角度 (°)"),
        ("position", "reference_position", ("North", "East", "Down"), "NED 位置", "位置 (m)"),
        ("velocity", "reference_velocity", ("North", "East", "Down"), "NED 速度", "速度 (m/s)"),
        ("rates", "reference_rates", ("ωx", "ωy", "ωz"), "FRD 机体角速度", "角速度 (rad/s)"),
    )
    for ax, (actual_key, reference_key, labels, title, ylabel) in zip(axes.flat, panels):
        for i, (color, label) in enumerate(zip(COLORS, labels)):
            ax.plot(t, data[actual_key][selected, i], color=color, linewidth=1.6, label=label)
            ax.step(t, data[reference_key][selected, i], where="post", color=color, linestyle="--", linewidth=1.0, alpha=0.65)
        ax.set(title=title, ylabel=ylabel, xlabel="时间 (s)", xlim=(0, end_s))
        ax.legend(ncol=3, loc="best", fontsize=9)
    fig.suptitle(f"悬停恢复｜前 {end_s:g} s 的四环演化", fontsize=17, y=0.99)
    fig.text(0.5, 0.01, f"实线：实际状态；同色虚线：同一时刻保持的参考。本图显示 {np.sum(selected)} 个样本。\n" + source_label, ha="center", fontsize=9)
    fig.tight_layout(rect=(0, 0.055, 1, 0.955))
    save_figure(fig, output_dir, "hover_recovery_transient")


def plot_overview(data, metrics, output_dir, source_label):
    t, position = data["time_s"], data["position"]
    fig = plt.figure(figsize=(13, 9))
    space = fig.add_subplot(2, 2, 1, projection="3d")
    space.plot(position[:, 0], position[:, 1], -position[:, 2], color=COLORS[0], linewidth=1.6)
    space.scatter(*[position[0, 0], position[0, 1], -position[0, 2]], color=COLORS[2], marker="^", s=50, label="初始位置")
    space.scatter(0, 0, 0, color="#B93835", marker="*", s=100, label="目标原点")
    peak = int(np.argmax(data["position_error"]))
    space.scatter(position[peak, 0], position[peak, 1], -position[peak, 2], color=COLORS[1], s=40, label="误差峰值位置")
    space.set(title="空间轨迹（高度 h = -Down）", xlabel="North (m)", ylabel="East (m)", zlabel="高度 (m)")
    space.set_box_aspect(np.maximum(np.ptp(position, axis=0), 0.08))
    space.zaxis.set_major_locator(MaxNLocator(nbins=3, prune="both"))
    space.legend(loc="upper left", fontsize=8)
    specifications = (
        (2, "position_error", "三维位置误差", "误差 (m)", 0.05),
        (3, "speed", "实际三维速度范数", "速度 (m/s)", 0.05),
        (4, "attitude_error_deg", "相对水平、零航向的最短姿态误差", "转角 (°)", 2.0),
    )
    for slot, key, title, ylabel, limit in specifications:
        ax = fig.add_subplot(2, 2, slot)
        ax.semilogy(t, np.ma.masked_less_equal(data[key], 0), color=COLORS[0], label="实际值")
        if key == "attitude_error_deg":
            ax.semilogy(t, np.ma.masked_less_equal(data["attitude_tracking_error_deg"], 0), color=COLORS[1], alpha=0.7, linestyle="--", label="对外环目标的跟踪误差")
        ax.axhline(limit, color="#B93835", linestyle="--", linewidth=1, label=f"末 2 s 门槛 {limit:g}")
        ax.axvspan(28, 30, color=COLORS[2], alpha=0.12)
        if key == "position_error":
            ax.axhline(0.8, color="#717A86", linestyle=":", linewidth=1, label="全程峰值门槛 0.8 m")
            ax.annotate(f"峰值 {metrics['peak_position_error_m']:.4f} m\nt={metrics['peak_position_error_time_s']:.3f} s", xy=(t[peak], data[key][peak]), xytext=(50, -40), textcoords="offset points", arrowprops={"arrowstyle": "->", "color": COLORS[1]}, bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.9}, fontsize=9)
        ax.set(title=title, ylabel=ylabel, xlabel="时间 (s)", xlim=(0, 30))
        ax.legend(fontsize=8, loc="best")
    fig.suptitle("悬停恢复｜30 s 全程与误差收敛", fontsize=17, y=0.99)
    fig.text(0.5, 0.01, "误差面板采用对数纵轴；零值不画在对数轴上。绿色阴影为 28–30 s 验收窗口。\n" + source_label, ha="center", fontsize=9)
    fig.tight_layout(rect=(0, 0.055, 1, 0.955))
    save_figure(fig, output_dir, "hover_recovery_overview")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="Actual hover_recovery CSV exported by C++")
    parser.add_argument("--output-dir", type=Path, help="New directory for PNG, SVG and metrics JSON")
    parser.add_argument("--transient-end-s", type=float, default=10.0)
    args = parser.parse_args()
    if not 0 < args.transient_end_s <= 30:
        parser.error("--transient-end-s must be in (0, 30]")
    data = load_hover_csv(args.csv)
    metrics = trajectory_metrics(data)
    output_dir = args.output_dir or args.csv.parent / "plots"
    stems = ("hover_recovery_transient", "hover_recovery_overview")
    outputs = [output_dir / f"{stem}.{suffix}" for stem in stems for suffix in ("png", "svg")]
    outputs.append(output_dir / "hover_recovery_metrics.json")
    if any(path.exists() for path in outputs):
        raise FileExistsError("Plot artifacts already exist; choose a new --output-dir")
    output_dir.mkdir(parents=True, exist_ok=True)
    configure_style()
    source_label = f"来源：用户插件运行导出的 C++ CSV · {args.csv.name} · 文件共 30001 个样本"
    plot_transient(data, output_dir, args.transient_end_s, source_label)
    plot_overview(data, metrics, output_dir, source_label)
    metrics.update({"csv": str(args.csv.resolve()), "csv_sha256": hashlib.sha256(args.csv.read_bytes()).hexdigest(), "provenance": "User-run C++ trajectory; Codex plotting and CSV-derived diagnostics (G)"})
    outputs[-1].write_text(json.dumps(metrics, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"plots": [str(path.resolve()) for path in outputs], "metrics": metrics}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
