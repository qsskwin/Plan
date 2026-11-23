"""Plot actual user/plugin C++ circle and gust CSVs; all analysis here is G.

Reads existing samples only: no executable launch and no plant re-simulation.
Circle scoring uses the ideal position at each sample's current time, whereas
CSV reference columns describe the values held by the sampled controllers.
"""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from plot_cascade_hover_trajectory import (
    AXES_NED, COLORS, NUMERIC_FIELDS, columns, configure_style,
    euler_zyx_deg, save_figure,
)
import matplotlib.pyplot as plt


CASES = {"circle_ff_on": 48000, "circle_ff_off": 48000, "gust_recovery": 24000}
ON, OFF = "#2563A6", "#D87624"
LABELS = {"circle_ff_on": "加速度前馈开", "circle_ff_off": "加速度前馈关"}


def circle_reference(t):
    """Analytic reference only, matching source R=1 m, T=24 s, Down=-0.5 m."""
    phase = 2 * np.pi / 24 * np.asarray(t)
    return np.column_stack((np.cos(phase), np.sin(phase), np.full_like(phase, -0.5)))


def load_case(path, case):
    data = {name: [] for name in NUMERIC_FIELDS}
    with path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        if set(reader.fieldnames or []) != {"case_name", *NUMERIC_FIELDS}:
            raise ValueError(f"Unexpected CSV schema: {path}")
        for line, row in enumerate(reader, 2):
            if row.get("case_name") != case or None in row:
                raise ValueError(f"Unexpected case or malformed CSV line {line}: {path}")
            for name in NUMERIC_FIELDS:
                data[name].append(float(row[name]))
    data = {key: np.asarray(value) for key, value in data.items()}
    steps = CASES[case]
    if len(data["time_s"]) != steps + 1 or not all(np.isfinite(v).all() for v in data.values()):
        raise ValueError(f"Expected {steps + 1} finite samples: {path}")
    if not np.allclose(data["time_s"], np.arange(steps + 1) * .001, rtol=0, atol=1e-12):
        raise ValueError(f"Incomplete 1 ms time grid: {path}")
    for key, prefix, suffix, axes in (
        ("position", "position", "m", AXES_NED),
        ("velocity", "velocity", "mps", AXES_NED),
        ("held_position", "reference_position", "m", AXES_NED),
        ("held_velocity", "reference_velocity", "mps", AXES_NED),
        ("rates", "rate", "radps", "xyz"),
        ("held_rates", "reference_rate", "radps", "xyz"),
    ):
        data[key] = columns(data, [f"{prefix}_{a}_{suffix}" for a in axes])
    for prefix, key in (("q", "euler"), ("reference_q", "held_euler")):
        q = columns(data, [f"{prefix}_{a}" for a in "wxyz"])
        if np.max(np.abs(np.linalg.norm(q, axis=1) - 1)) > 1e-12:
            raise ValueError(f"Non-unit quaternion: {path}")
        data[key] = euler_zyx_deg(q)
    t = data["time_s"]
    ideal = circle_reference(t) if case.startswith("circle") else np.zeros_like(data["position"])
    latest_step = np.minimum(np.arange(steps + 1), steps - 1)
    latest_step -= latest_step % 80
    held_expected = circle_reference(latest_step * .001) if case.startswith("circle") else ideal
    if not np.allclose(data["held_position"], held_expected, rtol=0, atol=1e-12):
        raise ValueError(f"Held reference differs from source: {path}")
    expected_p0 = [1, 0, -.5] if case.startswith("circle") else [0, 0, 0]
    expected_v0 = [0, 2*np.pi/24, 0] if case.startswith("circle") else [0, 0, 0]
    if not (np.allclose(data["position"][0], expected_p0, rtol=0, atol=1e-12)
            and np.allclose(data["velocity"][0], expected_v0, rtol=0, atol=1e-12)
            and np.max(np.abs(data["euler"][0])) < 1e-10):
        raise ValueError(f"Unexpected initial conditions: {path}")
    data["ideal_position"] = ideal
    data["error_vector"] = ideal - data["position"]
    data["error"] = np.linalg.norm(data["error_vector"], axis=1)
    data["speed"] = np.linalg.norm(data["velocity"], axis=1)
    data["source"] = {"csv": str(path.resolve()), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
    return data


def collect_metrics(data, case):
    t = data["time_s"]
    metrics = {**data["source"], "samples": len(t)}
    if case.startswith("circle"):
        second = (t >= 24) & (t <= 48)
        metrics.update({
            "second_lap_samples": int(second.sum()),
            "second_lap_position_rmse_m": float(np.sqrt(np.mean(data["error"][second]**2))),
            "second_lap_peak_position_error_m": float(np.max(data["error"][second])),
        })
    else:
        peak = int(np.argmax(data["error"]))
        after_indices = np.flatnonzero(t >= 6)
        inside = (data["error"][after_indices] <= .15) & (data["speed"][after_indices] <= .15)
        outside = np.flatnonzero(~inside)
        candidate = int(outside[-1] + 1) if len(outside) else 0
        recovered_at = float(t[after_indices[candidate]]) if candidate < len(after_indices) else None
        onset = (data["velocity"][5001] - data["velocity"][5000]) / .001
        metrics.update({
            "peak_position_error_m": float(data["error"][peak]),
            "peak_position_error_time_s": float(t[peak]),
            "post_gust_samples": len(after_indices),
            "recovered_at_time_s": recovered_at,
            "recovery_duration_s": recovered_at - 6 if recovered_at is not None else None,
            "gust_onset_mean_acceleration_ned_mps2": onset.tolist(),
        })
    return metrics


def finish(fig, output, stem, title, caption):
    fig.suptitle(title, fontsize=17, y=.99)
    fig.text(.5, .012, caption, ha="center", fontsize=9)
    fig.tight_layout(rect=(0, .065, 1, .95))
    save_figure(fig, output, stem)


def plot_circle_comparison(cases, metrics, output):
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    xy, error_ax, components, phase_ax = axes.flat
    ideal = circle_reference(np.linspace(24, 48, 1001))
    xy.plot(ideal[:, 1], ideal[:, 0], "k--", lw=1.2, label="理想圆，半径 1 m")
    for case, color in (("circle_ff_on", ON), ("circle_ff_off", OFF)):
        d = cases[case]
        indices = np.arange(24000, 48001, 10)
        t, p = d["time_s"][indices], d["position"][indices]
        xy.plot(p[:, 1], p[:, 0], color=color, lw=1.8, label=LABELS[case])
        for stamp in (24, 30, 36, 42):
            ref = circle_reference(np.array([stamp]))[0]
            actual = d["position"][stamp*1000]
            xy.plot([ref[1], actual[1]], [ref[0], actual[0]], color=color, alpha=.6)
            xy.scatter(actual[1], actual[0], color=color, s=20)
        metric = metrics[case]
        error_ax.plot(t, d["error"][indices], color=color, lw=1.7,
                      label=f"{LABELS[case]}，RMSE {metric['second_lap_position_rmse_m']:.5f} m")
        for axis, linestyle, label in ((0, "-", "North"), (1, "--", "East"), (2, ":", "Down")):
            components.plot(t, d["error_vector"][indices, axis], color=color, ls=linestyle,
                            lw=1.2, label=f"{'开' if case.endswith('on') else '关'} / {label}")
        phase = np.arctan2(p[:, 1], p[:, 0]) - 2*np.pi/24*t
        phase = np.degrees(np.arctan2(np.sin(phase), np.cos(phase)))
        phase_ax.plot(t, phase, color=color, lw=1.7, label=LABELS[case])
    for stamp in (24, 30, 36, 42):
        ref = circle_reference(np.array([stamp]))[0]
        xy.scatter(ref[1], ref[0], color="black", marker="x", s=28)
        xy.annotate(f"{stamp} s", (ref[1], ref[0]), xytext=(5, 6), textcoords="offset points", fontsize=9)
    xy.set(title="第二圈俯视轨迹与同一时刻的位置连线", xlabel="East (m)", ylabel="North (m)")
    xy.set_aspect("equal", adjustable="box")
    error_ax.axhline(.45, color="#9A4646", ls=":", label="峰值门槛 0.45 m")
    error_ax.set(title="三维位置误差：与当前 t 的理想位置比较", ylabel="误差范数 (m)")
    components.set(title="三轴位置误差：理想位置 − 实际位置", ylabel="误差分量 (m)")
    phase_ax.axhline(0, color="gray", lw=.7)
    phase_ax.set(title="实际位置相位 − 理想相位（正值为超前）", ylabel="相位差 (°)")
    for ax in (error_ax, components, phase_ax):
        ax.set(xlabel="时间 (s)", xlim=(24, 48))
    for ax in axes.flat:
        ax.legend(fontsize=8, loc="best", ncol=2 if ax is components else 1)
    finish(fig, output, "circle_tracking_comparison", "圆轨迹｜加速度前馈开 / 关的第二圈对照",
           "实线轨迹来自本人插件 C++ CSV；黑色虚线由解析参考生成。两组均保留速度前馈。\n"
           "统计使用完整 1 ms 样本；曲线每 10 ms 显示一点。相位差只描述水平方位，不能替代三维位置误差。")


def plot_circle_states(cases, output):
    fig, axes = plt.subplots(3, 2, figsize=(14, 11), sharex=True)
    panels = (("position", "held_position", ("North", "East", "Down"), "位置 (m)"),
              ("velocity", "held_velocity", ("North", "East", "Down"), "速度 (m/s)"),
              ("euler", "held_euler", ("roll", "pitch", "yaw"), "ZYX 角度 (°)"))
    for col, case in enumerate(("circle_ff_on", "circle_ff_off")):
        d = cases[case]
        selected = np.arange(0, 48001, 10)
        t = d["time_s"][selected]
        for row, (actual, held, labels, unit) in enumerate(panels):
            ax = axes[row, col]
            for i, (color, label) in enumerate(zip(COLORS, labels)):
                ax.plot(t, d[actual][selected, i], color=color, lw=1.4, label=label)
                ax.step(t, d[held][selected, i], where="post", color=color, ls="--", lw=.9, alpha=.7)
            ax.axvspan(24, 48, color="#2D8A63", alpha=.07)
            ax.set(title=f"{LABELS[case]} / {('位置', '速度', '姿态')[row]}", ylabel=unit,
                   xlabel="时间 (s)", xlim=(0, 48))
            ax.legend(fontsize=8, ncol=3, loc="best")
    finish(fig, output, "circle_state_evolution", "圆轨迹｜位置、速度与姿态的两圈演化",
           "实线：实际状态；同色虚线：CSV 中控制器保持的参考。绿色背景：第二圈验收窗口。\n"
           "速度虚线是“轨迹速度前馈 + 位置反馈修正”经限幅后的结果；姿态虚线是加速度转换结果，并非独立给定。")


def gust_marks(ax, metrics, end=14):
    ax.axvspan(5, 6, color=OFF, alpha=.18)
    if metrics["recovered_at_time_s"] is not None:
        ax.axvline(metrics["recovered_at_time_s"], color="#2D8A63", ls=":", lw=1.2)
    ax.set(xlabel="时间 (s)", xlim=(0, end))


def plot_gust_overview(d, metrics, output):
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    position, speed, error_ax, height = axes.flat
    selected = np.arange(0, 24001, 5)
    t = d["time_s"][selected]
    for i, (color, label) in enumerate(zip(COLORS, ("North", "East", "Down"))):
        position.plot(t, d["position"][selected, i], color=color, lw=1.5, label=label)
    position.axhline(0, color="gray", ls="--", lw=.8, label="原点目标")
    position.set(title="三轴位置：主要沿 East 偏移后回原点", ylabel="位置 (m)")
    speed.plot(t, d["speed"][selected], color=ON, lw=1.6, label="实际三维速度范数")
    speed.axhline(.15, color="#9A4646", ls="--", label="速度带 0.15 m/s")
    speed.set(title="恢复需同时满足速度条件", ylabel="速度范数 (m/s)")
    error_ax.plot(t, d["error"][selected], color=ON, lw=1.6, label="三维位置误差")
    error_ax.axhline(.15, color="#9A4646", ls="--", label="位置带 0.15 m")
    error_ax.axhline(.9, color="gray", ls=":", label="峰值门槛 0.9 m")
    peak_t, peak = metrics["peak_position_error_time_s"], metrics["peak_position_error_m"]
    error_ax.annotate(f"峰值 {peak:.4f} m\nt={peak_t:.3f} s", xy=(peak_t, peak), xytext=(30, 25),
                      textcoords="offset points", arrowprops={"arrowstyle": "->"}, fontsize=9)
    error_ax.set(title=f"6 s 撤去，{metrics['recovered_at_time_s']:.3f} s 起持续满足双条件", ylabel="位置误差 (m)")
    # East-height projection avoids magnifying roundoff in the almost-zero North axis.
    height.plot(d["position"][selected, 1], -d["position"][selected, 2], color=ON, lw=1.5)
    for stamp, marker in ((5, "^"), (6, "s"), (metrics["recovered_at_time_s"], "o")):
        index = int(round(stamp * 1000))
        height.scatter(d["position"][index, 1], -d["position"][index, 2], s=40, marker=marker,
                       label=f"{stamp:g} s")
    height.scatter(0, 0, marker="*", s=100, color="#9A4646", label="目标原点")
    height.set(title="East–高度投影（两轴量程不同）", xlabel="East (m)", ylabel="高度 = −Down (m)")
    for ax in (position, speed, error_ax):
        gust_marks(ax, metrics)
    for ax in axes.flat:
        ax.legend(fontsize=8, loc="best")
    finish(fig, output, "gust_recovery_overview", "阵风恢复｜对象被向东推开后回到原点",
           f"橙色背景：外力作用 5–6 s；绿色竖线：持续恢复起点，距撤去 {metrics['recovery_duration_s']:.3f} s。\n"
           "恢复判据使用实际三维位置误差和速度范数；已逐样本核对至 24 s。时间面板放大至前 14 s。")


def plot_gust_states(d, metrics, output):
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    force, velocity, attitude, thrust = axes.flat
    selected = np.arange(0, 24001, 5)
    t = d["time_s"][selected]
    force.step([0, 5, 6, 24], [0, .9, 0, 0], where="post", color=OFF, lw=2, label="配置外力 East 0.9 N")
    force.set(title="外力输入（按工况配置重建）", ylabel="East 外力 (N)", ylim=(-.05, 1.08))
    force.text(.03, .88, "对应额外加速度 = 0.9 / 1.5 = 0.6 m/s²\n只加到对象端，控制器前馈为零",
               transform=force.transAxes, fontsize=9)
    for i, (color, label) in enumerate(zip(COLORS, ("North", "East", "Down"))):
        velocity.plot(t, d["velocity"][selected, i], color=color, lw=1.5, label=label)
        velocity.step(t, d["held_velocity"][selected, i], where="post", color=color, ls="--", lw=.9, alpha=.7)
    velocity.set(title="速度反馈：实际速度与位置环给出的速度参考", ylabel="速度 (m/s)")
    for i, (color, label) in enumerate(zip(COLORS, ("roll", "pitch", "yaw"))):
        attitude.plot(t, d["euler"][selected, i], color=color, lw=1.5, label=label)
        attitude.step(t, d["held_euler"][selected, i], where="post", color=color, ls="--", lw=.9, alpha=.7)
    attitude.set(title="通过倾斜产生水平纠偏力", ylabel="ZYX 角度 (°)")
    thrust.step(t, d["requested_thrust_n"][selected], where="post", color=OFF, ls="--", lw=1.2, label="保持的总推力请求")
    thrust.plot(t, d["actual_thrust_n"][selected], color=ON, lw=1.4, label="实际电机桨速产生的总推力")
    thrust.axhline(1.5*9.80665, color="gray", ls=":", label="mg")
    thrust.set(title="总推力请求与实际推力", ylabel="推力 (N)")
    for ax in axes.flat:
        gust_marks(ax, metrics)
        ax.set_xlim(4, 12)
        ax.legend(fontsize=8, loc="best")
    finish(fig, output, "gust_control_evolution", "阵风恢复｜外力 → 速度偏差 → 姿态与推力响应",
           "速度、姿态：实线为实际状态，同色虚线为控制器保持的参考。外力面板来自配置，其余曲线来自本人 C++ CSV。\n"
           "放大 4–12 s；外力撤去后，已有的速度、位置偏差和电机/姿态动态仍需时间消退。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_dir", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    out = args.output_dir or args.csv_dir / "plots"
    stems = ("circle_tracking_comparison", "circle_state_evolution", "gust_recovery_overview", "gust_control_evolution")
    outputs = [out / f"{stem}.{suffix}" for stem in stems for suffix in ("png", "svg")]
    metrics_path = out / "task_c_metrics.json"
    if any(p.exists() for p in [*outputs, metrics_path]):
        raise FileExistsError("Artifacts already exist; choose a new --output-dir")
    cases = {name: load_case(args.csv_dir / f"{name}.csv", name) for name in CASES}
    metrics = {name: collect_metrics(data, name) for name, data in cases.items()}
    metrics["comparison"] = {
        "rmse_reduction_percent": 100*(1 - metrics["circle_ff_on"]["second_lap_position_rmse_m"] /
                                       metrics["circle_ff_off"]["second_lap_position_rmse_m"]),
        "provenance": "User/plugin C++ CSV; Codex read-only plotting and full-sample diagnostics (G). No C++ execution.",
    }
    out.mkdir(parents=True, exist_ok=True)
    configure_style()
    plot_circle_comparison(cases, metrics, out)
    plot_circle_states(cases, out)
    plot_gust_overview(cases["gust_recovery"], metrics["gust_recovery"], out)
    plot_gust_states(cases["gust_recovery"], metrics["gust_recovery"], out)
    metrics_path.write_text(json.dumps(metrics, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"outputs": [str(p.resolve()) for p in [*outputs, metrics_path]], "metrics": metrics},
                     ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
