"""检查第九周十三维运行轨迹 CSV，并按需生成结果图，来源 G。

--input 只读取已有 CSV；--binary 由用户或 CTest 显式执行时才调用 C++。
验证器只用标准库，绘图依赖只在 --plots 时加载。不把 CSV 验收当作全量 CTest。
输出目录作为根目录，每次创建独立子目录，保留旧 CSV、摘要和图片。
"""

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import io
import json
import math
from pathlib import Path
import subprocess
import sys
from uuid import uuid4


FIELDS = (
    "case", "time_s", "p_n_m", "p_e_m", "p_d_m", "v_n_mps", "v_e_mps", "v_d_mps",
    "q_w", "q_x", "q_y", "q_z", "omega_x_radps", "omega_y_radps", "omega_z_radps",
    "raw_quaternion_norm_error", "reference_rate_radps", "total_thrust_n",
    "raw_roll_moment_nm", "applied_roll_moment_nm", "held_moment_x_nm", "held_moment_y_nm",
    "held_moment_z_nm", "control_updated", "control_update_count", "roll_rate_control_enabled",
    "gain_nm_per_radps", "max_abs_moment_nm",
)
STATE_FIELDS = FIELDS[2:15]
INTEGER_FIELDS = ("control_updated", "control_update_count", "roll_rate_control_enabled")
CASE_NAMES = ("free_fall", "level_hover", "constant_roll_thrust", "roll_rate_p_baseline", "roll_rate_p_double_gain")
GAINS = {"roll_rate_p_baseline": 0.08, "roll_rate_p_double_gain": 0.16}
GRAVITY_MPS2 = 9.80665
MASS_KG = 1.5
DT_S = 0.01
CONTROL_PERIOD_S = 0.02
NUM_STEPS = 200
NUM_UPDATES = 100
DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parents[1] / "docs" / "rigid_body"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_error(case_name, sample, metric, error, limit):
    require(math.isfinite(error) and error <= limit,
            f"{case_name}: {metric}={error:.12g} exceeds {limit:.12g} at t={sample['time_s']:.12g}")


def parse_csv(csv_text):
    """严格检查字段、工况顺序、数值及每个工况的样本数。"""
    reader = csv.DictReader(io.StringIO(csv_text.lstrip("\ufeff")))
    require(tuple(reader.fieldnames or ()) == FIELDS, f"unexpected CSV fields: {reader.fieldnames}")
    groups = {name: [] for name in CASE_NAMES}
    encountered = []
    for row_number, raw_row in enumerate(reader, start=2):
        require(None not in raw_row and all(value is not None for value in raw_row.values()),
                f"row {row_number}: unexpected field count")
        name = raw_row["case"]
        require(name in groups, f"row {row_number}: unknown case {name!r}")
        if not encountered or encountered[-1] != name:
            encountered.append(name)
        sample = {}
        try:
            for field in FIELDS[1:]:
                value = int(raw_row[field]) if field in INTEGER_FIELDS else float(raw_row[field])
                require(math.isfinite(value), f"row {row_number}: non-finite {field}")
                sample[field] = value
        except (ValueError, OverflowError) as error:
            raise ValueError(f"row {row_number}: invalid numeric field: {error}") from error
        require(sample["control_updated"] in (0, 1) and sample["roll_rate_control_enabled"] in (0, 1),
                f"row {row_number}: control flags must be 0 or 1")
        require(sample["control_update_count"] >= 0, f"row {row_number}: negative control count")
        groups[name].append(sample)
    require(encountered == list(CASE_NAMES), f"unexpected case order: {encountered}")
    for name, samples in groups.items():
        require(len(samples) == NUM_STEPS + 1, f"{name}: expected 201 samples, got {len(samples)}")
    return groups


def open_loop_reference(case_name, time_s):
    """独立公式参考，不调用项目动力学或积分器。"""
    state = [0.0] * 13
    state[6] = 1.0
    if case_name == "free_fall":
        state[2] = 0.5 * GRAVITY_MPS2 * time_s**2
        state[5] = GRAVITY_MPS2 * time_s
    elif case_name == "constant_roll_thrust":
        rate = 0.5
        angle = rate * time_s
        state[1] = GRAVITY_MPS2 * (time_s / rate - math.sin(angle) / rate**2)
        state[2] = GRAVITY_MPS2 * (0.5 * time_s**2 + (math.cos(angle) - 1.0) / rate**2)
        state[4] = GRAVITY_MPS2 * (1.0 - math.cos(angle)) / rate
        state[5] = GRAVITY_MPS2 * (time_s - math.sin(angle) / rate)
        state[6:8] = [math.cos(0.5 * angle), math.sin(0.5 * angle)]
        state[10] = rate
    return state


def sample_hold_reference(time_s, gain):
    multiplier = 1.0 - gain * CONTROL_PERIOD_S / 0.04
    completed = min(int(math.floor(time_s / CONTROL_PERIOD_S + 1e-10)), NUM_UPDATES)
    elapsed = max(0.0, time_s - completed * CONTROL_PERIOD_S)
    start_error = 0.5 * multiplier**completed
    return 0.5 - start_error + gain * start_error / 0.04 * elapsed


def validate_groups(groups):
    """核对全部样本，闭环仅对角速度和输入设置解析要求。"""
    summaries = {}
    for name, samples in groups.items():
        closed_loop = name in GAINS
        gain = GAINS.get(name, 0.0)
        multiplier = 1.0 - gain * CONTROL_PERIOD_S / 0.04 if closed_loop else None
        metrics = {
            "samples": len(samples), "integration_steps": len(samples) - 1, "t_end_s": samples[-1]["time_s"],
            "mass_kg": MASS_KG,
            "inertia_kg_m2": [0.04, 0.03, 0.04] if closed_loop else [0.02, 0.03, 0.04],
            "gain_nm_per_radps": gain, "sampled_error_multiplier": multiplier,
            "max_raw_quaternion_norm_error": 0.0, "max_quaternion_norm_error": 0.0,
            "max_position_error_m": None if closed_loop else 0.0,
            "max_velocity_error_mps": None if closed_loop else 0.0,
            "max_quaternion_sign_invariant_error": None if closed_loop else 0.0,
            "max_angular_rate_error_radps": 0.0,
            "max_sampled_roll_rate_error_radps": 0.0 if closed_loop else None,
            "control_updates": 0, "saturated_updates": 0,
            "max_abs_raw_moment_nm": 0.0, "max_abs_applied_moment_nm": 0.0,
        }
        expected_thrust = 0.0 if name == "free_fall" else MASS_KG * GRAVITY_MPS2
        for index, sample in enumerate(samples):
            check_error(name, sample, "time_grid_error_s", abs(sample["time_s"] - index * DT_S), 1e-12)
            if index:
                require(sample["time_s"] > samples[index - 1]["time_s"], f"{name}: time must increase")
            q = [sample[field] for field in ("q_w", "q_x", "q_y", "q_z")]
            norm_error = abs(math.hypot(*q) - 1.0)
            check_error(name, sample, "quaternion_norm_error", norm_error, 1e-12)
            require(sample["raw_quaternion_norm_error"] >= 0.0, f"{name}: negative raw quaternion norm error")
            metrics["max_raw_quaternion_norm_error"] = max(metrics["max_raw_quaternion_norm_error"], sample["raw_quaternion_norm_error"])
            metrics["max_quaternion_norm_error"] = max(metrics["max_quaternion_norm_error"], norm_error)
            check_error(name, sample, "thrust_error_n", abs(sample["total_thrust_n"] - expected_thrust), 1e-12)
            check_error(name, sample, "gain_error", abs(sample["gain_nm_per_radps"] - gain), 1e-14)
            check_error(name, sample, "moment_limit_error_nm", abs(sample["max_abs_moment_nm"] - (0.1 if closed_loop else 0.0)), 1e-14)
            require(sample["roll_rate_control_enabled"] == int(closed_loop), f"{name}: wrong control enable flag")
            expected_update = int(closed_loop and index < NUM_STEPS and index % 2 == 0)
            expected_count = min(index // 2 + 1, NUM_UPDATES) if closed_loop else 0
            require(sample["control_updated"] == expected_update, f"{name}: unexpected update flag at t={sample['time_s']}")
            require(sample["control_update_count"] == expected_count, f"{name}: unexpected update count at t={sample['time_s']}")
            metrics["control_updates"] += sample["control_updated"]
            check_error(name, sample, "reference_error_radps", abs(sample["reference_rate_radps"] - (0.5 if closed_loop else 0.0)), 1e-12)

            command_index = min(index // 2, NUM_UPDATES - 1)
            expected_moment = gain * 0.5 * multiplier**command_index if closed_loop else 0.0
            for field in ("raw_roll_moment_nm", "applied_roll_moment_nm", "held_moment_x_nm"):
                check_error(name, sample, field, abs(sample[field] - expected_moment), 1e-12)
            for field in ("held_moment_y_nm", "held_moment_z_nm"):
                check_error(name, sample, field, abs(sample[field]), 1e-12)
            metrics["max_abs_raw_moment_nm"] = max(metrics["max_abs_raw_moment_nm"], abs(sample["raw_roll_moment_nm"]))
            metrics["max_abs_applied_moment_nm"] = max(metrics["max_abs_applied_moment_nm"], abs(sample["applied_roll_moment_nm"]))
            if closed_loop and sample["control_updated"] and abs(sample["raw_roll_moment_nm"]) > 0.1:
                metrics["saturated_updates"] += 1

            if closed_loop:
                error = abs(sample["omega_x_radps"] - sample_hold_reference(index * DT_S, gain))
                other_rate_error = max(abs(sample["omega_y_radps"]), abs(sample["omega_z_radps"]))
                check_error(name, sample, "roll_rate_reference_error_radps", error, 1e-10)
                check_error(name, sample, "other_axis_rate_error_radps", other_rate_error, 1e-10)
                metrics["max_angular_rate_error_radps"] = max(metrics["max_angular_rate_error_radps"], error, other_rate_error)
                if index % 2 == 0:
                    metrics["max_sampled_roll_rate_error_radps"] = max(metrics["max_sampled_roll_rate_error_radps"], error)
            else:
                reference = open_loop_reference(name, index * DT_S)
                state = [sample[field] for field in STATE_FIELDS]
                position_error = max(abs(state[item] - reference[item]) for item in range(3))
                velocity_error = max(abs(state[item] - reference[item]) for item in range(3, 6))
                quaternion_error = min(math.hypot(*(q[item] - sign * reference[item + 6] for item in range(4))) for sign in (-1, 1))
                rate_error = max(abs(state[item] - reference[item]) for item in range(10, 13))
                translation_limit = 1e-8 if name == "constant_roll_thrust" else 1e-10
                for metric, error, limit in (("max_position_error_m", position_error, translation_limit),
                                             ("max_velocity_error_mps", velocity_error, translation_limit),
                                             ("max_quaternion_sign_invariant_error", quaternion_error, 1e-8),
                                             ("max_angular_rate_error_radps", rate_error, 1e-10)):
                    check_error(name, sample, metric, error, limit)
                    metrics[metric] = max(metrics[metric], error)

        require(metrics["control_updates"] == (NUM_UPDATES if closed_loop else 0), f"{name}: wrong total control count")
        require(samples[-1]["control_updated"] == 0 and metrics["saturated_updates"] == 0, f"{name}: terminal update or saturation")
        metrics["terminal_control_updated"] = samples[-1]["control_updated"]
        metrics["initial_raw_moment_nm"] = samples[0]["raw_roll_moment_nm"]
        metrics["initial_applied_moment_nm"] = samples[0]["applied_roll_moment_nm"]
        metrics["final_state"] = {field: samples[-1][field] for field in STATE_FIELDS}
        if closed_loop:
            metrics["final_tracking_error_radps"] = abs(0.5 - samples[-1]["omega_x_radps"])
            require(metrics["final_tracking_error_radps"] < 0.01, f"{name}: final tracking error is not below 0.01")
            metrics["first_control_time_s"] = next(sample["time_s"] for sample in samples if sample["control_updated"])
            metrics["last_control_time_s"] = next(sample["time_s"] for sample in reversed(samples) if sample["control_updated"])
        summaries[name] = metrics
    return summaries


def create_plots(groups, output_dir, source_label):
    """绘制输入 CSV 的实际样本，并将解析参考单独标记。"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from plot_roll_rate_p_reference import configure_style

    configure_style()
    colors = {"free_fall": "#707B85", "level_hover": "#70752F", "constant_roll_thrust": "#9F4770",
              "roll_rate_p_baseline": "#245B8F", "roll_rate_p_double_gain": "#B66A25"}
    labels = {"free_fall": "自由落体", "level_hover": "水平平衡", "constant_roll_thrust": "持续滚转推力",
              "roll_rate_p_baseline": "P 环 k=0.08", "roll_rate_p_double_gain": "P 环 k=0.16"}
    styles = ("-", "--", "-.", "-", "--")
    paths = []

    def save_figure(figure, stem):
        for suffix in ("png", "svg"):
            path = output_dir / f"{stem}.{suffix}"
            figure.savefig(path, dpi=180, facecolor="white")
            paths.append(path)
        plt.close(figure)

    fig, axes = plt.subplots(3, 2, figsize=(12, 9), sharex=True)
    fig.subplots_adjust(left=0.09, right=0.97, top=0.86, bottom=0.12, hspace=0.28, wspace=0.24)
    fig.suptitle("十三维刚体模型：位置与线速度", x=0.09, y=0.97, ha="left", fontsize=18)
    for axis_index, axis_name in enumerate(("North", "East", "Down")):
        for name, style in zip(CASE_NAMES, styles):
            samples = groups[name]
            times = [sample["time_s"] for sample in samples]
            for column, fields in enumerate((("p_n_m", "p_e_m", "p_d_m"), ("v_n_mps", "v_e_mps", "v_d_mps"))):
                axes[axis_index, column].plot(times, [sample[fields[axis_index]] for sample in samples],
                                             color=colors[name], linestyle=style, linewidth=1.6, label=labels[name])
        axes[axis_index, 0].set_ylabel(f"{axis_name} 位置 (m)")
        axes[axis_index, 1].set_ylabel(f"{axis_name} 速度 (m/s)")
    for axis in axes.flat:
        axis.grid(color="#DEE3E8", linewidth=0.6)
        axis.set_xlim(0.0, 2.0)
        axis.set_axisbelow(True)
    axes[2, 0].set_xlabel("时间 (s)")
    axes[2, 1].set_xlabel("时间 (s)")
    handles, legend_labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, legend_labels, loc="upper center", bbox_to_anchor=(0.53, 0.93), ncol=5, frameon=False, fontsize=10)
    fig.text(0.09, 0.04, f"来源：{source_label}；Down 正方向向下，角速度闭环未设置位置/高度收敛要求。", fontsize=9)
    save_figure(fig, "rigid_body_translation")

    fig, axes = plt.subplots(2, 1, figsize=(11.6, 8.3), sharex=True)
    fig.subplots_adjust(left=0.105, right=0.975, top=0.86, bottom=0.15, hspace=0.32)
    fig.suptitle("滚转角速度闭环：运行样本、参考与力矩", x=0.105, y=0.97, ha="left", fontsize=18)
    dense_times = [index / 1000.0 for index in range(2001)]
    for name, gain in GAINS.items():
        samples = groups[name]
        times = [sample["time_s"] for sample in samples]
        color = colors[name]
        axes[0].plot(times, [sample["omega_x_radps"] for sample in samples], color=color, linewidth=2.0, label=f"k={gain:.2f} 运行样本")
        axes[0].plot(dense_times, [0.5 * (1.0 - math.exp(-gain * time / 0.04)) for time in dense_times],
                     color=color, linestyle="--", linewidth=1.4, label=f"k={gain:.2f} 连续解释")
        control_times = times[::10]
        axes[0].plot(control_times, [sample_hold_reference(time, gain) for time in control_times],
                     linestyle="none", marker="o" if gain == 0.08 else "s", color=color,
                     markersize=4.5, markerfacecolor="white", label=f"k={gain:.2f} 离散参考")
        axes[1].step(times, [sample["applied_roll_moment_nm"] for sample in samples], where="post",
                     color=color, linewidth=2.1, label=f"k={gain:.2f} applied")
        axes[1].step(times, [sample["raw_roll_moment_nm"] for sample in samples], where="post",
                     color=color, linestyle="--", linewidth=1.2, label=f"k={gain:.2f} raw")
    axes[0].axhline(0.5, color="#707B85", linestyle=":", linewidth=1.0)
    axes[0].set_ylabel("滚转角速度 (rad/s)")
    axes[0].set_ylim(0.0, 0.54)
    axes[1].axhline(0.1, color="#707B85", linestyle=":", linewidth=1.0, label="正限幅 0.1 N·m")
    axes[1].set_ylabel("滚转力矩 (N·m)")
    axes[1].set_xlabel("时间 (s)")
    axes[1].set_ylim(-0.003, 0.11)
    for axis in axes:
        axis.set_xlim(0.0, 2.0)
        axis.grid(color="#DEE3E8", linewidth=0.6)
        axis.set_axisbelow(True)
        axis.legend(loc="upper right" if axis is axes[1] else "lower right", frameon=False, fontsize=9)
    fig.text(0.105, 0.055, f"来源：{source_label}；空心标记为采样参考，虚线连续指数仅用于解释。", fontsize=9)
    fig.text(0.105, 0.025, "控制时刻记录新命令；终点沿用上一条命令。raw 与 applied 重合表示本组工况未触发限幅。", fontsize=9)
    save_figure(fig, "rigid_body_roll_rate")
    return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--input", type=Path, help="只读取已有的十三维运行 CSV")
    source.add_argument("--binary", type=Path, help="显式调用该 C++ 程序的 --trajectory-csv，由用户或 CTest 执行")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR,
                        help="输出根目录；每次创建独立子目录，保留旧结果")
    parser.add_argument("--plots", action="store_true", help="验收通过后绘制运行样本图")
    args = parser.parse_args()
    # 输出组织由 Codex 整理（G）；只改变保存位置，不改变模型或验收阈值。
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    output_dir = args.output_dir.resolve() / f"run-{stamp}-{uuid4().hex[:8]}"
    summary_path = output_dir / "rigid_body_analysis.json"
    source_path = args.input.resolve() if args.input is not None else output_dir / "rigid_body_trajectory.csv"
    if args.input is not None and source_path == summary_path.resolve():
        parser.error("输入 CSV 与输出摘要不能使用同一路径")
    output_dir.mkdir(parents=True, exist_ok=False)
    try:
        if args.binary is not None:
            result = subprocess.run([str(args.binary.resolve()), "--trajectory-csv"], capture_output=True, check=True)
            csv_bytes = result.stdout
            source_path.write_bytes(csv_bytes)
        else:
            csv_bytes = source_path.read_bytes()
        csv_hash = hashlib.sha256(csv_bytes).hexdigest()
        groups = parse_csv(csv_bytes.decode("utf-8-sig"))
        summaries = validate_groups(groups)
        plots = create_plots(groups, output_dir, f"{source_path.name} / SHA256 {csv_hash[:12]}") if args.plots else []
        summary = {
            "validation": "PASS", "evidence_kind": "cpp_trajectory_csv",
            "input_csv": str(source_path), "input_sha256": csv_hash,
            "cpp_executable_invoked": args.binary is not None,
            "full_ctest_result": "not_collected_by_this_script",
            "total_cases": len(groups), "total_samples": sum(len(samples) for samples in groups.values()),
            "fields": list(FIELDS), "cases": summaries, "plots": [str(path) for path in plots],
            "reference_scope": "open-loop full state; closed-loop angular rate, command and scheduling; no closed-loop position/height convergence requirement",
        }
        summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        for name, metrics in summaries.items():
            print(f"[PASS] {name} samples={metrics['samples']} control_updates={metrics['control_updates']} "
                  f"max_rate_error_radps={metrics['max_angular_rate_error_radps']:.12g}")
        print(f"CSV analysis passed: cases={len(groups)} samples={summary['total_samples']}; full CTest result is separate.")
        print(summary_path)
        return 0
    except (ValueError, OSError, ImportError, subprocess.CalledProcessError) as error:
        summary_path.write_text(json.dumps({"validation": "FAIL", "input_csv": str(source_path), "reason": str(error)},
                                          ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(f"[FAIL] rigid-body CSV analysis: {error}", file=sys.stderr)
        if isinstance(error, subprocess.CalledProcessError) and error.stderr:
            print(error.stderr.decode("utf-8", errors="replace"), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
