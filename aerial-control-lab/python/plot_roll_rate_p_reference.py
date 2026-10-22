"""绘制第九周滚转角速度 P 环的连续解释与采样保持参考，来源 G。

曲线由解析公式生成，仅叠加用户于 2026-10-22 提供的两个末值。
本脚本不执行 C++ 程序、不读取完整运行轨迹，也不代替场景或全量回归。
"""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


PLAN_DIR = Path(__file__).resolve().parents[2]
DEFAULT_OUTPUT_DIR = PLAN_DIR / "week_plan" / "week9" / "assets"
INERTIA_X_KG_M2 = 0.04
REFERENCE_RATE_RADPS = 0.5
INITIAL_RATE_RADPS = 0.0
INTEGRATION_STEP_S = 0.01
CONTROL_PERIOD_S = 0.02
DURATION_S = 2.0
GAINS = (0.08, 0.16)
COLORS = {0.08: "#245B8F", 0.16: "#B66A25"}
REPORTED_FINAL_RATES = {0.08: 0.491564840321, 0.16: 0.499880394063}
STEM = "roll_rate_p_reference_comparison"


def continuous_reference(time_s, gain):
    """连续反馈的指数响应，仅用于解释。"""
    initial_error = REFERENCE_RATE_RADPS - INITIAL_RATE_RADPS
    return REFERENCE_RATE_RADPS - initial_error * np.exp(-gain * time_s / INERTIA_X_KG_M2)


def sampled_reference(time_s, gain):
    """采样时刻用幂次参考，区间内使用恒定力矩对应的线性变化。"""
    multiplier = 1.0 - gain * CONTROL_PERIOD_S / INERTIA_X_KG_M2
    # 微小容差只用于识别浮点表示的控制边界；终点对应完成 100 个区间。
    completed_periods = np.floor(time_s / CONTROL_PERIOD_S + 1e-10).astype(int)
    completed_periods = np.minimum(completed_periods, round(DURATION_S / CONTROL_PERIOD_S))
    elapsed_s = np.maximum(time_s - completed_periods * CONTROL_PERIOD_S, 0.0)
    period_start_error = (REFERENCE_RATE_RADPS - INITIAL_RATE_RADPS) * multiplier**completed_periods
    return REFERENCE_RATE_RADPS - period_start_error + gain * period_start_error / INERTIA_X_KG_M2 * elapsed_s


def configure_style():
    """复用本机中文字体，以线型和颜色共同区分参考种类。"""
    installed = {entry.name for entry in font_manager.fontManager.ttflist}
    for candidate in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC"):
        if candidate in installed:
            plt.rcParams["font.family"] = candidate
            break
    plt.rcParams.update({
        "font.size": 11,
        "axes.titlesize": 13,
        "axes.labelsize": 11,
        "axes.unicode_minus": False,
        "svg.fonttype": "path",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.edgecolor": "#65717B",
        "text.color": "#28313A",
        "axes.labelcolor": "#28313A",
        "xtick.color": "#48535E",
        "ytick.color": "#48535E",
    })


def write_reference_data(output_dir):
    """导出明确标为解析参考的数据及用户末值，便于追溯图中数字。"""
    times = np.arange(round(DURATION_S / INTEGRATION_STEP_S) + 1) * INTEGRATION_STEP_S
    rows = []
    summaries = []
    for gain in GAINS:
        continuous = continuous_reference(times, gain)
        sampled = sampled_reference(times, gain)
        multiplier = 1.0 - gain * CONTROL_PERIOD_S / INERTIA_X_KG_M2
        reported = REPORTED_FINAL_RATES[gain]
        expected_final = REFERENCE_RATE_RADPS - (REFERENCE_RATE_RADPS - INITIAL_RATE_RADPS) * multiplier**100
        if not math.isclose(float(sampled[-1]), expected_final, rel_tol=0.0, abs_tol=1e-14):
            raise ValueError("采样保持末值与独立的控制时刻公式不一致")
        if not math.isclose(reported, expected_final, rel_tol=0.0, abs_tol=1e-10):
            raise ValueError("用户提供的末值与本组参数的离散参考不一致")
        for index, time_s in enumerate(times):
            rows.append({
                "data_origin": "analytical_reference",
                "gain_nm_per_radps": gain,
                "time_s": float(time_s),
                "control_update_due": int(index < 200 and index % 2 == 0),
                "continuous_rate_radps": float(continuous[index]),
                "sample_hold_reference_rate_radps": float(sampled[index]),
                "reference_difference_radps": float(sampled[index] - continuous[index]),
            })
        summaries.append({
            "gain_nm_per_radps": gain,
            "continuous_time_constant_s": INERTIA_X_KG_M2 / gain,
            "sampled_error_multiplier": multiplier,
            "initial_moment_nm": gain * (REFERENCE_RATE_RADPS - INITIAL_RATE_RADPS),
            "continuous_final_rate_radps": float(continuous[-1]),
            "sample_hold_final_rate_radps": expected_final,
            "user_reported_final_rate_radps": reported,
            "tracking_error_from_displayed_endpoint_radps": abs(REFERENCE_RATE_RADPS - reported),
            "reported_endpoint_difference_from_reference_radps": abs(reported - expected_final),
            "runtime_evidence": "user_pasted_pass_line" if gain == 0.08 else "user_pasted_endpoint_and_confirmed_pass",
        })

    csv_path = output_dir / "roll_rate_p_reference_samples.csv"
    with csv_path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    metadata = {
        "source": "第09周计划及2026-10-22对话中用户提供的两个运行末值",
        "curve_data_origin": "analytical_reference",
        "full_cpp_trajectory_loaded": False,
        "cpp_executable_invoked": False,
        "full_ctest_evidence": False,
        "samples_per_reference_case": len(times),
        "total_reference_rows": len(rows),
        "inertia_x_kg_m2": INERTIA_X_KG_M2,
        "reference_rate_radps": REFERENCE_RATE_RADPS,
        "control_period_s": CONTROL_PERIOD_S,
        "duration_s": DURATION_S,
        "cases": summaries,
    }
    json_path = output_dir / "roll_rate_p_reference_summary.json"
    json_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return csv_path, json_path, metadata


def draw_comparison(output_dir):
    """上图比较响应，下图放大两类参考的差异，不虚构运行全轨迹。"""
    configure_style()
    times = np.linspace(0.0, DURATION_S, 2001)
    control_times = np.arange(101) * CONTROL_PERIOD_S
    fig, axes = plt.subplots(2, 1, figsize=(11.6, 8.3), sharex=True,
                             gridspec_kw={"height_ratios": [1.8, 1.0]})
    fig.subplots_adjust(left=0.105, right=0.975, bottom=0.15, top=0.85, hspace=0.35)
    fig.suptitle("滚转角速度 P 环：连续反馈与采样保持参考", x=0.105, y=0.97, ha="left", fontsize=18)
    fig.text(0.105, 0.915, "Jx = 0.04 kg·m²    参考 = 0.5 rad/s    Tc = 0.02 s    区间：0–2 s", fontsize=11)
    axes[0].set_title("角速度响应：实线为采样保持参考，虚线为连续反馈解释", loc="left", pad=12)
    for gain in GAINS:
        color = COLORS[gain]
        sampled = sampled_reference(times, gain)
        continuous = continuous_reference(times, gain)
        axes[0].plot(times, sampled, color=color, linewidth=2.1, label=f"k = {gain:.2f}  采样保持参考")
        axes[0].plot(times, continuous, color=color, linewidth=1.6, linestyle="--", label=f"k = {gain:.2f}  连续反馈解释")
        # 空心圆标出控制时刻的解析参考，稀疏显示以保持图面清楚。
        axes[0].plot(control_times[::5], sampled_reference(control_times[::5], gain),
                     linestyle="none", marker="o" if gain == 0.08 else "s", markersize=3.7,
                     markerfacecolor="white", color=color)
        axes[0].plot(DURATION_S, REPORTED_FINAL_RATES[gain], marker="x", color="#20262C",
                     markersize=8, markeredgewidth=1.7, linestyle="none")
        axes[1].plot(times, sampled - continuous, color=color, linewidth=1.8,
                     linestyle="-" if gain == 0.08 else "-.", label=f"k = {gain:.2f}")

    axes[0].axhline(REFERENCE_RATE_RADPS, color="#6B737B", linewidth=1.0, linestyle=":")
    axes[0].text(0.06, 0.507, "目标 0.5 rad/s", color="#626B74", fontsize=10)
    axes[0].set_ylim(0.0, 0.54)
    axes[0].set_ylabel("滚转角速度 (rad/s)")
    axes[0].legend(loc="lower right", frameon=False, fontsize=10)
    axes[1].set_title("参考之间的差值：采样保持参考 − 连续反馈解释", loc="left", pad=12)
    axes[1].set_ylabel("角速度差 (rad/s)")
    axes[1].set_xlabel("时间 (s)")
    axes[1].set_ylim(bottom=0.0)
    axes[1].legend(loc="upper right", frameon=False, fontsize=10)
    for axis in axes:
        axis.set_xlim(0.0, 2.04)
        axis.set_xticks(np.arange(0.0, DURATION_S + 0.1, 0.25))
        axis.grid(axis="both", color="#DEE3E8", linewidth=0.65)
        axis.set_axisbelow(True)
    fig.text(0.105, 0.055, "曲线由解析公式生成；× 仅表示用户提供的两个末值，不代表已读取运行全轨迹。", fontsize=10, color="#59646F")
    fig.text(0.105, 0.025, "控制时刻误差：e[n] = e[0]·rⁿ；两个控制时刻之间角速度线性变化。连续指数不作为逐点验收标准。", fontsize=10, color="#59646F")
    paths = []
    for suffix in ("png", "svg"):
        path = output_dir / f"{STEM}.{suffix}"
        fig.savefig(path, dpi=180, facecolor="white")
        paths.append(path)
    plt.close(fig)
    return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    csv_path, json_path, metadata = write_reference_data(args.output_dir)
    paths = draw_comparison(args.output_dir)
    for case in metadata["cases"]:
        print(f"gain={case['gain_nm_per_radps']:.2f} r={case['sampled_error_multiplier']:.2f} "
              f"continuous_end={case['continuous_final_rate_radps']:.12f} "
              f"sample_hold_end={case['sample_hold_final_rate_radps']:.12f}")
    print("Generated analytical references and user-reported endpoint markers only; no C++ executable was invoked.")
    for path in (*paths, csv_path, json_path):
        print(path)


if __name__ == "__main__":
    main()
