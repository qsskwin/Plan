"""周三 A 的实际轨迹与全轨迹误差图，来源 G；只读取已归档数据。"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

CASES = ("coupled_dt_0p01", "coupled_dt_0p005", "coupled_dt_0p0025")
POSITION_FIELDS = ("p_n_m", "p_e_m", "p_d_m")
VELOCITY_FIELDS = ("v_n_mps", "v_e_mps", "v_d_mps")
OMEGA_FIELDS = ("omega_x_radps", "omega_y_radps", "omega_z_radps")
MATRIX_FIELDS = tuple(f"r_nb_{i}{j}" for i in range(3) for j in range(3))
COLORS = ("#245B8F", "#B66A25", "#70752F")
STYLES = ("-", "--", "-.")
LABELS = ("C++ dt = 0.01 s", "C++ dt = 0.005 s", "C++ dt = 0.0025 s")


def grouped_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        rows = list(csv.DictReader(source))
    groups = {case: [row for row in rows if row["case"] == case] for case in CASES}
    assert sum(map(len, groups.values())) == len(rows) == 1403
    assert list(map(len, groups.values())) == [201, 401, 801]
    return groups


def columns(rows, fields):
    result = np.array([[float(row[field]) for field in fields] for row in rows])
    assert np.isfinite(result).all()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    summary = json.loads((args.run_dir / "analysis.json").read_text(encoding="utf-8"))
    cpp_path = args.run_dir / "cpp_coupled_trajectory.csv"
    reference_path = args.run_dir / "independent_reference_18state.csv"
    assert summary["source"]["kind"] == "cpp_process_stdout" and summary["validation"] == "PASS"
    assert hashlib.sha256(cpp_path.read_bytes()).hexdigest() == summary["source"]["input_sha256"]
    cpp = grouped_rows(cpp_path)
    reference = grouped_rows(reference_path)
    for rows in reference.values():
        assert all(row["source_kind"] == "independent_dop853_reference" for row in rows)
    plt.rcParams.update({
        "font.family": "Microsoft YaHei", "font.size": 10.5,
        "axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False,
        "axes.edgecolor": "#8A929B", "axes.labelcolor": "#27313C",
        "text.color": "#27313C", "xtick.color": "#4F5965", "ytick.color": "#4F5965",
        "figure.facecolor": "white", "axes.facecolor": "white",
        "grid.color": "#E1E5EA", "grid.linewidth": 0.6, "svg.fonttype": "none",
    })
    manifest = {
        "provenance": {"cpp": str(cpp_path.resolve()), "reference": str(reference_path.resolve()),
                       "cpp_sha256": hashlib.sha256(cpp_path.read_bytes()).hexdigest(),
                       "reference_sha256": hashlib.sha256(reference_path.read_bytes()).hexdigest(),
                       "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()},
        "reference_regenerated": False, "cpp_rerun": False,
        "source_kind": "archived_actual_cpp_and_separately_labeled_reference",
        "figures": [], "maxima": [],
    }
    arrays = {}
    for case in CASES:
        times = columns(cpp[case], ("time_s",)).ravel()
        reference_times = columns(reference[case], ("time_s",)).ravel()
        assert np.array_equal(times, reference_times)
        q = columns(cpp[case], ("q_w", "q_x", "q_y", "q_z"))
        assert np.max(np.abs(np.linalg.norm(q, axis=1) - 1)) <= 1e-12
        # SciPy 仅转换已保存的 C++ 四元数；参考矩阵直接读取独立参考 CSV。
        rotation_cpp = Rotation.from_quat(q[:, [1, 2, 3, 0]]).as_matrix()
        rotation_reference = columns(reference[case], MATRIX_FIELDS).reshape(-1, 3, 3)
        actual = [columns(cpp[case], fields) for fields in (POSITION_FIELDS, VELOCITY_FIELDS, OMEGA_FIELDS)]
        expected = [columns(reference[case], fields) for fields in (POSITION_FIELDS, VELOCITY_FIELDS, OMEGA_FIELDS)]
        errors = {
            "position_m": np.max(np.abs(actual[0] - expected[0]), axis=1),
            "velocity_mps": np.max(np.abs(actual[1] - expected[1]), axis=1),
            "rotation_frobenius": np.linalg.norm(rotation_cpp - rotation_reference, axis=(1, 2)),
            "angular_rate_radps": np.max(np.abs(actual[2] - expected[2]), axis=1),
        }
        for metric, values in errors.items():
            index = int(np.argmax(values))
            archived = summary["analysis"]["cases"][case]["trajectory_errors"][metric]
            assert abs(float(values[index]) - archived["value"]) <= 2e-14
            assert abs(float(times[index]) - archived["time_s"]) <= 1e-12
            manifest["maxima"].append({
                "case": case, "metric": metric, "maximum_error": float(values[index]),
                "time_s": float(times[index]), "limit": archived["limit"],
                "passed": bool(values[index] <= archived["limit"]),
            })
        arrays[case] = (times, actual, expected, errors)

    def save_figure(figure, stem):
        figure.canvas.draw()
        renderer = figure.canvas.get_renderer()
        width, height = figure.canvas.get_width_height()
        # 核对轴标题、标签、刻度、图例及说明的文本包围框；目视检查另行完成。
        text_outside = []
        for text in figure.findobj(matplotlib.text.Text):
            if text.get_visible() and text.get_text():
                box = text.get_window_extent(renderer)
                if box.width > 0 and box.height > 0 and (box.x0 < -2 or box.y0 < -2 or box.x1 > width + 2 or box.y1 > height + 2):
                    text_outside.append(text.get_text())
        assert not text_outside, text_outside
        for extension in ("png", "svg"):
            path = args.output_dir / (stem + "." + extension)
            assert not path.exists(), f"Refusing to overwrite {path}"
            figure.savefig(path, dpi=160, facecolor="white")
            manifest["figures"].append(path.name)
        plt.close(figure)

    times, actual, expected, _ = arrays[CASES[0]]
    fig, axes = plt.subplots(3, 3, figsize=(13.8, 9.8), sharex=True)
    fig.subplots_adjust(left=0.085, right=0.975, bottom=0.13, top=0.84, hspace=0.34, wspace=0.31)
    fig.suptitle("一般三轴运动：C++ 实际样本与独立参考", x=0.085, y=0.965, ha="left", fontsize=18)
    fig.text(0.085, 0.92, "基准步长 0.01 s｜201 个共同保存时刻｜位置、速度、角速度分别展示", fontsize=11)
    component_names = (("North", "East", "Down"), ("North", "East", "Down"), ("body x", "body y", "body z"))
    column_names = ("位置 NED（m）", "速度 NED（m/s）", "机体系角速度（rad/s）")
    for column in range(3):
        for row in range(3):
            axis = axes[row, column]
            axis.plot(times, expected[column][:, row], color=COLORS[1], linestyle="--", linewidth=1.8, label="独立矩阵参考 / DOP853")
            axis.plot(times, actual[column][:, row], color=COLORS[0], linestyle="-", linewidth=1.05,
                      marker="o", markevery=20, markersize=4, markerfacecolor="white",
                      markeredgewidth=1, label="C++ 实际样本 / RK4")
            axis.set_ylabel(component_names[column][row])
            axis.grid(True)
            axis.set_axisbelow(True)
            axis.set_xlim(0, 2)
            axis.set_xticks(np.arange(0, 2.01, 0.5))
            axis.ticklabel_format(axis="y", style="plain", useOffset=False)
            if row == 0:
                axis.set_title(column_names[column], pad=12, fontsize=12)
            if row == 2:
                axis.set_xlabel("时间（s）")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", bbox_to_anchor=(0.975, 0.945), frameon=False, ncol=2, fontsize=10)
    fig.text(0.085, 0.068, "各分量采用独立纵轴刻度以展示形状；重合程度不能替代数值误差检查，精确差异见误差图。", fontsize=10)
    fig.text(0.085, 0.035, f"来源：周二实际 C++ CSV / SHA256 {manifest['provenance']['cpp_sha256'][:12]}；参考 CSV 独立标记。Down 正方向向下。", fontsize=9)
    save_figure(fig, "baseline_state_comparison")

    fig, axes = plt.subplots(2, 2, figsize=(13.8, 9.5))
    fig.subplots_adjust(left=0.085, right=0.975, bottom=0.14, top=0.79, hspace=0.43, wspace=0.25)
    fig.suptitle("全轨迹误差：C++ 与独立参考", x=0.085, y=0.965, ha="left", fontsize=18)
    fig.text(0.085, 0.92, "三组均覆盖 0–2 s；参考按各组实际保存时刻对齐；纵轴为对数刻度", fontsize=11)
    keys = ("position_m", "velocity_mps", "rotation_frobenius", "angular_rate_radps")
    titles = ("位置最大分量误差", "速度最大分量误差", "旋转矩阵 Frobenius 误差", "机体系角速度最大分量误差")
    units = ("误差（m）", "误差（m/s）", "误差（无量纲）", "误差（rad/s）")
    for axis, metric, title, unit in zip(axes.flat, keys, titles, units):
        for case, color, style, label in zip(CASES, COLORS, STYLES, LABELS):
            case_times, _, _, errors = arrays[case]
            values = errors[metric]
            positive = np.where(values > 0.0, values, np.nan)
            axis.plot(case_times, positive, color=color, linestyle=style, linewidth=1.45, label=label)
        limit = summary["analysis"]["cases"][CASES[0]]["trajectory_errors"][metric]["limit"]
        axis.axhline(limit, color="#434A54", linestyle=":", linewidth=1.1, label="计划阈值")
        values = arrays[CASES[0]][3][metric]
        index = int(np.argmax(values))
        axis.plot(times[index], values[index], "o", color=COLORS[0], markerfacecolor="white", markersize=6)
        axis.set_title(f"{title}\n基准最大 {values[index]:.3g}，发生于 {times[index]:.2f} s", fontsize=11, pad=9)
        axis.set_yscale("log")
        axis.set_ylim(1e-17, limit * 3.5)
        axis.set_xlim(0, 2)
        axis.set_xticks(np.arange(0, 2.01, 0.5))
        axis.set_xlabel("时间（s）")
        axis.set_ylabel(unit)
        axis.grid(True, which="major")
        axis.set_axisbelow(True)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper left", bbox_to_anchor=(0.085, 0.895), frameon=False, ncol=4, fontsize=9.5)
    fig.text(0.085, 0.067, "每个时刻分别计算分量绝对误差的最大值，或矩阵 Frobenius 误差；空心圆标记基准组的全时段最大误差。", fontsize=9.5)
    fig.text(0.085, 0.033, "零误差点在对数轴上留空，不人为抬高为正数。图中步长组用于展示，收敛解释留在周三任务 B。", fontsize=9.5)
    save_figure(fig, "full_trajectory_errors")
    manifest["checks"] = {"actual_and_reference_times_identical": True, "maxima_match_archived_results": True,
                          "text_bounding_boxes_inside_canvas": True, "visual_review": "pending"}
    output = args.output_dir / "plot_manifest.json"
    assert not output.exists()
    output.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(output)
    print("Generated 2 figures, each exported as PNG and SVG; all maxima match actual archived analysis.")


if __name__ == "__main__":
    main()

