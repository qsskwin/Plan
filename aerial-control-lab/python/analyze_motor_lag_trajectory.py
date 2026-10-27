"""复核第十周两组固定电机阶跃 CSV，不生成或运行 C++ 轨迹。"""

import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import sys


EXPECTED_FIELDS = [
    "time_constant_s", "time_s", "integration_step_s",
    "thrust_coefficient_n_per_radps_squared",
    *[f"command_{rotor}_radps" for rotor in range(1, 5)],
    *[f"rotor_speed_{rotor}_radps" for rotor in range(1, 5)],
    *[f"thrust_{rotor}_n" for rotor in range(1, 5)],
]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def new_peak():
    return {"value": 0.0, "time_s": 0.0, "rotor": 1}


def record_peak(peak, value, time_s, rotor):
    if value > peak["value"]:
        peak.update(value=value, time_s=time_s, rotor=rotor)


def verify_trajectory(input_path):
    raw_bytes = input_path.read_bytes()
    reader = csv.DictReader(io.StringIO(raw_bytes.decode("utf-8")))
    require(reader.fieldnames == EXPECTED_FIELDS, "CSV 字段或顺序不符合固定 16 列格式")
    rows = []
    for line_number, raw_row in enumerate(reader, start=2):
        require(set(raw_row) == set(EXPECTED_FIELDS), f"第 {line_number} 行字段数错误")
        require(all(value is not None for value in raw_row.values()), f"第 {line_number} 行缺值")
        row = {name: float(raw_row[name]) for name in EXPECTED_FIELDS}
        require(all(math.isfinite(value) for value in row.values()), f"第 {line_number} 行存在非有限值")
        rows.append(row)
    require(len(rows) == 602, "两组固定实验应各有 301 个样本，共 602 个")

    cases = []
    for case_index, tau in enumerate((0.05, 0.10)):
        case_rows = rows[case_index * 301:(case_index + 1) * 301]
        speed_error_peak = new_peak()
        thrust_mapping_error_peak = new_peak()
        thrust_reference_error_peak = new_peak()
        at_tau = None
        for index, row in enumerate(case_rows):
            time_s = row["time_s"]
            require(row["time_constant_s"] == tau, "时间常数或工况块顺序错误")
            require(abs(time_s - index * 0.001) <= 1e-12, "保存时间网格错误")
            require(row["integration_step_s"] == 0.001, "积分步长与固定实验不符")
            coefficient = row["thrust_coefficient_n_per_radps_squared"]
            require(coefficient == 1e-5, "推力系数与固定教学参数不符")
            # 使用稳定的闭式解求值，不调用项目动力学、RK4 或参考列。
            reference_speed = -600.0 * math.expm1(-time_s / tau)
            reference_thrust = 1e-5 * reference_speed * reference_speed
            for rotor in range(1, 5):
                command = row[f"command_{rotor}_radps"]
                speed = row[f"rotor_speed_{rotor}_radps"]
                thrust = row[f"thrust_{rotor}_n"]
                require(command == 600.0, "保存的命令应全程保持 600 rad/s")
                require(0.0 <= speed <= command <= 1000.0, "实际转速或命令超出本实验范围")
                require(thrust >= 0.0, "推力大小应非负")
                if index == 0:
                    require(speed == 0.0 and thrust == 0.0, "初始转速及推力应为零")
                speed_error = abs(speed - reference_speed)
                mapping_error = abs(thrust - coefficient * speed * speed)
                thrust_reference_error = abs(thrust - reference_thrust)
                record_peak(speed_error_peak, speed_error, time_s, rotor)
                record_peak(thrust_mapping_error_peak, mapping_error, time_s, rotor)
                record_peak(thrust_reference_error_peak, thrust_reference_error, time_s, rotor)
            if abs(time_s - tau) <= 1e-12:
                at_tau = {
                    "time_s": time_s,
                    "rotor_speed_radps": [row[f"rotor_speed_{rotor}_radps"] for rotor in range(1, 5)],
                    "actual_thrust_n": [row[f"thrust_{rotor}_n"] for rotor in range(1, 5)],
                    "speed_ratio": [row[f"rotor_speed_{rotor}_radps"] / 600.0 for rotor in range(1, 5)],
                    "thrust_ratio": [row[f"thrust_{rotor}_n"] / 3.6 for rotor in range(1, 5)],
                }

        require(speed_error_peak["value"] <= 1e-6, "全轨迹转速误差超过 1e-6 rad/s")
        require(thrust_mapping_error_peak["value"] <= 1e-12, "CSV 推力不符合实际转速平方关系")
        require(at_tau is not None, "缺少一个时间常数处的实际保存样本")
        cases.append({
            "time_constant_s": tau,
            "samples": len(case_rows),
            "time_start_s": case_rows[0]["time_s"],
            "time_end_s": case_rows[-1]["time_s"],
            "max_speed_error_radps": speed_error_peak,
            "speed_error_limit_radps": 1e-6,
            "max_thrust_mapping_error_n": thrust_mapping_error_peak,
            # 推力对解析参考的差异作统计，不新增计划外的验收阈值。
            "max_thrust_reference_error_n": thrust_reference_error_peak,
            "final_rotor_speed_radps": [case_rows[-1][f"rotor_speed_{rotor}_radps"] for rotor in range(1, 5)],
            "final_actual_thrust_n": [case_rows[-1][f"thrust_{rotor}_n"] for rotor in range(1, 5)],
            "at_time_constant": at_tau,
            "passed": True,
        })

    return {
        "validation": "PASS",
        "source": {
            "kind": "existing_cpp_csv_path_supplied_by_user",
            "csv_path": str(input_path.resolve()),
            "csv_sha256": hashlib.sha256(raw_bytes).hexdigest(),
            "cpp_execution_in_this_verification": False,
        },
        "verification_method": "Python stdlib closed-form evaluation at every saved timestamp; no project dynamics or RK4 calls",
        "verifier_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "columns": EXPECTED_FIELDS,
        "total_samples": len(rows),
        "cases": cases,
        "expected_at_time_constant": {
            "speed_ratio": -math.expm1(-1.0),
            "thrust_ratio": math.expm1(-1.0) ** 2,
            "steady_speed_radps": 600.0,
            "steady_thrust_n_per_rotor": 3.6,
        },
        "scope": "固定教学模型、两组阶跃、0 至 0.3 s 的实际保存样本；不表示实测标定、完整回归或飞行验证",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--binary-artifact", type=Path, help="仅记录已有二进制的哈希，不执行它")
    args = parser.parse_args()
    try:
        report = verify_trajectory(args.input)
        if args.binary_artifact is not None:
            report["source"]["binary_artifact_path"] = str(args.binary_artifact.resolve())
            report["source"]["binary_artifact_sha256"] = hashlib.sha256(args.binary_artifact.read_bytes()).hexdigest()
        # 独占新建输出文件，已有验收摘要不覆盖。
        with args.output.open("x", encoding="utf-8", newline="\n") as output:
            json.dump(report, output, ensure_ascii=False, allow_nan=False, indent=2)
            output.write("\n")
        print(f"PASS: {report['total_samples']} samples, {len(EXPECTED_FIELDS)} columns")
        for case in report["cases"]:
            peak = case["max_speed_error_radps"]
            at_tau = case["at_time_constant"]
            print(f"tau={case['time_constant_s']}: samples={case['samples']} "
                  f"max_error={peak['value']:.15g} at t={peak['time_s']:.15g}; "
                  f"at_tau_speed_ratio={at_tau['speed_ratio'][0]:.15g} "
                  f"at_tau_thrust_ratio={at_tau['thrust_ratio'][0]:.15g}")
        print(f"verification_json={args.output.resolve()}")
        return 0
    except (OSError, ValueError, TypeError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
