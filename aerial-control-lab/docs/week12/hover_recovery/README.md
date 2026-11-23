# 原周四 A：悬停恢复演化图

绘图与 CSV 记录由 Codex 提供（G）。数据来自本人通过插件运行的 C++ 十七维仿真；绘图脚本只读 CSV，不运行 C++ 或重新仿真。

## 本次实际图与观察（2026-11-19）

- [前 10 s 姿态、位置、速度和角速度](plots/hover_recovery_transient.png)
- [30 s 全程、空间轨迹和误差收敛](plots/hover_recovery_overview.png)
- [CSV 复算指标与来源哈希](plots/hover_recovery_metrics.json)

实际 CSV 共 30001 个样本，末 2 s 为 2001 个样本。重算的四项门槛指标与本人回传的 PASS 摘要一致，ZYX 欧拉角及最短姿态转角另经 SciPy Rotation 独立核对。

位置误差在 **1.449 s** 达到 **0.4094338664 m**。位置、速度与姿态三个指标首次同时进入并持续留在各自误差带的状态样本时刻为 **4.383 s**；具体门槛为 0.05 m、0.05 m/s、2 度，结论覆盖其后直到 30 s 的每个 1 ms 样本。图中可见先外移、再回到原点，以及滚转和俯仰的小幅振荡衰减。前 10 s 图显示 10001 个样本，30 s 全程图使用全部样本。

## 导出一次实际轨迹

通过原插件，以 `windows-mingw-gcc-debug` 预设构建 `quadrotor_cascade_demo`，运行参数：

```text
--case hover_recovery --validate --trajectory-csv D:/Qss/Qss/HNU/Private/Plan/aerial-control-lab/docs/week12/hover_recovery/trajectory.csv
```

程序保留原验收摘要，另输出 `trajectory_csv=... trajectory_rows=30001`。已有 CSV 不覆盖，重跑时另选输出文件名。

## 绘图

在 `aerial-control-lab` 目录执行：

```powershell
& D:\anaconda\python.exe python/plot_cascade_hover_trajectory.py docs/week12/hover_recovery/trajectory.csv
```

默认输出到 CSV 同目录的 `plots` 文件夹；已有图不覆盖，可用 `--output-dir` 选择新的目录。

- `hover_recovery_transient.png/.svg`：默认前 10 s 的 ZYX 姿态、NED 位置、NED 速度与 FRD 机体角速度。实线为实际状态，同色虚线为当时保持的参考；可用 `--transient-end-s` 调整时间范围。
- `hover_recovery_overview.png/.svg`：30 s 空间轨迹、三维位置误差、实际三维速度范数和最短姿态误差。误差图使用对数纵轴，零值不画在对数轴上；绿色阴影为 28–30 s。
- `hover_recovery_metrics.json`：从实际 CSV 重新计算的指标、位置误差峰值时刻、首次进入并持续留在三个误差带的状态样本时刻，以及 CSV 路径与 SHA256。这里只检查离散的 1 ms 状态样本。

## 坐标与数据时序

世界系为 NED；空间图将 Down 改为向上的高度 `h=-Down`，位置、速度时序图仍保留 NED 符号。姿态四元数按 wxyz 保存，表示 B→N，绘图转换为 ZYX 的 roll、pitch、yaw（度）。机体角速度使用 FRD、rad/s。

CSV 的每行来自已有 `BodyRateSample`：控制更新后、RK4 推进前的真实状态及保持参考。终点只记录，不额外更新控制。共 38 列，包括时间、工况名、十七维实际状态、位置／速度／姿态／角速度参考、四桨命令及请求／实际总推力。

悬停姿态门槛使用相对水平、零航向的最短转角；对外环保持姿态目标的跟踪误差另外显示。实际轨迹图不从摘要峰值或末值插值生成。
