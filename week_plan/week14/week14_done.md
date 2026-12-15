# 第 14 周进度汇报

## 1. 执行情况

- 原计划周期为 2026-11-09 至 2026-11-15。周一 A 于 2026-12-14 实际执行。
- 周一 A 环境核对完成。周一 B、C 待执行。环境检查和记录由 Codex 完成，记为 G。

## 2. PX4 SITL 基线

### 2026-12-14｜原周一 A 环境核对

| 核对项目 | 现场结果 |
|---|---|
| Ubuntu | WSL 2 发行版 `Ubuntu-24.04`，`/etc/os-release` 显示 Ubuntu `24.04.5 LTS` |
| PX4 | `/home/kwin/PX4-Autopilot`，`git describe --tags --always --dirty` 返回 `v1.17.0`，完整提交为 `d6f12ad1c4f70ad3230afd7d86e971421e02fef4` |
| PX4 工作区 | `HEAD` 分离，`git status --short --branch` 显示一项未跟踪文件 `Tools/setup/xtensa-esp-elf-13.2.0_20240530-x86_64-linux-gnu.tar.xz` |
| Gazebo | 初始终端找不到 `gz`。加载 `/opt/ros/jazzy/setup.bash` 后，`gz` 位于 `/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz`，`gz sim --version` 返回 Gazebo Sim `8.15.0`，退出码为 0 |
| 机型与目标 | Bash 历史有 `make px4_sitl gz_x500`。`ninja -C build/px4_sitl_default -t query gz_x500` 返回已有目标。机架文件 `4001_gz_x500` 定义 Gazebo x500 四旋翼，默认世界为 `default` |
| 本地资源与旧构建 | `Tools/simulation/gz/` 中已有 `x500`、`x500_base` 模型和 `worlds/default.sdf`。已有 `build/px4_sitl_default/bin/px4`，加载 ROS Jazzy 后 `ldd` 可解析其 Gazebo Transport 和 Messages 库 |

已确认候选命令可沿用历史目标。以下命令供后续在 Ubuntu Bash 中启动原生 SITL 使用。

```bash
source /opt/ros/jazzy/setup.bash
cd /home/kwin/PX4-Autopilot
make px4_sitl gz_x500
```

本轮完成版本、仓库状态、已配置目标及本地资源检查。SITL 启动与连接、起飞、悬停、降落及 ULog 均待后续验收。
