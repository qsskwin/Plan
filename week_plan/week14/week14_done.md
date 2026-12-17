# 第 14 周进度汇报

原计划周期为 2026-11-09 至 2026-11-15。

## 周一 A｜核对现有 PX4 SITL 环境

- 原任务日期为 2026-11-09，实际核对日期为 2026-12-15。Codex 执行了只读检查并整理记录（G）。
- Ubuntu 24.04.5 LTS，来自 `/etc/os-release`。Gazebo Harmonic 已安装，`gz sim --versions` 返回 `8.15.0`。
- PX4 源码位于 `/home/laptop/Qss/PX4/PX4-Autopilot`。当前分支为 `px4-v1.17-stable`，HEAD 为 `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`，`git describe --tags --always --dirty` 返回 `v1.17.0-dirty`。
- `git status --short --branch` 显示 `.gitignore` 和 `.vscode/settings.json` 有未暂存修改。Gazebo 子模块 `Tools/simulation/gz` 位于仓库登记的提交 `b6127f4ec20de867e215fb5f78ae88b80f371909`，状态干净。
- X500 是四旋翼，PX4 机架定义为 `4001_gz_x500`，默认世界为 `default`。本地已有 X500、X500 Base 及默认世界的 SDF 文件。
- `build/px4_sitl_default` 已有 PX4 可执行文件，生成的版本头记录的提交与当前 HEAD 一致。构建缓存指向系统的 `gz-sim8`，`ninja -C build/px4_sitl_default -t query gz_x500` 确认现有构建已注册该目标。
- 终端历史中有下方启动命令。沿用该入口。本次验收覆盖环境、机型和目标的只读核对，启动与仿真就绪待周二 A 实测。

```bash
cd /home/laptop/Qss/PX4/PX4-Autopilot
make px4_sitl gz_x500
```

## 周一 B｜原生 SITL 操作与取证检查单

原任务日期为 2026-11-09，编制日期为 2026-12-15。Codex 根据当前 PX4 源码和本机已有日志核对命令与路径（G）。周二由本人在 X500 软件仿真中执行一次原生起飞、悬停、降落。

| 阶段 | 操作 | 取证 |
|---|---|---|
| 启动 | 在 Bash 执行周一 A 的启动命令。等待 Gazebo 报告世界已就绪、X500 已生成，再进入 `pxh>`。用 `commander status` 和 `listener vehicle_local_position` 核对状态，间隔观察两次。 | 记录实际命令和世界就绪信息。确认位置消息的 `timestamp` 在推进、`z_valid=true`，记下起飞前的 `z` 作为地面参考。 |
| 起飞 | 在 `pxh>` 执行 `commander takeoff`。当前源码在起飞模式请求获准后发出正常解锁请求。若被拒绝，保存首条关键告警。 | 用 `listener vehicle_status` 记录 `nav_state` 和 `arming_state`。用 `listener vehicle_land_detected` 确认 `landed` 变为 `false`，并核对 `vehicle_local_position.z` 随爬升减小。从 `logger status` 或 `Opened full log file` 输出记下本次 `.ulg` 的路径。 |
| 短悬停 | 等爬升结束、`z` 稳定且 `vz` 接近零后，在无额外指令的情况下留出至少 10 秒仿真时间。可给悬停多留几秒，方便事后选窗口。 | 保存悬停首尾的 `vehicle_local_position.timestamp`，两者相差至少 `10_000_000` 微秒。确认 `z_valid` 和 `v_z_valid`，同时记下当时的 `vehicle_status.nav_state`。后续从 ULog 复核完整窗口。 |
| 降落 | 在 `pxh>` 执行 `commander land`，等触地和自动停桨、解除解锁。 | 记录实际 `nav_state` 变化，核对 `z` 回到地面附近、`vehicle_land_detected.landed=true`、`vehicle_status.arming_state=1`（已解除解锁）。 |
| 归档 | 待日志完成写入并正常退出仿真。按控制台记下的 `./log/<日期>/<文件>.ulg`，从 `build/px4_sitl_default/rootfs/log/` 找到对应文件，将原件复制至本周目录 `sitl/<实际运行日期>/`。 | 确认归档文件存在且非空，保存实际运行日期、启动命令、模式变化、悬停首尾时间、首条关键告警（如有）及归档路径。 |

`vehicle_local_position.z` 和 `vz` 是 NED 的向下位置和速度，单位分别为 m 和 m/s。用 `z_ground - z` 表示相对起飞点的高度，保留原始时间戳供日志分析。模式可按 `VehicleStatus.msg` 核对（如 `17` 为自动起飞、`4` 为自动悬停、`18` 为自动降落），以实际记录的状态为准。

如果仿真无法就绪或没有生成对应的 `.ulg`，记录命令、首条关键报错及下次所需条件。环境排障累计上限为 3 小时。

## 周一 C｜第 12 周 C++ 与 PX4 SITL 信号链

原任务日期为 2026-11-09，实际核对日期为 2026-12-15。以第 12 周 `hover_recovery` 和本周原生 X500 SITL 为对照。图与字段来自源码核对（G），实际 ULog 字段待本次飞行后确认。

```mermaid
flowchart LR
    subgraph CPP[第 12 周 C++ 悬停恢复]
        direction LR
        CPos[位置 P] -->|速度参考| CVel[速度 P]
        CVel -->|NED 加速度请求| CConvert[加速度转姿态与推力]
        CConvert -->|姿态参考| CAtt[姿态 P]
        CAtt -->|角速度参考| CRate[角速度 PI]
        CRate -->|三轴力矩请求 N·m| CAlloc[静态分配]
        CConvert -->|总推力请求 N| CAlloc
        CAlloc -->|四桨转速命令| CPlant[电机与刚体 RK4]
        CPlant -->|直接读取状态角速度| CRate
    end
    subgraph PX4[PX4 原生 X500 SITL]
        direction LR
        POuter[位置 / 速度 / 姿态环] -->|角速度参考| PRate[角速度控制]
        PRate -->|归一化推力与力矩请求| PAlloc[控制分配]
        PAlloc -->|归一化电机命令| PPlant[输出映射与 Gazebo 模型]
        PPlant --> PImu[仿真陀螺与信号处理]
        PImu -->|机体系角速度反馈| PRate
        PPlant -. 仿真姿态 .-> PTruth[独立的真值话题]
    end
```

第 12 周完整串级在速度环更新时调用 `accelerationToAttitude`。它将加速度请求经重力补偿、限幅及参考航向转换为一组姿态参考 `qNbRef` 和总推力请求 `totalThrustN`。姿态参考走姿态环和角速度环，生成三轴力矩请求。总推力请求保持到下一次速度环更新，分配器在每个角速度控制拍把它和本拍力矩请求一起换算成四桨命令。

| 信号 | 第 12 周 C++ | PX4 SITL |
|---|---|---|
| 滚转参考 | 姿态环产生 `referenceRateRadps(0)`，按姿态环节拍更新并保持。 | 姿态控制发布 `vehicle_rates_setpoint.roll`，由角速度环订阅。两侧均为 FRD 机体前轴角速度，单位 `rad/s`。 |
| 滚转反馈 | `state(10)` 是积分得到的滚转角速度。该悬停工况直接使用它作为 `measuredRateRadps(0)`，其他诊断工况可另加噪声、延迟或滤波。 | 角速度环读取 `vehicle_angular_velocity.xyz[0]`，来自仿真陀螺，经滤波、校准和偏置校正，单位 `rad/s`。 |
| 分配后的命令 | `commandRotorSpeedRadps` 是四桨目标转速，单位 `rad/s`，每次分配后保持到下一控制拍。 | `actuator_motors.control[i]` 是无量纲的归一化推力命令，经输出映射交给 Gazebo 电机模型。以 ULog 中实际有效的电机通道为准。 |
| 对象真值 | `state(10)` 是机体滚转角速度，`state.tail<4>()` 是实际桨速。`rotorSpeedsToWrench` 使用实际桨速重构模型的真实推力和力矩。 | 对象状态来自 Gazebo。桥接可发布 `vehicle_attitude_groundtruth` 等话题。本机的 `vehicle_angular_velocity_groundtruth` 由欧拉角差分得到，定量比较前须核对角速度定义和坐标系。实际日志可能没有真值字段。 |

- **允许比较的量** — 同一次 PX4 悬停内，以反馈时刻取最近一条不晚于它的有效 `roll` 参考，再与 `xyz[0]` 求差。在共同覆盖窗口算 RMSE，电机命令用来观察分配后的输出变化。
- **需要映射或独立证据的量** — PX4 的归一化推力/力矩请求与 C++ 的 N、N·m 请求量纲不同。`actuator_motors.control[i]` 与 C++ 桨速命令处在同一环节，数值要经过执行器映射才有可比性。C++ 的静态重构力矩来自目标桨速，积分阶段的实际力矩来自实际桨速。PX4 的处理后反馈、欧拉角差分和 FRD 机体真值也须按各自定义解读。两次工况各自报告跟踪结果。

源码入口 [C++ 串级演示](../../aerial-control-lab/cpp/New_apps/apps/quadrotor_cascade_demo.cpp) · [PX4 角速度环](../../../PX4/PX4-Autopilot/src/modules/mc_rate_control/MulticopterRateControl.cpp) · [PX4 控制分配](../../../PX4/PX4-Autopilot/src/modules/control_allocator/ControlAllocator.cpp) · [Gazebo 桥接](../../../PX4/PX4-Autopilot/src/modules/simulation/gz_bridge/GZBridge.cpp)

## 周二 A｜本人启动 SITL 并核对位置更新

- 原任务日期为 2026-11-10，实际执行日期为 2026-12-16。本人操作并回传控制台输出，Codex 核对字段及证据（G）。
- `commander status` 显示 `Disarmed`，实际与请求模式均为 `Hold`，当时 `in failsafe: no`。
- 两次 `listener vehicle_local_position` 的消息时间戳为 `45024000` 和 `86536000` 微秒，相隔 `41.512 s`。两条消息在读取时均约 `4 ms` 新，且 `xy_valid`、`z_valid`、`v_xy_valid`、`v_z_valid` 均为 `True`。位置估计持续更新，周二 A 通过。
- 第二次 `z=-0.05916 m` 记录为一条地面位置估计样本。`heading_good_for_control=False` 和 `dist_bottom_valid=False` 原样保留。起飞前检查结果以 PX4 现场输出为准。

## 周二 B｜本人完成 X500 原生起飞、悬停和降落

- 原任务日期为 2026-11-10，实际执行日期为 2026-12-16。本人操作，Codex 从原始 ULog 补核悬停窗口和模式变化（G）。
- 首次解锁检查失败。告警为 `Preflight Fail: No connection to the GCS`，随后 `Arming denied: Resolve system health failures first`。成功尝试前，控制台显示 `Preflight check: OK`。回传中没有注明使用的地面站。
- 本人通过 `commander takeoff` 起飞，PX4 报告默认起飞高度 `2.5 m`。ULog 的 `vehicle_status` 显示在 `1459.592 s` 以 `Takeoff` 模式解锁，`1466.708 s` 转为 `Hold`，`1552.460 s` 转为 `Land`。时刻均为 PX4 仿真时间。
- 以本人回传的位置样本为起点，从 ULog 选取 `1531.344–1546.344 s` 的 `Hold` 窗口，共 `15.000 s`、`1876` 个位置样本。`z` 在 `−2.56485` 至 `−2.53360 m` 之间，`max |vz| = 0.01785 m/s`，该窗口的位置和垂直速度有效标志均有效。
- 本人执行 `commander land`，控制台报告 `Landing detected` 和 `Disarmed by landing`。`vehicle_land_detected.landed=True`，最终 `commander status` 显示 `Disarmed`、`Hold`、`in failsafe: no`。周二 B 通过。

## 周二 C｜归档本次 ULog 与操作记录

- 启动命令为 `make px4_sitl gz_x500`，从周一 A 记录的 PX4 仓库根目录执行。操作顺序和首条关键告警见周二 B。
- 归档原件为 [02_40_44.ulg](sitl/2026-12-16/02_40_44.ulg)。源文件位于 PX4 `build/px4_sitl_default/rootfs/log/2026-12-16/02_40_44.ulg`。大小 `449582021` 字节，与控制台 `closed logfile` 一致，归档副本与源文件逐字节一致。
- SHA-256 为 `968b5b9202b6ca32050836d39784fadcd8dbeeabfb26a6a98626c55ba37c42ed`。本机 `pyulog` 已读出位置、模式和着陆话题，未报告文件损坏或 dropout 记录。周二 C 完成。
- 周三 A 从该归档取滚转角速度参考、反馈和电机命令。滚转跟踪指标留待周三 B。

## 周三 A｜辨认 ULog 字段与飞行阶段

原任务日期为 2026-11-11，实际执行日期为 2026-12-16。Codex 用本机 `pyulog` 核对本次飞行的 ULog 字段与有效通道（G）。本人根据给出的字段清单说明了三个信号在控制环中的角色（H，提示为字段清单）。[原始 ULog](sitl/2026-12-16/02_40_44.ulg)

| ULog 字段 | 本人解释与日志核对 |
|---|---|
| `vehicle_rates_setpoint.roll` | 角速度环要达到的滚转角速度，由姿态控制器发布。以 FRD 机体前轴为旋转轴，单位 `rad/s`。悬停窗口内有 750 个有限样本。 |
| `vehicle_angular_velocity.xyz[0]` | 角速度环实际读取的当前滚转角速度，由陀螺信号处理后提供。与参考使用同一轴和单位。悬停窗口内有 1500 个有限样本。 |
| `actuator_motors.control[0..3]` | 控制分配器接收推力和力矩请求后发布的四路归一化推力命令，量纲为一。悬停窗口内每路有 150 个有限样本，`control[4..11]` 无有限值。 |

- `vehicle_status.nav_state` 在 `1459.592 s` 为 `17`（Takeoff），在 `1466.708 s` 转为 `4`（Hold），在 `1552.460 s` 转为 `18`（Land）。沿用周二选定的 `1531.344–1546.344 s` 悬停窗口。窗内模式均为 Hold、`vehicle_land_detected.landed=false`，`vehicle_local_position.z` 和 `vz` 均有效，位置稳定且垂直速度接近零。
- 周三 A 通过。周三 B 使用同一悬停窗口检查时间间隔、对齐参考与反馈并计算滚转角速度 RMSE。

## 周三 B｜对齐滚转角速度并计算 RMSE

原任务日期为 2026-11-11，实际执行日期为 2026-12-16。Codex 用本机 `pyulog` 和 NumPy 计算（G），沿用 `1531.344–1546.344 s` 的 Hold 窗口。三个话题都用消息 `timestamp`，以 PX4 启动为共同时间原点。匹配保留整数微秒，记录中的时刻换算为秒。[原始 ULog](sitl/2026-12-16/02_40_44.ulg)

| ULog 字段 | 窗内有效样本 | 相邻记录间隔 |
|---|---:|---|
| `vehicle_rates_setpoint.roll` | 750 | 多数为 20 ms，范围 16–24 ms |
| `vehicle_angular_velocity.xyz[0]` | 1500 | 主要为 8 和 12 ms，范围 4–16 ms |
| `actuator_motors.control[0..3]` | 每路 150 | 100 ms |

- 在参考与反馈共同覆盖的窗口内，对每个反馈时刻 $t_i$ 查找最近一条满足 $t_{\mathrm{ref}}\le t_i$ 的有限参考值。首个反馈样本在 `1531.352 s`，匹配窗口前的 `1531.336 s` 参考，下一条参考在 `1531.356 s` 才发布。所有匹配的参考时间比对应反馈早 0–20 ms。`pyulog` 报告 0 条 dropout。
- 以 $e_i=\omega_{\mathrm{ref}}(t_i)-\omega_{\mathrm{fb}}(t_i)$ 计算 $\mathrm{RMSE}=\sqrt{\frac{1}{N}\sum_{i=1}^{N}e_i^2}$。共得到 **1500 对**有效样本，**RMSE 为 `0.00163203 rad/s`（`0.09351 °/s`）**。这个数值衡量该窗口内参考与控制器反馈的跟踪差异。逐样本二分复算得到相同配对与结果，周三 B 通过。

## 周三 C｜解释着陆后的电机命令与验证边界

原任务日期为 2026-11-11，实际执行日期为 2026-12-16。Codex 用本机 `pyulog` 核对日志、参数和本机源码并整理说明（G）。表中时间为 PX4 启动后的仿真时间。[原始 ULog](sitl/2026-12-16/02_40_44.ulg)

| 时刻（s） | 日志证据 |
|---:|---|
| 1552.460 | `vehicle_status.nav_state` 进入 Land。此前在 `1552.440 s`，四路 `actuator_motors.control` 约为 `0.729`。 |
| 1557.776 | `vehicle_land_detected.landed` 变为 `true`。随后，`vehicle_thrust_setpoint.xyz[2]` 从 `−0.12` 变为 `−0.001`。在 `1557.840 s`，四路 `actuator_motors.control` 已降至 `0–0.002`，`actuator_outputs.output[0..3]` 为 `[152,150,152,150]`。 |
| 1559.796 | 日志记录 `Disarmed by landing`，`actuator_armed.armed` 变为 `false`。下一条记录于 `1559.840 s`，四路 `actuator_outputs.output` 全为零，分配层仍发布小幅非零命令。 |

- PX4 检测接地后抑制位置环的推力请求。确认着陆到自动解除解锁相隔 `2.020 s`，与日志参数 `COM_DISARM_LAND=2.0 s` 一致。解除解锁后，输出层应用解除解锁值，仿真四路输出归零。[位置控制](../../../PX4/PX4-Autopilot/src/modules/mc_pos_control/MulticopterPositionControl.cpp#L499) · [自动解除解锁](../../../PX4/PX4-Autopilot/src/modules/commander/Commander.cpp#L2280) · [输出层](../../../PX4/PX4-Autopilot/src/lib/mixer_module/mixer_module.cpp#L451)
- 日志含 `vehicle_attitude_groundtruth` 和 `vehicle_angular_velocity_groundtruth`。本机桥接用欧拉角差分填后者，周三 B 的 RMSE 用控制器反馈求得，尚未与独立的 FRD 机体角速度真值比较。`actuator_outputs` 是发给仿真器的命令。本机 `esc_status.esc[*].esc_rpm` 也来自同一条 `command/motor_speed` 命令话题，因此本次证据缺少独立的实际桨速和电机力矩观测。[角速度真值实现](../../../PX4/PX4-Autopilot/src/modules/simulation/gz_bridge/GZBridge.cpp#L532) · [Gazebo 电机接口](../../../PX4/PX4-Autopilot/src/modules/simulation/gz_bridge/GZMixingInterfaceESC.cpp#L36)
- 本次 `make px4_sitl gz_x500` 运行覆盖 PX4 原生控制栈的起飞、悬停跟踪和降落。验证自研控制器接入还需记录自研模块在 SITL 中实际参与闭环的运行证据。周三 C 完成。

## 周四 A｜判断 2R 足端可达性

原任务日期为 2026-11-12，实际执行日期为 2026-12-16。沿用髋在原点、$x$ 向前、$z$ 向上、两杆各 $0.2\,\mathrm m$ 的正运动学约定。[2R 正运动学](../../legged-control-lab/src/planar_leg.cpp#L27)

- 本人根据同向伸直与反向折叠的提示（H），判断 `[0.4,0]` 时两杆水平伸直，`[0.2,-0.2]` 可达且膝盖可在髋到目标连线的两侧，`[0.41,0]` 不可达，`[0,0]` 时两杆重合折叠，转动髋角后足端仍在原点。
- Codex 从正运动学两坐标平方相加，得到 $x^2+z^2=l_1^2+l_2^2+2l_1l_2\cos q_2$，并用 Python `fractions.Fraction` 复核四个目标的 $\cos q_2$ 依次为 $1$、$0$、$1.10125$、$-1$（G）。最后一项对应 $q_2=\pi$，两段位移相消，髋角任意。周四 A 通过。周四 B 接续求 `[0.2,-0.2]` 的两组完整关节角并用正运动学回代。

## 周四 B｜求两组关节角并用正运动学回代

原任务日期为 2026-11-12，实际执行日期为 2026-12-17。目标为 `[0.2,-0.2] m`。用髋到目标连线的中垂线和杆长求得两个膝盖位置。Codex 示范第一支（G），本人根据第二个膝盖位置和大小腿方向求得第二支（H）。两支的三角形膝部内角均为 $90^\circ$，按项目的有向膝角约定分别取 $-90^\circ$ 和 $+90^\circ$。[关节角约定](../../legged-control-lab/include/planar_leg.hpp#L14)

| 膝盖位置（m） | 髋角和膝相对角（rad） | C++ 回代足端（m） | 欧氏误差（m） |
|---|---|---|---:|
| `[0.2,0]` | `[0,-π/2]` | `[0.2,-0.2]` | 0 |
| `[0,-0.2]` | `[-π/2,+π/2]` | `[0.2,-0.2]` | 0 |

- Codex 将两组弧度输入临时 C++ 程序，使用 `c++ -std=c++17` 与现有 `src/planar_leg.cpp` 一起编译，调用 `legForwardKinematics` 并用 `std::hypot` 计算足端欧氏误差（G）。两支的双精度回代均低于 $10^{-9}\,\mathrm m$，周四 B 通过。周四 C 接续设计逆解接口。

## 周四 C｜逆解接口初稿

原任务日期为 2026-11-12，初稿日期为 2026-12-17。本人提出增加标志位表示目标是否超过最大伸展距离（H）。Codex 将标志扩为四值状态，以同时表达内侧不可达和等长杆折回原点等情形（G）。

| `status` | 含义 | `anglesRad` 中有效的元素 |
|---|---|---|
| `Unreachable` | $r>l_1+l_2$ 或 $r<\lvert l_1-l_2\rvert$ | 无 |
| `Boundary` | 外侧伸直，或不等长杆在内侧完全折叠 | `[0]` |
| `TwoSolutions` | 位于内、外边界之间，可向两边弯折 | `[0]`、`[1]` |
| `Degenerate` | 等长杆折回髋原点，膝角为 $\pi$（模 $2\pi$），髋角任意 | 无有限枚举 |

输入沿用 `PlanarLegParameters`，目标坐标为 `[x,z]`（m），解的顺序为 `[髋角, 膝相对角]`（rad）。状态已经决定有效解数量。以下为周报内的接口草案。

```cpp
enum class PlanarLegIkStatus { Unreachable, Boundary, TwoSolutions, Degenerate };

struct PlanarLegIkResult
{
  PlanarLegIkStatus status = PlanarLegIkStatus::Unreachable;
  std::array<std::array<double, 2>, 2> anglesRad{};
};

PlanarLegIkResult legInverseKinematics(
    const PlanarLegParameters &parameters,
    const std::array<double, 2> &targetFootM);
```

本人已在周四 B 求出第二支的关节角（H），本节通用髋角计算按本人委托由 Codex 补齐并验证（G）。对可达的非零目标，先确定对应分支的膝角，再把髋角设为零，得到临时足端。保持膝角时，髋转过的角度等于目标方向角减去临时足端方向角。等长杆折回原点时按 `Degenerate` 处理，原点没有方向角。

```cpp
const auto footAtZeroHipM =
    legForwardKinematics(parameters, 0.0, kneeAngleRad);
const double initialDirectionRad =
    std::atan2(footAtZeroHipM[1], footAtZeroHipM[0]);
const double targetDirectionRad =
    std::atan2(targetFootM[1], targetFootM[0]);
const double hipAngleRad = targetDirectionRad - initialDirectionRad;
```

- Codex 用 `c++ -std=c++17` 将临时验证程序和已有的 `src/planar_leg.cpp` 一起编译。程序用周四 A 的余弦公式计算两支膝角，按本节代码计算髋角，最后用 `legForwardKinematics` 回代并用 `std::hypot` 检查足端误差。
- 等长杆目标 `[0.2,-0.2] m` 的两组角为 `[−π/2,+π/2]` 和 `[0,−π/2]`，回代误差均为 `0 m`。杆长 `0.3 m`、`0.2 m`，目标 `[-0.15,0.3] m` 时，两支回代误差约为 `6.21e−17 m` 和 `1.00e−16 m`，均低于 `1e−9 m`。周四 C 的接口初稿和角度计算核对完成，逆解函数的源码集成与边界验收接续周五。

## 周五 A｜接入 2R 逆运动学

原任务日期为 2026-11-13，实际执行日期为 2026-12-17。Codex 将周四的接口初稿和几何推导接入 `legInverseKinematics`，并做定向验证（G）。[公开接口](../../legged-control-lab/include/planar_leg.hpp#L23) · [逆解实现](../../legged-control-lab/src/planar_leg.cpp#L48)

1. 根据目标到髋的距离与 $\lvert l_1-l_2\rvert$、$l_1+l_2$ 的比较决定状态。边界容差按输入的浮点精度计算。等长杆且目标恰为原点时返回 `Degenerate`。非法杆长或非有限目标坐标抛出 `std::invalid_argument`。
2. 普通目标用余弦定理的半角形式求膝角大小。计算 $\cos q_2$ 后直接取 `acos`，在伸直和折叠附近容易舍入为 $\pm 1$。实现用内外边界的距离差构造与 $\sin(q_2/2)$、$\cos(q_2/2)$ 成比例的量，再用 `atan2` 求角度。
3. 对每个膝角分支，髋角取「目标方向角减去髋角为零时的足端方向角」，并环绕到 $[-\pi,\pi]$。普通解按正膝角、负膝角的顺序返回，伸直或不等长杆完全折叠的边界只返回一组。

| 工况 | 函数结果 |
|---|---|
| 默认杆长，目标 `[0.2,-0.2] m` | `TwoSolutions`，`[−π/2,+π/2]` 和 `[0,−π/2]`，两次 FK 回代误差均为 `0 m` |
| 默认杆长，目标 `[0.4,0] m` | `Boundary`，一组 `[0,0]` |
| 默认杆长，目标 `[0.41,0] m` | `Unreachable` |
| 默认杆长，目标 `[0,0] m` | `Degenerate`，髋角任意 |
| 杆长 `0.3 m`、`0.2 m`，目标 `[0,-0.1] m` 与 `[0.05,0] m` | 分别为 `Boundary` 和 `Unreachable` |

- 用 `c++ -std=c++17 -Wall -Wextra -Werror -pedantic` 编译临时验证程序并链接现有 `src/planar_leg.cpp`。13 个几何工况、零杆长与 NaN 目标检查均通过。圆内非零近原点目标保留两支，距外边界 `1e−12 m` 的内外目标分别判为双解和不可达。所有返回的有效解经正运动学回代，最大位置误差约为 `6.21e−17 m`。
- 用临时 CMake 构建运行 `planar_leg_demo --jacobian --virtual-work --validate`，结果为 `PASS`。周五 A 完成，周五 B 接续实现 `--ik --validate` 入口与按当前关节姿态选支的实验。

## 周五 B｜固定足端目标，验证逆解选支

原任务日期为 2026-11-13，实际执行日期为 2026-12-17。Codex 在演示程序中接入 `--ik` 并完成定向构建与运行（G）。每支候选解与当前姿态逐关节相减，用 `std::remainder(角度差, 2π)` 将差值环绕到 $[-\pi,\pi]$。髋角差和膝角差各自平方后相加，选代价较小的一支，代价相等时选正膝角支。[演示源码](../../legged-control-lab/apps/planar_leg_demo.cpp#L151)

默认杆长各 `0.2 m`，足端目标固定为 `[0.2,-0.2] m`。两支分别为 `[−π/2,+π/2]` 和 `[0,−π/2]`，两次正运动学回代的欧氏误差均为 `0 m`，满足 `1e−9 m` 阈值。

| 当前 `[髋角, 膝角]`（rad） | 正膝支代价（rad²） | 负膝支代价（rad²） | 实际选支 |
|---|---:|---:|---|
| `[−1.50,+1.40]` | 0.03418 | 11.07563 | 正膝角 |
| `[−0.10,−1.40]` | 10.98887 | 0.03917 | 负膝角 |
| `[−1.50,−3.10]` | 2.60481 | 4.58846 | 正膝角 |
| `[−π/4,0]` | 3.08425 | 3.08425 | 正膝角 |

- 跨越角度边界的第三组用 Python 复算。直接用原始角差时，正负两支的代价约为 `21.82135` 和 `4.58846 rad²`，会选负膝角。将角度差环绕后，正膝角支的代价约为 `2.60481 rad²`，与演示结果一致。
- `[0.4,0] m` 返回一组奇异边界解 `[0,0]`，回代误差为 `0 m`。`[0.41,0] m` 返回不可达。`[0,0] m` 返回等长杆折回退化，髋角任意。这两个状态在演示里都输出 `solution_count=0`，状态检查分别通过。
- 在临时目录执行 `cmake -S legged-control-lab -B "$build_dir"` 与 `cmake --build "$build_dir"`，运行 `planar_leg_demo --ik --validate` 得到 `validation=PASS`。原有 `--jacobian --virtual-work --validate` 及与 `--ik` 组合的检查均通过。周五 B 完成，周六 B 仍由本人通过 CMake 插件验收。

## 周五 C｜冻结本周交付与准备滚转对照

原任务日期为 2026-11-13，实际执行日期为 2026-12-17。Codex 核对本周证据、复算日志指标，并执行一次本地滚转反馈检查（G）。

- **足式范围收口于 2R。** 周五 A、B 已验证逆解、边界、选支和正运动学回代。周六 B 由本人用 CMake 插件构建并运行 `planar_leg_demo --ik --validate`。Go1 留作第 15 周后续。[选支运行记录](#周五-b固定足端目标验证逆解选支)
- **PX4 原生 SITL 基线通过。** 本人用 `make px4_sitl gz_x500` 完成起飞、悬停和降落，原始日志已归档。本次用 `sha256sum week_plan/week14/sitl/2026-12-16/02_40_44.ulg` 核对到同一校验值 `968b5b9202b6ca32050836d39784fadcd8dbeeabfb26a6a98626c55ba37c42ed`。复算用本机 `pyulog.ULog` 读取 `vehicle_rates_setpoint.roll` 和 `vehicle_angular_velocity.xyz[0]`，在 `1531.344–1546.344 s` 用 `np.searchsorted(ref_t, feedback_t, side="right") - 1` 匹配每条反馈当时的最新有效参考，再对误差平方取均值并开方。复得 `1500` 对、`0.001632029043 rad/s`，ULog 的 dropout 数为 `0`。[原始 ULog](sitl/2026-12-16/02_40_44.ulg) · [启动与归档步骤](#周一-b原生-sitl-操作与取证检查单)

### 单轴桥接准备

复用第 12 周十七维模型、悬停初态和静态分配，滚转 PI 沿用默认 $K_p=0.24$、$K_i=0.12$，LQR 沿用第 13 周 `lqr_nominal` 的物理增益 `[0.18971815698197847, 0.24795732884363408]`。两组从同一水平悬停初态开始，共用固定总推力 `mg`、零俯仰和偏航力矩请求、滚转请求上限 `±0.1 N·m`、20 ms 控制周期和 1 ms RK4 步长。固定参考在 `[0.5,1.5) s` 为 `0.1 rad/s`，其他时刻为零，总时长 `3 s`。以整数步索引驱动调度，共 `3000` 个积分步、`150` 个控制更新。[第 12 周模型与悬停初态](../../aerial-control-lab/cpp/New_apps/apps/quadrotor_cascade_demo.cpp#L312) · [第 13 周基准增益](../../aerial-control-lab/cpp/New_apps/apps/roll_rate_lqr_demo.cpp#L185)

每个控制拍从 `state(10)` 取滚转角速度，并从 `state.tail<4>()` 取四个实际桨速。本地反馈力矩为 `rotorSpeedsToWrench(state.tail<4>(), model.actuator).momentBodyNm.x()`，与角速度一同输入 `RollRateLqrController::compute`。两组均对限幅后请求做静态分配，并将命令桨速保持到下一拍。PI 的抗饱和更新沿用静态重构力矩。运行时分别记录原始请求、限幅后请求、分配重构力矩和实际桨速重构力矩，并用相同的采样窗口比较脉冲段角速度 RMSE、撤回后角速度响应、力矩请求以及请求限幅与分配约束触发情况。[LQR 输入定义](../../aerial-control-lab/cpp/New_apps/include/core/roll_rate_lqr.hpp#L57) · [分配与抗饱和](../../aerial-control-lab/cpp/New_apps/apps/quadrotor_cascade_demo.cpp#L870)

用本机 `c++ -std=c++17` 和系统 Eigen 编译临时检查程序，直接链接现有 LQR、分配、组合动力学与 RK4。以悬停状态作为 `0.500 s` 脉冲首拍，计算并保持该拍的分配转速命令，推进 20 个 1 ms 积分步，再重构下一拍的实际力矩。首拍四桨实际转速均为 `606.423429 rad/s`，实际滚转力矩为 `0 N·m`，限幅请求与静态重构均为 `0.0189718157 N·m`。到 `0.520 s`，实际滚转力矩为 `0.00625467091 N·m`，与 LQR 状态偏差的第二项相同。检查通过。当前完成桥接准备和一拍反馈检查，完整 3 秒 PI/LQR 对照尚未运行。周五 C 完成。

## 周六 A｜验收飞控交付

原任务日期为 2026-11-14。Codex 用版本命令、本机 `pyulog`、NumPy、`cmp` 和 `sha256sum` 核对现有运行证据（G）。

| 检查项 | 核对结果 |
|---|---|
| 系统和启动入口 | Ubuntu 24.04.5 LTS，Gazebo Harmonic 8.15.0，PX4 `v1.17.0-dirty`。本机 HEAD 与 ULog 的 `ver_sw` 均为 `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`，日志硬件标识为 `PX4_SITL`。本人从 PX4 仓库根目录执行 `make px4_sitl gz_x500`。 |
| 原始日志 | 周目录副本和 PX4 `rootfs/log/` 源文件均为 `449582021` 字节，`cmp` 通过，SHA-256 与周二 C 记录一致。`pyulog` 报告 0 条 dropout。 |
| 飞行过程 | `1459.592 s` 以 Takeoff 解锁，`1466.708 s` 转 Hold，`1552.460 s` 转 Land，`1557.776 s` 确认着陆，`1559.796 s` 自动解除解锁。启动与操作可按周一 B 的检查单复现。 |
| 悬停与信号 | `1531.344–1546.344 s` 内有 `1876` 条有效位置样本，最大 `\|vz\|` 为 `0.017846743 m/s`。用最新的有效 `vehicle_rates_setpoint.roll` 匹配每条 `vehicle_angular_velocity.xyz[0]`，复得 `1500` 对和 `0.001632029043 rad/s` 的跟踪 RMSE。四路 `actuator_motors.control[0..3]` 每路有 `150` 个有限样本。 |

周六 A 通过。此项验收覆盖 PX4 原生 X500 软件仿真。单轴桥接已有 `20 ms` 反馈取值核对，完整 `3 s` PI/LQR 对照尚未运行。原生 SITL、低阶 LQR 和本地桥接的运行证据各见对应记录。[本次 ULog](sitl/2026-12-16/02_40_44.ulg) · [周三 C 的解释和真值范围](#周三-c解释着陆后的电机命令与验证边界) · [周五 C 的单拍检查](#周五-c冻结本周交付与准备滚转对照)

## 周六 B｜单腿定向验收

Codex 在 Ubuntu 用 GCC 13.3.0 定向复验（G）。在临时构建目录执行 `cmake -S legged-control-lab -B "$build_dir" -DCMAKE_BUILD_TYPE=Debug`、`cmake --build "$build_dir" --target planar_leg_demo`，再运行 `"$build_dir/planar_leg_demo" --ik --validate`。退出码为 `0`，报告 `validation=PASS`。双解均回到 `[0.2,-0.2] m`，欧氏误差均为 `0 m`。正负支切换、角度环绕、等距规则、伸直边界、不可达和等长杆原点退化均通过。[周五 B 的分支与边界明细](#周五-b固定足端目标验证逆解选支)

本人 CMake Tools 验收待回传。Ubuntu 上以 `legged-control-lab` 为 VS Code 工作区，在工作区设置中把 `cmake.buildDirectory` 设为 `${workspaceFolder}/build-ubuntu`，以避开现有 Windows MinGW 构建缓存。使用插件的 `CMake: Select a Kit` 选择本机 GCC，再执行 `CMake: Configure` 和 `CMake: Build`。在该工作区打开终端，运行 `./build-ubuntu/planar_leg_demo --ik --validate` 并保存程序输出。

## 周六 C｜第 14 周周报与十一月对账

原计划周期为 `2026-11-09–2026-11-15`，执行记录自 `2026-12-15` 开始。预排 `40` 小时，实际有效工时待本人补记。

| 项目 | 状态 | 验收证据与后续 |
|---|---|---|
| PX4 原生 SITL | 通过 | 本人运行 X500，归档日志与源文件一致，悬停指标可复算。 |
| 两状态低阶 LQR | 通过 | 第 13 周完成四组逐采样核对，共 `1204` 个采样点。基准 `roll_rate_lqr_demo.validation` 定向 CTest 为 `1/1`。沿用已保存结果。[第 13 周收口](../week13/week13_done.md#2026-12-14原周六-abc四组逐采样核对与第-13-周工程收口g) |
| 十七维滚转 PI/LQR 对照 | 部分完成 | 工况和信号路径已确定，`20 ms` 反馈核对通过。完整 `3 s` 对照顺延。 |
| 2R 单腿 IK | 部分完成 | 逆解、回代、选支和边界的工程复验通过。本人 CMake 插件运行证据待补。 |
| Go1 | 未运行 | 2R 验收后，接续加载模型并核对关节顺序、驱动器输入、浮动基座和接触。 |

- 本人运行证据为周二启动并完成 X500 起飞、悬停、降落。H 包括辨认滚转信号、判断 2R 可达性以及在几何提示后算出第二支关节角。G 包括日志复核与 RMSE、2R 逆解和选支实现、定向工程验证及滚转反馈探查。本周暂无新增 I 类代码实现记录。
- 第 15 周飞控先接续已准备的十七维单轴 PI/LQR 对照。足式先收口本人 2R 验收，再进入 Go1。LeetCode 200、994 暂无本人评级，207 为有余量且前两题收口后才启动的可选题。

## 周六 B 接续｜本人通过 CMake Tools 验收 2R

实际执行日期为 2026-12-17。本人通过 VS Code CMake Tools 在 `legged-control-lab/build-ubuntu` 配置和构建。Codex 核对插件日志，工具链为 GCC 13.3.0、Ninja、Debug，`planar_leg_demo` 编译链接完成，构建退出码为 `0`。

本人在 `legged-control-lab` 目录运行 `./build-ubuntu/planar_leg_demo --ik --validate` 并回传输出。双解的足端回代误差均为 `0 m`，切换当前姿态时依次选中正、负膝角支。跨越 $\pm\pi$ 和等距算例均选中预期分支。伸直边界返回一组，超出最大距离和等长杆折回原点各返回对应状态及零组枚举解。最终输出为 `validation_scope=position_and_inverse_kinematics` 和 `validation=PASS`。

周六 B 本人验收通过，周六 C 对账中的 2R 单腿 IK 更新为**通过**。周六 A、B、C 均已完成。第 15 周足式可接续 Go1 模型加载与接口核对，飞控可接续十七维单轴 PI/LQR 对照。
