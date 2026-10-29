# aerial-control-lab

用于学习和验证飞行器动力学、坐标变换与控制算法的最小 C++/Python 工程。

C++ 工程使用标准 C++17、Eigen 3.4.1、GoogleTest 1.17.0 和 CTest；Python 旋转矩阵与四元数验证使用 NumPy 和 pytest。第三方 C++ 依赖由 CMake 固定到明确提交，避免 Ubuntu 与 Windows 获取不同版本。

支持的工具链只有：

- Ubuntu GCC/G++（权威主环境）；
- Windows MinGW GCC/G++（次级验证环境）。

MSVC 不受支持，CMake 检测到 MSVC 时会直接提示改用 MinGW GCC。双机角色和问题定位见 [`docs/build_troubleshooting.md`](docs/build_troubleshooting.md)。

## 第一周旋转模块

当前 `aerial_core` 已包含基于 Eigen 的最小四元数旋转接口：

- `normalizeQuaternion`：验证并归一化非零有限四元数；
- `composeRotation`：按“先第一个、再第二个”的明确顺序组合旋转；
- `rotateBodyToNed`：把 FRD 机体系向量转换到 NED 世界系；
- `rotateNedToBody`：执行上述变换的逆变换。

公共接口位于 [`cpp/include/core/rotation.hpp`](cpp/include/core/rotation.hpp)，约定见 [`docs/coordinate_conventions.md`](docs/coordinate_conventions.md)，Python/C++ 共用的固定用例见 [`docs/rotation_test_vectors.md`](docs/rotation_test_vectors.md)。

## 构建与测试

推荐使用与主机匹配的 CMake preset。

Ubuntu：

```bash
cmake --preset ubuntu-gcc-debug
cmake --build --preset ubuntu-gcc-debug
ctest --preset ubuntu-gcc-debug
```

Windows PowerShell（MinGW GCC，不使用 MSVC）：

```powershell
cmake --preset windows-mingw-gcc-debug
cmake --build --preset windows-mingw-gcc-debug
ctest --preset windows-mingw-gcc-debug
```

在 Linux 或已经显式选定 GNU generator 的环境中，也可以使用不带 preset 的通用命令；Windows 应优先使用上面的 MinGW preset，避免 CMake 自动选择 MSVC：

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

构建完成后可运行最小应用：

```bash
./build/sanity_check
```

使用 preset 时，程序位于对应的 `build/<preset-name>/` 目录；Windows 可执行文件带 `.exe` 后缀。

运行第一周周二任务 A 的练习程序和单项测试：

```bash
./build/cpp/exercises/Week1/Tue/task_A/week1_tue_task_a_demo
ctest --test-dir build -R exercises.week1.tue.task_a --output-on-failure
```

运行第一周周三任务 A 的生命周期与 RAII 练习：

```bash
./build/cpp/exercises/Week1/Wed/task_A/week1_wed_task_a_demo
ctest --test-dir build -R exercises.week1.wed.task_a --output-on-failure
```

运行 Python 旋转矩阵测试：

```bash
PYTHONPATH=python python -m pytest python/tests -v
```

Windows PowerShell：

```powershell
$env:PYTHONPATH = "python"
python -m pytest python/tests -v
```

只运行 C++ 旋转 GoogleTest（应先完成对应 preset 的配置和构建）：

```bash
ctest --preset ubuntu-gcc-debug -R RotationUtilitiesTest
```

Windows PowerShell：

```powershell
ctest --preset windows-mingw-gcc-debug -R RotationUtilitiesTest
```

运行正式 C++ 积分器测试（Windows PowerShell；应先完成对应 preset 的配置）：

```powershell
cmake --build --preset windows-mingw-gcc-debug --target aerial_core_gtest
ctest --preset windows-mingw-gcc-debug -R "^CoreIntegrator" --output-on-failure
```

运行正式 Python 积分器定向测试和 Python 全量测试。本机已核对的解释器为
`D:\anaconda\python.exe`，`PYTHONPATH` 设置仅对当前 PowerShell 会话及其子进程生效：

```powershell
$env:PYTHONPATH = (Resolve-Path .\python).Path
& D:\anaconda\python.exe -m pytest .\python\tests\test_integrators.py -q
& D:\anaconda\python.exe -m pytest .\python -q
```

本次验证使用的 NumPy/pytest 版本记录在 [`requirements-dev.txt`](requirements-dev.txt)。已有可用环境不必为第一周主动重装；需要精确复现时再在各自机器的独立虚拟环境中安装该文件。

## 第四周三维质点平动与跨语言演示

`aerial_core` 和 Python 包均提供固定姿态下的三维质点平动模型。状态顺序为
`[p_n,p_e,p_d,v_n,v_e,v_d]`：前三项是 NED 位置（m），后三项是 NED
速度（m/s），其导数依次为速度和加速度。

- NED 世界系的 `+z` 指向 Down；FRD 机体系的 `+z` 也指向 Down。
- `q_NB/R_NB` 把机体系 B 中的向量转换到 NED 世界系 N。
- Python 四元数数组顺序为 `[w,x,y,z]`；`Eigen::Quaterniond` 构造参数顺序
  为 `(w,x,y,z)`，但 `coeffs()` 返回 `(x,y,z,w)`。
- `T` 是非负总推力标量，实际 FRD 推力向量为 `[0,0,-T]`；NED 重力为
  `[0,0,+g]`，其中 `g=9.80665 m/s²`。
- 模型只包含平动；质量、姿态和推力在每个工况中保持常量，不包含姿态积分、
  转动动力学、执行器或反馈控制器。
- Python 演示复用 `simulate_fixed_step` 和 `rk4_step`，C++ 演示复用
  `rk4Step`、`pointMassDerivative` 和 `rotateBodyToNed`。两端均使用双精度、
  整数步索引，并保存初始状态和终点。

Windows PowerShell 中运行三个统一工况：

```powershell
$env:PYTHONPATH = (Resolve-Path .\python).Path
& D:\anaconda\python.exe .\python\exercises\Week4\Fri\task_A\point_mass_demo.py

cmake --preset windows-mingw-gcc-debug
cmake --build .\build\windows-mingw-gcc-debug --target point_mass_demo -j 4
& .\build\windows-mingw-gcc-debug\cpp\exercises\Week4\Fri\task_A\point_mass_demo.exe

& D:\anaconda\python.exe .\python\exercises\Week4\Fri\task_B\compare_point_mass_outputs.py
```

两端使用相同的六维零初态和 `dt=0.01 s`。自由落体使用 `m=1.5 kg`、
`T=0`、单位姿态和 `tf=2 s`；悬停使用 `T=mg=14.709975 N`、单位姿态和
`tf=10 s`；固定正滚转使用 `roll=10°`、`T=mg/cos(roll)` 和 `tf=2 s`。
每个保存时刻均与独立解析解比较，并再次逐时刻、逐分量比较 Python/C++；
使用 `rtol=0`、位置 `atol=1e-10 m`、速度 `atol=1e-10 m/s`。

| 工况 | 样本数 | Python/C++→解析最大位置误差 (m) | Python/C++→解析最大速度误差 (m/s) | Python↔C++位置/速度误差 |
|---|---:|---:|---:|---:|
| 自由落体 | 201 | `2.1316282072803006e-14` | `3.907985046680551e-14` | `0 / 0` |
| 水平悬停 | 1001 | `0` | `0` | `0 / 0` |
| 固定正滚转 | 201 | `9.3258734068513149e-15` | `1.3322676295501878e-14` | `0 / 0` |

质量偏差实验保持名义悬停推力 `14.709975 N`，只把实际质量改为
`1.65 kg`，使用单位姿态、零初态、`dt=0.01 s` 和 `tf=2 s`。运行命令为：

```powershell
$env:PYTHONPATH = (Resolve-Path .\python).Path
& D:\anaconda\python.exe .\python\exercises\Week4\Fri\task_A\point_mass_demo.py --mass-bias-only
& .\build\windows-mingw-gcc-debug\cpp\exercises\Week4\Fri\task_A\point_mass_demo.exe --mass-bias-only
& D:\anaconda\python.exe .\python\exercises\Week4\Fri\task_C\compare_mass_bias_outputs.py
```

此时 Down 合力为 `1.4709975 N`，Down 加速度为
`0.8915136363636364 m/s²`；`t=2 s` 的解析位置为
`[0,0,1.783027272727273] m`，解析速度为
`[0,0,1.783027272727273] m/s`。Python/C++→解析的最大位置/速度误差分别为
`2.886579864025407e-15 m` 和 `4.6629367034256575e-15 m/s`，两端完整轨迹
互差为零。

原推力只是按名义质量计算的固定前馈平衡输入。质量变化后，它不会依据位置或
速度偏差自动修正。第五周已在同一平动模型上增加高度 PD 反馈；高度定义为
`h=-p_d`，向上速度为 `v_h=-v_d`。接口、调度和运行入口见下一节。

上述命令只针对周五新增演示和比较程序，不代表当前 CTest、GoogleTest 或 pytest
全量回归；干净构建与全量验收按计划留到周六。

## 第五周高度 PD 闭环

高度控制接口位于
[`cpp/include/core/altitude_pd.hpp`](cpp/include/core/altitude_pd.hpp)，实现位于
[`cpp/src/altitude_pd.cpp`](cpp/src/altitude_pd.cpp)，闭环演示入口为
[`cpp/apps/altitude_pd_demo.cpp`](cpp/apps/altitude_pd_demo.cpp)。控制器计算：

```text
e = h_ref - h
a_cmd = kp*e - kd*v_h
raw_thrust = m_nominal*(g + a_cmd)
applied_thrust = clamp(raw_thrust, min_thrust, max_thrust)
```

当前演示使用名义质量 `1.5 kg`、实际质量 `1.65 kg`、`kp=4 s^-2`、
`kd=4 s^-1`、积分步长 `0.01 s` 和控制周期 `0.02 s`，用于展示纯 PD 在常值
质量偏差下的非零稳态误差。程序还执行两次与动力学隔离的静态探测，分别展示
推力上、下限以及 `rawThrustN` 与 `appliedThrustN` 的区别。

程序内的职责边界为：

| 职责 | 位置 | 不负责什么 |
|---|---|---|
| 计算控制 | `AltitudePdController::compute` | 不积分动力学、不打印、不写文件 |
| 运行工况 | `runCase` | 不汇总指标、不导出 CSV |
| 汇总结果 | `summarizeCase` / `printSummary` | 不改变状态或控制命令 |
| 导出数据 | `exportSamplesCsv` | 只读取已保存的 `Sample` |

Windows PowerShell 中定向构建并运行：

```powershell
cmake --build .\build\windows-mingw-gcc-debug --target altitude_pd_demo -j 4
& .\build\windows-mingw-gcc-debug\altitude_pd_demo.exe
```

需要导出每次控制更新的数据时，显式提供输出路径；程序默认不写文件：

```powershell
& .\build\windows-mingw-gcc-debug\altitude_pd_demo.exe `
  --output-csv .\build\windows-mingw-gcc-debug\altitude_pd_mass_bias.csv
```

CSV 字段为时间、参考高度、高度、向上速度、限幅前推力和实际推力。当前 10 秒
工况共有 500 行数据，不包含额外的终点控制更新。

调用关系与对象生命周期如下：

```text
main
├── AltitudePdController（main 持有，覆盖整个同步仿真）
├── runCase(case, controller)
│   ├── plantParameters / heldInput / state（runCase 局部持有）
│   ├── controller.compute（仅在控制采样时刻调用）
│   └── rk4Step
│       └── dynamics lambda
│           └── pointMassDerivative
├── summarizeCase(result)
├── printSummary(result, summary)
├── printSaturationChecks(controller)
└── exportSamplesCsv(result.samples)（仅指定 --output-csv 时）
```

`dynamics` lambda 按引用读取 `plantParameters` 与 `heldInput`，但它只在 `runCase`
返回前同步调用，因此被引用对象始终存活。`CaseResult` 按值返回并拥有自己的
`finalState` 与 `samples`；后续汇总、打印和导出只通过 `const` 引用读取结果。
本节命令属于定向演示，不代表 C++ 或 Python 全量回归。

VS Code 中可用左侧 Source Control 视图检查同一批改动：`Changes` 表示尚未暂存，
文件右侧 `+` 会加入暂存区；`Staged Changes` 表示下一次提交的预览，文件右侧 `-`
可取消暂存。点击文件可查看工作区与基线的逐行 diff。检查时不要把 `build/`、
`__pycache__/` 或临时文件加入版本控制，也不要为了查看 diff 而实际提交。本次周五
文件可以在不 stage/unstage 的情况下直接预览，并使用 `git status --short`、
`git diff -- README.md CMakeLists.txt` 和未跟踪文件清单交叉核对。

每周练习默认参与构建。如只需正式核心库和应用，可以配置：

```bash
cmake -S . -B build -DAERIAL_BUILD_EXERCISES=OFF
```

需要验证干净构建时，不删除现有构建目录；应选择一个尚不存在、路径明确的新构建目录。例如在 Windows PowerShell 中运行：

```powershell
cmake --preset windows-mingw-gcc-debug -B .\build\week2-sat-clean-20260822
cmake --build .\build\week2-sat-clean-20260822 --parallel 4
ctest --test-dir .\build\week2-sat-clean-20260822 --output-on-failure
```

## 第六周姿态运动学

给定初始姿态和恒定机体系角速度，用现有 RK4 积分得到姿态轨迹，并与轴角解析解及
机体三轴方向比较。导数接口位于
[`cpp/include/core/attitude_kinematics.hpp`](cpp/include/core/attitude_kinematics.hpp)，
演示入口为 [`cpp/apps/attitude_kinematics_demo.cpp`](cpp/apps/attitude_kinematics_demo.cpp)。
`attitudeKinematicsDerivative` 返回四元数导数；`runAttitudeCase` 负责循环、整步
归一化和样本保存。角速度由工况外部给定，当前实验不计算力矩或反馈控制指令。

- 世界系为 NED，机体系为 FRD；`q_NB` 表示从 B 到 N 的旋转。
- 四元数状态顺序为 `[w,x,y,z]`；角速度分量表达在机体系中，单位为 `rad/s`。
- 每个 RK4 整步后先记录原始范数偏差，再归一化姿态；导数和 RK4 中间阶段不归一化。
- 比较姿态时允许 `q` 与 `-q` 等价，取两种符号下四元数差的较小二范数。

在 `aerial-control-lab` 目录完成对应 preset 的配置后，Windows PowerShell 中运行：

```powershell
cmake --build --preset windows-mingw-gcc-debug --target attitude_kinematics_demo
& .\build\windows-mingw-gcc-debug\attitude_kinematics_demo.exe
```

程序默认打印四个固定工况的终态和全轨迹最大误差。2026-09-23 已记录的结果如下；
各工况统一使用 `dt=0.01 s`、200 次积分、201 个样本，末时间为 `2 s`。

| 工况 | 全轨迹最大四元数误差（符号不敏感） | 终态方向 |
|---|---:|---|
| 静止 | `0` | 前轴 North |
| 正偏航 90° | `1.56e-12` | 前轴 East |
| 正滚转 10° | `2.22e-16` | 机体 `-z_B` 的 East 分量约 `+0.173648` |
| 初始正偏航 90°，再绕机体前轴正滚转 90° | `1.56e-12` | 前、右、下轴依次指向 East、Down、North |

四工况中最大的三轴方向误差约为 `3.11e-12`，最大的归一化后范数偏差约为
`2.22e-16`。这些结果适用于本组理想、短时、恒定角速度工况。
已有[方向图](docs/attitude_kinematics_axes.png)展示第四工况的机体轴在 NED 中的方向，
图中曲线表示轴端点方向变化，不表示飞机的位置轨迹。

## 第七周三轴角速度动力学

正式接口位于 [`cpp/include/core/rotational_dynamics.hpp`](cpp/include/core/rotational_dynamics.hpp)，
实现位于 [`cpp/src/rotational_dynamics.cpp`](cpp/src/rotational_dynamics.cpp)，
演示入口为 [`cpp/apps/angular_rate_demo.cpp`](cpp/apps/angular_rate_demo.cpp)。模型计算：

$$
J\boldsymbol\beta_B
=\boldsymbol M_B-\boldsymbol\omega_B\times(J\boldsymbol\omega_B),
\qquad
\boldsymbol\beta_B=\frac{\mathrm d\boldsymbol\omega_B}{\mathrm dt}.
$$

采用质心处的 FRD 机体系，坐标轴与惯量主轴重合，
$J=\operatorname{diag}(J_x,J_y,J_z)$ 固定且各分量严格为正。
这是固定惯量的理想刚体模型，忽略阻力矩、柔性、转子额外动力学及执行器效应；
每个工况直接给定恒定机体系合外力矩。

| 对象 | 类型与成员 | 顺序或含义 | SI 单位 |
|---|---|---|---|
| 状态 | 三维 `StateVector angularRateBodyRadps` | $[\omega_x,\omega_y,\omega_z]$，机体系角速度 | $\mathrm{rad/s}$ |
| 参数 | `RotationalParameters::principalInertiaKgM2`，`Eigen::Vector3d` | $[J_x,J_y,J_z]$，主惯量 | $\mathrm{kg\cdot m^2}$ |
| 输入 | `RotationalInput::momentBodyNm`，`Eigen::Vector3d` | $[M_x,M_y,M_z]$，关于质心的机体系合外力矩 | $\mathrm{N\cdot m}$ |
| 导数 | `angularRateDerivative` 返回的三维 `StateVector` | $[\beta_x,\beta_y,\beta_z]$，机体系角加速度 | $\mathrm{rad/s^2}$ |

导数函数只读取输入并返回角加速度，不积分、不打印；拒绝维数错误、非有限输入、
非正惯量及非有限返回值。`runAngularRateCase` 用按值捕获的固定参数和输入适配回调，
每次使用 RK4 传入的 `evaluationState` 求导，将 `rk4Step` 返回的下一角速度赋回当前状态。
轨迹按值保存初态与每一步的下一状态，时间由整数步索引构造。
角速度和角加速度均保留实际大小，不归一化。

基准四工况使用教学惯量 $[0.02,0.03,0.04]\,\mathrm{kg\cdot m^2}$、
步长 $0.01\,\mathrm s$、200 次积分和 201 个样本，终点为 $2\,\mathrm s$。
以下为 2026-10-12 已实际核对的基准结果；当前滚转工况已完成下方的惯量变化实验：

| 工况 | 初始角速度（$\mathrm{rad/s}$） | 力矩（$\mathrm{N\cdot m}$） | 结果 |
|---|---|---|---|
| 静止 | $[0,0,0]$ | $[0,0,0]$ | 全程为零，全轨迹最大分量绝对误差为零 |
| 无力矩主轴转动 | $[0,0,1]$ | $[0,0,0]$ | 全程保持初值，全轨迹最大分量绝对误差为零 |
| 恒定正滚转力矩 | $[0,0,0]$ | $[0.01,0,0]$ | 末角速度 $[1.0000000000000007,0,0]$；最大误差 $7.7715611723760958\times10^{-16}\,\mathrm{rad/s}$ |
| 无力矩三轴耦合 | $[1,2,3]$ | $[0,0,0]$ | 初始角加速度约为 $[-3,2,-0.5]\,\mathrm{rad/s^2}$；末角速度约为 $[-0.2589769891,-2.2899580546,2.9212214123]\,\mathrm{rad/s}$ |

上述基准运行的四个工况均输出 `validation=PASS`，程序退出码为 0，
样本均为三维、有限且时间对齐。
前三个无耦合特例使用常量角加速度和线性角速度解析参考，误差阈值为
$10^{-10}\,\mathrm{rad/s}$。第四工况单独检查初始导数与轨迹有效性，
初始导数容差为 $10^{-12}\,\mathrm{rad/s^2}$，其 `validation` 不包含守恒统计。

周六惯量变化实验中，当前 `main` 的滚转工况使用专用 `positiveRollParameters`，
将 $J_x$ 改为 $0.04\,\mathrm{kg\cdot m^2}$，其余两个主惯量为 $0.03$、$0.04$；
其他三个工况继续使用原基准惯量。滚转初态、力矩、步长和时长保持原值，
因此解析角加速度为 $0.25\,\mathrm{rad/s^2}$，两秒末滚转角速度为
$0.5\,\mathrm{rad/s}$。本人提供的实际输出为初始角加速度 $[0.25,0,0]\,\mathrm{rad/s^2}$、
末角速度 $[0.50000000000000033,0,0]\,\mathrm{rad/s}$，
全轨迹最大分量绝对误差 $3.8857805861880479\times10^{-16}\,\mathrm{rad/s}$。
四个工况均保持 `validation=PASS`，其余三个工况的结果与基准一致。
下方运行命令使用当前源码参数；上表原滚转结果作为基准保留。

无力矩三轴轨迹的守恒量由辅助脚本读取 C++ 样本后计算：

$$
E=\tfrac12\boldsymbol\omega_B^{\mathsf T}J\boldsymbol\omega_B,
\qquad H=\lVert J\boldsymbol\omega_B\rVert.
$$

已保存的 201 个样本中，$E_0=0.25\,\mathrm J$，
$H_0=0.13564659966250536\,\mathrm{kg\cdot m^2/s}$；
两项全轨迹最大相对漂移分别为 $2.5123125801940205\times10^{-10}$ 和
$1.379477479922008\times10^{-10}$，均低于 $10^{-6}$。
完整指标见 [JSON](docs/angular_rate_conservation_metrics.json)，
图见[角速度轨迹](docs/angular_rate_trajectory.png)与[守恒漂移](docs/angular_rate_conservation.png)。

在 `aerial-control-lab` 目录使用已有 Windows 构建树，不必重新配置或下载依赖。
以下命令构建全部目标、运行演示并把输出保存为 UTF-8 运行记录，再执行全量 CTest：

```powershell
cmake --build --preset windows-mingw-gcc-debug
$angularRateOutput = & .\build\windows-mingw-gcc-debug\angular_rate_demo.exe
$angularRateOutput
$angularRateOutput | Set-Content -LiteralPath .\build\windows-mingw-gcc-debug\angular_rate_demo_output.txt -Encoding utf8
ctest --preset windows-mingw-gcc-debug
```

2026-10-12 集成后的全量 CTest 实际通过 122/122，退出码为 0，包含正式导数的
维数、NaN/Inf、非正惯量、返回值溢出和输入保持检查。Python 正式模块未改动，
本次未重复运行 pytest。

第七周 `angular_rate_demo` 的当前默认输出只包含各工况摘要与代表性诊断，已经不再
输出完整的 201 行角速度轨迹。下列脚本仍可读取当时保存的历史运行记录；它们不适合
解析第八周联合模型的新 CSV：

```powershell
& 'D:\anaconda\python.exe' .\python\plot_angular_rate_trajectory.py --input .\build\windows-mingw-gcc-debug\angular_rate_demo_output.txt
& 'D:\anaconda\python.exe' .\python\analyze_angular_rate_conservation.py --input .\build\windows-mingw-gcc-debug\angular_rate_demo_output.txt
```

现有 `docs/angular_rate_trajectory.png`、`docs/angular_rate_conservation.png` 和对应 JSON
均由历史保存数据生成，不表示当前程序默认输出仍包含完整轨迹。
本组教学参数和短时软件检查不代表实测四旋翼模型或飞行验证；守恒量检查须与初始
导数符号检查配合，不能单独排除耦合项反号。当前仅积分角速度，没有联合积分姿态，
因此只检查角动量模长，不声称已验证惯性系角动量方向。力矩不依据参考与状态误差
更新，当前模型尚未形成反馈控制。

## 第八周姿态与角速度联合模型

联合导数接口位于 [`cpp/include/core/attitude_rate_dynamics.hpp`](cpp/include/core/attitude_rate_dynamics.hpp)，
实现位于 [`cpp/src/attitude_rate_dynamics.cpp`](cpp/src/attitude_rate_dynamics.cpp)，演示入口为
[`cpp/apps/attitude_rate_demo.cpp`](cpp/apps/attitude_rate_demo.cpp)。状态顺序固定为
`[q_w,q_x,q_y,q_z,omega_x,omega_y,omega_z]`；NED 为固定惯性系，FRD 为机体系，
`q_NB` 和 `R_NB` 均表示从 B 到 N 的旋转。

普通 RK4 同时推进完整七维状态，导数回调直接使用 RK4 提供的中间
`evaluationState`。每个完整 RK4 步结束后，程序先保存归一化前四元数范数误差，
随后只归一化前四项；后三项角速度保持 RK4 原始结果。四个固定工况均使用
`dt=0.01 s`、200 次积分、201 个样本和 `2 s` 终止时刻：静止、初始偏航后机体滚转、
恒定负滚转力矩和无力矩三轴耦合。

Windows PowerShell 中可依次构建、查看默认摘要、导出轨迹、执行只读分析和运行回归：

```powershell
cmake --build --preset windows-mingw-gcc-debug
& .\build\windows-mingw-gcc-debug\attitude_rate_demo.exe
& .\build\windows-mingw-gcc-debug\attitude_rate_demo.exe --trajectory-csv |
  Set-Content -LiteralPath .\build\windows-mingw-gcc-debug\attitude_rate_trajectory.csv -Encoding utf8
python .\python\analyze_attitude_rate_trajectory.py `
  --input .\build\windows-mingw-gcc-debug\attitude_rate_trajectory.csv
ctest --preset windows-mingw-gcc-debug --output-on-failure
```

`--trajectory-csv` 的标准输出只包含表头和数据；四个工况仍执行与默认模式相同的验收，
任一工况失败时返回非零。字段为：

```text
case,time_s,q_w,q_x,q_y,q_z,omega_x_radps,omega_y_radps,omega_z_radps,raw_quaternion_norm_error
```

四个工况共导出 804 行数据，不含表头。辅助脚本检查字段、行数、时间轴、有限性、
归一化后四元数范数误差，并从第四工况的姿态和机体系角速度重建
$H_N=R_{NB}J\boldsymbol\omega_B$。该工况的能量最大相对变化和惯性系角动量**向量**
最大相对变化均以 $10^{-6}$ 为阈值；后者使用
$\lVert H_N(k)-H_N(0)\rVert_2/\lVert H_N(0)\rVert_2$，不以两个模长之差替代。
上述结果属于本地软件仿真与回归验证，不是实机验证。

2026-10-17 在 Windows MinGW GCC Debug 构建树实际核对：默认四工况均为
`validation=PASS`；CSV 包含 1 行表头和 804 行数据，每个工况各 201 行。辅助脚本得到
第四工况最大相对能量变化 `2.5123125801940205e-10`，惯性系角动量向量最大相对变化
`3.7141279875149193e-09`，并输出 `validation=PASS`。加入 CSV 模式测试后的 C++ 全量
CTest 为 133/133 通过。

## 第九周十三维刚体与滚转角速度闭环

新模块和演示位于 [`cpp/New_apps`](cpp/New_apps/README.md)：联合导数复用已有平动、
四元数和角速度模块，同一次 RK4 整体推进
`[p_n,p_e,p_d,v_n,v_e,v_d,q_w,q_x,q_y,q_z,omega_x,omega_y,omega_z]`。
NED/FRD、B→N 和 `[w,x,y,z]` 顺序继续沿用；只在完整积分步后处理四元数下标 6—9。

固定工况为自由落体、水平平衡、持续滚转推力、滚转角速度 P 基准和增益加倍对照。
均使用 `dt=0.01 s`、200 次积分、201 个样本，终点为 `2 s`。质量为 `1.5 kg`；
三个开环惯量为 `[0.02,0.03,0.04] kg·m²`，两个闭环为 `[0.04,0.03,0.04] kg·m²`。
闭环参考为 `0.5 rad/s`，增益为 `0.08`、`0.16`，滚转力矩限幅为 `±0.1 N·m`，
总推力固定 `mg`。控制在 `0,0.02,…,1.98 s` 更新，共 100 次；终点只记录。
回调引用读取保持输入，每个 RK4 步内的四次求导均不更新控制器。

| 接口 | 行为 |
|---|---|
| `rigid_body_demo` 默认模式 | 输出五工况参数、误差、计数与通过状态；失败返回非零 |
| `--trajectory-csv` | 同样执行五工况验收，标准输出仅包含 CSV 表头及 1005 行数据 |
| 未知参数 | 输出用法并返回 2 |

CSV 包含时间、十三维状态、归一化前范数误差、参考、推力、raw/applied 命令、
保持力矩、更新标记及累计计数、控制开关和参数。全部 28 列按固定顺序输出，
以最大可往返精度保存 double；字段清单见
[`analyze_rigid_body_trajectory.py`](python/analyze_rigid_body_trajectory.py) 的 `FIELDS`。
控制时刻的行记录新算出的命令；终点保留上一命令并标记未更新。开环参考、控制参数和计数记零。

十三维专用分析器不会修改旧七维分析脚本。它检查字段、工况顺序、每组 201 行、
时间网格、有限性、四元数范数、保持输入、100 次控制更新与终点；三个开环核对完整
状态解析参考，两个闭环核对采样保持角速度及命令参考。闭环位置/高度不设置收敛阈值。
连续指数只用于解释：闭环实际验收的每控制周期误差倍率为 `0.96`、`0.92`。

CSV 分析只依赖标准库；`--plots` 才加载现有绘图库。两种数据来源显式区分：

- `--input <CSV路径>`：只读取已经导出的数据，不运行 C++。
- `--binary <程序路径>`：由用户或 CTest 显式执行时调用程序导出，再保存和验收 CSV。

输出 `rigid_body_analysis.json` 保存源 CSV 路径、SHA256、五工况指标和验证范围；
绘图模式还生成 `rigid_body_translation.png/.svg` 与 `rigid_body_roll_rate.png/.svg`，
前者显示 N/E/D 位置和速度，后者区分运行角速度、离散参考、连续解释及 raw/applied 力矩。
这些图必须由实际导出的 CSV 生成，不使用解析参考数据冒充运行轨迹。

按本项目当前协作方式，新增 CTest 条目由本人按
[接入说明](docs/week9_cmake_integration.md) 修改，之后通过 CMake 插件使用
`windows-mingw-gcc-debug` 配置、构建并运行全量 CTest。新增 CSV 测试自动将运行数据保存到
`build/windows-mingw-gcc-debug/rigid_body_analysis/run-<UTC时间>-<随机标记>/`，
控制台末行给出本次摘要路径；旧根目录及旧子目录中的结果保留，不覆盖。
`--output-dir` 现在指定输出根目录，CSV、摘要及可选图片都保存到本次新建的子目录。
数据分析与绘图可由 Codex 按 G 处理。

2026-10-22，本人按上述说明保存 CMake 条目，经读取核对后，通过插件配置、构建并运行测试，
回复“全部成功”。本轮全量 CTest 按本人自述通过记录；未提供本轮测试总数，不沿用第八周
`133/133`。Codex 未执行 C++ 构建、程序或 CTest。

Codex 读取本轮实际导出的 CSV，保存原始字节到
[运行数据](docs/rigid_body/rigid_body_trajectory.csv)，再以 `--input --plots` 完成辅助复核和绘图（G）。
五工况合计 1005 行数据、28 列；每工况 201 个样本、200 次积分、终点 2 s，全部通过对应参考检查。
源文件 SHA256 为 `84c621c7097290a7912c05a2c191a53235cd396c9d1814c2d5b6297b5c01d870`；
完整指标和范围见[分析摘要](docs/rigid_body/rigid_body_analysis.json)。

| 闭环结果 | 基准增益 0.08 | 对照增益 0.16 |
|---|---:|---:|
| 两秒末角速度（rad/s） | 0.4915648403205751 | 0.4998803940626714 |
| 末跟踪误差（rad/s） | 0.008435159679424875 | 0.0001196059373285707 |
| 全样本角速度离散参考最大误差（rad/s） | 2.7755575615628914e-16 | 2.7755575615628914e-16 |
| 控制更新次数 | 100 | 100 |
| 饱和更新次数 | 0 | 0 |

两个闭环均在 `0—1.98 s` 更新，终点无额外更新。下图曲线来自保存的实际运行 CSV；
参考标记及连续解释单独标示，不将参考曲线当作运行样本。

![五工况位置与线速度](docs/rigid_body/rigid_body_translation.png)

![滚转角速度与 raw/applied 力矩](docs/rigid_body/rigid_body_roll_rate.png)

图形同时保留 SVG：[平动图](docs/rigid_body/rigid_body_translation.svg)、
[角速度与力矩图](docs/rigid_body/rigid_body_roll_rate.svg)。具体帮助来源、历史状态和后续接续点见
[第九周记录](../week_plan/week9/week9_done.md)。

本模型采用固定质量、主惯量和理想总推力/力矩，忽略气动阻力、执行器、传感器和地面
接触；当前只控制机体滚转角速度，没有姿态、位置或高度反馈。通过本组理想短时软件
验收不构成实机或飞行验证。

## 目录结构

```text
cpp/include/core/  C++ 公共头文件
cpp/src/           aerial_core 实现
cpp/apps/          可执行程序
cpp/tests/         CTest 测试程序
cpp/New_apps/      第九周起的新模块、演示及测试
cpp/exercises/     按 WeekN/Day/task_X 分层的每日练习
python/            Python 包与测试
configs/           配置文件
docs/              项目文档
```

当前练习目录为：

```text
cpp/exercises/
└── Week1/
    ├── Tue/
    │   ├── task_A/
    │   └── task_C/
    ├── Wed/
    │   ├── task_A/
    │   ├── task_B/
    │   └── task_C/
    ├── Thu/
    │   ├── task_A/
    │   ├── task_B/
    │   └── task_C/
    └── Fri/
        ├── task_A/
        ├── task_B/
        ├── task_C/
        └── task_E/
```

后续周次、日期和任务遵循相同命名规则，详见
[`cpp/exercises/README.md`](cpp/exercises/README.md)。

## 第三方依赖与离线兜底

首次 CMake 配置会下载固定提交的 Eigen 和 GoogleTest。若 GoogleTest 网络获取失败，可保留 CTest smoke test：

```bash
cmake -S . -B build/ctest-fallback -DAERIAL_ENABLE_GOOGLETEST=OFF
cmake --build build/ctest-fallback
ctest --test-dir build/ctest-fallback --output-on-failure
```

完全离线时可以使用 `-DAERIAL_FETCH_DEPENDENCIES=OFF`，但本机必须提供完全匹配版本的 Eigen3 和 GoogleTest CMake package。不要把另一台机器的 `_deps/` 或整个构建目录提交到 Git。


## Week10 周六工程收口

2026-10-28，本人通过 CMake 插件报告全部目标构建完成、没有警告，全量 CTest `179/179` 通过、0 失败。Codex 读取本轮新生成的五工况/三轴轨迹摘要，并对本人提供的新执行器 CSV 完成独立离线复核；没有代跑 C++、CMake 或 CTest。

本轮数据、图、运行前后证据范围及复现入口见[周六 A 说明](docs/week10/saturday/README.md)。179 项为本人报告的全量测试数量，电机与静态分配的 Python 离线检查另列；未将执行器连接十三维刚体或扩展完整闭环。
