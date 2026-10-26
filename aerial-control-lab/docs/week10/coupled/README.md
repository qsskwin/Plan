# 第十周一般三轴独立参考（G）

C++ 是主仿真，Python/SciPy 仅用于同一理想物理模型的独立数值对照。此目录与旧 `docs/rigid_body` 分开；每次运行创建唯一子目录，保留旧产物。

## 方程与数据来源

- 参考状态为 `[p_N(3), v_N(3), R_NB(9, row-major), omega_B(3)]`，共 18 个元素。
- NED/FRD，列向量，右手正角；`R_NB` 将 B 系向量变换到 N 系。
- 独立构造 `Rz(30°) Ry(-15°) Rx(20°)`，不从 CSV 四元数建立参考初态。
- 质量 1.5 kg，主惯量 `[0.02,0.03,0.04]` kg·m²，重力 9.80665 m/s²。
- 初始位置 `[1,-2,0.5]` m，速度 `[0.4,-0.3,0.2]` m/s，机体系角速度 `[1,2,3]` rad/s。
- 推力 `T=0.8mg` 沿机体负 z 轴，通过质心；机体系合外力矩为零。忽略阻力和执行器动态。

$$
\dot p_N=v_N,\qquad
\dot v_N=[0,0,g]^{\mathsf T}-\frac{T}{m}R_{NB}[:,2],\qquad
\dot R_{NB}=R_{NB}[\omega_B]_\times.
$$

其中 `[:,2]` 表示按零起始索引读取第三列。刚体分量方程独立写为：

$$
\dot\omega_x=\frac{M_x+(J_y-J_z)\omega_y\omega_z}{J_x},\quad
\dot\omega_y=\frac{M_y+(J_z-J_x)\omega_z\omega_x}{J_y},\quad
\dot\omega_z=\frac{M_z+(J_x-J_y)\omega_x\omega_y}{J_z}.
$$

脚本不导入项目动力学、四元数或 RK4；仅在比较端将 CSV 中已通过单位范数检查的 wxyz 四元数转换成矩阵。

## 参考自身复核

使用 [SciPy 1.13.1 solve_ivp](https://docs.scipy.org/doc/scipy-1.13.1/reference/generated/scipy.integrate.solve_ivp.html) 的 `DOP853` 与连续输出，在输入 CSV 的实际时刻求值；不重新构造时间来替换实际 CSV 时间。

| 设置 | rtol | atol | max_step（s） |
|---|---:|---:|---:|
| 计划基准 | 1e-11 | 1e-13 | 0.02 |
| 严格复核 | 1e-13 | 1e-15 | 0.005 |

两套参考在实际输入时刻、两套求解器步点及 4001 点监测网格的并集上复核。位置、速度差异分别不得超过 `1e-9`，矩阵 Frobenius 差异、角速度分量差异分别不得超过 `1e-10`。两套参考的 `||RᵀR-I||F`、`|det(R)-1|`、旋转动能与完整惯性系角动量向量的相对漂移均不得超过 `1e-10`。这些是严格于项目轨迹阈值的辅助保护限，检查的是有限采样点，不构成全时域误差证明。

不做正交化或 SVD 投影来掩盖矩阵漂移。参考复核失败会拒绝后续轨迹验收。参考生成用计划固定初态和输入，绝不从被检查轨迹拟合参数。

## 三种入口

在 `aerial-control-lab` 目录执行辅助 Python 时，使用已有解释器，无需安装或升级依赖：

```powershell
& 'D:\anaconda\python.exe' 'python\analyze_coupled_rigid_body_trajectory.py' --reference-only
```

该入口只输出参考自身复核及计划监测网格上的参考 CSV，摘要明确为 `REFERENCE_SELF_CHECK_PASS` / `NOT_RUN_NO_CPP_SAMPLES`，没有 C++ 轨迹通过含义。

```powershell
& 'D:\anaconda\python.exe' 'python\analyze_coupled_rigid_body_trajectory.py' --input '<本人插件运行后得到的26列CSV路径>'
```

`--input` 保存输入副本、路径及 SHA256；来源标记为 `supplied_csv_origin_unverified`，仅凭内容不会自动认定它由 C++ 产生。需要结合本人插件执行记录核对来源。

`--binary` 供本人经 CMake 插件/CTest 执行时使用：调用目标的 `--coupled-trajectory-csv`，保存进程 stdout 原始字节、stderr、退出码、二进制 SHA256 和命令。Codex 不代跑此入口。输出文件命名为 `cpp_coupled_trajectory.csv`。

默认输出到本目录下的新子目录；`--output-dir` 可指定输出根目录，脚本仍会新建唯一子目录，避免重跑覆盖。名称中的时间标记为 UTC，实际任务序号与执行日期仍以周报为准。

- `analysis.json`：环境、来源、脚本 SHA256、模型、参考自身复核；有输入时再保存实际轨迹指标。
- `independent_reference_18state.csv`：独立参考，首列明确为 `independent_dop853_reference`，表头包含矩阵，不使用 C++ 的 26 列格式。
- `failure.json`：被拒绝的输入、进程或参考检查及原因。失败时返回非零。

## CSV、比较与证据边界

精确核对 C++ `writeCoupledTrajectoryCsvHeader()` 的 26 列及顺序，拒绝重复字段、额外列、缺列、空行、未知工况、工况块重复、非有限数值与非整数积分次数。逐行核对参数、推力和三轴保持力矩；核对初态、三组 201/401/801 个样本、严格递增时间及 0 到 2 s 网格。样本数只有从实际输入读取后才是运行证据。

| 从全轨迹计算的指标 | 项目阈值 |
|---|---:|
| 位置最大分量误差 | 1e-6 m |
| 速度最大分量误差 | 1e-6 m/s |
| 旋转矩阵最大 Frobenius 误差 | 1e-7 |
| 机体系角速度最大分量误差 | 1e-7 rad/s |
| 旋转动能最大相对漂移 | 1e-6 |
| 完整惯性系角动量向量最大相对漂移 | 1e-6 |
| 保存的整步后四元数范数误差 | 1e-12 |

误差记录首次最大值及发生时刻；分量误差同时保存零起始分量索引。保存的归一化前范数误差只统计，不套用归一化后阈值。

守恒量为 `E=0.5*omega_Bᵀ J omega_B` 与 `H_N=R_NB J omega_B`。角动量相对漂移为 `||H_N(t)-H_N(0)||₂ / ||H_N(0)||₂`，不能以模长差替代。不要求总机械能守恒。

步长自对照以粗步长组的实际保存时刻为目标，按时间搜索细组样本并检查 `1e-12 s` 对齐，不按行号配对，不插值 C++ 状态。报告相邻步长差异、比值、观测阶数 `log2(ratio)`。数值下限按 `max(1e-12, 10*基准与严格参考差异)` 标记；在下限以上要求差异减小，四阶解释保留到周三结合实际结果完成，不机械要求比值等于 16。

定向辅助测试位于 `python/tests/test_coupled_reference.py`。所有夹具都是内存合成数据；冻结轨迹应通过格式检查而被动力学比较拒绝，恒模长但转向的角动量应被向量守恒检查拒绝。这些测试及参考自身检查均不是 C++ 运行或全量 CTest 证据。

## 下一步：本人接入 CMake

在根 `CMakeLists.txt` 的 `if(BUILD_TESTING)` 内，已有 `rigid_body_demo.trajectory_csv` 注册之后新增以下条目（由本人亲自修改，Codex 回读核对）：

```cmake
    # 三轴 CSV、独立矩阵参考及数值保护检查；每次写入独立结果子目录。
    add_test(NAME rigid_body_demo.coupled_trajectory_csv
        COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/python/analyze_coupled_rigid_body_trajectory.py"
                --binary "$<TARGET_FILE:rigid_body_demo>"
                --output-dir "${CMAKE_CURRENT_BINARY_DIR}/week10_coupled_analysis"
    )
```

这是 Python 分析入口，无需增加 C++ 源文件或再建可执行目标。本人在插件本机配置里将 `Python3_EXECUTABLE` 设为 `D:/anaconda/python.exe`，重新配置后核对缓存；机器绝对路径不写进共享 CMake 源码。沿用 `windows-mingw-gcc-debug`。保存 CMake 后先回读核对，再指导插件配置、构建与定向测试。后续结合实际产物继续周二 C 和周三解释任务。
