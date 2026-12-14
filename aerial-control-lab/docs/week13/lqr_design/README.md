# Week13 离散 LQR 离线设计

实际学习日期：2026-12-03。执行者：Codex，来源 **G**。

## 模型与代价

沿用固定两状态局部模型，状态顺序为实际角速度、实际滚转力矩；输入为保持的力矩请求。参数为 $J_x=0.04\,\mathrm{kg\,m^2}$、$\tau_m=0.05\,\mathrm s$、$T_c=0.02\,\mathrm s$。

恒定参考 $x_{\mathrm{ref}}=[\omega_{\mathrm{ref}},0]^{\mathsf T}$；偏差为实际减参考。使用已核对的精确 ZOH 模型，尺度为 $S_x=\operatorname{diag}(0.2\,\mathrm{rad/s},0.04\,\mathrm{N\,m})$、$S_u=0.04\,\mathrm{N\,m}$。

归一化状态为 $z=S_x^{-1}(x-x_{\mathrm{ref}})$，归一化输入为 $\nu=u/S_u$；两组均取 $Q=\operatorname{diag}(1,0.1)$，分别取 $R=1,4$。

## 设计结果

在给定模型、恒定参考、完整状态反馈和无输入约束的条件下，从当前状态出发的最优累计代价为 $V_*(z)=z^{\mathsf T}Pz$。反馈为 $\nu=-K_nz$，物理增益为 $K=S_uK_nS_x^{-1}$。这些设计值尚未接入 C++ 控制器。

| R | 归一化坐标中的 P | 归一化增益 Kn | 物理增益 K | 离散闭环极点 |
|---:|---|---|---|---|
| 1 | [[13.155908202947513, 2.4961006220716317], [2.4961006220716317, 0.7206647440309389]] | [0.9485907849098923, 0.24795732884363406] | [0.18971815698197847, 0.24795732884363408] | 0.9065506758221453, 0.6653465725392372 |
| 4 | [[23.085999983674345, 4.993869763126732], [4.993869763126732, 1.3490807280383121]] | [0.48727460466454664, 0.12492215153305795] | [0.09745492093290933, 0.12492215153305795] | 0.9514492386756801, 0.6691201850354096 |

物理增益的两项单位依次是 N*m/(rad/s)、无量纲。P 对应归一化状态。改变 R 后，P 对应的累计代价函数也改变，不能把两个设计各自的代价数值直接作为统一评分比较。

## 检查结果与证据范围

使用 `D:\anaconda\python.exe`、NumPy 1.26.4、SciPy 1.13.1 的 `solve_discrete_are` 求解，并代回 DARE 及闭环 Lyapunov 等式检查。执行退出码 0，摘要 `passed=true`。

| R | DARE 残差 Frobenius 范数 | Lyapunov 等式残差 Frobenius 范数 | P 最小特征值 | 最大极点模长 |
|---:|---:|---:|---:|---:|
| 1 | 1.3554755828808169e-14 | 1.4408993714511532e-14 | 0.23833585530268236 | 0.9065506758221453 |
| 4 | 6.913590193221061e-15 | 4.7259725953568894e-15 | 0.2566812774881875 | 0.9514492386756801 |

两组残差均小于计划规定的 1e-10；P 对称正定，极点模长均小于 1。物理增益与计划中舍入参考值的最大绝对差分别约为 3.66e-13、9.07e-14。归一化和物理坐标下闭环极点也已核对一致。

完整精度、模型和脚本 SHA256、环境与检查结果见 [design_20261203.json](design_20261203.json)。本次证据为离线设计及代数检查，不包含 C++ 实际控制计算、RK4 采样闭环、限幅行为、十七状态模型或实机验证，也不推定本人已独立掌握。

从 `aerial-control-lab` 目录复现到一个新文件：

```powershell
& 'D:\anaconda\python.exe' 'docs/week13/lqr_design/check_lqr_design.py' --output 'docs/week13/lqr_design/design_new.json'
```

脚本会拒绝覆盖已有结果。此次未修改 CMake、共享积分器或 C++ 控制核心，未运行 C++ 或 CTest。

## 2026-12-14｜C++ 控制采样轨迹

四组固定滚转仿真已逐点对照。C++ 每 1 ms 运行 RK4，每 20 ms 更新控制。SciPy 用增广矩阵指数建立精确离散模型，重算两组 LQR 增益，并用参考模型自己的状态独立生成请求。每组比较 301 个时刻，含初态和终点。

从 `aerial-control-lab` 目录复现。将二进制路径指向本地构建结果，输出目录须为新目录。

```powershell
& 'D:/anaconda/python.exe' docs/week13/lqr_design/check_sampled_trajectories.py --binary ./build/windows-mingw-gcc-debug/roll_rate_lqr_demo.exe --output-dir ./build/week13_sampled_review
ctest --test-dir ./build/windows-mingw-gcc-debug -R '^roll_rate_lqr_demo\.validation$' --output-on-failure
```

只导出一组时，可用 `roll_rate_lqr_demo --case lqr_nominal --validate --report-json nominal.json`。其余三个工况为 `p_legacy`、`p_matched` 和 `lqr_effort4`。轨迹、控制台摘要、参考模型、增益、极点和误差见 [2026-12-14 验证结果](codex_runs/20261214_sampled_trajectories/comparison.json)。
