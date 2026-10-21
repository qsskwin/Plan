# 第 09 周进度汇报

## 1. 执行情况

- 原计划周期：2026-10-05 至 2026-10-11。
- 实际执行区间：2026-10-19 开始，进行中。
- 预排 40 小时 / 实际有效投入：实际有效投入未提供。
- 健康与恢复：未提供。
- 当前进度：周一任务 A 进行中；本轮记录十三维状态整理的第一小步，尚未完成整个任务 A。

## 2. 每日记录

| 原任务日期 | 实际执行日 | 完成内容与证据 | 未完成及原因 |
|---|---|---|---|
| 10-05 | 2026-10-19 | 开始周一任务 A。针对写出十三维状态、坐标系、单位、下标及六维/七维分块的要求，本人明确回答“我不知道”，并要求记录后由 Codex 给出答案；状态映射与分块答案由 Codex 直接提供，来源 G。 | 本人尚未自行给出本步答案，理解尚待后续核对；任务 A 的导数模块对应及耦合关系尚未完成。 |

## 3. 来源与当前能力

| 内容 | I/H/G | 本人完成或解释的部分 | 获得的帮助 |
|---|---|---|---|
| 十三维状态顺序、坐标系、单位和分块 | G | 本人明确表示不知道，尚未提交自己的答案。 | Codex 按本人要求直接给出完整映射及前六维/后七维分块；未据此记录为本人已掌握。 |

## 2026-10-19 追加：周一任务 A 第一步——十三维状态与分块

本节答案由 Codex 直接提供，来源 G。

固定状态顺序为：

$$
x=[p_n,p_e,p_d,\ v_n,v_e,v_d,\ q_w,q_x,q_y,q_z,\ \omega_x,\omega_y,\omega_z]^{\mathsf T}.
$$

下标从 0 开始：

| 状态部分 | 下标 | 坐标系或变换方向 | 单位 |
|---|---|---|---|
| 位置 $p_N=[p_n,p_e,p_d]^{\mathsf T}$ | 0—2 | NED 世界系：北、东、下 | m |
| 线速度 $v_N=[v_n,v_e,v_d]^{\mathsf T}$ | 3—5 | NED 世界系：北、东、下 | m/s |
| 四元数 $q_{NB}=[q_w,q_x,q_y,q_z]^{\mathsf T}$ | 6—9 | 表示机体系 B 到世界系 N 的旋转；标量部在前 | 无量纲 |
| 角速度 $\omega_B=[\omega_x,\omega_y,\omega_z]^{\mathsf T}$ | 10—12 | FRD 机体系：前、右、下 | rad/s |

- 前六维平动状态为 $x_{\mathrm{translation}}=[p_N^{\mathsf T},v_N^{\mathsf T}]^{\mathsf T}$，对应 `state.head(6)`。
- 后七维旋转状态为 $x_{\mathrm{rotation}}=[q_w,q_x,q_y,q_z,\omega_x,\omega_y,\omega_z]^{\mathsf T}$，对应 `state.tail(7)`。
- 四元数在十三维状态中对应 `state.segment<4>(6)`。

本轮仅整理学习记录和答案，未修改项目源码，未配置、构建或运行测试。下一小步为对照已有函数，标出平动和旋转导数分别由哪个模块计算。

## 2026-10-19 追加：周一任务 A 坐标选择、导数模块与耦合关系

- 本人追问为什么线速度表达在世界系，而角速度表达在机体系。Codex 说明：两者都允许选择表达坐标系；世界系线速度便于直接积分世界系位置，机体系角速度便于使用固定的主惯量矩阵与机体系力矩。相应变换为 $\omega_N=R_{NB}\omega_B$、$J_N=R_{NB}J_BR_{NB}^{\mathsf T}$。讲解来源 G；本人表示“明白了，讲解的很清楚”，记录为本人理解自述，尚无独立推导证据。
- Codex 直接给出模块对应（G）：前六维状态交给 `pointMassDerivative(...)`，返回 $[\dot p_N,\dot v_N]$；后七维交给 `attitudeRateDerivative(...)`，返回 $[\dot q_{NB},\dot\omega_B]$；新模块负责输入准备与导数组合。
- 在耦合关系提问后，本人正确指出姿态通过坐标变换直接影响线速度导数，这一局部回答记 H；但本人将推力变换方向说成“转化成机体系表达”。Codex 纠正（G）：推力原本为机体系 $F_B=[0,0,-T]^{\mathsf T}$，需要通过 $F_N=R_{NB}F_B$ 转到世界系，与世界系重力共同计算 $\dot v_N$。尚无本人纠正后对变换方向的复述。
- 本模型的主要耦合链为：姿态变化 → 推力在世界系中的方向变化 → 世界系加速度变化 → 后续速度与位置变化。位置导数为 $\dot p_N=v_N$；保持当前速度不变时，姿态不会直接改变本次位置导数。上述完整整理来源 G。
- 针对保持姿态、角速度、力矩和惯量不变，只改变位置与线速度的情形，本人判断四元数导数不变，局部结论正确，记 H；其理由只提到姿态不变，Codex 补充：还需利用题设中的角速度也保持不变，因为 $\dot q_{NB}=\tfrac12q_{NB}\otimes[0,\omega_B]$ 同时依赖姿态与角速度。
- 本人对角加速度是否改变尚不确定，但正确提到零力矩时刚体耦合项仍可能产生非零角加速度。Codex 说明（G）：应区分“角加速度是否为零”与“改变位置、线速度后是否与原来不同”。由 $\dot\omega_B=J_B^{-1}[M_B-\omega_B\times(J_B\omega_B)]$ 可知，在当前固定惯量、外部指定力矩的理想模型中，位置与线速度不直接进入转动方程；当 $\omega_B$、$M_B$ 和 $J_B$ 不变时，角加速度保持原值，该原值可以非零。此区别尚无本人纠正后独立解释证据。
- 当前进度：周一任务 A 所列的状态顺序、坐标与单位、六维/七维分块、导数模块对应及主要耦合关系已整理完成；来源为 G/H 混合，不记录为本人已经独立掌握全部内容。周一任务 B、C 尚未开始；本轮未修改项目源码，未构建或运行测试。

## 2026-10-19 追加：周一任务 B 预测与混合状态导数核对完成

- 本人明确调整记录方式：完成一个完整任务（A、B 或 C）后再统一整理周报，不再逐次回答都追加；本节在任务 B 完成后统一记录。
- 水平平衡：本人在混合状态核对中正确给出单位姿态、$T=mg$ 时 $\dot v_N=0$。Codex 补充（G）：力的抵消同时依赖推力大小与当前方向，不能只依据两个标量大小相等。
- 持续滚转预测：在单位初始姿态、$T=mg$、$M_B=0$、$\omega_B=[0.5,0,0]^{\mathsf T}$ 的条件下，本人正确预测小正滚转角对应 East、Down 加速度均为正，并解释推力倾斜后产生 East 分量、向上分量不足以抵消重力。该提示后预测与物理解释记 H。Codex 进一步整理 $a_e=g\sin\phi$、$a_d=g(1-\cos\phi)$、$\phi(t)=0.5t$，并指出本工况 $0$ 至 $2\,\mathrm{s}$ 内两者均从零开始增大；精确公式与时间变化说明来源 G。
- 混合初态采用单位四元数、$T=mg$、$v_N=[1,2,3]^{\mathsf T}$、$\omega_B=[1,2,3]^{\mathsf T}$、零力矩和 $J=\operatorname{diag}(0.02,0.03,0.04)$。本人正确给出位置导数 $[1,2,3]^{\mathsf T}$、平动加速度 $[0,0,0]^{\mathsf T}$，记 H。本人提到初始角速度在此时尚未影响平动、后续会变化；Codex 补充（G）：当前角速度已经作用于四元数导数，后续姿态改变会使推力方向改变，变化快慢不能统一称为“缓慢”。
- 本人追问滚转角是否属于欧拉角。Codex 说明（G）：本次单位初始姿态、纯机体 x 轴转动的工况中，单轴转角也等于 ZYX 欧拉滚转角，满足 $\dot\phi=\omega_x$；一般三轴运动中，欧拉角变化率与机体系角速度存在随姿态变化的映射。本人表示已听懂，记录为理解自述。
- 在给定四元数导数公式后，本人正确给出 $\dot q_{NB}=[0,0.5,1,1.5]^{\mathsf T}$；在给定刚体方程、参数及先计算 $J\omega_B$、再计算叉积和逐分量除惯量的提示后，本人正确给出 $\dot\omega_B=[-3,2,-0.5]^{\mathsf T}\,\mathrm{rad/s^2}$。这两项依据公式提示完成的数值回答记 H。
- Codex 将本人的四块正确数值统一排列为十三维初始导数，整理来源 G：

$$
\dot x(0)=[1,2,3,\ 0,0,0,\ 0,0.5,1,1.5,\ -3,2,-0.5]^{\mathsf T}.
$$

- 当前进度：周一任务 B 的水平平衡、持续滚转预测及混合初态导数纸面核对完成，来源为 H/G 混合；尚未通过程序运行核对。本轮未修改项目源码，未配置、构建或测试。下一接续点为周一任务 C 的接口草稿与数据流，先讨论输入结构和姿态状态的关系。

## 2026-10-19 追加：周一任务 C 接口与数据流整理完成

- 输入与状态的区别：针对输入结构保存初始姿态且不更新的情形，本人指出推力投影、速度和位置会出错，但初步认为新输入结构仍需保存姿态。Codex 说明（G）：十三维 `state` 中的姿态正常推进，过期的是输入结构中的第二份姿态；若持续滚转工况的平动模块始终使用单位姿态，在零初始速度、$T=mg$ 下就会错误地得到全程零加速度、零速度和零位置。新 `RigidBodyInput` 只保存总推力和机体系力矩；联合导数每次从收到的十三维状态中读取四元数，再构造本次调用旧平动模块所需的 `PointMassInput`。本人尚未在纠正后独立复述这一区别。
- 根据成员类型和名字提示，本人写出 `double totalThrustN` 与 `Eigen::Vector3d momentBodyNm`，成员选择记 H；Codex 补充分号、结构体框架、包含项与命名空间并写入文件，整理来源 G。本人按提示正确写出 `RigidBodyParameters`，按值组合 `PointMassParameters translation` 与 `RotationalParameters rotation`，记 H；Codex 说明旧头文件中已定义这两个类型，包含后即可复用，无需重复定义，讲解与文件接入来源 G。
- 本人依据接口要求正确写出 `rigidBodyDerivative(double timeS, const StateVector& state, const RigidBodyParameters& parameters, const RigidBodyInput& input)`，返回 `StateVector`，该声明记 H。Codex 将其写入新头文件并补上直接依赖的包含项，来源 G。
- 本人指定从本周起新增 C++ 代码放入 `aerial-control-lab/cpp/New_apps`。Codex 已创建 `include/core/`、`src/`、`apps/`、`tests/` 和目录说明、空目录占位文件（G）；本次新头文件为 `aerial-control-lab/cpp/New_apps/include/core/rigid_body_dynamics.hpp`。旧模块通过包含其头文件继续复用。
- 本人明确表示不会画本步数据流图并要求 Codex 直接给出。下面的图、支路说明与执行步骤均为 G，不记录为本人独立设计或已经能独立解释。

```mermaid
flowchart TD
    C["工况：初态、质量/惯量、推力/力矩、步长与步数"] --> S["校验初态，仅归一化四元数，保存 t=0 样本"]
    S --> R["RK4：推进完整十三维状态一步"]
    C -->|"参数与输入"| D["rigidBodyDerivative：组合平动与旋转导数"]
    R -->|"四次求导，各自传入本次中间状态"| D
    D -->|"每次返回十三维导数"| R
    R -->|"完整步结束，返回原始下一状态"| Q["记录原始四元数范数误差；仅归一化下标 6—9，回写 state"]
    Q --> H["按值保存步末时间与状态样本"]
    H -->|"还有积分步"| R
    H -->|"全部积分完成"| K["用完整轨迹计算指标、比较参考"]
```

每次联合求导内部的连接为：

1. 从同一份十三维求值状态读取前六维平动状态、后七维旋转状态，以及下标 6—9 的四元数（`state.segment<4>(6)`）。
2. 将当前四元数与输入总推力组合为本次 `PointMassInput`，交给 `pointMassDerivative`；这条“当前姿态 → 推力方向 → 平动加速度”的支路连接平动与旋转。
3. 将后七维状态、惯量与机体系力矩交给 `attitudeRateDerivative`。
4. 将前六维平动导数与后七维旋转导数组合返回；完整一步由同一次十三维 RK4 推进完成。

- 四元数从十三维状态下标 6 开始；完整步后的四元数处理只作用于下标 6—9，位置、线速度和角速度保持 RK4 给出的数值。图是本周待实现程序的数据流设计，尚无程序运行结果。
- 当前进度：周一任务 C 的接口草稿、输入与姿态的数据来源、四元数位置及完整数据流已整理完成，来源为 H/G 混合。当前新头文件只有两个结构体与函数声明；尚无联合导数函数体、新演示、构建接入、编译或运行测试。本轮未改动旧核心模块，未提交 Git。
- 周一任务 A、B、C 的材料至此齐备；本轮未提供第 94 题复习评级，算法项暂不记录完成。下一接续点为周二任务 A：本人尝试组合十三维联合导数，常规输入检查与测试接入由 Codex 按 G 处理。

## 2026-10-19 追加：周二任务 A 联合导数实现与静态核对完成

- 开始前核对周二任务 A、最新周报、新头文件和相关旧模块；Git 为 `main` 相对 `origin/main` ahead 6，工作区起初干净。Codex 在 `aerial-control-lab/cpp/New_apps/src/rigid_body_dynamics.cpp` 创建函数框架和十三维维数检查，来源 G。
- 本人在分步提示后亲自写入核心组合：使用显式 `StateVector` 复制 `state.head(6)`、`state.tail(7)`；从当前 `rotationState(0—3)` 构造 `[w,x,y,z]` 四元数，并与 `input.totalThrustN` 组合成 `PointMassInput`；调用 `pointMassDerivative(timeS, translationState, parameters.translation, translationInput)`；以 `input.momentBodyNm` 构造 `RotationalInput`，调用 `attitudeRateDerivative(timeS, rotationState, parameters.rotation, rotationInput)`；最后将六维与七维导数写入十三维 `derivative` 并按值返回。以上根据提示完成的核心实现记 H，不记为独立实现 I。
- 静态核对确认：`rotationState` 对应原状态下标 6—12，因此其前四项正确对应十三维状态的四元数下标 6—9；平动与旋转均读取同一次求导收到的状态，当前姿态确实进入推力变换，未缓存初始姿态。函数返回十三维导数，未进行状态积分或修改输入状态。
- 本人完成组装后，仍保留了 `return derivative` 后不可达的 `std::logic_error` 占位语句，Codex 已删除（G）。Codex 补充有限时间、有限十三维状态及有限返回导数检查，并为新头文件补充状态顺序与函数职责说明，均记 G。
- 质量、推力和四元数检查复用 `pointMassDerivative` 及旋转工具；主惯量、力矩和角速度检查复用七维旋转模块。联合导数允许有效的非单位 RK4 中间四元数，不对输入状态进行归一化；底层旋转工具仅使用局部单位化副本执行向量旋转，不修改当前四元数状态。
- 本轮验证：完整静态审阅新头文件与实现；`git diff --check` 通过，新实现文件未发现行末空格。尚未将新模块接入根 CMake，未配置、编译、运行单元测试或轨迹，不能记录为运行验收通过。配置和编译继续按本周计划由本人执行，常规检查和测试接入由 Codex 处理。
- 当前进度：周二任务 A 的实现与静态核对完成，来源为 H/G 混合；周二任务 B、C 尚未完成。下一接续点为任务 B：用零推力、水平平衡、倾斜姿态及状态依赖检查验证联合导数；构建与运行证据另行记录。本次未提交 Git，实际有效投入与健康情况未提供。

## 2026-10-19 追加：周二任务 B 状态依赖检查与 GTest 运行完成

- 本人在提示后的状态依赖预测中正确指出：只改变位置不会改变十三维导数，理由是当前导数计算不依赖位置，记 H。对只改变线速度的情形，本人正确给出位置导数变为 `[-2,0,4]`，但最初将改变范围说成导数下标 0—5；Codex 纠正（G）：只有位置导数下标 0—2 改变，当前模型没有速度相关阻力，平动加速度及七维旋转导数保持原值。尚无本人纠正后的独立复述。
- Codex 在 `cpp/New_apps/tests/rigid_body_dynamics_test.cpp` 新增 13 项代表性 GTest，来源 G：覆盖十三维混合状态解析参考、零推力与水平平衡、当前倾斜姿态的推力投影、位置与线速度依赖、非单位中间四元数性质、输入保持、错误维数与非有限输入、非法质量/推力/惯量/力矩/四元数及有限输入造成的平动溢出。
- Codex 将新实现文件加入根 `CMakeLists.txt` 的 `aerial_core`，将 `cpp/New_apps/include` 加入公共头文件搜索路径，将新测试文件加入已有 `aerial_core_gtest`，构建接入记 G。本人追问目标来源后，Codex 解释 `add_library`、`add_executable`、链接依赖和配置/构建/测试执行的区别，讲解来源 G。
- 本人明确指定后续配置、编译等使用 CMake 插件，Codex 按插件操作指导，不再提供命令行步骤；该偏好沿用到后续任务。本人本次提供测试运行摘要：`86 tests from 10 test suites ran. (299 ms total)`、`[ PASSED ] 86 tests.`，据此记录本人提供的 GTest 86/86 通过结果。
- Codex 只读核对当前 `build/windows-mingw-gcc-debug/aerial_core_gtest.exe` 已更新，新实现与新测试的对象文件均存在。当前生效的 `aerial_core_gtest_ced677ed_tests.cmake` 清单实测包含 86 项测试，其中 `RigidBodyDynamicsTest` 为 13 项，与本人给出的运行总数一致；旧的 `aerial_core_gtest[1]_tests.cmake` 属于历史文件，未把它作为本次清单。以上是构建产物及当前测试注册证据，不记录为 Codex 独立执行了这次测试。
- 证据范围：本次是 `aerial_core_gtest` 测试程序的 86 项测试通过，包含当前新加入的 13 项联合导数检查；不是本轮项目全量 CTest。`Testing/Temporary/LastTest.log` 仍是 2026-10-17 的历史记录，没有用其中的 133/133 充当本轮结果。本人未提供本轮完整配置和构建日志，不补写具体操作命令或警告统计。
- 当前进度：周二任务 B 的代表性输入检查与本次 GTest 运行完成，个人回答与生成测试分别按 H/G 保留；周二任务 C 尚未完成，第 104 题本轮复习评级未提供。下一接续点为任务 C：结合当前源码区分 Eigen 分块表达式、独立副本及返回值的数据所有权。周报在本任务完成后统一整理，本次未提交 Git。

## 2026-10-19 追加：周二任务 C 数据所有权核对与收尾

- 本人正确说明：显式 `StateVector translationState = state.head(6)` 独立持有复制的数据；`auto translationBlock = state.head(6)` 推导出借用原状态数据的 Eigen 分块表达式，并不独立拥有六项数据。本人随后正确说明：函数返回类型为 `StateVector`，`return derivative` 是按值返回，调用方的结果不会因局部变量生命周期结束而失效。这些是已学习概念的正确复述，按 H 保留，不据此重新升级为新的独立实现证据。
- 对照当前源码：`translationState` 和 `rotationState` 均为显式 `StateVector` 副本；`translationInput.qNb` 是由四个系数构造的四元数值对象；返回的十三维 `StateVector` 拥有结果数据。当前四元数通过 `rotationState(0—3)` 读取，对应原十三维状态下标 6—9，与 `state.segment<4>(6)` 指向同一组分量。没有为了重复练习而改动这一正确实现。
- 本人明确指出视图/副本、按值返回等问题在前面已经重复问过多次。Codex 接受这一纠正：后续直接沿用已确认的理解证据，不再重复开启这些基础复述；学习提问转向新的动力学工况、控制律推导、状态耦合、数值结果解释和实际异常定位。
- 本轮构建后已有本人提供的 86/86 GTest 通过结果；未收到需要本人分析的首个编译错误，不编造错误或故意制造错误来补验收。本轮仅统一整理任务 C 周报，没有修改源码或重复运行已通过的测试。
- 当前进度：周二任务 A、B、C 已完成，来源及软件运行证据以前述任务记录为准；第 104 题本轮复习评级未提供，因此不将算法项或周二整日记为全部结束。下一主线入口为周三任务 A：在 `cpp/New_apps/apps/` 组织十三维仿真循环，随后用三个开环工况验证轨迹。实际有效投入与健康情况未提供，本次未提交 Git。

## 2026-10-19 追加：第 94、104 题复习评级与周一、周二收尾

本人明确指定本次复习评级如下，按本人评级原样记录；历史评级保留，本次作为新的复习记录，不由 Codex 自行升降级。

| 原任务日期 | 实际记录日 | 题号与内容 | 新题或复习 | 本人评级 |
|---|---|---|---|---|
| 10-05（周一） | 2026-10-19 | 94：二叉树的中序遍历 | 复习 | B |
| 10-06（周二） | 2026-10-19 | 104：二叉树的最大深度 | 复习 | B |

- 按本周计划，LeetCode 只收本人评级，不追加代码、用时或 AC 证明要求。
- 周一任务 A、B、C 及第 94 题复习已完成；周二任务 A、B、C 及第 104 题复习已完成。各项 I/H/G 来源、本人理解证据及测试范围仍以前述记录为准。
- 本人提醒每天可能包含 LeetCode 小任务，不能漏掉。后续每天收尾同时核对 A/B/C 与当天算法任务；未完成项明确保留，再确定下一天入口。周报继续在完整任务完成后统一整理。
- 下一主线入口为周三任务 A：组织十三维仿真循环；周三另有第 226 题“翻转二叉树”新题，执行时一并核对。本轮仅更新周报，未修改源码或运行测试，未提交 Git。

## 2026-10-20 追加：周三任务 A 十三维循环实现与运行核对完成

- 本节在整个任务 A 完成后统一整理。2026-10-20 收到本人提供的运行输出；此前的实现、讲解和静态核对在前序会话中完成，不把接收输出的日期推定为全部代码的编写日期。
- 本人根据 Codex 分步给出的示例，在 `cpp/New_apps/apps/rigid_body_demo.cpp` 写入整数步循环：以 `step * dtS` 计算当前时间，调用 `rk4Step(dynamicsCallback, timeS, state, dtS)`，在完整步后记录原始四元数范数误差，回写完整十三维状态，仅归一化 `state.segment<4>(6)`，再按值保存步末样本，最后返回样本容器。本人按提示写入和衔接记 H；示例代码与具体写法本身来源 G，不据此记录为独立编写 I。
- 回调学习与命名：本人追问完整函数调用链、lambda 与 `std::bind` 的关系，并指出积分器通过统一调用形式使用不同模型。Codex 区分 `DerivativeFunction` 类型、回调对象和导数结果，给出 lambda/`std::bind` 对照，讲解来源 G。实际代码保留 lambda，按值保存本次开环工况的固定参数和输入。
- 应本人要求，Codex 此前在 19 个 C++ 文件中统一了模糊命名：通用回调变量改为 `dynamicsCallback`，通用导数结果改为 `stateDerivative`；具体动力学函数名、`k1`—`k4`、`quaternionDerivative` 等明确名称保留。这项修改记 G；当时静态核对确认仅有 119 处获准的标识符替换及相关注释/空白调整，没有改变计算公式或捕获方式。历史周报中的旧变量名保留为当时记录。
- Codex 负责结构体与容器准备、初态与步长检查、有限时长及样本容量检查、异常四元数范数保护、归一化后有限性检查、三个工况初始化、样本与时间网格检查、运行入口及 CMake/CTest 接入，均记 G。没有用外围自动检查替代本人的独立能力证据。

### 本人提供的运行结果

此前按本人偏好给出 CMake 插件配置、构建和运行指导；本人本次提供以下输出，未附完整配置/构建日志：

```text
[PASS] free_fall steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=0 max_q_norm_error=0
[PASS] level_hover steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=0 max_q_norm_error=0
[PASS] constant_roll_thrust steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=2.22044604925e-16 max_q_norm_error=1.11022302463e-16
Loop checks passed for 3 cases; analytical trajectory validation is pending.
```

- 三个工况均为 200 次积分、201 个样本，终点为 2 s。结合当前 `checkLoopSamples` 的实现，本次通过项包括：初态快照、样本数、完整时间网格及其递增性、十三维保存状态的有限性、原始范数误差的有效性、完整步后四元数单位范数检查。
- 持续滚转工况的最大归一化前范数误差为 `2.22044604925e-16`，最大归一化后误差为 `1.11022302463e-16`；后者满足本周 `1e-12` 的范数误差要求。这些是四元数范数误差，不是姿态角、位置或速度轨迹误差。

### 核对范围与接续点

- Codex 只读核对当前 `build/windows-mingw-gcc-debug/rigid_body_demo.exe` 及对应对象文件均存在，生成的 `CTestTestfile.cmake` 已注册 `rigid_body_demo.loop_validation`。这支持新目标已经接入并产生构建产物；Codex 本轮没有重新编译或执行程序。
- 本轮运行证据为本人提供的三个循环检查通过输出，不是 Codex 独立重跑，不是本轮 GTest 或项目全量 CTest 结果。测试注册也不等于该 CTest 已实际执行；未据此沿用此前的 86/86 或更早的 133/133 作为本轮回归结果，未补写警告统计。
- 当前演示尚未接入解析轨迹比较。四元数范数正确不保证其方向正确，也不能据此宣称平动/旋转耦合的轨迹精度通过。自由落体、水平平衡与持续滚转的解析验收分别保留到任务 B、C。
- 当前进度：周三任务 A 的最小十三维循环实现与本次运行核对完成，来源 H/G 混合，不记为全部独立掌握。下一小步为周三任务 B：先明确自由落体与水平平衡的解析参考，再由 Codex 接入全轨迹误差检查并按 CMake 插件流程核对实际结果。
- 周三第 226 题“翻转二叉树”本人评级尚未提供，算法项仍待完成；不将周三整日记为结束。实际有效投入与健康情况未提供。
- 核对时 Git 为 `main...origin/main [ahead 7]`，最近提交为 `c7620f1`；本周已有未提交源码及 CMake 修改，新 demo 仍未跟踪。保留所有现有改动，本轮只追加周报，未提交 Git。

## 2026-10-20 追加：周三任务 B 自由落体与水平平衡全轨迹验收完成

本节在任务 B 的解析参考、检查接入和本人提供的运行结果全部齐备后统一追加，不逐次记录微步骤；此前任务 A 的历史记录保留。

### 解析参考与来源

- 自由落体：本人在给定恒定重力、零初值后，正确写出 `vd=vd0+vd't` 及位置对速度积分的关系，提示后回答记 H。本人随后明确要求 Codex 直接给出完整推导和结果；Codex 从 $\dot v_d=g$ 积分得到 $v_d(t)=v_d(0)+gt$、$p_d(t)=p_d(0)+v_d(0)t+\tfrac12gt^2$，该具体推导与数值来源 G，不据此记录为本人独立完成整套推导。
- 当前自由落体零初值参考为 $p_N(t)=[0,0,\tfrac12gt^2]^{\mathsf T}$、$v_N(t)=[0,0,gt]^{\mathsf T}$，其中 $g=9.80665\,\mathrm{m/s^2}$。两秒末 $p_d=19.6133\,\mathrm m$、$v_d=19.6133\,\mathrm{m/s}$；两者均为 Down 正方向，数值相同不代表单位或物理量相同。
- 水平平衡：单位姿态、零角速度、零力矩、$T=mg=14.709975\,\mathrm N$。在 Codex 已给出全程零平动加速度的提示后，本人正确回答 $v_N(t)$、$p_N(t)$ 均为三维零向量，记 H。两个工况的旋转参考均为 $q_{NB}=[1,0,0,0]$、$\omega_B=0$；完整参考整理来源 G。

### 自动检查接入

- Codex 在 `cpp/New_apps/apps/rigid_body_demo.cpp` 增加 `TrajectoryCheckMetrics`、`checkTrajectoryTolerance` 和 `checkConstantAttitudeTrajectory`，均记 G。逐个检查从初态到终点的全部 201 个样本，解析参考不通过调用待检查的动力学函数生成。
- 全轨迹位置、速度误差分别取三维分量绝对误差的最大值，阈值为 $10^{-10}\,\mathrm m$、$10^{-10}\,\mathrm{m/s}$；四元数采用 $\min(\|q-q_{\mathrm{ref}}\|,\|q+q_{\mathrm{ref}}\|)$，阈值为 $10^{-8}$；角速度最大分量误差阈值为 $10^{-10}\,\mathrm{rad/s}$。误差非有限或超限时，报告工况、样本时间、指标和阈值，并通过异常使程序返回非零。
- 保留三个工况原有的循环与范数检查。自由落体、水平平衡输出 `validation=loop+analytical` 及轨迹误差和末状态；持续滚转明确输出 `validation=loop_only analytical_trajectory=pending`。入口改为 `runRigidBodyValidation`，根 CMake 中对应测试名由 `rigid_body_demo.loop_validation` 改为 `rigid_body_demo.validation`，输出和构建接入均记 G。
- 接入后 Codex 完整静态审阅修改后的 demo，执行 `git diff --check`，并单独检查仍未跟踪的 demo 无行末空白。上述静态检查完成时尚未编译或运行，未提前记为运行通过；动力学和 RK4 计算逻辑未在本任务中修改。

### 本人提供的运行结果

按本人偏好，通过 CMake 插件沿用 `windows-mingw-gcc-debug` 的配置、构建和运行流程。本人本次提供以下程序输出，未附完整配置、构建日志：

```text
[PASS] free_fall steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=0 max_q_norm_error=0 validation=loop+analytical max_position_error_m=2.13162820728e-14 max_velocity_error_mps=3.90798504668e-14 max_q_error_sign_invariant=0 max_angular_rate_error_radps=0 p_d_end_m=19.6133 v_d_end_mps=19.6133
[PASS] level_hover steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=0 max_q_norm_error=0 validation=loop+analytical max_position_error_m=0 max_velocity_error_mps=0 max_q_error_sign_invariant=0 max_angular_rate_error_radps=0 p_d_end_m=0 v_d_end_mps=0
[PASS] constant_roll_thrust steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=2.22044604925e-16 max_q_norm_error=1.11022302463e-16 validation=loop_only analytical_trajectory=pending
Loop checks passed for 3 cases; analytical trajectory checks passed for free_fall and level_hover.
Constant-roll analytical trajectory validation is pending.
```

- 自由落体的位置、速度全轨迹最大分量误差分别为 `2.13162820728e-14 m`、`3.90798504668e-14 m/s`，均小于各自的 `1e-10` 阈值；两秒末状态与解析参考一致到当前显示精度。水平平衡对应误差均输出为零；两个工况的符号不敏感四元数误差、角速度误差也均输出为零。结合当前逐点检查代码，记录自由落体、水平平衡的全轨迹解析验收通过，旧平动结论在本组十三维联合仿真中保持成立。
- 本轮未出现需要定位的失败，不编造异常诊断证据。通过结果针对本组理想短时工况，不等于扰动恢复、完整模型覆盖或真实飞行精度验证。

### 核对范围与接续点

- Codex 只读核对当前 `rigid_body_demo.exe` 及对应对象文件已更新，生成的 `CTestTestfile.cmake` 已注册 `rigid_body_demo.validation`。本轮没有由 Codex 重新配置、编译或执行程序；运行证据归属于本人提供的上述输出，测试注册不等于该 CTest 已执行。
- `Testing/Temporary/LastTest.log` 仍为 2026-10-17 的历史记录，本轮未收到全量 CTest 或 GTest 运行结果，不沿用此前 86/86、133/133 作为本次回归证据，也不补写构建警告统计。
- 当前进度：周三任务 A、B 已完成，任务 B 来源为 H/G 混合；持续滚转仍只通过循环检查，其解析轨迹验收保留到任务 C。下一小步为从 $a_e(t)=g\sin(\Omega t)$、$v_e(0)=0$ 开始推导 East 速度参考，其中 $\Omega=0.5\,\mathrm{rad/s}$。
- 周三 LeetCode 226 本人评级仍未提供，不将周三整日记为结束。实际有效投入与健康情况未提供。Git 仍为 `main...origin/main [ahead 7]`、最近提交 `c7620f1`；已有未提交修改和未跟踪 demo 全部保留，本轮未提交 Git。

## 2026-10-21 追加：周三任务 C 持续滚转全轨迹解析验收完成

本节在任务 C 的解析参考、检查接入与本人提供的实际结果齐备后统一追加。解析讲解在前序对话中进行，本次于 2026-10-21 收到运行输出，不据此推定全部理论与实现环节均发生在本日。

### 解析学习与来源

- 对 $a_e(t)=g\sin(\Omega t)$ 的积分，本人最初写成 `gΩcos(Ωt)`。Codex 指出该式是加速度的时间导数，并给出反向求导提示；本人随后说明自己把积分算错，表示会计算并要求直接给出答案。具体积分推导、初值处理和数值由 Codex 给出，记 G；不因一次笔误推断本人不具备积分能力，也不补写纠正后独立完成推导的证据。
- East 位置、Down 速度与位置的常规积分由 Codex 直接整理，均记 G。本次全部参考仍针对单位初始姿态、零初始位置与线速度、$T=mg$、零力矩和恒定 $\Omega=0.5\,\mathrm{rad/s}$ 的纯主轴滚转：

| 状态量 | 全轨迹解析参考 |
|---|---|
| East 速度 | $v_e(t)=\dfrac{g}{\Omega}[1-\cos(\Omega t)]$ |
| East 位置 | $p_e(t)=\dfrac{gt}{\Omega}-\dfrac{g\sin(\Omega t)}{\Omega^2}$ |
| Down 速度 | $v_d(t)=g[t-\sin(\Omega t)/\Omega]$ |
| Down 位置 | $p_d(t)=g[t^2/2+(\cos(\Omega t)-1)/\Omega^2]$ |
| 四元数 | $q_{NB}(t)=[\cos(\Omega t/2),\sin(\Omega t/2),0,0]$ |
| 机体系角速度 | $\omega_B(t)=[\Omega,0,0]^{\mathsf T}$ |

- North 位置与速度保持零。Codex 说明 Down 正方向表示向下，固定推力 $mg$ 在滚转后向上分量不足，故不能保持高度；这些整理与解释来源 G，沿用此前本人关于推力倾斜的 H 预测，不将其改写为新的独立解释证据。
- 本人进一步提出：若角速度随积分时间变化，是否直接写入积分即可。Codex 说明（G）：纯滚转时先求累计转角 $\phi(t)=\phi(0)+\int_0^t\omega_x(s)\,\mathrm ds$，再用 $a_e=g\sin\phi$ 积分速度与位置；不能用 $\omega_x(t)t$ 代替一般的累计转角。以 $\omega_x(t)=\alpha t$、零初始转角为例，转角为 $\alpha t^2/2$。当前固定主惯量、零力矩的纯主轴工况保持恒定角速度；一般三轴运动仍需四元数方程。本人随后表示“好的”，记录为理解自述；本次没有新增变角速度工况。

### 自动检查接入与静态核对

- Codex 将 demo 中的 `checkConstantAttitudeTrajectory` 扩展为 `checkOpenLoopTrajectory`，为持续滚转加入上述完整十三维解析参考，并复用已有逐样本比较和异常报告，记 G。参考角速度固定为工况约定的 `0.5 rad/s`，不从待检查的数值轨迹反推解析转角。
- 持续滚转全部 201 个样本的位置、速度最大分量误差阈值分别为 $10^{-8}\,\mathrm m$、$10^{-8}\,\mathrm{m/s}$；符号不敏感四元数误差阈值为 $10^{-8}$，角速度最大分量误差阈值为 $10^{-10}\,\mathrm{rad/s}$。自由落体和水平平衡继续使用此前更严格的平动阈值，三个工况均保留循环、有限性和四元数范数检查。
- Codex 统一三个工况的 `validation=loop+analytical` 输出，增加 East/Down 末状态，以及持续滚转的末滚转角、末滚转角速度；更新 CMake 注释，仍使用 `rigid_body_demo.validation`，均记 G。动力学、lambda 回调及 RK4 循环在本任务中保持既有实现。接入后完成静态审阅、`git diff --check` 和未跟踪 demo 的行末空白检查，未提前宣称编译或运行通过。

### 本人提供的实际运行结果

此前按本人偏好给出 CMake 插件构建、运行指导，沿用 `windows-mingw-gcc-debug`。本人本次提供以下完整程序输出，未附完整构建日志：

```text
[PASS] free_fall steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=0 max_q_norm_error=0 validation=loop+analytical max_position_error_m=2.13162820728e-14 max_velocity_error_mps=3.90798504668e-14 max_q_error_sign_invariant=0 max_angular_rate_error_radps=0 p_e_end_m=0 p_d_end_m=19.6133 v_e_end_mps=0 v_d_end_mps=19.6133
[PASS] level_hover steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=0 max_q_norm_error=0 validation=loop+analytical max_position_error_m=0 max_velocity_error_mps=0 max_q_error_sign_invariant=0 max_angular_rate_error_radps=0 p_e_end_m=0 p_d_end_m=0 v_e_end_mps=0 v_d_end_mps=0
[PASS] constant_roll_thrust steps=200 samples=201 t_end_s=2 max_raw_q_norm_error=2.22044604925e-16 max_q_norm_error=1.11022302463e-16 validation=loop+analytical max_position_error_m=7.07958136559e-11 max_velocity_error_mps=2.33626451518e-11 max_q_error_sign_invariant=1.62613159698e-13 max_angular_rate_error_radps=0 p_e_end_m=6.21855426741 p_d_end_m=1.58092243138 v_e_end_mps=9.01618878433 v_d_end_mps=3.10927713364 roll_angle_end_rad=1 omega_x_end_radps=0.5
Loop and analytical trajectory checks passed for 3 open-loop cases.
```

| 持续滚转全轨迹指标 | 本人提供的最大误差 | 验收阈值 | 结论 |
|---|---:|---:|---|
| 位置最大分量误差 | `7.07958136559e-11 m` | `1e-8 m` | 通过 |
| 速度最大分量误差 | `2.33626451518e-11 m/s` | `1e-8 m/s` | 通过 |
| 符号不敏感四元数误差 | `1.62613159698e-13` | `1e-8` | 通过 |
| 角速度最大分量误差 | `0 rad/s` | `1e-10 rad/s` | 通过 |

- 两秒末 East/Down 位置、速度与解析参考相符；末滚转角输出为 `1 rad`，末滚转角速度为 `0.5 rad/s`。最大归一化前、后四元数范数误差仍为 `2.22044604925e-16`、`1.11022302463e-16`，后者满足 `1e-12` 阈值。轨迹误差和范数误差分别验收，没有相互替代。
- 三个工况均为 200 次积分、201 个样本、终点 2 s。本次输出也包含自由落体与水平平衡的解析检查通过结果；这属于同一 demo 的三个工况运行结果，不是项目全量回归。

### 当前姿态依赖、证据范围与接续点

- Codex 只读核对：`rigidBodyDerivative` 每次从当前求值状态构造平动四元数，`pointMassDerivative` 据此旋转机体系推力，RK4 各阶段沿用该调用链。源码依赖与持续滚转全轨迹结果共同支持本组工况中的“当前姿态变化 → 推力方向变化 → 平动轨迹变化”连接正确；不只依据单独模块或四元数范数通过来判断。
- 若平动推力错误地始终使用初始单位姿态，在零初始平动状态、$T=mg$ 下会得到全程零位置与零速度，与本次非零解析参考明显不符并触发检查。这是解析反例及当前检查逻辑的结论；本轮未注入冻结姿态故障，没有编造故障运行或本人异常定位证据。
- 当前 `rigid_body_demo.exe` 及对象文件已更新，生成的 CTest 文件注册 `rigid_body_demo.validation`。以上由 Codex 只读核对；Codex 没有重新配置、编译或执行程序。本次运行结果明确归属于本人提供的输出，不据此推断本人独立实现了 G 部分。
- `Testing/Temporary/LastTest.log` 仍为 2026-10-17 的历史记录。本轮尚无 GTest 或全量 CTest 通过证据，未沿用旧测试数，也未补写构建警告统计；本次只完成理想模型与给定短时工况的软件验证。
- 当前进度：周三任务 A、B、C 主线均已完成；任务 C 的具体解析推导、检查代码和结果整理以 G 为主，个人理解自述与已有 H 证据分别保留。周三 LeetCode 226“翻转二叉树”本人评级仍未提供，下一小步先核对该算法项，不将周三整日记为结束，不追加代码、用时或 AC 证明要求。
- 原有未提交修改与未跟踪 demo 全部保留，Git 仍为 `main...origin/main [ahead 7]`，最近提交 `c7620f1`；本次仅追加周报，未提交 Git。实际有效投入与健康情况未提供。

## 2026-10-21 追加：第 226 题本人评级与周三收尾

| 原任务日期 | 实际记录日 | 题号与内容 | 新题或复习 | 本人评级 |
|---|---|---|---|---|
| 10-07（周三） | 2026-10-21 | 226：翻转二叉树 | 新题 | B |

- 本人明确提供本次评级 B，按原样记录，不由 Codex 升降级，不追加代码、用时或 AC 证明要求。
- 周三任务 A、B、C 及第 226 题均已完成，周三收尾完成。各项 I/H/G 来源、本人提供的运行输出、Codex 静态核对范围及本轮尚无全量 CTest 证据等边界，继续以前述记录为准。
- 下一接续点为周四任务 A：从单轴动力学 $J_x\dot\omega_x=M_x$ 出发，推导滚转角速度 P 反馈、误差变化与采样保持递推，不重做已完成的三个开环工况。
- 本次只追加学习记录，未修改源码或运行测试，未提交 Git；保留全部现有未提交工作。实际有效投入与健康情况未提供。
