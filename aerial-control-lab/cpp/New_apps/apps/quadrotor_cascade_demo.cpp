// 第十二周四环串级演示。阅读顺序为 main -> makeBodyRateCases
// -> runBodyRateCase（生成状态与控制样本）-> summarizeBodyRateCase（核对样本并输出摘要）。
// position_direction、hover_recovery、position_step、circle_ff_on/off、gust_recovery 启用全部四环。
// 其余工况分层检查速度、姿态或角速度环。
//
// NED 为世界系北、东、下，位置、速度、加速度都在 NED 中表达，负 Down 表示向上。
// FRD 为机体系前、右、下，角速度和力矩都在 FRD 中表达。qNb 将机体系向量转到 NED。
// 位置 P -> NED 速度参考 -> 速度 P -> NED 加速度请求 -> 加速度转换。
// 转换输出两份配套请求：qNbRef 进入姿态 P，先变成角速度参考，再由角速度 PI 变成力矩；
// totalThrustN 直接和力矩汇合，交给分配器。动力学用实际电机转速计算受力，推进到下一状态。
//
// 本文件的工况、记录、验收和外围接线主要为 Codex G。
// 姿态更新取余判断、控制调用实参和返回成员路径含本人在提示后的 H 回答。
// 既有循环与各段实现的详细 H/G 来源、本人插件运行证据见 week_plan/week12/week12_done.md。
// 原周三速度环配置与接线骨架为 G，80 步取余更新来自本人回答（H）。

#include "core/actuated_rigid_body_dynamics.hpp"
#include "core/cascade_control.hpp"
#include "core/integrators.hpp"
#include "core/roll_rate_p.hpp"
#include "core/rotation.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace aerial_control
{

  // 工况用度表达目标，Eigen 的轴角构造接收弧度，摘要再将转角转换成度。
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kDegreesToRadians = kPi / 180.0;
  constexpr double kRadiansToDegrees = 180.0 / kPi;

  // 原周四 C 的参考接口骨架（G）。三个向量来自同一轨迹、同一时刻，均用 NED 表达。
  // 这是轨迹自身的运动信息；位置误差和速度误差修正仍由后面的控制器计算。
  struct TrajectoryReference
  {
    Eigen::Vector3d positionNedM = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocityNedMps = Eigen::Vector3d::Zero();
    Eigen::Vector3d accelerationNedMps2 = Eigen::Vector3d::Zero();
  };

  // timeS 是从圆轨迹开始计的仿真时间，单位 s；返回同一时刻的位置、速度和加速度。
  // 本函数按本人明确委托完成（G）；runBodyRateCase 在圆轨迹的 80 ms 共用拍调用它。
  TrajectoryReference makeCircleTrajectoryReference(double timeS)
  {
    if (!std::isfinite(timeS) || timeS < 0.0)
    {
      throw std::invalid_argument("circle trajectory time must be finite and nonnegative");
    }

    // 参数来自原周四 C / 原周五圆轨迹工况：水平半径 1 m，周期 24 s，Down=-0.5 m。
    constexpr double radiusM = 1.0;
    constexpr double periodS = 24.0;
    constexpr double angularRateRadps = 2.0 * kPi / periodS;
    // 用时间参数确定相位，单位 rad；三组参考都在这一相位计算。
    const double phaseRad = angularRateRadps * timeS;
    const double cosPhase = std::cos(phaseRad);
    const double sinPhase = std::sin(phaseRad);
    const double tangentialSpeedMps = radiusM * angularRateRadps;
    const double centripetalAccelerationMps2 = radiusM * angularRateRadps * angularRateRadps;

    TrajectoryReference reference;
    // NED 位置，m。t=0 从圆心北侧出发；水平圆心为 North=East=0。
    reference.positionNedM = Eigen::Vector3d{
        radiusM * cosPhase,
        radiusM * sinPhase,
        -0.5};
    // 对位置求时间导数，m/s；t=0 的切向速度沿 East 正方向。
    reference.velocityNedMps = Eigen::Vector3d{
        -tangentialSpeedMps * sinPhase,
        tangentialSpeedMps * cosPhase,
        0.0};
    // 对速度再求时间导数，m/s^2；水平加速度指向圆心，Down 方向为零。
    // 这是轨迹自身的加速度，位置/速度误差修正由控制器另外计算。
    reference.accelerationNedMps2 = Eigen::Vector3d{
        -centripetalAccelerationMps2 * cosPhase,
        -centripetalAccelerationMps2 * sinPhase,
        0.0};
    return reference;
  }

  // 原周四 C 的对象端阵风参数骨架（G），来自计划的 East 外力工况。
  struct GustCaseParameters
  {
    double startTimeS = 5.0; // 激活区间包含起点，单位 s。
    double endTimeS = 6.0; // 激活区间不包含终点，单位 s。
    Eigen::Vector3d forceNedN{0.0, 0.9, 0.0}; // NED 外力，单位 N，沿 East 正方向。
  };

  // 原周四 C 的诊断选项接口（G），处理实现及对照工况留原周五 C。
  // 只改变 20 ms 拍内送入角速度 PI 的 FRD 测量，不改真实 state 或角速度参考。
  struct RateMeasurementDiagnostics
  {
    bool usePreviousControlSample = false; // 上一角速度控制拍的测量，当前额外延迟 20 ms。
    bool enableRollNoise = false; // 只在 FRD 滚转测量上叠加确定性噪声。
    bool enableLowPass = false; // 在测量输入处做一阶低通。
    double rollNoiseAmplitudeRadps = 0.05;
    double rollNoiseFrequencyHz = 12.5;
    double lowPassTimeConstantS = 0.040;
  };

  // 原周五 C 的状态与返回记录骨架（G），各向量均为 FRD 三轴角速度，rad/s。
  struct RateMeasurementState
  {
    bool initialized = false;
    Eigen::Vector3d previousRawRateRadps = Eigen::Vector3d::Zero(); // 上一控制拍的含噪原始测量。
    Eigen::Vector3d filteredRateRadps = Eigen::Vector3d::Zero(); // 上一控制拍的滤波输出。
  };

  struct RateMeasurementResult
  {
    Eigen::Vector3d rawRateRadps = Eigen::Vector3d::Zero(); // 当前真值加本拍噪声。
    Eigen::Vector3d selectedRateRadps = Eigen::Vector3d::Zero(); // 选择当前或上一控制拍测量。
    Eigen::Vector3d measuredRateRadps = Eigen::Vector3d::Zero(); // 最终准备送入 PI 的测量。
  };

  // 仅由 20 ms 角速度控制拍调用，状态由每个工况单独持有，不在 RK4 回调中更新。
  // 三段测量处理核心按本次明确委托由 Codex 完成（G）；此前概念判断保留 H。
  RateMeasurementResult processRateMeasurementForControlSample(
      const Eigen::Vector3d &actualRateRadps, double timeS, double controlPeriodS,
      const RateMeasurementDiagnostics &diagnostics, RateMeasurementState &measurementState)
  {
    if (!actualRateRadps.allFinite() || !std::isfinite(timeS) || timeS < 0.0 ||
        !std::isfinite(controlPeriodS) || controlPeriodS <= 0.0 ||
        !measurementState.previousRawRateRadps.allFinite() || !measurementState.filteredRateRadps.allFinite())
    {
      throw std::invalid_argument("rate measurement requires finite rates, time and a positive control period");
    }
    RateMeasurementResult result;
    result.rawRateRadps = actualRateRadps; // 复制真值；本函数不接收可写的真实 state。
    RateMeasurementState nextState = measurementState;

    if (diagnostics.enableRollNoise)
    {
      if (!std::isfinite(diagnostics.rollNoiseAmplitudeRadps) || diagnostics.rollNoiseAmplitudeRadps < 0.0 ||
          !std::isfinite(diagnostics.rollNoiseFrequencyHz) || diagnostics.rollNoiseFrequencyHz <= 0.0)
      {
        throw std::invalid_argument("roll noise requires a nonnegative amplitude and positive frequency");
      }
      const double phaseRad = 2.0 * kPi * diagnostics.rollNoiseFrequencyHz * timeS;
      if (!std::isfinite(phaseRad))
      {
        throw std::invalid_argument("roll noise phase must be finite");
      }
      // 原 TODO 27（G）：正弦噪声只叠加到局部滚转测量，不改真实 state。
      const double noiseRadps = diagnostics.rollNoiseAmplitudeRadps * std::sin(phaseRad);
      result.rawRateRadps(0) += noiseRadps;
    }

    if (!nextState.initialized)
    {
      // 第一拍用当前测量初始化历史，避免读取不存在的上一拍或凭空制造初始滤波误差。
      nextState.previousRawRateRadps = result.rawRateRadps;
      nextState.filteredRateRadps = result.rawRateRadps;
      nextState.initialized = true;
    }

    result.selectedRateRadps = result.rawRateRadps;
    if (diagnostics.usePreviousControlSample)
    {
      // 原 TODO 28（G）：先读旧值；下方公共语句随后保存本拍原始测量。
      result.selectedRateRadps = nextState.previousRawRateRadps;
    }
    // 按本人正确判断，选出旧值后才保存当前值；这份历史供下一控制拍读取。
    nextState.previousRawRateRadps = result.rawRateRadps;
    result.measuredRateRadps = result.selectedRateRadps;

    if (diagnostics.enableLowPass)
    {
      if (!std::isfinite(diagnostics.lowPassTimeConstantS) || diagnostics.lowPassTimeConstantS <= 0.0)
      {
        throw std::invalid_argument("measurement low-pass time constant must be positive and finite");
      }
      // 一阶模型后向欧拉离散：本周 dt=20 ms、tau=40 ms，filterWeight=1/3。
      const double filterWeight = controlPeriodS / (diagnostics.lowPassTimeConstantS + controlPeriodS);
      if (!std::isfinite(filterWeight) || filterWeight <= 0.0 || filterWeight > 1.0)
      {
        throw std::invalid_argument("measurement low-pass weight must be in (0,1]");
      }
      // 原 TODO 29（G）：上一输出加上本拍差值的 filterWeight 倍。
      result.measuredRateRadps = nextState.filteredRateRadps +
                                filterWeight * (result.selectedRateRadps - nextState.filteredRateRadps);
    }

    if (!result.rawRateRadps.allFinite() || !result.selectedRateRadps.allFinite() || !result.measuredRateRadps.allFinite())
    {
      throw std::runtime_error("processed rate measurement must remain finite");
    }
    nextState.filteredRateRadps = result.measuredRateRadps;
    measurementState = nextState;
    return result;
  }

  // 原周五 C 的固定诊断类别（G），用于选择相应指标与验收范围。
  enum class RateDiagnosticKind
  {
    None,
    Baseline,
    Gain,
    Delay,
    Noise
  };

  // 每个工况列出要启用的环、最外层的参考和模型参数。
  // caseDefinition 是该配置的只读引用。下文同名的局部控制器对象持有参数并执行 compute。
  struct BodyRateCase
  {
    std::string name; // --case 使用的名称，同时写入输出摘要。
    ActuatedRigidBodyParameters model; // 质量、惯量、电机滞后和旋翼分配参数。
    // 原周四 C 的对象端扰动开关（G）；仅 gust_recovery 启用，其他工况默认关闭。
    bool enableGust = false;
    GustCaseParameters gust;
    // 原周四 A 初态字段骨架（G）。由初态函数在控制循环开始前读取一次。
    // 默认零位置、零速度和单位姿态；带初始偏差的工况在下方显式赋值。
    Eigen::Vector3d initialPositionNedM = Eigen::Vector3d::Zero(); // NED，m。
    Eigen::Vector3d initialVelocityNedMps = Eigen::Vector3d::Zero(); // NED，m/s。
    Eigen::Quaterniond initialQNb = Eigen::Quaterniond::Identity(); // 实际初始 B->N 姿态。
    BodyRatePiParameters controller; // 三轴角速度 PI 的增益、力矩上限和积分设置。
    RateMeasurementDiagnostics rateMeasurement; // 默认全部关闭，公共 compute 接口保持不变。
    RateDiagnosticKind rateDiagnostic = RateDiagnosticKind::None;
    Eigen::Vector3d referenceAfterStepRadps = Eigen::Vector3d::Zero(); // 直接角速度工况的阶跃目标，FRD，rad/s。
    std::size_t referenceStartStep = 0U; // 阶跃时刻用积分步索引表示，由最外侧启用环在更新时读入。
    // 原周五 B 的撤回边界（G）；只用于直接角速度参考，默认保持到工况结束。
    std::size_t referenceEndStep = std::numeric_limits<std::size_t>::max(); // 不包含此步。
    std::size_t numIntegrationSteps = 0U; // 执行的完整 RK4 步数，状态样本数为它加一。
    double integrationStepS = 0.001; // 一次动力学积分推进的时间，单位 s。
    std::size_t controlEveryNSteps = 20U; // 内环每隔多少个积分步更新，默认 20 ms。
    bool compareWithLegacyRollP = false; // 在相同测量输入上核对旧滚转 P 的力矩请求。

    // 姿态环启用时生成角速度参考。只有单独检查角速度环时才直接使用上面的阶跃。
    bool enableAttitudeControl = false;
    AttitudePParameters attitudeController; // 姿态 P 的三轴增益和角速度参考上限。
    Eigen::Quaterniond qNbRefAfterStep = Eigen::Quaterniond::Identity(); // 姿态阶跃目标，目标机体系到 NED。
    std::size_t attitudeEveryNSteps = 40U; // 外环每隔多少个积分步更新，默认 40 ms。

    // 速度 P 每 80 ms 生成加速度请求，随后由 accelerationToAttitude 转换。
    // referenceVelocityAfterStepNedMps 供速度阶跃使用，位置工况的速度参考改由位置 P 生成。
    bool enableVelocityControl = false;
    VelocityPParameters velocityController;
    AccelerationAttitudeParameters accelerationAttitude; // 加速度与总倾角限值。
    Eigen::Vector3d referenceVelocityAfterStepNedMps = Eigen::Vector3d::Zero(); // 阶跃后的 NED 速度目标，m/s。
    Eigen::Vector3d accelerationFeedforwardNedMps2 = Eigen::Vector3d::Zero(); // 轨迹给定的加速度前馈，m/s^2。
    double yawRefRad = 0.0; // 期望机头航向，rad。
    std::size_t velocityEveryNSteps = 80U;

    // 位置 P 复用速度环的 80 ms 调度，同一拍先算位置，再算速度。
    // 速度前馈进入位置环的输出端，加速度前馈进入速度环的输出端。
    bool enablePositionControl = false;
    // 原周四 C 的工况开关（G）；仅圆轨迹工况启用，其他工况默认关闭。
    bool enableCircleTrajectory = false;
    // 原周四 C 的对照开关骨架（G）：只选择圆轨迹实际采用的加速度前馈。
    bool enableCircleAccelerationFeedforward = true;
    PositionPParameters positionController;
    Eigen::Vector3d referencePositionAfterStepNedM = Eigen::Vector3d::Zero(); // 阶跃后的位置目标，m。
    Eigen::Vector3d velocityFeedforwardNedMps = Eigen::Vector3d::Zero(); // 轨迹给定的速度，m/s。
    bool validateHoverRecovery = false; // 悬停采用峰值及末 2 s 门槛。
    bool validatePositionStep = false; // 位置阶跃在方向检查外，验收末 2 s 的位置和实际速度。
    bool validateGustRecovery = false; // 定点阵风采用峰值及撤去后的持续恢复时间门槛。
    bool validateAntiWindup = false; // 原周五 B 的专用摘要与验收开关。
  };

  // 跨积分步保存各层最近一次的结果。控制拍到期时只覆盖对应成员，其他成员继续保持。
  // referenceVelocityNedMps 连接位置环和速度环，qNbRef 连接加速度转换和姿态环，
  // referenceRateRadps 连接姿态环和角速度环。跟踪这些赋值可以看到参考从哪里来、被谁读取。
  struct HeldBodyRateControl
  {
    Eigen::Vector3d referenceRateRadps = Eigen::Vector3d::Zero(); // 当前保持的 FRD 三轴角速度参考，rad/s。
    BodyRateMomentCommand command; // 内环误差，以及原始、限幅后的力矩请求。
    RateMeasurementResult rateMeasurement; // 本拍 raw、selected、measured 三份测量快照。
    StaticAllocationResult allocation{}; // 最近一次分配的四桨命令、静态重构受力及可实现性。
    Eigen::Vector3d integralBeforeNm = Eigen::Vector3d::Zero(); // 本拍 compute 读取的累计积分力矩副本，N*m。
    Eigen::Vector3d integralAfterNm = Eigen::Vector3d::Zero(); // 本拍分配后更新得到的积分力矩副本，N*m。
    std::size_t numControlUpdates = 0U; // 截至本样本已经执行的角速度更新次数，包含第 0 步。
    Eigen::Quaterniond qNbRef = Eigen::Quaterniond::Identity(); // 速度拍或直接姿态工况写入的保持目标姿态。
    AttitudeRateCommand attitudeCommand; // 外环误差四元数，以及原始、限幅后的角速度参考。
    std::size_t numAttitudeControlUpdates = 0U; // 已执行的姿态更新次数，关闭外环时为零。
    Eigen::Vector3d referenceVelocityNedMps = Eigen::Vector3d::Zero(); // 当前保持的速度目标，m/s。
    VelocityAccelerationCommand velocityCommand; // 速度误差、比例加速度与加速度请求。
    AccelerationAttitudeCommand accelerationCommand; // 限幅后的加速度、目标姿态和总推力。
    double totalThrustN = 0.0; // 初始为 mg，速度拍将写入转换结果，供分配器读取。
    std::size_t numVelocityControlUpdates = 0U; // 位置环开启时也表示位置和速度的共用拍次数。
  };

  // 样本按值保存同一时刻的整步状态和保持量。控制更新已写入 control，
  // 动力学尚未响应这些新命令，所以 state 仍是本积分步的起点。
  // state 从 0 起算。0-2 为 NED 位置（m），3-5 为 NED 速度（m/s），6-9 为 qNb（wxyz）。
  // 10-12 为 FRD 角速度（rad/s），13-16 为四个电机的实际转速（rad/s）。
  struct BodyRateSample
  {
    double timeS; // 当前样本的仿真时间，单位 s。
    StateVector state; // 本时刻完整的十七维真实状态，四元数已完成整步归一化。
    HeldBodyRateControl control; // 本时刻完成控制更新后的保持记录。
    bool controlUpdated; // 当前时刻是否执行了内环更新，供摘要核对调度。
    double rawQuaternionNormError; // 推进到本时刻时，归一化前的 |norm(q)-1|；初态读取自身范数。
    bool attitudeUpdated; // 当前时刻是否执行了姿态更新，终点样本为 false。
    bool velocityUpdated; // 当前时刻是否执行了速度更新。位置工况中这也是位置环的更新标记。
  };

  // 各工况共用同一套教学模型，便于对照控制结构和参考输入的变化。
  ActuatedRigidBodyParameters makeBodyRateModelParameters()
  {
    // 质量 1.5 kg，机体系三个主惯量为 [0.04,0.03,0.04] kg*m^2。
    const RigidBodyParameters rigidBody{PointMassParameters{1.5}, RotationalParameters{Eigen::Vector3d{0.04, 0.03, 0.04}}};
    // 四个电机采用相同的一阶转速响应，时间常数为 0.05 s。
    const MotorLagParameters motor{0.05};
    // 参数依次为臂长 L=0.2 m、推力系数 k_F=1e-5 N/(rad/s)^2、
    // 反扭矩系数 k_Q=2e-7 N*m/(rad/s)^2、命令转速上限 1000 rad/s。
    // 固定 X 构型和旋翼编号沿用执行器模块，分配与实际受力映射使用同一组参数。
    const QuadrotorActuatorParameters actuator{0.2, 1e-5, 2e-7, 1000.0};
    return ActuatedRigidBodyParameters{rigidBody, motor, actuator};
  }

  StateVector makeBodyRateInitialState(const BodyRateCase &caseDefinition)
  {
    // G：模型参数仍来自同一个工况，新增初始条件也由该工况提供。
    const ActuatedRigidBodyParameters &parameters = caseDefinition.model;
    // 水平悬停时四个电机转速相同，由 4*k_F*Omega_h^2=mg 求悬停实际转速。
    const double hoverThrustN = parameters.rigidBody.translation.massKg * kStandardGravityMps2;
    const double hoverRotorSpeedRadps = std::sqrt(hoverThrustN / (4.0 * parameters.actuator.thrustCoefficientNPerRadpsSquared));
    // 先清零十七维状态，再写入本工况的位置和速度；初始角速度保持为零。
    // 姿态读取工况指定的 initialQNb；四个实际桨速取悬停值。
    StateVector state = StateVector::Zero(17);
    // 原 TODO 22：起始索引 0、3 由本人正确给出（H），两句赋值按本次委托由 Codex 写入（G）。
    state.segment<3>(0) = caseDefinition.initialPositionNedM; // NED 位置，m。
    state.segment<3>(3) = caseDefinition.initialVelocityNedMps; // NED 速度，m/s。
    // 初始姿态归一化及 wxyz 写入按本次明确委托由 Codex 完成（G）。
    const Eigen::Quaterniond q0 = normalizeQuaternion(caseDefinition.initialQNb);
    state.segment<4>(6) = Eigen::Vector4d{q0.w(), q0.x(), q0.y(), q0.z()};
    state.tail<4>().setConstant(hoverRotorSpeedRadps);
    return state;
  }

  // 原周四 A 悬停恢复配置（G），摘要按峰值及末 2 s 门槛验收。
  // 初始偏差在第 0 步就存在，四环从第 0 步开始将飞机引回原点。
  BodyRateCase makeHoverRecoveryCase()
  {
    BodyRateCase hoverRecovery;
    hoverRecovery.name = "hover_recovery";
    hoverRecovery.model = makeBodyRateModelParameters();
    hoverRecovery.enableAttitudeControl = true;
    hoverRecovery.enableVelocityControl = true;
    hoverRecovery.enablePositionControl = true;
    hoverRecovery.validateHoverRecovery = true;
    hoverRecovery.referenceStartStep = 0U;
    hoverRecovery.numIntegrationSteps = 30000U; // 1 ms 积分，运行 30 s。
    hoverRecovery.initialPositionNedM = Eigen::Vector3d{0.20, -0.15, -0.10};
    hoverRecovery.initialVelocityNedMps = Eigen::Vector3d{0.05, 0.0, 0.0};
    hoverRecovery.referencePositionAfterStepNedM.setZero();
    hoverRecovery.velocityFeedforwardNedMps.setZero();
    hoverRecovery.accelerationFeedforwardNedMps2.setZero();
    hoverRecovery.yawRefRad = 0.0; // 全程参考航向为零，单位 rad。

    // 这些欧拉角描述实际初始姿态。先把度转为 rad，供轴角构造函数读取。
    const double initialRollRad = 4.0 * kDegreesToRadians;
    const double initialPitchRad = -3.0 * kDegreesToRadians;
    const double initialYawRad = 0.0 * kDegreesToRadians;
    // ZYX 顺序由本人正确给出（H）；轴角 API 和赋值表达式由 Codex 提供（G）。
    hoverRecovery.initialQNb =
        Eigen::AngleAxisd(initialYawRad, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(initialPitchRad, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(initialRollRad, Eigen::Vector3d::UnitX());

    // makeBodyRateInitialState 将读取这些初态，角速度为零，实际桨速沿用悬停值。
    return hoverRecovery;
  }

  // 原周四 B 的位置阶跃配置（G），由摘要验收方向及末 2 s 的收敛。
  // 该工况从标准悬停初态开始，位置参考在 2 s 切换，四环及增益沿用既有设置。
  BodyRateCase makePositionStepCase()
  {
    BodyRateCase positionStep;
    positionStep.name = "position_step";
    positionStep.model = makeBodyRateModelParameters();
    positionStep.enableAttitudeControl = true;
    positionStep.enableVelocityControl = true;
    positionStep.enablePositionControl = true;
    positionStep.validatePositionStep = true;
    positionStep.referenceStartStep = 2000U; // 2 s，和 80 ms 外层更新拍对齐。
    positionStep.numIntegrationSteps = 20000U; // 1 ms 积分，共 20 s。
    positionStep.referencePositionAfterStepNedM = Eigen::Vector3d{1.0, -0.6, -0.5};
    positionStep.initialPositionNedM.setZero();
    positionStep.initialVelocityNedMps.setZero();
    positionStep.initialQNb = Eigen::Quaterniond::Identity();
    positionStep.velocityFeedforwardNedMps.setZero();
    positionStep.accelerationFeedforwardNedMps2.setZero();
    positionStep.yawRefRad = 0.0;
    return positionStep;
  }

  // 原周四 C 的圆轨迹工况配置（G）。按参数生成前馈开/关两组，其余配置一致。
  BodyRateCase makeCircleTrajectoryCase(bool enableAccelerationFeedforward)
  {
    BodyRateCase circle;
    circle.name = enableAccelerationFeedforward ? "circle_ff_on" : "circle_ff_off";
    circle.model = makeBodyRateModelParameters();
    circle.enableAttitudeControl = true;
    circle.enableVelocityControl = true;
    circle.enablePositionControl = true;
    circle.enableCircleTrajectory = true;
    circle.enableCircleAccelerationFeedforward = enableAccelerationFeedforward;
    circle.referenceStartStep = 0U;
    circle.numIntegrationSteps = 48000U; // 1 ms 积分，运行 48 s，即两个 24 s 周期。
    circle.yawRefRad = 0.0;

    // 同一参考函数在 t=0 给出起点位置和对应切向速度，避免两处另写公式产生不一致。
    const TrajectoryReference initialReference = makeCircleTrajectoryReference(0.0);
    circle.initialPositionNedM = initialReference.positionNedM;
    circle.initialVelocityNedMps = initialReference.velocityNedMps;
    // 初始姿态沿用水平、零航向；实际桨速仍由 makeBodyRateInitialState 设为悬停值。
    // p/v 初始匹配只使对应反馈修正为零，向心加速度前馈仍需由姿态和推力逐步实现。
    return circle;
  }

  // 原周四 C 的定点阵风工况（G），验收对象偏移及撤去后的持续恢复。
  BodyRateCase makeGustRecoveryCase()
  {
    BodyRateCase gustRecovery;
    gustRecovery.name = "gust_recovery";
    gustRecovery.model = makeBodyRateModelParameters();
    gustRecovery.enableAttitudeControl = true;
    gustRecovery.enableVelocityControl = true;
    gustRecovery.enablePositionControl = true;
    gustRecovery.enableGust = true;
    gustRecovery.validateGustRecovery = true;
    gustRecovery.referenceStartStep = 0U;
    gustRecovery.numIntegrationSteps = 24000U; // 1 ms 积分，共 24 s。
    gustRecovery.referencePositionAfterStepNedM.setZero();
    gustRecovery.velocityFeedforwardNedMps.setZero();
    gustRecovery.accelerationFeedforwardNedMps2.setZero();
    gustRecovery.yawRefRad = 0.0;
    // 初态沿用零位置/速度、水平零航向、零角速度及悬停实际桨速。
    // gust 参数沿用 [5,6) s 的 East 0.9 N 外力；只在对象端回调生效。
    return gustRecovery;
  }

  // 原周五 B 的共用参数工厂（G），两组只切换冻结开关，名称用于区分输出。
  // --case anti_windup_comparison 只运行这两组，并复用返回的统计进行比较。
  BodyRateCase makeAntiWindupCase(bool enableAntiWindup)
  {
    BodyRateCase antiWindup;
    antiWindup.name = enableAntiWindup ? "anti_windup_on" : "anti_windup_off";
    antiWindup.model = makeBodyRateModelParameters();
    // 仅本反例降低转速上限；初始实际桨速仍由同一初态函数取悬停值。
    antiWindup.model.actuator.maxRotorSpeedRadps = 610.0;
    antiWindup.controller.maxAbsMomentNm(2) = 0.035; // 偏航请求的对称上限，N*m。
    antiWindup.controller.enableAntiWindup = enableAntiWindup;
    antiWindup.validateAntiWindup = true;
    // Kp、Ki 及各轴 +/-0.5 N*m 的积分保护界沿用默认，两组保持相同。
    // 只启用三轴角速度 PI，总推力沿用 runBodyRateCase 的固定 mg。
    antiWindup.enableAttitudeControl = false;
    antiWindup.enableVelocityControl = false;
    antiWindup.enablePositionControl = false;
    antiWindup.referenceAfterStepRadps = Eigen::Vector3d{0.0, 0.0, 1.8};
    antiWindup.referenceStartStep = 400U; // 0.4 s 开始，包含此步。
    antiWindup.referenceEndStep = 2400U; // 2.4 s 撤回，不包含此步。
    antiWindup.numIntegrationSteps = 8000U; // 1 ms 积分，共 8 s。
    // 初态为零角速度、水平零航向及悬停实际桨速，控制周期仍为 20 ms。
    return antiWindup;
  }

  // 原周五 C 的配置准备（G）。抽取既有三轴阶跃配置，作为单因素对照的共同基线。
  BodyRateCase makeBodyRateStepCase()
  {
    BodyRateCase bodyRateStep;
    bodyRateStep.name = "body_rate_step";
    bodyRateStep.rateDiagnostic = RateDiagnosticKind::Baseline;
    bodyRateStep.model = makeBodyRateModelParameters();
    bodyRateStep.referenceAfterStepRadps = Eigen::Vector3d{0.18, -0.14, 0.10};
    bodyRateStep.referenceStartStep = 1000U;
    bodyRateStep.numIntegrationSteps = 4000U;
    return bodyRateStep;
  }

  // 原周五 C 单因素变体，沿用同一基线的模型、初态和调度（G）。
  BodyRateCase makeBodyRateGainCase()
  {
    BodyRateCase gainCase = makeBodyRateStepCase();
    gainCase.name = "body_rate_gain_1p5";
    gainCase.rateDiagnostic = RateDiagnosticKind::Gain;
    gainCase.controller.kpNmPerRadps *= 1.5; // 只直接改变 P 增益，Ki 及限值沿用基线。
    return gainCase;
  }

  BodyRateCase makeBodyRateDelayCase()
  {
    BodyRateCase delayCase = makeBodyRateStepCase();
    delayCase.name = "body_rate_delay_20ms";
    delayCase.rateDiagnostic = RateDiagnosticKind::Delay;
    delayCase.rateMeasurement.usePreviousControlSample = true;
    return delayCase;
  }

  BodyRateCase makeRollNoiseCase(bool enableLowPass)
  {
    BodyRateCase noiseCase = makeBodyRateStepCase();
    noiseCase.name = enableLowPass ? "roll_noise_lpf_40ms" : "roll_noise_raw";
    noiseCase.rateDiagnostic = RateDiagnosticKind::Noise;
    noiseCase.referenceAfterStepRadps.setZero(); // 零角速度参考，两组都从第 0 步开始。
    noiseCase.referenceStartStep = 0U;
    noiseCase.rateMeasurement.enableRollNoise = true;
    noiseCase.rateMeasurement.enableLowPass = enableLowPass;
    // 噪声幅值 0.05 rad/s、频率 12.5 Hz；低通时间常数 40 ms，沿用诊断参数。
    // 两组均运行 4 s，后续比较末 2 s 的力矩请求与真实滚转角速度 RMS。
    return noiseCase;
  }

  std::vector<BodyRateCase> makeBodyRateCases()
  {
    // 旧 P 请求兼容性工况。令 Ki=0，只对滚转轴保留原 Kp=0.08 和 0.1 N*m 上限。
    // 目标从第 0 步起为 0.5 rad/s，运行 2 s。
    // 摘要将同一采样状态输入旧控制器，比较原始和限幅后的请求。
    BodyRateCase compatibility;
    compatibility.name = "rate_p_compatibility";
    compatibility.model = makeBodyRateModelParameters();
    compatibility.controller.kpNmPerRadps = Eigen::Vector3d{0.08, 0.0, 0.0};
    compatibility.controller.kiNmPerRad.setZero();
    compatibility.controller.maxAbsMomentNm.setConstant(0.1);
    compatibility.referenceAfterStepRadps = Eigen::Vector3d{0.5, 0.0, 0.0};
    compatibility.referenceStartStep = 0U;
    compatibility.numIntegrationSteps = 2000U;
    compatibility.compareWithLegacyRollP = true;

    // 三轴 PI 工况。沿用 BodyRatePiParameters 的默认增益，在 1 s 给混合阶跃，
    // 运行 4 s，末 1 s 按每个轴的绝对角速度误差验收。
    BodyRateCase mixedStep = makeBodyRateStepCase();

    // 姿态串级工况。参考在 1 s 切换，仿真运行 10 s。
    // 目标采用项目的 ZYX 约定，q_NB 对应 Rz(yaw)*Ry(pitch)*Rx(roll)。
    // 人工给定的度数先转成弧度，供 Eigen::AngleAxisd 构造目标四元数。
    // 内环仍使用默认 PI 参数，姿态外环每 40 ms 生成一次限幅后的角速度参考。
    BodyRateCase attitudeStep;
    attitudeStep.name = "attitude_step";
    attitudeStep.model = makeBodyRateModelParameters();
    attitudeStep.enableAttitudeControl = true;
    attitudeStep.referenceStartStep = 1000U;
    attitudeStep.numIntegrationSteps = 10000U;
    const double rollRad = 8.0 * kDegreesToRadians;
    const double pitchRad = -6.0 * kDegreesToRadians;
    const double yawRad = 10.0 * kDegreesToRadians;
    attitudeStep.qNbRefAfterStep =
        Eigen::AngleAxisd(yawRad, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(pitchRad, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(rollRad, Eigen::Vector3d::UnitX());

    // 原周三 B 速度阶跃。位置环关闭，2 s 切换 NED 速度目标，运行 10 s。
    // 每 80 ms 计算加速度、目标姿态与总推力，参考航向固定为零，加速度前馈为零。
    BodyRateCase velocityStep;
    velocityStep.name = "velocity_step";
    velocityStep.model = makeBodyRateModelParameters();
    velocityStep.enableAttitudeControl = true;
    velocityStep.enableVelocityControl = true;
    velocityStep.referenceVelocityAfterStepNedMps = Eigen::Vector3d{0.4, -0.2, -0.15};
    velocityStep.referenceStartStep = 2000U;
    velocityStep.numIntegrationSteps = 10000U;
    velocityStep.velocityEveryNSteps = 80U;

    // 原周三 C 的四环方向检查。飞机先在原点悬停，0.4 s 给 [1,-0.6,-0.5] m，
    // 两种前馈均为零。首拍按零反馈估算，位置 P 给 [0.50,-0.30,-0.35] m/s，
    // 速度 P 据此给 [0.55,-0.33,-0.70] m/s^2。观察到 1.2 s，核对是否向北、向西、向上移动。
    BodyRateCase positionDirection;
    positionDirection.name = "position_direction";
    positionDirection.model = makeBodyRateModelParameters();
    positionDirection.enableAttitudeControl = true;
    positionDirection.enableVelocityControl = true;
    positionDirection.enablePositionControl = true;
    positionDirection.referencePositionAfterStepNedM = Eigen::Vector3d{1.0, -0.6, -0.5};
    positionDirection.referenceStartStep = 400U;
    positionDirection.numIntegrationSteps = 1200U;

    return {compatibility, mixedStep, attitudeStep, velocityStep, positionDirection,
            makeHoverRecoveryCase(), makePositionStepCase(),
            makeCircleTrajectoryCase(true), makeCircleTrajectoryCase(false), makeGustRecoveryCase(),
            makeAntiWindupCase(true), makeAntiWindupCase(false),
            makeBodyRateGainCase(), makeBodyRateDelayCase(),
            makeRollNoiseCase(false), makeRollNoiseCase(true)};
  }

  // 从控制循环复制当前状态与保持量。三个更新标记描述本拍动作，累计次数保存在 control 内。
  // rawQuaternionNormError 来自推进至本时刻的原始积分结果，随后再与归一化后的状态比较。
  BodyRateSample makeBodyRateSample(double timeS, const StateVector &state, const HeldBodyRateControl &control, bool controlUpdated, double rawQuaternionNormError, bool attitudeUpdated, bool velocityUpdated)
  {
    if (!std::isfinite(timeS) || state.size() != 17 || !state.allFinite() || !std::isfinite(rawQuaternionNormError) || rawQuaternionNormError < 0.0)
    {
      throw std::invalid_argument("body-rate sample requires finite time and a finite 17-state vector");
    }
    return BodyRateSample{timeS, state, control, controlUpdated, rawQuaternionNormError, attitudeUpdated, velocityUpdated};
  }

  // 原周四 C 的对象端外扰选择（G）。stepTimeS 是当前积分步起点，单位 s。
  Eigen::Vector3d gustAccelerationForStep(const BodyRateCase &caseDefinition, double stepTimeS)
  {
    if (!caseDefinition.enableGust)
    {
      return Eigen::Vector3d::Zero();
    }
    const GustCaseParameters &gust = caseDefinition.gust;
    const double massKg = caseDefinition.model.rigidBody.translation.massKg;
    if (!std::isfinite(stepTimeS) || stepTimeS < 0.0 ||
        !std::isfinite(gust.startTimeS) || !std::isfinite(gust.endTimeS) ||
        gust.startTimeS < 0.0 || gust.endTimeS <= gust.startTimeS ||
        !gust.forceNedN.allFinite() || !std::isfinite(massKg) || massKg <= 0.0)
    {
      throw std::invalid_argument("gust requires valid step time, force window and positive mass");
    }
    if (stepTimeS < gust.startTimeS || stepTimeS >= gust.endTimeS)
    {
      return Eigen::Vector3d::Zero();
    }
    // F/m：N 除以 kg 得到 m/s^2，外力与速度导数均用 NED 表达。
    const Eigen::Vector3d accelerationNedMps2 = gust.forceNedN / massKg;
    if (!accelerationNedMps2.allFinite())
    {
      throw std::invalid_argument("gust acceleration must be finite");
    }
    return accelerationNedMps2;
  }

  std::vector<BodyRateSample> runBodyRateCase(const BodyRateCase &caseDefinition)
  {
    if (caseDefinition.rateDiagnostic != RateDiagnosticKind::None &&
        (caseDefinition.enableAttitudeControl || caseDefinition.enableVelocityControl ||
         caseDefinition.enablePositionControl || caseDefinition.validateAntiWindup))
    {
      throw std::invalid_argument("rate diagnostics require rate-only control");
    }
    // 每轮以 state 作为 t 时刻的反馈，先执行到期的控制，再记录 t 样本，最后积分到 t+dt。
    // 四环同拍时顺序为位置 P -> 速度 P -> 加速度转换 -> 姿态 P -> 角速度 PI -> 分配。
    // 到期条件只决定本拍做哪些计算。每层计算完立即保存输出，同拍下游会读到新值。
    // 外环依赖下一层接收参考，因此开启位置环要求速度环，开启速度环要求姿态环。
    if (caseDefinition.enableVelocityControl &&
        (!caseDefinition.enableAttitudeControl || caseDefinition.velocityEveryNSteps == 0U))
    {
      throw std::invalid_argument("velocity control requires attitude control and a positive update interval");
    }
    if (caseDefinition.enablePositionControl && !caseDefinition.enableVelocityControl)
    {
      throw std::invalid_argument("position control requires velocity control");
    }
    if (caseDefinition.enableCircleTrajectory && !caseDefinition.enablePositionControl)
    {
      throw std::invalid_argument("circle trajectory requires position control");
    }
    // 每个工况重新构造整步状态、控制器及其积分状态。工况中的成员只保存参数。
    StateVector state = makeBodyRateInitialState(caseDefinition);
    BodyRatePiController controller(caseDefinition.controller);
    AttitudePController attitudeController(caseDefinition.attitudeController);
    VelocityPController velocityController(caseDefinition.velocityController);
    PositionPController positionController(caseDefinition.positionController);
    RateMeasurementState rateMeasurementState; // 每工况独立，仅在角速度控制拍更新。
    // PI 的积分增量按内环周期累计，默认 0.001 s*20=0.020 s。
    // RK4 的积分步长由 integrationStepS 单独提供。
    const double controlPeriodS =
        caseDefinition.integrationStepS *
        static_cast<double>(caseDefinition.controlEveryNSteps);

    // 初始总推力取 mg。角速度和姿态阶跃全程用这份大小，速度和位置工况由速度拍刷新。
    const double totalThrustN =
        caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;

    // 初始转速命令与悬停实际转速相等。之后 heldCommandRadps 每 20 ms 接收分配命令，
    // state 的最后四项则由一阶电机模型以 1 ms 积分推进，逐渐跟随命令。
    Eigen::Vector4d heldCommandRadps = state.tail<4>();
    // G：外扰只在一个 1 ms 积分步内保持，不属于控制器的前馈或 heldControl。
    Eigen::Vector3d heldGustAccelerationNedMps2 = Eigen::Vector3d::Zero();

    // 控制记录对象跨积分步存在，供内环读取上次外环生成的参考，并用于样本快照。
    HeldBodyRateControl heldControl;
    heldControl.totalThrustN = totalThrustN;

    // N 个积分步对应 N+1 个状态时刻，预留初态、各步状态和最终终点的存储。
    std::vector<BodyRateSample> samples;
    samples.reserve(caseDefinition.numIntegrationSteps + 1U);
    // 初态尚无前一次 RK4 结果，这一项先记录初态自身的四元数范数误差。
    double sampleRawQuaternionNormError =
        std::abs(state.segment<4>(6).norm() - 1.0);

    // rk4Step 每步调用回调四次。各阶段传入各自的 evaluationState，
    // 即使 k2 和 k3 位于同一中间时刻，试算状态也来自不同的阶段斜率。
    // 每次用本阶段的实际桨速求受力，用同一份保持命令求电机转速导数。
    // 回调只给出导数，控制器、分配器和角速度积分项只在外面的到期分支更新。
    const DerivativeFunction dynamicsCallback =
        [&caseDefinition, &heldCommandRadps, &heldGustAccelerationNedMps2](
            double evaluationTimeS, const StateVector &evaluationState) -> StateVector
    {
      StateVector derivative = actuatedRigidBodyDerivative(
          evaluationTimeS,
          evaluationState,
          heldCommandRadps,
          caseDefinition.model);
      if (caseDefinition.enableGust)
      {
        // 速度段导数的选择由本人正确给出（H）；本次对象端接线为 G。
        derivative.segment<3>(3) += heldGustAccelerationNedMps2;
      }
      return derivative;
    };

    // position_direction 在 0.400 s 执行全部四环，0.420 s 只更新角速度和分配，
    // 0.440 s 还运行姿态环以刷新角速度参考，0.480 s 才用新的位置和速度反馈重算外层。
    // 两次更新之间，上游参考保持；内环先读当前真值，再按工况生成测量输入。
    // 循环处理第 0 到 N-1 步，推进至第 N 个状态时刻后再单独记录终点。
    for (std::size_t step = 0U;
         step < caseDefinition.numIntegrationSteps;
         ++step)
    {
      // 由整数步索引构造时间，避免不断累加浮点时间带来的控制时刻漂移。
      // 默认每步 1 ms，因此 step=1000 对应 1 s。
      const double timeS =
          static_cast<double>(step) * caseDefinition.integrationStepS;
      // 按步起点选择 [5,6) s 的外扰；同一步 k1-k4 共用，避免开关边界跨阶段取值。
      heldGustAccelerationNedMps2 = gustAccelerationForStep(caseDefinition, timeS);
      // 内环每 20 步更新一次，step=0 也满足取余条件。
      const bool controlUpdated =
          step % caseDefinition.controlEveryNSteps == 0U;

      // 每 80 个积分步进入一次外层分支。位置环启用时复用此条件。
      // 80 步取余来自本人回答（H），字段、开关与接线外围为 G。
      const bool velocityUpdated =
          caseDefinition.enableVelocityControl &&
          step % caseDefinition.velocityEveryNSteps == 0U;
      if (velocityUpdated)
      {
        // G：先把原有工况的三个参考装入同一结构；位置阶跃前仍为零，两种前馈沿用工况值。
        TrajectoryReference outerReference;
        outerReference.velocityNedMps = caseDefinition.velocityFeedforwardNedMps;
        outerReference.accelerationNedMps2 = caseDefinition.accelerationFeedforwardNedMps2;
        if (step >= caseDefinition.referenceStartStep)
        {
          outerReference.positionNedM = caseDefinition.referencePositionAfterStepNedM;
        }
        if (caseDefinition.enableCircleTrajectory)
        {
          // 原 TODO 23 按本人本次明确委托完成（G）：同一 timeS 返回完整的轨迹参考。
          // 整组覆盖本拍 outerReference，供下方位置 P 和速度 P 依次读取。
          outerReference = makeCircleTrajectoryReference(timeS);
        }
        if (caseDefinition.enablePositionControl)
        {
          // 位置 P 的三个输入依次为目标位置、整步实际位置、速度前馈。
          // 目标与前馈由本拍 outerReference 提供，实际位置仍读取 state 的第 0-2 项。
          // 位置误差逐轴乘位置增益后得到速度修正（m/s），加速度前馈留给后面的速度环。
          // compute 在加上速度前馈后做水平模长与 Down 分量限幅，返回 PositionVelocityCommand。
          const Eigen::Vector3d measuredPositionNedM = state.segment<3>(0);
          const PositionVelocityCommand positionCommand = positionController.compute(
              outerReference.positionNedM,
              measuredPositionNedM,
              outerReference.velocityNedMps);
          // positionCommand 只在此分支使用。下方速度环读的是这里保存的限幅后速度参考。
          heldControl.referenceVelocityNedMps = positionCommand.limitedVelocityNedMps;
        }
        else if (step >= caseDefinition.referenceStartStep)
        {
          heldControl.referenceVelocityNedMps = caseDefinition.referenceVelocityAfterStepNedMps;
        }
        else
        {
          heldControl.referenceVelocityNedMps.setZero();
        }
        // velocity_step 的参考由上方位置环关闭的分支直接给定。两类工况都从同一个整步
        // state 取第 3-5 项作为 NED 速度反馈（m/s），此时动力学尚未推进。
        const Eigen::Vector3d measuredVelocityNedMps = state.segment<3>(3);

        // G：保留轨迹自身的解析加速度，另用局部变量选择实际送入速度 P 的前馈，单位 m/s^2。
        Eigen::Vector3d appliedAccelerationFeedforwardNedMps2 = outerReference.accelerationNedMps2;
        if (caseDefinition.enableCircleTrajectory && !caseDefinition.enableCircleAccelerationFeedforward)
        {
          // 原 TODO 24：Eigen 清零调用及开关接线为 G，首拍总请求为零的预测由本人给出（H）。
          // 只清零这个前馈副本，位置参考、速度前馈和速度反馈项继续保留。
          appliedAccelerationFeedforwardNedMps2.setZero();
        }

        // 速度 P 由原 TODO 15 接入（G）。速度参考减实际速度，再逐轴乘速度增益，
        // 得到 NED 加速度修正（m/s^2）。加上独立的加速度前馈得到 requestedAccelerationNedMps2。
        heldControl.velocityCommand = velocityController.compute(
            heldControl.referenceVelocityNedMps,
            measuredVelocityNedMps,
            appliedAccelerationFeedforwardNedMps2);

        // 原 TODO 16 传入完整加速度请求、参考航向、质量和限值（G）。
        // 转换先限制加速度及总倾角，再用 s_N = g*e_D - a_limited 确定期望机体 Down 轴。
        // 参考航向补齐机体前、右轴以构造 qNbRef，质量乘 s_N 的模长给出 totalThrustN。
        heldControl.accelerationCommand = accelerationToAttitude(
            heldControl.velocityCommand.requestedAccelerationNedMps2,
            caseDefinition.yawRefRad,
            caseDefinition.model.rigidBody.translation.massKg,
            caseDefinition.accelerationAttitude);

        // 原 TODO 17 保存两条下游输入（G）。qNbRef 由姿态 P 读取，
        // totalThrustN 直接由分配器读取，两者保持到下个 80 ms 拍。
        heldControl.qNbRef = heldControl.accelerationCommand.qNbRef;
        heldControl.totalThrustN = heldControl.accelerationCommand.totalThrustN;
        ++heldControl.numVelocityControlUpdates;
      }

      // 姿态环每 40 步更新一次。与内环同时到期时先执行这个分支，
      // 使下方内环能在本拍读取刚生成的角速度参考。
      const bool attitudeUpdated =
          caseDefinition.enableAttitudeControl &&
          step % caseDefinition.attitudeEveryNSteps == 0U;
      if (attitudeUpdated)
      {
        // 直接姿态工况在这里选目标；速度工况读取上方速度拍写入的保持目标。
        if (!caseDefinition.enableVelocityControl)
        {
          // attitude_step 的第 1000 步与姿态采样网格对齐，目标在 1 s 生效。
          if (step >= caseDefinition.referenceStartStep)
          {
            heldControl.qNbRef = caseDefinition.qNbRefAfterStep;
          }
          else
          {
            heldControl.qNbRef = Eigen::Quaterniond::Identity();
          }
        }
        // 从本拍真实状态读取当前 B->N 姿态。Eigen 构造函数的参数顺序为 wxyz。
        const Eigen::Quaterniond qNb{
            state(6), state(7), state(8), state(9)};

        // 姿态 P 接收保持的目标 qNbRef 和本拍真实 qNb，均为 B->N 四元数。
        // 在 AttitudePController::compute 内归一化后构造 q_e = qNb^-1 * qNbRef，
        // 选标量部非负的等价表示，再将 2*vec(q_e) 逐轴乘姿态增益并限幅。
        // 返回值包含误差四元数和参考角速度，角速度分量沿当前机体 FRD 各轴表达。
        heldControl.attitudeCommand = attitudeController.compute(
            heldControl.qNbRef, qNb);

        // 将限幅后的角速度参考（rad/s）交给下方角速度 PI。下一次姿态更新前一直保持。
        heldControl.referenceRateRadps =
            heldControl.attitudeCommand.limitedReferenceRateRadps;
        ++heldControl.numAttitudeControlUpdates; // 本拍外环结果已生成，累计执行次数加一。
      }

      if (controlUpdated)
      {
        // 直接角速度工况在此取阶跃目标。其余工况沿用姿态环最近写入的 referenceRateRadps。
        if (!caseDefinition.enableAttitudeControl)
        {
          // 上界由 Codex 从本人 <= 的尝试补正为 <（G）；撤回拍立即将参考归零。
          if (step >= caseDefinition.referenceStartStep &&
              step < caseDefinition.referenceEndStep)
          {
            heldControl.referenceRateRadps = caseDefinition.referenceAfterStepRadps;
          }
          else
          {
            heldControl.referenceRateRadps.setZero();
          }
        }

        // 每个内环采样点都重新读取当前实际角速度，FRD 三轴，单位 rad/s。
        // 先保存控制器本拍将使用的积分贡献，便于和分配后的积分结果比较。
        const Eigen::Vector3d actualRateRadps = state.segment<3>(10);
        heldControl.rateMeasurement = processRateMeasurementForControlSample(
            actualRateRadps, timeS, controlPeriodS, caseDefinition.rateMeasurement, rateMeasurementState);
        const Eigen::Vector3d &measuredRateRadps = heldControl.rateMeasurement.measuredRateRadps;
        heldControl.integralBeforeNm = controller.integralMomentNm();

        // 角速度 PI 对参考减实测得到的 FRD 角速度误差做比例映射，加上本拍开始时的积分力矩。
        // BodyRateMomentCommand 记录误差（rad/s）以及逐轴限幅前、后的请求力矩（N*m）。
        heldControl.command = controller.compute(
            heldControl.referenceRateRadps, measuredRateRadps);

        // 分配处汇合两条路径。总推力取速度拍保持的大小（N），
        // 三轴力矩取角速度 PI 本拍的限幅后请求（N*m，FRD）。
        RigidBodyInput requestedWrench;
        requestedWrench.totalThrustN = heldControl.totalThrustN;
        requestedWrench.momentBodyNm = heldControl.command.limitedMomentNm;

        // 静态分配求四桨推力及转速命令，再用限幅后的转速命令重构静态可实现的推力和力矩。
        // 电机模型随后才用这些命令推进实际转速，实际受力由此后的积分阶段计算。
        heldControl.allocation = allocateStaticWrench(
            requestedWrench, caseDefinition.model.actuator);
        // 复制四桨命令，供接下来的动力学求值读取，保持到下一个内环分配时刻。
        heldCommandRadps = heldControl.allocation.commandRotorSpeedRadps;
        // 分配后按 20 ms 周期更新一次积分。开启抗饱和时，用原始力矩与静态重构力矩之差
        // 判断积分增量是否让请求进一步偏离可实现力矩，并冻结这种增量。更新值供下一拍 compute 使用。
        controller.updateIntegral(
            heldControl.command,
            heldControl.allocation.reconstructedWrench.momentBodyNm,
            controlPeriodS);

        // 这份副本用于核对积分冻结、累加和保护界，实际累计值保存在 controller 内部。
        heldControl.integralAfterNm = controller.integralMomentNm();
        ++heldControl.numControlUpdates;
      }

      // 先记录 t 时刻，再推进。阶跃首拍样本里已经能看到新的参考、力矩和桨速命令，
      // 此时 state 中实际姿态、角速度及桨速仍是本积分步起点的值。
      samples.push_back(makeBodyRateSample(
          timeS, state, heldControl, controlUpdated, sampleRawQuaternionNormError, attitudeUpdated, velocityUpdated));

      // 使用当前状态从 t 推进到 t+dt。四次阶段求值共享当前四桨命令和本步外扰，
      // 每次由 dynamicsCallback 接收 RK4 自己生成的阶段时间和十七维阶段状态。
      const StateVector rawNextState = rk4Step(
          dynamicsCallback, timeS, state, caseDefinition.integrationStepS);

      // rawNextState 包含推进后的全部十七维状态，先记录其中四元数的原始范数。
      const double rawQuaternionNorm = rawNextState.segment<4>(6).norm();

      // 范数有限且为正，后面的四元数归一化除法才有有效定义。
      if (!std::isfinite(rawQuaternionNorm) || rawQuaternionNorm <= 0.0)
      {
        throw std::runtime_error("integrated quaternion must have a positive finite norm");
      }

      // 写回完整积分结果，再对姿态的四个分量做整步归一化。
      state = rawNextState;
      state.segment<4>(6) /= rawQuaternionNorm;

      // 下一轮记录 t+dt 样本时使用此诊断，摘要可同时检查归一化前后的范数。
      sampleRawQuaternionNormError = std::abs(rawQuaternionNorm - 1.0);
    }

    // 终点 t=N*dt 补记最后一次积分后的真实状态，即使此时刻恰落在控制网格上也只采样。
    // 三个标记均为 false。保持量和累计次数沿用最后一次有效更新。
    const double durationS =
        static_cast<double>(caseDefinition.numIntegrationSteps) *
        caseDefinition.integrationStepS;
    samples.push_back(makeBodyRateSample(
        durationS, state, heldControl, false, sampleRawQuaternionNormError, false, false));
    return samples;
  }

  // 验收用的姿态距离，输入为目标和当前 B->N 四元数，输出最短转角标量，单位 rad。
  // 先归一化并求相对旋转，再用 2*atan2(norm(v),abs(w)) 得到 [0,pi] 内的转角。
  // abs(w) 使 q 与 -q 返回同一距离，零旋转时向量部为零，结果也为零。
  // 姿态控制器内部另外使用三维反馈量 2*vec(q_e)，这里计算的是验收角度。
  double shortestAttitudeErrorRad(const Eigen::Quaterniond &qNbRef, const Eigen::Quaterniond &qNb)
  {
    const Eigen::Quaterniond qNbRefUnit = normalizeQuaternion(qNbRef);
    const Eigen::Quaterniond qNbUnit = normalizeQuaternion(qNb);
    const Eigen::Quaterniond errorQuaternion = normalizeQuaternion(qNbUnit.inverse() * qNbRefUnit);
    return 2.0 * std::atan2(errorQuaternion.vec().norm(), std::abs(errorQuaternion.w()));
  }

  // 原周四 C 的轨迹误差统计（G）。收集平方和后求 RMSE，峰值保留三维误差范数。
  struct CirclePositionErrorStatistics
  {
    double squaredErrorSumM2 = 0.0;
    double rmseM = 0.0;
    double peakErrorM = 0.0;
    std::size_t sampleCount = 0U;
  };

  CirclePositionErrorStatistics collectCirclePositionErrorStatistics(
      const std::vector<BodyRateSample> &samples, double startTimeS, double endTimeS)
  {
    if (!std::isfinite(startTimeS) || !std::isfinite(endTimeS) || startTimeS < 0.0 || endTimeS < startTimeS)
    {
      throw std::invalid_argument("circle error window requires finite, ordered nonnegative times");
    }

    CirclePositionErrorStatistics statistics;
    for (const BodyRateSample &sample : samples)
    {
      if (!std::isfinite(sample.timeS))
      {
        throw std::runtime_error("circle error sample time must be finite");
      }
      if (sample.timeS < startTimeS || sample.timeS > endTimeS)
      {
        continue;
      }
      if (sample.state.size() != 17 || !sample.state.allFinite())
      {
        throw std::runtime_error("circle error sample requires a finite 17-state vector");
      }

      // 评估使用当前样本时刻的理想轨迹；控制器本身仍按 80 ms 共用拍更新。
      const TrajectoryReference referenceAtSample = makeCircleTrajectoryReference(sample.timeS);
      const Eigen::Vector3d positionErrorNedM = referenceAtSample.positionNedM - sample.state.segment<3>(0);
      const double squaredErrorM2 = positionErrorNedM.squaredNorm();
      statistics.squaredErrorSumM2 += squaredErrorM2;
      if (!std::isfinite(statistics.squaredErrorSumM2))
      {
        throw std::runtime_error("circle position error statistics must stay finite");
      }
      statistics.peakErrorM = std::max(statistics.peakErrorM, std::sqrt(squaredErrorM2));
      ++statistics.sampleCount;
    }
    if (statistics.sampleCount == 0U)
    {
      throw std::runtime_error("circle error window contains no state samples");
    }
    // G：先除以样本数求均方误差（m^2），再开方回到位置单位 m。
    statistics.rmseM = std::sqrt(
        statistics.squaredErrorSumM2 / static_cast<double>(statistics.sampleCount));
    return statistics;
  }

  // 原周四 C 的定点阵风恢复统计（G）。恢复时间只认持续到记录末尾的连续进带段。
  struct GustRecoveryStatistics
  {
    double peakPositionErrorM = 0.0;
    std::size_t postGustSampleCount = 0U;
    bool recovered = false;
    double recoveredAtTimeS = -1.0; // 仿真绝对时刻；未恢复时为 -1。
    double recoveryDurationS = -1.0; // 从撤去阵风开始计时；未恢复时为 -1。
  };

  GustRecoveryStatistics collectGustRecoveryStatistics(
      const std::vector<BodyRateSample> &samples, const Eigen::Vector3d &referencePositionNedM,
      double gustEndTimeS, double positionBandM, double speedBandMps)
  {
    if (!referencePositionNedM.allFinite() || !std::isfinite(gustEndTimeS) || gustEndTimeS < 0.0 ||
        !std::isfinite(positionBandM) || positionBandM < 0.0 ||
        !std::isfinite(speedBandMps) || speedBandMps < 0.0)
    {
      throw std::invalid_argument("gust recovery requires a finite fixed reference, end time and nonnegative bands");
    }

    GustRecoveryStatistics statistics;
    double candidateRecoveryTimeS = -1.0;
    double previousTimeS = -1.0;
    for (const BodyRateSample &sample : samples)
    {
      if (!std::isfinite(sample.timeS) || sample.timeS < 0.0 || sample.timeS <= previousTimeS ||
          sample.state.size() != 17 || !sample.state.allFinite())
      {
        throw std::runtime_error("gust recovery requires ordered finite 17-state samples");
      }
      previousTimeS = sample.timeS;
      const double positionErrorM = (referencePositionNedM - sample.state.segment<3>(0)).norm();
      const double speedNormMps = sample.state.segment<3>(3).norm();
      if (!std::isfinite(positionErrorM) || !std::isfinite(speedNormMps))
      {
        throw std::runtime_error("gust recovery errors must remain finite");
      }
      statistics.peakPositionErrorM = std::max(statistics.peakPositionErrorM, positionErrorM);
      if (sample.timeS < gustEndTimeS)
      {
        continue;
      }
      ++statistics.postGustSampleCount;
      const bool insideBothBands = positionErrorM <= positionBandM && speedNormMps <= speedBandMps;
      if (!insideBothBands)
      {
        // 任一项越界就丢弃旧候选；不能把第一次进带直接当成最终恢复。
        candidateRecoveryTimeS = -1.0;
      }
      else if (candidateRecoveryTimeS < 0.0)
      {
        candidateRecoveryTimeS = sample.timeS;
      }
    }
    if (statistics.postGustSampleCount == 0U)
    {
      throw std::runtime_error("gust recovery requires samples at or after force removal");
    }
    if (candidateRecoveryTimeS >= 0.0)
    {
      statistics.recovered = true;
      statistics.recoveredAtTimeS = candidateRecoveryTimeS;
      statistics.recoveryDurationS = candidateRecoveryTimeS - gustEndTimeS;
    }
    return statistics;
  }

  // 原周五 B 的指标骨架（G），在仿真结束后读取样本，不修改控制器或动力学。
  struct AntiWindupStatistics
  {
    double yawIntegralBeforeReleaseNm = 0.0; // 撤回指令前已累积的偏航积分力矩，保留符号。
    double maxAbsYawIntegralBeforeReleaseNm = 0.0; // 撤回前累计积分力矩的最大绝对值。
    std::size_t postReleaseSamples = 0U; // 撤回拍至记录末尾的状态样本数，含两端。
    bool recovered = false;
    double recoveredAtTimeS = -1.0; // 持续回到偏航角速度带内的绝对时刻；未恢复为 -1。
    double recoveryDurationS = -1.0; // 从撤回指令算起的恢复耗时；未恢复为 -1。
  };

  // 原周五 B 的统计外围为 G，Before 选择和进带表达式由本人给出（H）；尚未调用。
  // referenceEndStep 为撤回拍样本索引，当前为 2400；该拍必须实际更新过控制。
  // yawRateBandRadps 为真实偏航角速度的绝对值门槛，单位 rad/s，当前计划为 0.05。
  AntiWindupStatistics collectAntiWindupStatistics(
      const std::vector<BodyRateSample> &samples,
      std::size_t referenceEndStep,
      double yawRateBandRadps)
  {
    if (samples.empty() || referenceEndStep >= samples.size() ||
        !std::isfinite(yawRateBandRadps) || yawRateBandRadps < 0.0)
    {
      throw std::invalid_argument("anti-windup statistics require a valid release sample and rate band");
    }
    const BodyRateSample &releaseSample = samples[referenceEndStep];
    if (!releaseSample.controlUpdated || !releaseSample.control.integralBeforeNm.allFinite())
    {
      throw std::runtime_error("release sample must contain a fresh pre-update integral snapshot");
    }

    AntiWindupStatistics statistics;
    // 本人正确选择 Before（H）；具体偏航分量读取和赋值由 Codex 接入（G）。
    statistics.yawIntegralBeforeReleaseNm = releaseSample.control.integralBeforeNm(2);

    double previousTimeS = -1.0;
    double candidateRecoveryTimeS = -1.0;
    for (std::size_t index = 0U; index < samples.size(); ++index)
    {
      const BodyRateSample &sample = samples[index];
      if (!std::isfinite(sample.timeS) || sample.timeS < 0.0 ||
          sample.timeS <= previousTimeS || sample.state.size() != 17 ||
          !sample.state.allFinite() || !sample.control.integralAfterNm.allFinite())
      {
        throw std::runtime_error("anti-windup statistics require ordered finite state and integral samples");
      }
      previousTimeS = sample.timeS;
      if (index < referenceEndStep)
      {
        // 撤回前每个控制拍取更新后的累计积分；保持期间不重复统计控制更新。
        if (sample.controlUpdated)
        {
          statistics.maxAbsYawIntegralBeforeReleaseNm = std::max(
              statistics.maxAbsYawIntegralBeforeReleaseNm,
              std::abs(sample.control.integralAfterNm(2)));
        }
        continue;
      }
      // 包含撤回拍和终点：2.4-8 s 的完整 1 ms 网格共有 5601 个样本。
      ++statistics.postReleaseSamples;
      const double actualYawRateRadps = sample.state(12);
      // 原 TODO 25：本人给出双边且包含边界的表达式（H），具体接入为 G。
      const bool insideBand = actualYawRateRadps <= yawRateBandRadps &&
                              actualYawRateRadps >= -yawRateBandRadps;
      if (!insideBand)
      {
        // 任何一次越界都丢弃旧候选；最终只保留持续到记录末尾的进带段。
        candidateRecoveryTimeS = -1.0;
      }
      else if (candidateRecoveryTimeS < 0.0)
      {
        candidateRecoveryTimeS = sample.timeS;
      }
    }

    if (candidateRecoveryTimeS >= 0.0)
    {
      statistics.recovered = true;
      statistics.recoveredAtTimeS = candidateRecoveryTimeS;
      // 恢复耗时从撤回指令计起；未恢复时保留 false 与两个 -1。
      statistics.recoveryDurationS = candidateRecoveryTimeS - releaseSample.timeS;
    }
    return statistics;
  }

  // 原周五 C 的响应与噪声指标（G），性能量读取真实状态，力矩请求读取控制快照。
  struct RateDiagnosticStatistics
  {
    Eigen::Vector3d riseTime10To90S = Eigen::Vector3d::Constant(-1.0); // 未到达相应阈值时保留 -1。
    Eigen::Vector3d overshootPercent = Eigen::Vector3d::Zero();
    double rollRawMomentRmsNm = 0.0;
    double rollLimitedMomentRmsNm = 0.0;
    double rollTrueRateRmsRadps = 0.0;
    std::size_t rmsControlSamples = 0U;
    std::size_t rmsStateSamples = 0U;
  };

  RateDiagnosticStatistics collectRateDiagnosticStatistics(
      const BodyRateCase &caseDefinition, const std::vector<BodyRateSample> &samples)
  {
    const double durationS = static_cast<double>(caseDefinition.numIntegrationSteps) * caseDefinition.integrationStepS;
    if (samples.empty() || caseDefinition.referenceStartStep >= samples.size() ||
        samples[caseDefinition.referenceStartStep].state.size() != 17 ||
        !samples[caseDefinition.referenceStartStep].state.allFinite() ||
        !std::isfinite(durationS) || durationS < 2.0)
    {
      throw std::invalid_argument("rate diagnostics require a valid step sample and at least two seconds");
    }
    const bool noiseCase = caseDefinition.rateDiagnostic == RateDiagnosticKind::Noise;
    const Eigen::Vector3d initialRateRadps = samples[caseDefinition.referenceStartStep].state.segment<3>(10);
    const Eigen::Vector3d stepAmplitudeRadps = caseDefinition.referenceAfterStepRadps - initialRateRadps;
    if (!noiseCase && (!stepAmplitudeRadps.allFinite() || (stepAmplitudeRadps.cwiseAbs().array() <= 1e-12).any()))
    {
      throw std::invalid_argument("step-response diagnostics require a nonzero step on each axis");
    }
    const double stepTimeS = static_cast<double>(caseDefinition.referenceStartStep) * caseDefinition.integrationStepS;
    Eigen::Vector3d first10TimeS = Eigen::Vector3d::Constant(-1.0);
    Eigen::Vector3d first90TimeS = Eigen::Vector3d::Constant(-1.0);
    Eigen::Vector3d maximumProgress = Eigen::Vector3d::Zero();
    double squaredRawMomentSum = 0.0;
    double squaredLimitedMomentSum = 0.0;
    double squaredTrueRateSum = 0.0;
    RateDiagnosticStatistics statistics;
    for (const BodyRateSample &sample : samples)
    {
      if (!std::isfinite(sample.timeS) || sample.state.size() != 17 || !sample.state.allFinite())
      {
        throw std::runtime_error("rate diagnostics require finite state samples");
      }
      if (!noiseCase && sample.timeS >= stepTimeS)
      {
        for (int axis = 0; axis < 3; ++axis)
        {
          // 除以带符号的阶跃幅值，使负俯仰阶跃也按从 0 到 1 的进度计算。
          const double progress = (sample.state(10 + axis) - initialRateRadps(axis)) / stepAmplitudeRadps(axis);
          maximumProgress(axis) = std::max(maximumProgress(axis), progress);
          if (first10TimeS(axis) < 0.0 && progress >= 0.1)
          {
            first10TimeS(axis) = sample.timeS;
          }
          if (first90TimeS(axis) < 0.0 && progress >= 0.9)
          {
            first90TimeS(axis) = sample.timeS;
          }
        }
      }
      if (sample.timeS >= durationS - 2.0)
      {
        const double actualRollRateRadps = sample.state(10);
        squaredTrueRateSum += actualRollRateRadps * actualRollRateRadps;
        ++statistics.rmsStateSamples;
        if (sample.controlUpdated)
        {
          const double rawMomentNm = sample.control.command.rawMomentNm(0);
          const double limitedMomentNm = sample.control.command.limitedMomentNm(0);
          squaredRawMomentSum += rawMomentNm * rawMomentNm;
          squaredLimitedMomentSum += limitedMomentNm * limitedMomentNm;
          ++statistics.rmsControlSamples;
        }
      }
    }
    if (statistics.rmsControlSamples == 0U || statistics.rmsStateSamples == 0U ||
        !std::isfinite(squaredRawMomentSum) || !std::isfinite(squaredLimitedMomentSum) ||
        !std::isfinite(squaredTrueRateSum) || !maximumProgress.allFinite())
    {
      throw std::runtime_error("rate diagnostic windows and squared sums must be valid");
    }
    for (int axis = 0; axis < 3; ++axis)
    {
      if (first10TimeS(axis) >= 0.0 && first90TimeS(axis) >= first10TimeS(axis))
      {
        statistics.riseTime10To90S(axis) = first90TimeS(axis) - first10TimeS(axis);
      }
      statistics.overshootPercent(axis) = 100.0 * std::max(0.0, maximumProgress(axis) - 1.0);
    }
    statistics.rollRawMomentRmsNm = std::sqrt(squaredRawMomentSum / static_cast<double>(statistics.rmsControlSamples));
    statistics.rollLimitedMomentRmsNm = std::sqrt(squaredLimitedMomentSum / static_cast<double>(statistics.rmsControlSamples));
    statistics.rollTrueRateRmsRadps = std::sqrt(squaredTrueRateSum / static_cast<double>(statistics.rmsStateSamples));
    return statistics;
  }

  // 仿真结束后读样本做检查并打印一行摘要。先核对调度、数据传递、保持和边界，再按工况判断响应。
  // 位置短程工况看三轴位移和误差是否减小，悬停检查全程峰值及末 2 s 最大值。
  // 速度与姿态阶跃看末 1 s 的实际状态误差，
  // 直接角速度工况检查初始转向，并按工况检查旧 P 兼容性或末段逐轴误差。
  // 可选输出参数只返回已计算的反例统计，供入口比较两组，不重复扫描或仿真（G）。
  bool summarizeBodyRateCase(const BodyRateCase &caseDefinition, const std::vector<BodyRateSample> &samples,
                             bool validate, AntiWindupStatistics *antiWindupStatisticsOutput = nullptr)
  {
    // 先校验样本数量，再按索引访问初态、阶跃时刻及终点。
    if (samples.size() != caseDefinition.numIntegrationSteps + 1U)
    {
      throw std::runtime_error("sample count must include the initial state and endpoint");
    }
    // 旧 P 对照在同一份采样状态上重新计算请求，供兼容工况比较。
    const RollRatePController legacyController(RollRatePParameters{0.08, 0.1});
    // 控制步从 0 开始，按各环的间隔向后数，且步索引严格小于 N。
    // 因此 position_direction 的 1200 个积分步有 60 次角速度、30 次姿态、15 次位置和速度更新，
    // 另记终点后共 1201 个状态样本。
    const std::size_t expectedUpdates = (caseDefinition.numIntegrationSteps + caseDefinition.controlEveryNSteps - 1U) / caseDefinition.controlEveryNSteps;
    const std::size_t expectedAttitudeUpdates = caseDefinition.enableAttitudeControl
                                                  ? (caseDefinition.numIntegrationSteps + caseDefinition.attitudeEveryNSteps - 1U) / caseDefinition.attitudeEveryNSteps
                                                  : 0U;
    const std::size_t expectedVelocityUpdates = caseDefinition.enableVelocityControl
                                                  ? (caseDefinition.numIntegrationSteps + caseDefinition.velocityEveryNSteps - 1U) / caseDefinition.velocityEveryNSteps
                                                  : 0U;
    const double durationS = static_cast<double>(caseDefinition.numIntegrationSteps) * caseDefinition.integrationStepS;
    const double controlPeriodS = caseDefinition.integrationStepS * static_cast<double>(caseDefinition.controlEveryNSteps);
    // 末段性能指标。直接角速度工况逐轴记录误差，姿态和速度工况记录对应范数。
    Eigen::Vector3d maxTailErrorRadps = Eigen::Vector3d::Zero();
    double maxTailAttitudeErrorRad = 0.0;
    double maxTailRateNormRadps = 0.0;
    double maxTailVelocityErrorMps = 0.0;
    // 原周四 A 的验收外围为 G；本人已正确选择实际三轴速度范数作为悬停指标（H）。
    double peakPositionErrorM = 0.0;
    double maxTailPositionErrorM = 0.0;
    double maxTailVelocityNormMps = 0.0;
    double maxTailAttitudeTrackingErrorRad = 0.0;
    std::size_t hoverTailSamples = 0U;
    std::size_t positionStepTailSamples = 0U;
    CirclePositionErrorStatistics circlePositionStatistics;
    GustRecoveryStatistics gustRecoveryStatistics;
    AntiWindupStatistics antiWindupStatistics;
    RateDiagnosticStatistics rateDiagnosticStatistics;
    bool antiWindupRecoveryOk = false;
    std::size_t expectedGustActiveSteps = 0U;
    bool gustOnsetResponseOk = false;
    Eigen::Vector3d expectedGustAccelerationNedMps2 = Eigen::Vector3d::Zero();
    Eigen::Vector3d gustOnsetMeanAccelerationNedMps2 = Eigen::Vector3d::Zero();
    const double secondLapStartS = 0.5 * durationS; // 固定两圈圆轨迹中，第二圈为 24-48 s。
    // 范数诊断分别保留整步归一化后的状态误差与归一化前的原始误差。
    double maxQuaternionNormError = 0.0;
    double maxRawQuaternionNormError = 0.0;
    // 请求兼容差、四桨命令保持差和外环参考保持差分别衡量不同的数据连接。
    double maxLegacyRequestDifferenceNm = 0.0;
    double maxCommandHoldDifferenceRadps = 0.0;
    double maxRateReferenceHoldDifferenceRadps = 0.0;
    double maxAttitudeReferenceHoldDifferenceRad = 0.0;
    double maxTotalThrustHoldDifferenceN = 0.0;
    double maxAccelerationConversionErrorMps2 = 0.0;
    double maxReferenceTiltRad = 0.0;
    double maxRateMeasurementReconstructionErrorRadps = 0.0;
    double maxRateMeasurementHoldDifferenceRadps = 0.0;
    Eigen::Vector3d previousExpectedFilteredRateRadps = Eigen::Vector3d::Zero();
    bool expectedFilterInitialized = false;
    // observed*Updates 在遍历样本时按时间网格累加，并与仿真实际记录的标记与累计次数逐点核对。
    // 限幅计数只在各层更新拍增加，同一拍有多个轴受限仍计一次。
    std::size_t observedUpdates = 0U;
    std::size_t observedAttitudeUpdates = 0U;
    std::size_t observedVelocityUpdates = 0U;
    std::size_t positionLimitedUpdates = 0U;
    std::size_t accelerationLimitedUpdates = 0U;
    std::size_t attitudeLimitedUpdates = 0U;
    std::size_t controllerLimitedUpdates = 0U;
    std::size_t allocationClippedUpdates = 0U;
    // 数值门槛或结构条件失败时累计为 false，非法状态和非有限值则抛出异常。
    bool checksOk = true;
    bool initialStateOk = false;
    if (caseDefinition.validateHoverRecovery)
    {
      // 核对实际样本确实装入了配置偏差，避免把零偏差平衡保持当作恢复工况。
      const StateVector &initialState = samples.front().state;
      const Eigen::Quaterniond initialQNb{initialState(6), initialState(7), initialState(8), initialState(9)};
      initialStateOk = (initialState.segment<3>(0) - caseDefinition.initialPositionNedM).norm() <= 1e-12 &&
                       (initialState.segment<3>(3) - caseDefinition.initialVelocityNedMps).norm() <= 1e-12 &&
                       shortestAttitudeErrorRad(caseDefinition.initialQNb, initialQNb) <= 1e-12 &&
                       initialState.segment<3>(10).norm() <= 1e-12;
      checksOk = checksOk && initialStateOk && caseDefinition.enablePositionControl &&
                 caseDefinition.enableVelocityControl && caseDefinition.enableAttitudeControl &&
                 caseDefinition.referenceStartStep == 0U &&
                 caseDefinition.referencePositionAfterStepNedM.norm() <= 1e-12 &&
                 caseDefinition.velocityFeedforwardNedMps.norm() <= 1e-12 &&
                 caseDefinition.accelerationFeedforwardNedMps2.norm() <= 1e-12 &&
                 std::abs(caseDefinition.yawRefRad) <= 1e-12;
    }
    if (caseDefinition.validatePositionStep)
    {
      // G：确认本工况从标准悬停开始，而非沿用 A 的初始偏差。
      const StateVector &initialState = samples.front().state;
      const Eigen::Quaterniond initialQNb{initialState(6), initialState(7), initialState(8), initialState(9)};
      const RigidBodyInput initialWrench = rotorSpeedsToWrench(initialState.tail<4>(), caseDefinition.model.actuator);
      const double hoverThrustN = caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;
      initialStateOk = initialState.segment<3>(0).norm() <= 1e-12 &&
                       initialState.segment<3>(3).norm() <= 1e-12 &&
                       shortestAttitudeErrorRad(Eigen::Quaterniond::Identity(), initialQNb) <= 1e-12 &&
                       initialState.segment<3>(10).norm() <= 1e-12 &&
                       std::abs(initialWrench.totalThrustN - hoverThrustN) <= 1e-10 &&
                       initialWrench.momentBodyNm.norm() <= 1e-10;
      checksOk = checksOk && initialStateOk && !caseDefinition.validateHoverRecovery &&
                 caseDefinition.enablePositionControl && caseDefinition.enableVelocityControl &&
                 caseDefinition.enableAttitudeControl && caseDefinition.referenceStartStep == 2000U &&
                 (caseDefinition.referencePositionAfterStepNedM - Eigen::Vector3d{1.0, -0.6, -0.5}).norm() <= 1e-12 &&
                 caseDefinition.velocityFeedforwardNedMps.norm() <= 1e-12 &&
                 caseDefinition.accelerationFeedforwardNedMps2.norm() <= 1e-12 &&
                 std::abs(caseDefinition.yawRefRad) <= 1e-12;
    }

    if (caseDefinition.enableCircleTrajectory)
    {
      // G：圆轨迹须从同一参考给出的起点位置和切向速度出发，初始姿态仍为水平零航向。
      const TrajectoryReference initialReference = makeCircleTrajectoryReference(0.0);
      const StateVector &initialState = samples.front().state;
      const Eigen::Quaterniond initialQNb{initialState(6), initialState(7), initialState(8), initialState(9)};
      const RigidBodyInput initialWrench = rotorSpeedsToWrench(initialState.tail<4>(), caseDefinition.model.actuator);
      const double hoverThrustN = caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;
      initialStateOk = (initialState.segment<3>(0) - initialReference.positionNedM).norm() <= 1e-12 &&
                       (initialState.segment<3>(3) - initialReference.velocityNedMps).norm() <= 1e-12 &&
                       shortestAttitudeErrorRad(Eigen::Quaterniond::Identity(), initialQNb) <= 1e-12 &&
                       initialState.segment<3>(10).norm() <= 1e-12 &&
                       std::abs(initialWrench.totalThrustN - hoverThrustN) <= 1e-10 &&
                       initialWrench.momentBodyNm.norm() <= 1e-10;
      checksOk = checksOk && initialStateOk && caseDefinition.enablePositionControl &&
                 caseDefinition.enableVelocityControl && caseDefinition.enableAttitudeControl &&
                 !caseDefinition.validateHoverRecovery && !caseDefinition.validatePositionStep &&
                 caseDefinition.referenceStartStep == 0U && std::abs(caseDefinition.yawRefRad) <= 1e-12;
    }

    if (caseDefinition.validateGustRecovery)
    {
      // G：固定原点、静止悬停初态，确保只观察对象端阵风引起的偏移与恢复。
      const StateVector &initialState = samples.front().state;
      const Eigen::Quaterniond initialQNb{initialState(6), initialState(7), initialState(8), initialState(9)};
      const RigidBodyInput initialWrench = rotorSpeedsToWrench(initialState.tail<4>(), caseDefinition.model.actuator);
      const double hoverThrustN = caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;
      initialStateOk = initialState.segment<3>(0).norm() <= 1e-12 &&
                       initialState.segment<3>(3).norm() <= 1e-12 &&
                       shortestAttitudeErrorRad(Eigen::Quaterniond::Identity(), initialQNb) <= 1e-12 &&
                       initialState.segment<3>(10).norm() <= 1e-12 &&
                       std::abs(initialWrench.totalThrustN - hoverThrustN) <= 1e-10 &&
                       initialWrench.momentBodyNm.norm() <= 1e-10;
      checksOk = checksOk && initialStateOk && caseDefinition.enableGust &&
                 caseDefinition.enablePositionControl && caseDefinition.enableVelocityControl &&
                 caseDefinition.enableAttitudeControl && !caseDefinition.enableCircleTrajectory &&
                 !caseDefinition.validateHoverRecovery && !caseDefinition.validatePositionStep &&
                 caseDefinition.referenceStartStep == 0U &&
                 caseDefinition.referencePositionAfterStepNedM.norm() <= 1e-12 &&
                 caseDefinition.velocityFeedforwardNedMps.norm() <= 1e-12 &&
                 caseDefinition.accelerationFeedforwardNedMps2.norm() <= 1e-12 &&
                 std::abs(caseDefinition.yawRefRad) <= 1e-12 &&
                 std::abs(caseDefinition.gust.startTimeS - 5.0) <= 1e-12 &&
                 std::abs(caseDefinition.gust.endTimeS - 6.0) <= 1e-12 &&
                 (caseDefinition.gust.forceNedN - Eigen::Vector3d{0.0, 0.9, 0.0}).norm() <= 1e-12;
    }

    for (std::size_t index = 0U; index < samples.size(); ++index)
    {
      const BodyRateSample &sample = samples[index];
      // 校验真实状态和控制记录中的数值，随后才进行范数、差值和边界计算。
      if (sample.state.size() != 17 || !sample.state.allFinite() || !std::isfinite(sample.timeS) || !std::isfinite(sample.rawQuaternionNormError) || sample.rawQuaternionNormError < 0.0 || !sample.control.referenceRateRadps.allFinite() || !sample.control.command.rateErrorRadps.allFinite() || !sample.control.command.rawMomentNm.allFinite() || !sample.control.command.limitedMomentNm.allFinite() || !sample.control.integralBeforeNm.allFinite() || !sample.control.integralAfterNm.allFinite() || !sample.control.allocation.commandRotorSpeedRadps.allFinite() || !std::isfinite(sample.control.totalThrustN) || sample.control.totalThrustN <= 0.0)
      {
        throw std::runtime_error("sample state and control diagnostics must be finite");
      }
      if (!sample.control.rateMeasurement.rawRateRadps.allFinite() ||
          !sample.control.rateMeasurement.selectedRateRadps.allFinite() ||
          !sample.control.rateMeasurement.measuredRateRadps.allFinite())
      {
        throw std::runtime_error("recorded rate measurements must remain finite");
      }
      // 按整数索引重建本时刻应执行的更新，终点 index=N 的三个标记都应为 false。
      // 这也检查 step=0 是否执行了首次更新，以及终点是否额外执行了一次控制。
      const bool expectedControlUpdated = index < caseDefinition.numIntegrationSteps && index % caseDefinition.controlEveryNSteps == 0U;
      const bool expectedAttitudeUpdated = caseDefinition.enableAttitudeControl && index < caseDefinition.numIntegrationSteps && index % caseDefinition.attitudeEveryNSteps == 0U;
      const bool expectedVelocityUpdated = caseDefinition.enableVelocityControl && index < caseDefinition.numIntegrationSteps && index % caseDefinition.velocityEveryNSteps == 0U;
      if (expectedControlUpdated)
      {
        ++observedUpdates;
      }
      if (expectedAttitudeUpdated)
      {
        ++observedAttitudeUpdates;
      }
      if (expectedVelocityUpdated)
      {
        ++observedVelocityUpdates;
      }
      // 每一个状态时刻都核对时间、更新标记和截至本时刻的累计执行次数。
      const double expectedTimeS = static_cast<double>(index) * caseDefinition.integrationStepS;
      if (caseDefinition.validateGustRecovery && index < caseDefinition.numIntegrationSteps &&
          expectedTimeS >= caseDefinition.gust.startTimeS && expectedTimeS < caseDefinition.gust.endTimeS)
      {
        ++expectedGustActiveSteps;
      }
      checksOk = checksOk && std::abs(sample.timeS - expectedTimeS) <= 1e-12 && sample.controlUpdated == expectedControlUpdated && sample.control.numControlUpdates == observedUpdates;
      checksOk = checksOk && sample.attitudeUpdated == expectedAttitudeUpdated && sample.control.numAttitudeControlUpdates == observedAttitudeUpdates;
      checksOk = checksOk && sample.velocityUpdated == expectedVelocityUpdated && sample.control.numVelocityControlUpdates == observedVelocityUpdates;
      // 终点仅追加状态，其参考仍来自最后一个循环步。
      // 固定工况的阶跃时刻都与各自控制采样网格对齐。
      const std::size_t referenceIndex = index == caseDefinition.numIntegrationSteps ? index - 1U : index;
      if (caseDefinition.enableVelocityControl)
      {
        if (!sample.control.referenceVelocityNedMps.allFinite() ||
            !sample.control.velocityCommand.velocityErrorNedMps.allFinite() ||
            !sample.control.velocityCommand.feedbackAccelerationNedMps2.allFinite() ||
            !sample.control.velocityCommand.requestedAccelerationNedMps2.allFinite() ||
            !sample.control.accelerationCommand.limitedAccelerationNedMps2.allFinite() ||
            !sample.control.accelerationCommand.qNbRef.coeffs().allFinite() ||
            !sample.control.qNbRef.coeffs().allFinite() ||
            !std::isfinite(sample.control.accelerationCommand.totalThrustN))
        {
          throw std::runtime_error("velocity reference and acceleration conversion diagnostics must be finite");
        }
        // 按 80 ms 网格向下定位最近一次外层更新。例如 0.479 s 样本沿用 0.400 s 生成的参考。
        // 终点也回到最后一个实际循环步，再定位到产生该参考的控制拍。
        const std::size_t latestVelocityStep = referenceIndex - referenceIndex % caseDefinition.velocityEveryNSteps;
        // 保持检查重建上一控制拍的参考；性能统计另用当前 sample.timeS 的理想轨迹。
        TrajectoryReference expectedOuterReference;
        expectedOuterReference.velocityNedMps = caseDefinition.velocityFeedforwardNedMps;
        expectedOuterReference.accelerationNedMps2 = caseDefinition.accelerationFeedforwardNedMps2;
        if (latestVelocityStep >= caseDefinition.referenceStartStep)
        {
          expectedOuterReference.positionNedM = caseDefinition.referencePositionAfterStepNedM;
        }
        if (caseDefinition.enableCircleTrajectory)
        {
          const double latestVelocityTimeS = static_cast<double>(latestVelocityStep) * caseDefinition.integrationStepS;
          expectedOuterReference = makeCircleTrajectoryReference(latestVelocityTimeS);
        }
        Eigen::Vector3d expectedAccelerationFeedforwardNedMps2 = expectedOuterReference.accelerationNedMps2;
        if (caseDefinition.enableCircleTrajectory && !caseDefinition.enableCircleAccelerationFeedforward)
        {
          expectedAccelerationFeedforwardNedMps2.setZero();
        }
        Eigen::Vector3d expectedVelocityReferenceNedMps = Eigen::Vector3d::Zero();
        if (caseDefinition.enablePositionControl)
        {
          // 用那一拍的真实位置重算位置 P 的限幅后速度。用这一参考核对样本中的保持值，
          // 可同时检查位置环有没有读取正确状态、输出有没有正确交给速度环。
          const Eigen::Vector3d expectedPositionErrorNedM =
              expectedOuterReference.positionNedM - samples[latestVelocityStep].state.segment<3>(0);
          const PositionPParameters &positionParameters = caseDefinition.positionController;
          expectedVelocityReferenceNedMps =
              positionParameters.kpPerS.cwiseProduct(expectedPositionErrorNedM) +
              expectedOuterReference.velocityNedMps;
          const Eigen::Vector3d rawVelocityReferenceNedMps = expectedVelocityReferenceNedMps;
          const double horizontalSpeedMps = expectedVelocityReferenceNedMps.head<2>().norm();
          if (horizontalSpeedMps > positionParameters.maxHorizontalSpeedMps)
          {
            expectedVelocityReferenceNedMps.head<2>() *= positionParameters.maxHorizontalSpeedMps / horizontalSpeedMps;
          }
          expectedVelocityReferenceNedMps(2) = std::clamp(
              expectedVelocityReferenceNedMps(2), -positionParameters.maxAbsDownSpeedMps, positionParameters.maxAbsDownSpeedMps);
          // G：只统计位置更新拍，保持期间不重复计数；不改动实际控制输出。
          if (expectedVelocityUpdated && (rawVelocityReferenceNedMps - expectedVelocityReferenceNedMps).norm() > 1e-10)
          {
            ++positionLimitedUpdates;
          }
        }
        else if (latestVelocityStep >= caseDefinition.referenceStartStep)
        {
          expectedVelocityReferenceNedMps = caseDefinition.referenceVelocityAfterStepNedMps;
        }
        checksOk = checksOk && (sample.control.referenceVelocityNedMps - expectedVelocityReferenceNedMps).norm() <= 1e-12;
        checksOk = checksOk && shortestAttitudeErrorRad(sample.control.accelerationCommand.qNbRef, sample.control.qNbRef) <= 1e-12 &&
                   std::abs(sample.control.totalThrustN - sample.control.accelerationCommand.totalThrustN) <= 1e-12 &&
                   std::abs(sample.control.qNbRef.norm() - 1.0) <= 1e-12;

        // 用目标姿态把机体 Down 轴转到 NED，按 g*e_D - (T/m)*b3 反算加速度。
        // 这里核对的是目标姿态和总推力能否重构限幅后请求。实际加速度还取决于当前姿态和实际桨速。
        const Eigen::Quaterniond targetQNb = normalizeQuaternion(sample.control.qNbRef);
        const Eigen::Vector3d targetDownNed = targetQNb * Eigen::Vector3d::UnitZ();
        const Eigen::Vector3d targetForwardNed = targetQNb * Eigen::Vector3d::UnitX();
        const Eigen::Vector3d accelerationFromTargetNedMps2 =
            Eigen::Vector3d{0.0, 0.0, kStandardGravityMps2} -
            (sample.control.totalThrustN / caseDefinition.model.rigidBody.translation.massKg) * targetDownNed;
        maxAccelerationConversionErrorMps2 = std::max(
            maxAccelerationConversionErrorMps2,
            (accelerationFromTargetNedMps2 - sample.control.accelerationCommand.limitedAccelerationNedMps2).norm());
        // 总倾角是期望机体 Down 轴与世界 Down 轴的夹角。航向取期望前轴的水平投影。
        const double referenceTiltRad = std::atan2(targetDownNed.head<2>().norm(), targetDownNed(2));
        maxReferenceTiltRad = std::max(maxReferenceTiltRad, referenceTiltRad);
        const double headingDifferenceRad = std::atan2(targetForwardNed(1), targetForwardNed(0)) - caseDefinition.yawRefRad;
        checksOk = checksOk && std::abs(std::atan2(std::sin(headingDifferenceRad), std::cos(headingDifferenceRad))) <= 1e-12 &&
                   sample.control.accelerationCommand.limitedAccelerationNedMps2.head<2>().norm() <= caseDefinition.accelerationAttitude.maxHorizontalAccelerationMps2 + 1e-12 &&
                   std::abs(sample.control.accelerationCommand.limitedAccelerationNedMps2(2)) <= caseDefinition.accelerationAttitude.maxAbsDownAccelerationMps2 + 1e-12;

        if (index > 0U && !expectedVelocityUpdated)
        {
          maxAttitudeReferenceHoldDifferenceRad = std::max(
              maxAttitudeReferenceHoldDifferenceRad,
              shortestAttitudeErrorRad(samples[index - 1U].control.qNbRef, sample.control.qNbRef));
          maxTotalThrustHoldDifferenceN = std::max(
              maxTotalThrustHoldDifferenceN,
              std::abs(sample.control.totalThrustN - samples[index - 1U].control.totalThrustN));
        }
        if (expectedVelocityUpdated)
        {
          // 速度环诊断只在更新拍与本拍反馈比对，因为两拍之间保存的是上次计算结果。
          const Eigen::Vector3d expectedVelocityErrorNedMps = expectedVelocityReferenceNedMps - sample.state.segment<3>(3);
          const Eigen::Vector3d expectedFeedbackNedMps2 = caseDefinition.velocityController.kpPerS.cwiseProduct(expectedVelocityErrorNedMps);
          checksOk = checksOk && (sample.control.velocityCommand.velocityErrorNedMps - expectedVelocityErrorNedMps).norm() <= 1e-12 &&
                     (sample.control.velocityCommand.feedbackAccelerationNedMps2 - expectedFeedbackNedMps2).norm() <= 1e-12 &&
                     (sample.control.velocityCommand.requestedAccelerationNedMps2 - expectedFeedbackNedMps2 - expectedAccelerationFeedforwardNedMps2).norm() <= 1e-12;
          if ((sample.control.velocityCommand.requestedAccelerationNedMps2 - sample.control.accelerationCommand.limitedAccelerationNedMps2).cwiseAbs().maxCoeff() > 1e-10)
          {
            ++accelerationLimitedUpdates;
          }
        }
        if (expectedControlUpdated)
        {
          // 分配器保存原始请求，可直接核对总推力和力矩的两个输入来源。
          checksOk = checksOk && std::abs(sample.control.allocation.requestedWrench.totalThrustN - sample.control.totalThrustN) <= 1e-12 &&
                     (sample.control.allocation.requestedWrench.momentBodyNm - sample.control.command.limitedMomentNm).norm() <= 1e-12;
        }
      }
      if (caseDefinition.enableAttitudeControl)
      {
        // 外环的姿态、误差和角速度参考都应为有限值，便于后面验证保持与限幅。
        if (!sample.control.qNbRef.coeffs().allFinite() ||
            !sample.control.attitudeCommand.errorQuaternion.coeffs().allFinite() ||
            !sample.control.attitudeCommand.rawReferenceRateRadps.allFinite() ||
            !sample.control.attitudeCommand.limitedReferenceRateRadps.allFinite())
        {
          throw std::runtime_error("attitude reference and diagnostics must be finite");
        }
        // 根据阶跃配置独立选择期望目标，再用最短旋转角比较保存的目标。
        // 该比较允许同一姿态采用相反符号的四元数表示。
        if (!caseDefinition.enableVelocityControl)
        {
          Eigen::Quaterniond expectedQNbRef = Eigen::Quaterniond::Identity();
          if (referenceIndex >= caseDefinition.referenceStartStep)
          {
            expectedQNbRef = caseDefinition.qNbRefAfterStep;
          }
          checksOk = checksOk && shortestAttitudeErrorRad(expectedQNbRef, sample.control.qNbRef) <= 1e-12;
        }
        // 核对内环参考恰好接到外环的限幅后输出，并检查各轴参考的 rad/s 上限。
        checksOk = checksOk && (sample.control.referenceRateRadps - sample.control.attitudeCommand.limitedReferenceRateRadps).norm() <= 1e-12;
        checksOk = checksOk && (sample.control.referenceRateRadps.cwiseAbs().array() <= caseDefinition.attitudeController.maxAbsReferenceRateRadps.array() + 1e-12).all();
        // 两个姿态采样时刻之间，参考应与上一个样本相同。
        // 正常的外环更新允许参考变化，终点则继续参与保持检查。
        if (index > 0U && !expectedAttitudeUpdated)
        {
          const double holdDifferenceRadps =
              (sample.control.referenceRateRadps - samples[index - 1U].control.referenceRateRadps).cwiseAbs().maxCoeff();
          maxRateReferenceHoldDifferenceRadps = std::max(maxRateReferenceHoldDifferenceRadps, holdDifferenceRadps);
        }
        // 只在外环更新点统计限幅，1e-10 的差值容差用于忽略浮点舍入。
        if (expectedAttitudeUpdated &&
            (sample.control.attitudeCommand.rawReferenceRateRadps - sample.control.attitudeCommand.limitedReferenceRateRadps).cwiseAbs().maxCoeff() > 1e-10)
        {
          ++attitudeLimitedUpdates;
        }
      }
      else
      {
        // 直接角速度工况的参考完全由工况阶跃配置给定，按每个样本核对。
        Eigen::Vector3d expectedReferenceRadps = Eigen::Vector3d::Zero();
        if (referenceIndex >= caseDefinition.referenceStartStep &&
            referenceIndex < caseDefinition.referenceEndStep)
        {
          expectedReferenceRadps = caseDefinition.referenceAfterStepRadps;
        }
        checksOk = checksOk && (sample.control.referenceRateRadps - expectedReferenceRadps).norm() <= 1e-12;
      }
      // commandRadps 是分配命令，state.tail<4>() 是实际电机转速。
      // 分别检查命令上下界、实际转速非负、内环力矩上限和累计积分保护界。
      const Eigen::Vector4d commandRadps = sample.control.allocation.commandRotorSpeedRadps;
      checksOk = checksOk && (commandRadps.array() >= 0.0).all() && (commandRadps.array() <= caseDefinition.model.actuator.maxRotorSpeedRadps).all() && (sample.state.tail<4>().array() >= 0.0).all() && (sample.control.command.limitedMomentNm.cwiseAbs().array() <= caseDefinition.controller.maxAbsMomentNm.array() + 1e-12).all() && (sample.control.integralAfterNm.cwiseAbs().array() <= caseDefinition.controller.maxAbsIntegralMomentNm.array() + 1e-12).all();
      // 分配只在内环控制拍执行，其余时刻四桨命令必须与前一个样本一致。
      if (index > 0U && !expectedControlUpdated)
      {
        const double holdDifferenceRadps = (commandRadps - samples[index - 1U].control.allocation.commandRotorSpeedRadps).cwiseAbs().maxCoeff();
        maxCommandHoldDifferenceRadps = std::max(maxCommandHoldDifferenceRadps, holdDifferenceRadps);
      }
      // 同时检查归一化前后的误差，保留 RK4 原始姿态积分结果的数值信息。
      maxQuaternionNormError = std::max(maxQuaternionNormError, std::abs(sample.state.segment<4>(6).norm() - 1.0));
      maxRawQuaternionNormError = std::max(maxRawQuaternionNormError, sample.rawQuaternionNormError);
      if (index > 0U && !expectedControlUpdated)
      {
        const RateMeasurementResult &currentMeasurement = sample.control.rateMeasurement;
        const RateMeasurementResult &previousMeasurement = samples[index - 1U].control.rateMeasurement;
        maxRateMeasurementHoldDifferenceRadps = std::max({
            maxRateMeasurementHoldDifferenceRadps,
            (currentMeasurement.rawRateRadps - previousMeasurement.rawRateRadps).norm(),
            (currentMeasurement.selectedRateRadps - previousMeasurement.selectedRateRadps).norm(),
            (currentMeasurement.measuredRateRadps - previousMeasurement.measuredRateRadps).norm()});
      }
      if (caseDefinition.validateHoverRecovery)
      {
        // 全程位置误差包含初态和终点。目标固定为原点，误差单位为 m。
        const double positionErrorM =
            (caseDefinition.referencePositionAfterStepNedM - sample.state.segment<3>(0)).norm();
        peakPositionErrorM = std::max(peakPositionErrorM, positionErrorM);
        if (sample.timeS >= durationS - 2.0)
        {
          ++hoverTailSamples;
          maxTailPositionErrorM = std::max(maxTailPositionErrorM, positionErrorM);
          // 每个 1 ms 样本读取真实 North、East、Down 速度，单位 m/s；包含 30 s 终点。
          maxTailVelocityNormMps = std::max(maxTailVelocityNormMps, sample.state.segment<3>(3).norm());
          const Eigen::Quaterniond qNb{sample.state(6), sample.state(7), sample.state(8), sample.state(9)};
          // 悬停末段的固定姿态目标为水平、零航向，误差是符号不敏感的最短转角。
          maxTailAttitudeErrorRad = std::max(
              maxTailAttitudeErrorRad, shortestAttitudeErrorRad(Eigen::Quaterniond::Identity(), qNb));
          // 单独输出实际姿态对外环保持目标的跟踪误差，供分析，不替代固定悬停门槛。
          maxTailAttitudeTrackingErrorRad = std::max(
              maxTailAttitudeTrackingErrorRad, shortestAttitudeErrorRad(sample.control.qNbRef, qNb));
        }
      }
      if (caseDefinition.validatePositionStep && sample.timeS >= durationS - 2.0)
      {
        const Eigen::Vector3d targetPositionNedM = caseDefinition.referencePositionAfterStepNedM;
        const Eigen::Vector3d actualPositionNedM = sample.state.segment<3>(0);
        // 本人经提示给出相减顺序与范数关系（H）；具体写入及统计外围为 G。
        const double positionErrorM = (targetPositionNedM - actualPositionNedM).norm();
        ++positionStepTailSamples;
        maxTailPositionErrorM = std::max(maxTailPositionErrorM, positionErrorM);
        // G：到达固定目标后应停下来，因此取实际三轴速度范数，单位 m/s。
        maxTailVelocityNormMps = std::max(maxTailVelocityNormMps, sample.state.segment<3>(3).norm());
      }
      // 其余阶跃收敛指标从末 1 s 全部整步状态累计，包含终点。短程工况另检查位移。
      if (!caseDefinition.enablePositionControl && !caseDefinition.validateAntiWindup &&
          sample.timeS >= durationS - 1.0)
      {
        if (caseDefinition.enableVelocityControl)
        {
          // 每个实际 1 ms 样本重新求速度误差，包含终点，覆盖末 1 s 全段。
          const double velocityErrorMps =
              (caseDefinition.referenceVelocityAfterStepNedMps - sample.state.segment<3>(3)).norm();
          maxTailVelocityErrorMps = std::max(maxTailVelocityErrorMps, velocityErrorMps);
        }
        else if (caseDefinition.enableAttitudeControl)
        {
          // 每个样本都从真实状态重建当前姿态，得到这个时刻的实际姿态距离。
          // heldControl 中保存的外环误差对应上一次 40 ms 采样，验收在此重新计算。
          const Eigen::Quaterniond qNb{
              sample.state(6), sample.state(7), sample.state(8), sample.state(9)};
          maxTailAttitudeErrorRad = std::max(
              maxTailAttitudeErrorRad, shortestAttitudeErrorRad(caseDefinition.qNbRefAfterStep, qNb));
          // 姿态阶跃末段使用真实角速度的三维范数，衡量飞机剩余的转动速度。
          maxTailRateNormRadps = std::max(maxTailRateNormRadps, sample.state.segment<3>(10).norm());
        }
        else
        {
          // PI 角速度阶跃的三轴误差分别取绝对值，再逐轴累计末段最大值。
          const Eigen::Vector3d errorRadps = caseDefinition.referenceAfterStepRadps - sample.state.segment<3>(10);
          maxTailErrorRadps = maxTailErrorRadps.cwiseMax(errorRadps.cwiseAbs());
        }
      }
      if (expectedControlUpdated)
      {
        // G：用真实样本和解析噪声独立重建测量链，不读取处理函数的历史状态。
        const RateMeasurementDiagnostics &diagnostics = caseDefinition.rateMeasurement;
        const RateMeasurementResult &measurement = sample.control.rateMeasurement;
        Eigen::Vector3d expectedRawRateRadps = sample.state.segment<3>(10);
        if (diagnostics.enableRollNoise)
        {
          expectedRawRateRadps(0) += diagnostics.rollNoiseAmplitudeRadps *
                                     std::sin(2.0 * kPi * diagnostics.rollNoiseFrequencyHz * sample.timeS);
        }
        Eigen::Vector3d expectedSelectedRateRadps = expectedRawRateRadps;
        if (diagnostics.usePreviousControlSample && index >= caseDefinition.controlEveryNSteps)
        {
          const BodyRateSample &previousControlSample = samples[index - caseDefinition.controlEveryNSteps];
          expectedSelectedRateRadps = previousControlSample.state.segment<3>(10);
          if (diagnostics.enableRollNoise)
          {
            expectedSelectedRateRadps(0) += diagnostics.rollNoiseAmplitudeRadps *
                                          std::sin(2.0 * kPi * diagnostics.rollNoiseFrequencyHz * previousControlSample.timeS);
          }
        }
        Eigen::Vector3d expectedMeasuredRateRadps = expectedSelectedRateRadps;
        if (diagnostics.enableLowPass && expectedFilterInitialized)
        {
          // 与实现采用不同的代数形式：tau*y_previous+dt*x，再除以 tau+dt。
          expectedMeasuredRateRadps =
              (diagnostics.lowPassTimeConstantS * previousExpectedFilteredRateRadps +
               controlPeriodS * expectedSelectedRateRadps) /
              (diagnostics.lowPassTimeConstantS + controlPeriodS);
        }
        previousExpectedFilteredRateRadps = expectedMeasuredRateRadps;
        expectedFilterInitialized = true;
        maxRateMeasurementReconstructionErrorRadps = std::max({
            maxRateMeasurementReconstructionErrorRadps,
            (measurement.rawRateRadps - expectedRawRateRadps).norm(),
            (measurement.selectedRateRadps - expectedSelectedRateRadps).norm(),
            (measurement.measuredRateRadps - expectedMeasuredRateRadps).norm()});
        // 本人已正确指出内部误差应使用处理后的测量（H），具体快照接线为 G。
        const Eigen::Vector3d expectedRateErrorRadps = sample.control.referenceRateRadps - measurement.measuredRateRadps;
        checksOk = checksOk && (sample.control.command.rateErrorRadps - expectedRateErrorRadps).norm() <= 1e-12;
        if (caseDefinition.validateAntiWindup)
        {
          const double hoverThrustN = caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;
          checksOk = checksOk && std::abs(sample.control.totalThrustN - hoverThrustN) <= 1e-10 &&
                     std::abs(sample.control.allocation.requestedWrench.totalThrustN - hoverThrustN) <= 1e-10 &&
                     (sample.control.allocation.requestedWrench.momentBodyNm - sample.control.command.limitedMomentNm).norm() <= 1e-12;
        }
        // 内环力矩限幅与分配的静态可实现性分别计数，保持两种约束的诊断来源。
        if ((sample.control.command.rawMomentNm - sample.control.command.limitedMomentNm).cwiseAbs().maxCoeff() > 1e-10)
        {
          ++controllerLimitedUpdates;
        }
        // isFeasible 为 false 表示分配结果在容差内无法实现本拍请求。
        if (!sample.control.allocation.isFeasible)
        {
          ++allocationClippedUpdates;
        }
        if (caseDefinition.compareWithLegacyRollP)
        {
          // 旧 P 与新 PI 接收同一个滚转参考和测量，分别比较原始、限幅请求。
          // 该工况的其余两轴请求及积分贡献也应保持为零。
          const RollMomentCommand oldCommand = legacyController.compute(sample.control.referenceRateRadps(0), sample.state(10));
          const double rawDifferenceNm = std::abs(sample.control.command.rawMomentNm(0) - oldCommand.rawMomentNm);
          const double limitedDifferenceNm = std::abs(sample.control.command.limitedMomentNm(0) - oldCommand.appliedMomentNm);
          maxLegacyRequestDifferenceNm = std::max(maxLegacyRequestDifferenceNm, std::max(rawDifferenceNm, limitedDifferenceNm));
          checksOk = checksOk && sample.control.command.rawMomentNm.tail<2>().norm() <= 1e-12 && sample.control.command.limitedMomentNm.tail<2>().norm() <= 1e-12 && sample.control.integralAfterNm.norm() <= 1e-12;
        }
      }
    }

    if (caseDefinition.rateDiagnostic != RateDiagnosticKind::None)
    {
      rateDiagnosticStatistics = collectRateDiagnosticStatistics(caseDefinition, samples);
    }
    if (caseDefinition.validateAntiWindup)
    {
      antiWindupStatistics = collectAntiWindupStatistics(samples, caseDefinition.referenceEndStep, 0.05);
      antiWindupRecoveryOk = antiWindupStatistics.recovered &&
                             antiWindupStatistics.recoveryDurationS >= 0.0 &&
                             antiWindupStatistics.recoveryDurationS <= 3.0 + 1e-12;
      if (antiWindupStatisticsOutput != nullptr)
      {
        *antiWindupStatisticsOutput = antiWindupStatistics;
      }
    }

    if (caseDefinition.enableCircleTrajectory)
    {
      // G：第二圈逐个状态样本与同一时刻理想轨迹比较，包含 24 s 和 48 s 两个边界。
      circlePositionStatistics = collectCirclePositionErrorStatistics(samples, secondLapStartS, durationS);
    }

    if (caseDefinition.validateGustRecovery)
    {
      gustRecoveryStatistics = collectGustRecoveryStatistics(
          samples, caseDefinition.referencePositionAfterStepNedM, caseDefinition.gust.endTimeS, 0.15, 0.15);
      // G：固定工况在 5 s（第 5000 步）开始受扰，首个 1 ms 内仍是水平悬停输入。
      // 由真实速度增量检查对象是否确实受到 F/m，不只检查配置开关。
      constexpr std::size_t gustStartStep = 5000U;
      if (samples.size() > gustStartStep + 1U && std::isfinite(caseDefinition.integrationStepS) &&
          caseDefinition.integrationStepS > 0.0)
      {
        const BodyRateSample &onset = samples[gustStartStep];
        const BodyRateSample &afterFirstGustStep = samples[gustStartStep + 1U];
        expectedGustAccelerationNedMps2 =
            caseDefinition.gust.forceNedN / caseDefinition.model.rigidBody.translation.massKg;
        gustOnsetMeanAccelerationNedMps2 =
            (afterFirstGustStep.state.segment<3>(3) - onset.state.segment<3>(3)) / caseDefinition.integrationStepS;
        gustOnsetResponseOk = std::abs(onset.timeS - 5.0) <= 1e-12 &&
                             std::abs(afterFirstGustStep.timeS - onset.timeS - caseDefinition.integrationStepS) <= 1e-12 &&
                             expectedGustAccelerationNedMps2(1) > 0.0 &&
                             (gustOnsetMeanAccelerationNedMps2 - expectedGustAccelerationNedMps2).norm() <= 1e-8;
      }
    }

    // 阶跃首拍的控制记录已包含新请求，实际力矩则由这一时刻的实际桨速重算。
    // 原阶跃工况从水平悬停切换参考；恢复工况虽带初始倾角，四个初始实际桨速仍相等。
    // 两类工况的首拍机体系实际力矩均近似为零。
    const BodyRateSample &firstStepSample = samples[caseDefinition.referenceStartStep];
    const RigidBodyInput firstActualWrench = rotorSpeedsToWrench(firstStepSample.state.tail<4>(), caseDefinition.model.actuator);
    if (caseDefinition.validateHoverRecovery)
    {
      const double hoverThrustN = caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;
      initialStateOk = initialStateOk && std::abs(firstActualWrench.totalThrustN - hoverThrustN) <= 1e-10;
      checksOk = checksOk && initialStateOk;
    }
    // 所有工况共同验收计数、原始及归一化后的姿态范数、四桨命令保持。
    checksOk = checksOk && firstActualWrench.momentBodyNm.norm() <= 1e-10 &&
               observedUpdates == expectedUpdates && observedAttitudeUpdates == expectedAttitudeUpdates &&
               observedVelocityUpdates == expectedVelocityUpdates &&
               maxQuaternionNormError <= 1e-12 && maxRawQuaternionNormError <= 1e-12 &&
               maxCommandHoldDifferenceRadps <= 1e-12 &&
               maxRateMeasurementReconstructionErrorRadps <= 1e-12 &&
               maxRateMeasurementHoldDifferenceRadps <= 1e-12;
    const Eigen::Vector3d finalPositionNedM = samples.back().state.segment<3>(0);
    Eigen::Vector3d finalReferencePositionNedM = caseDefinition.referencePositionAfterStepNedM;
    if (caseDefinition.enableCircleTrajectory)
    {
      finalReferencePositionNedM = makeCircleTrajectoryReference(samples.back().timeS).positionNedM;
    }
    const double finalPositionErrorM = (finalReferencePositionNedM - finalPositionNedM).norm();
    bool positionDirectionOk = false;
    if (caseDefinition.enableVelocityControl)
    {
      // 位置和速度工况共用转换结果与各层保持检查。
      checksOk = checksOk && maxRateReferenceHoldDifferenceRadps <= 1e-12 &&
                 maxAttitudeReferenceHoldDifferenceRad <= 1e-12 &&
                 maxTotalThrustHoldDifferenceN <= 1e-12 &&
                 maxAccelerationConversionErrorMps2 <= 1e-10 &&
                 maxReferenceTiltRad <= caseDefinition.accelerationAttitude.maxTiltRad + 1e-12;
      if (caseDefinition.enablePositionControl)
      {
        if (caseDefinition.validateGustRecovery)
        {
          // G：恢复耗时从 6 s 撤去外扰计起，且须持续留在双带直到 24 s 记录末尾。
          checksOk = checksOk && caseDefinition.numIntegrationSteps == 24000U &&
                     std::abs(durationS - 24.0) <= 1e-12 &&
                     observedUpdates == 1200U && observedAttitudeUpdates == 600U && observedVelocityUpdates == 300U &&
                     expectedGustActiveSteps == 1000U && gustOnsetResponseOk &&
                     gustRecoveryStatistics.postGustSampleCount == 18001U &&
                     gustRecoveryStatistics.peakPositionErrorM <= 0.9 && gustRecoveryStatistics.recovered &&
                     gustRecoveryStatistics.recoveryDurationS <= 10.0;
        }
        else if (caseDefinition.enableCircleTrajectory)
        {
          // G：两组前馈对照采用同一窗口和门槛，不额外要求开组一定优于关组。
          checksOk = checksOk && caseDefinition.numIntegrationSteps == 48000U &&
                     std::abs(durationS - 48.0) <= 1e-12 &&
                     observedUpdates == 2400U && observedAttitudeUpdates == 1200U &&
                     observedVelocityUpdates == 600U && circlePositionStatistics.sampleCount == 24001U &&
                     circlePositionStatistics.rmseM <= 0.25 && circlePositionStatistics.peakErrorM <= 0.45;
        }
        else if (caseDefinition.validateHoverRecovery)
        {
          // 原周四 A 固定工况。末段取最大值，单个终点值不能代替整段收敛验收。
          checksOk = checksOk && caseDefinition.numIntegrationSteps == 30000U &&
                     std::abs(durationS - 30.0) <= 1e-12 &&
                     observedUpdates == 1500U && observedAttitudeUpdates == 750U &&
                     observedVelocityUpdates == 375U && hoverTailSamples == 2001U &&
                     peakPositionErrorM <= 0.8 && maxTailPositionErrorM <= 0.05 &&
                     maxTailVelocityNormMps <= 0.05 && maxTailAttitudeErrorRad <= 2.0 * kDegreesToRadians;
        }
        else
        {
          // 用终点位置减切换时的位置，得到阶跃后的净位移。每轴位移与该轴初始位置误差
          // 同号才算净位移方向正确，同时要求三维误差范数减小。
          const Eigen::Vector3d positionAtStepNedM = firstStepSample.state.segment<3>(0);
          const Eigen::Vector3d positionErrorAtStepNedM = caseDefinition.referencePositionAfterStepNedM - positionAtStepNedM;
          const Eigen::Vector3d displacementNedM = finalPositionNedM - positionAtStepNedM;
          positionDirectionOk = (displacementNedM.cwiseProduct(positionErrorAtStepNedM).array() > 0.0).all() &&
                                finalPositionErrorM < positionErrorAtStepNedM.norm();
          checksOk = checksOk && positionDirectionOk;
          if (caseDefinition.validatePositionStep)
          {
            // G：原周四 B 固定工况；末段取全窗口最大值，包含 20 s 终点。
            checksOk = checksOk && caseDefinition.numIntegrationSteps == 20000U &&
                       std::abs(durationS - 20.0) <= 1e-12 &&
                       observedUpdates == 1000U && observedAttitudeUpdates == 500U &&
                       observedVelocityUpdates == 250U && positionStepTailSamples == 2001U &&
                       maxTailPositionErrorM <= 0.10 && maxTailVelocityNormMps <= 0.06;
          }
        }
      }
      else
      {
        // 原周三 B 的速度阶跃验收门槛。
        checksOk = checksOk && maxTailVelocityErrorMps <= 0.06;
      }
    }
    else if (caseDefinition.enableAttitudeControl)
    {
      // 原周二 C 门槛为末 1 s 姿态误差不超过 1.5 度、角速度范数不超过 0.06 rad/s。
      // 内部角度统一用 rad 比较，打印时再转为度。
      checksOk = checksOk && maxTailAttitudeErrorRad <= 1.5 * kDegreesToRadians && maxTailRateNormRadps <= 0.06 && maxRateReferenceHoldDifferenceRadps <= 1e-12;
    }
    else if (caseDefinition.rateDiagnostic != RateDiagnosticKind::None)
    {
      const bool noiseCase = caseDefinition.rateDiagnostic == RateDiagnosticKind::Noise;
      const bool gainCase = caseDefinition.rateDiagnostic == RateDiagnosticKind::Gain;
      const bool delayCase = caseDefinition.rateDiagnostic == RateDiagnosticKind::Delay;
      const BodyRatePiParameters expectedController;
      const Eigen::Vector3d expectedKp = expectedController.kpNmPerRadps * (gainCase ? 1.5 : 1.0);
      Eigen::Vector3d expectedReferenceRadps{0.18, -0.14, 0.10};
      if (noiseCase)
      {
        expectedReferenceRadps.setZero();
      }
      const Eigen::Vector3d expectedFirstRawMomentNm = expectedKp.cwiseProduct(expectedReferenceRadps);
      const StateVector &initialState = samples.front().state;
      const Eigen::Quaterniond initialQNb{initialState(6), initialState(7), initialState(8), initialState(9)};
      const RigidBodyInput initialWrench = rotorSpeedsToWrench(initialState.tail<4>(), caseDefinition.model.actuator);
      const double hoverThrustN = caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;
      initialStateOk = initialState.segment<3>(0).norm() <= 1e-12 &&
                       initialState.segment<3>(3).norm() <= 1e-12 &&
                       initialState.segment<3>(10).norm() <= 1e-12 &&
                       shortestAttitudeErrorRad(Eigen::Quaterniond::Identity(), initialQNb) <= 1e-12 &&
                       std::abs(initialWrench.totalThrustN - hoverThrustN) <= 1e-10 &&
                       initialWrench.momentBodyNm.norm() <= 1e-10;
      checksOk = checksOk && initialStateOk && caseDefinition.numIntegrationSteps == 4000U &&
                 std::abs(caseDefinition.integrationStepS - 0.001) <= 1e-12 &&
                 caseDefinition.controlEveryNSteps == 20U && observedUpdates == 200U &&
                 observedAttitudeUpdates == 0U && observedVelocityUpdates == 0U &&
                 caseDefinition.referenceStartStep == (noiseCase ? 0U : 1000U) &&
                 caseDefinition.referenceEndStep == std::numeric_limits<std::size_t>::max() &&
                 (caseDefinition.referenceAfterStepRadps - expectedReferenceRadps).norm() <= 1e-12 &&
                 (caseDefinition.controller.kpNmPerRadps - expectedKp).norm() <= 1e-12 &&
                 (caseDefinition.controller.kiNmPerRad - expectedController.kiNmPerRad).norm() <= 1e-12 &&
                 (caseDefinition.controller.maxAbsMomentNm - expectedController.maxAbsMomentNm).norm() <= 1e-12 &&
                 (caseDefinition.controller.maxAbsIntegralMomentNm - expectedController.maxAbsIntegralMomentNm).norm() <= 1e-12 &&
                 caseDefinition.controller.enableAntiWindup &&
                 std::abs(caseDefinition.model.actuator.maxRotorSpeedRadps - 1000.0) <= 1e-12 &&
                 !caseDefinition.enableGust && !caseDefinition.enableCircleTrajectory &&
                 caseDefinition.rateMeasurement.usePreviousControlSample == delayCase &&
                 caseDefinition.rateMeasurement.enableRollNoise == noiseCase &&
                 (!caseDefinition.rateMeasurement.enableLowPass || noiseCase) &&
                 (firstStepSample.control.command.rawMomentNm - expectedFirstRawMomentNm).norm() <= 1e-10;
      if (noiseCase)
      {
        checksOk = checksOk && std::abs(caseDefinition.rateMeasurement.rollNoiseAmplitudeRadps - 0.05) <= 1e-12 &&
                   std::abs(caseDefinition.rateMeasurement.rollNoiseFrequencyHz - 12.5) <= 1e-12 &&
                   std::abs(caseDefinition.rateMeasurement.lowPassTimeConstantS - 0.040) <= 1e-12 &&
                   rateDiagnosticStatistics.rmsControlSamples == 100U && rateDiagnosticStatistics.rmsStateSamples == 2001U;
      }
      if (caseDefinition.rateDiagnostic == RateDiagnosticKind::Baseline)
      {
        // 保留既有 body_rate_step 的末段门槛；变体只核对诊断结构，实际改善不预设。
        checksOk = checksOk && (maxTailErrorRadps.array() <= 0.025).all();
        const std::size_t directionIndex = caseDefinition.referenceStartStep + caseDefinition.controlEveryNSteps;
        for (int axis = 0; axis < 3; ++axis)
        {
          checksOk = checksOk && samples[directionIndex].state(10 + axis) * expectedReferenceRadps(axis) > 0.0;
        }
      }
    }
    else if (caseDefinition.validateAntiWindup)
    {
      // G：固定工况、首拍接线、两层限幅及开启组恢复性能。
      const BodyRateSample &releaseSample = samples[caseDefinition.referenceEndStep];
      const StateVector &initialState = samples.front().state;
      const Eigen::Quaterniond initialQNb{initialState(6), initialState(7), initialState(8), initialState(9)};
      const RigidBodyInput initialWrench = rotorSpeedsToWrench(initialState.tail<4>(), caseDefinition.model.actuator);
      const double hoverThrustN = caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;
      initialStateOk = initialState.segment<3>(0).norm() <= 1e-12 &&
                       initialState.segment<3>(3).norm() <= 1e-12 &&
                       initialState.segment<3>(10).norm() <= 1e-12 &&
                       shortestAttitudeErrorRad(Eigen::Quaterniond::Identity(), initialQNb) <= 1e-12 &&
                       std::abs(initialWrench.totalThrustN - hoverThrustN) <= 1e-10 &&
                       initialWrench.momentBodyNm.norm() <= 1e-10;
      const BodyRatePiParameters expectedController;
      const Eigen::Vector3d expectedFirstRawMomentNm{0.0, 0.0, 0.432};
      const Eigen::Vector3d expectedFirstLimitedMomentNm{0.0, 0.0, 0.035};
      const Eigen::Vector3d expectedFirstStaticMomentNm{0.0, 0.0, 0.01924025};
      const double expectedFirstYawIntegralAfterNm = caseDefinition.controller.enableAntiWindup ? 0.0 : 0.00432;
      checksOk = checksOk && initialStateOk &&
                 !caseDefinition.enableAttitudeControl && !caseDefinition.enableVelocityControl &&
                 !caseDefinition.enablePositionControl && !caseDefinition.enableGust &&
                 !caseDefinition.enableCircleTrajectory && !caseDefinition.compareWithLegacyRollP &&
                 !caseDefinition.validateHoverRecovery && !caseDefinition.validatePositionStep &&
                 !caseDefinition.validateGustRecovery &&
                 !caseDefinition.rateMeasurement.usePreviousControlSample &&
                 !caseDefinition.rateMeasurement.enableRollNoise && !caseDefinition.rateMeasurement.enableLowPass &&
                 caseDefinition.numIntegrationSteps == 8000U &&
                 caseDefinition.referenceStartStep == 400U && caseDefinition.referenceEndStep == 2400U &&
                 std::abs(caseDefinition.integrationStepS - 0.001) <= 1e-12 &&
                 caseDefinition.controlEveryNSteps == 20U &&
                 std::abs(caseDefinition.model.actuator.maxRotorSpeedRadps - 610.0) <= 1e-12 &&
                 (caseDefinition.controller.maxAbsMomentNm - Eigen::Vector3d{0.15, 0.15, 0.035}).norm() <= 1e-12 &&
                 (caseDefinition.controller.kpNmPerRadps - expectedController.kpNmPerRadps).norm() <= 1e-12 &&
                 (caseDefinition.controller.kiNmPerRad - expectedController.kiNmPerRad).norm() <= 1e-12 &&
                 (caseDefinition.controller.maxAbsIntegralMomentNm - expectedController.maxAbsIntegralMomentNm).norm() <= 1e-12 &&
                 caseDefinition.controller.momentGapToleranceNm == expectedController.momentGapToleranceNm &&
                 (caseDefinition.referenceAfterStepRadps - Eigen::Vector3d{0.0, 0.0, 1.8}).norm() <= 1e-12 &&
                 observedUpdates == 400U && observedAttitudeUpdates == 0U && observedVelocityUpdates == 0U &&
                 antiWindupStatistics.postReleaseSamples == 5601U &&
                 (firstStepSample.control.command.rawMomentNm - expectedFirstRawMomentNm).norm() <= 1e-10 &&
                 (firstStepSample.control.command.limitedMomentNm - expectedFirstLimitedMomentNm).norm() <= 1e-10 &&
                 (firstStepSample.control.allocation.reconstructedWrench.momentBodyNm - expectedFirstStaticMomentNm).norm() <= 1e-10 &&
                 firstStepSample.control.integralBeforeNm.norm() <= 1e-12 &&
                 std::abs(firstStepSample.control.integralAfterNm(2) - expectedFirstYawIntegralAfterNm) <= 1e-12 &&
                 releaseSample.control.referenceRateRadps.norm() <= 1e-12 &&
                 controllerLimitedUpdates > 0U && allocationClippedUpdates > 0U;
      // 原 TODO 26 按本次明确委托完成（G）；-1 的未恢复哨兵不会被判为 3 s 内恢复。
      if (caseDefinition.controller.enableAntiWindup)
      {
        checksOk = checksOk && antiWindupRecoveryOk;
      }
    }
    else
    {
      // 首拍积分为零，PI 的原始力矩由三轴比例增益乘阶跃参考得到。
      Eigen::Vector3d expectedFirstRawMomentNm{0.0432, -0.0252, 0.0240};
      if (caseDefinition.compareWithLegacyRollP)
      {
        expectedFirstRawMomentNm = Eigen::Vector3d{0.04, 0.0, 0.0};
      }
      checksOk = checksOk && (firstStepSample.control.command.rawMomentNm - expectedFirstRawMomentNm).norm() <= 1e-10;
      // 查看阶跃后一个内环周期的真实角速度，验证各个非零目标轴的初始转动方向。
      const std::size_t directionIndex = std::min(caseDefinition.referenceStartStep + caseDefinition.controlEveryNSteps, caseDefinition.numIntegrationSteps);
      for (int axis = 0; axis < 3; ++axis)
      {
        if (caseDefinition.referenceAfterStepRadps(axis) != 0.0)
        {
          checksOk = checksOk && samples[directionIndex].state(10 + axis) * caseDefinition.referenceAfterStepRadps(axis) > 0.0;
        }
      }
      if (caseDefinition.compareWithLegacyRollP)
      {
        // 兼容工况以同输入请求差为主要门槛，末段角速度误差作为摘要数值输出。
        checksOk = checksOk && maxLegacyRequestDifferenceNm <= 1e-12;
      }
      else
      {
        // 正常三轴 PI 工况逐轴应用 0.025 rad/s 的末段最大误差门槛。
        checksOk = checksOk && (maxTailErrorRadps.array() <= 0.025).all();
      }
    }

    // 每个工况输出一行。先看计数确认各环是否按期更新，再看首拍参考和请求核对接线，
    // 最后用终点或末段指标核对实际响应。保持差描述命令在两个控制拍之间的最大变化。
    std::cout << std::setprecision(10) << "case=" << caseDefinition.name
              << " integration_steps=" << caseDefinition.numIntegrationSteps
              << " samples=" << samples.size()
              << " control_updates=" << observedUpdates
              << " expected_control_updates=" << expectedUpdates;
    if (caseDefinition.enableVelocityControl)
    {
      const Eigen::Vector3d finalVelocityNedMps = samples.back().state.segment<3>(3);
      std::cout << " attitude_updates=" << observedAttitudeUpdates
                << " expected_attitude_updates=" << expectedAttitudeUpdates
                << " velocity_updates=" << observedVelocityUpdates
                << " expected_velocity_updates=" << expectedVelocityUpdates;
      if (caseDefinition.enablePositionControl)
      {
        std::cout << " reference_position_ned_m=[" << finalReferencePositionNedM.transpose() << ']'
                  << " final_position_ned_m=[" << finalPositionNedM.transpose() << ']'
                  << " final_position_error_m=" << finalPositionErrorM;
        if (caseDefinition.validateGustRecovery)
        {
          std::cout << " initial_state_ok=" << (initialStateOk ? "true" : "false")
                    << " initial_position_ned_m=[" << samples.front().state.segment<3>(0).transpose() << ']'
                    << " initial_velocity_ned_mps=[" << samples.front().state.segment<3>(3).transpose() << ']'
                    << " initial_q_nb_wxyz=[" << samples.front().state.segment<4>(6).transpose() << ']'
                    << " gust_start_time_s=" << caseDefinition.gust.startTimeS
                    << " gust_end_time_s=" << caseDefinition.gust.endTimeS
                    << " gust_force_ned_n=[" << caseDefinition.gust.forceNedN.transpose() << ']'
                    << " expected_gust_acceleration_ned_mps2=[" << expectedGustAccelerationNedMps2.transpose() << ']'
                    << " expected_gust_active_steps=" << expectedGustActiveSteps
                    << " gust_onset_response_ok=" << (gustOnsetResponseOk ? "true" : "false")
                    << " gust_onset_mean_acceleration_ned_mps2=[" << gustOnsetMeanAccelerationNedMps2.transpose() << ']'
                    << " peak_position_error_m=" << gustRecoveryStatistics.peakPositionErrorM
                    << " post_gust_samples=" << gustRecoveryStatistics.postGustSampleCount
                    << " recovered=" << (gustRecoveryStatistics.recovered ? "true" : "false")
                    << " recovered_at_time_s=" << gustRecoveryStatistics.recoveredAtTimeS
                    << " recovery_duration_s=" << gustRecoveryStatistics.recoveryDurationS;
        }
        else if (caseDefinition.enableCircleTrajectory)
        {
          std::cout << " final_reference_time_s=" << samples.back().timeS
                    << " acceleration_feedforward_enabled=" << (caseDefinition.enableCircleAccelerationFeedforward ? "true" : "false")
                    << " initial_state_ok=" << (initialStateOk ? "true" : "false")
                    << " initial_position_ned_m=[" << samples.front().state.segment<3>(0).transpose() << ']'
                    << " initial_velocity_ned_mps=[" << samples.front().state.segment<3>(3).transpose() << ']'
                    << " initial_q_nb_wxyz=[" << samples.front().state.segment<4>(6).transpose() << ']'
                    << " second_lap_start_s=" << secondLapStartS
                    << " second_lap_end_s=" << durationS
                    << " second_lap_samples=" << circlePositionStatistics.sampleCount
                    << " second_lap_position_rmse_m=" << circlePositionStatistics.rmseM
                    << " second_lap_peak_position_error_m=" << circlePositionStatistics.peakErrorM;
        }
        else if (caseDefinition.validateHoverRecovery)
        {
          std::cout << " initial_state_ok=" << (initialStateOk ? "true" : "false")
                    << " initial_position_ned_m=[" << samples.front().state.segment<3>(0).transpose() << ']'
                    << " initial_velocity_ned_mps=[" << samples.front().state.segment<3>(3).transpose() << ']'
                    << " initial_q_nb_wxyz=[" << samples.front().state.segment<4>(6).transpose() << ']'
                    << " peak_position_error_m=" << peakPositionErrorM
                    << " tail_samples=" << hoverTailSamples
                    << " max_tail_position_error_m=" << maxTailPositionErrorM
                    << " max_tail_velocity_norm_mps=" << maxTailVelocityNormMps
                    << " max_tail_attitude_error_deg=" << maxTailAttitudeErrorRad * kRadiansToDegrees
                    << " max_tail_attitude_tracking_error_deg=" << maxTailAttitudeTrackingErrorRad * kRadiansToDegrees;
        }
        else
        {
          std::cout << " position_direction_ok=" << (positionDirectionOk ? "true" : "false");
          if (caseDefinition.validatePositionStep)
          {
            std::cout << " initial_state_ok=" << (initialStateOk ? "true" : "false")
                      << " initial_position_ned_m=[" << samples.front().state.segment<3>(0).transpose() << ']'
                      << " initial_velocity_ned_mps=[" << samples.front().state.segment<3>(3).transpose() << ']'
                      << " initial_q_nb_wxyz=[" << samples.front().state.segment<4>(6).transpose() << ']'
                      << " tail_samples=" << positionStepTailSamples
                      << " max_tail_position_error_m=" << maxTailPositionErrorM
                      << " max_tail_velocity_norm_mps=" << maxTailVelocityNormMps;
          }
        }
        std::cout << " position_limited_updates=" << positionLimitedUpdates
                  << " final_velocity_ned_mps=[" << finalVelocityNedMps.transpose() << ']';
      }
      else
      {
        std::cout << " max_tail_velocity_error_mps=" << maxTailVelocityErrorMps
                  << " final_velocity_ned_mps=[" << finalVelocityNedMps.transpose() << ']'
                  << " final_velocity_error_mps=" << (caseDefinition.referenceVelocityAfterStepNedMps - finalVelocityNedMps).norm();
      }
      std::cout << " first_reference_velocity_ned_mps=[" << firstStepSample.control.referenceVelocityNedMps.transpose() << ']'
                << " first_requested_acceleration_ned_mps2=[" << firstStepSample.control.velocityCommand.requestedAccelerationNedMps2.transpose() << ']'
                << " max_attitude_reference_hold_difference_rad=" << maxAttitudeReferenceHoldDifferenceRad
                << " max_total_thrust_hold_difference_n=" << maxTotalThrustHoldDifferenceN
                << " max_acceleration_conversion_error_mps2=" << maxAccelerationConversionErrorMps2
                << " max_reference_tilt_deg=" << maxReferenceTiltRad * kRadiansToDegrees
                << " acceleration_limited_updates=" << accelerationLimitedUpdates
                << " max_rate_reference_hold_difference_radps=" << maxRateReferenceHoldDifferenceRadps
                << " attitude_limited_updates=" << attitudeLimitedUpdates;
    }
    else if (caseDefinition.enableAttitudeControl)
    {
      // 终点误差是单个时刻的补充诊断，验收门槛仍使用上面累计的末段最大值。
      const Eigen::Quaterniond finalQNb{
          samples.back().state(6), samples.back().state(7), samples.back().state(8), samples.back().state(9)};
      std::cout << " attitude_updates=" << observedAttitudeUpdates
                << " expected_attitude_updates=" << expectedAttitudeUpdates
                << " max_tail_attitude_error_deg=" << maxTailAttitudeErrorRad * kRadiansToDegrees
                << " max_tail_rate_norm_radps=" << maxTailRateNormRadps
                << " final_attitude_error_deg=" << shortestAttitudeErrorRad(caseDefinition.qNbRefAfterStep, finalQNb) * kRadiansToDegrees
                << " first_reference_rate_radps=[" << firstStepSample.control.referenceRateRadps.transpose() << ']'
                << " max_rate_reference_hold_difference_radps=" << maxRateReferenceHoldDifferenceRadps
                << " attitude_limited_updates=" << attitudeLimitedUpdates;
    }
    else if (caseDefinition.rateDiagnostic != RateDiagnosticKind::None)
    {
      const char *kindName = caseDefinition.rateDiagnostic == RateDiagnosticKind::Baseline ? "baseline" :
                             caseDefinition.rateDiagnostic == RateDiagnosticKind::Gain ? "gain" :
                             caseDefinition.rateDiagnostic == RateDiagnosticKind::Delay ? "delay" : "noise";
      std::cout << " diagnostic_kind=" << kindName
                << " validation_scope=" << (caseDefinition.rateDiagnostic == RateDiagnosticKind::Baseline ? "baseline_tracking" : "diagnostic_structure")
                << " initial_state_ok=" << (initialStateOk ? "true" : "false")
                << " kp_multiplier=" << (caseDefinition.rateDiagnostic == RateDiagnosticKind::Gain ? 1.5 : 1.0)
                << " measurement_delay_s=" << (caseDefinition.rateMeasurement.usePreviousControlSample ? controlPeriodS : 0.0)
                << " roll_noise_enabled=" << (caseDefinition.rateMeasurement.enableRollNoise ? "true" : "false")
                << " low_pass_enabled=" << (caseDefinition.rateMeasurement.enableLowPass ? "true" : "false")
                << " max_measurement_reconstruction_error_radps=" << maxRateMeasurementReconstructionErrorRadps
                << " max_measurement_hold_difference_radps=" << maxRateMeasurementHoldDifferenceRadps;
      if (caseDefinition.rateDiagnostic == RateDiagnosticKind::Noise)
      {
        std::cout << " rms_window_start_s=" << durationS - 2.0 << " rms_window_end_s=" << durationS
                  << " rms_control_samples=" << rateDiagnosticStatistics.rmsControlSamples
                  << " rms_state_samples=" << rateDiagnosticStatistics.rmsStateSamples
                  << " roll_raw_moment_rms_nm=" << rateDiagnosticStatistics.rollRawMomentRmsNm
                  << " roll_limited_moment_rms_nm=" << rateDiagnosticStatistics.rollLimitedMomentRmsNm
                  << " roll_true_rate_rms_radps=" << rateDiagnosticStatistics.rollTrueRateRmsRadps;
      }
      else
      {
        std::cout << " rise_time_10_90_s=[" << rateDiagnosticStatistics.riseTime10To90S.transpose() << ']'
                  << " overshoot_pct=[" << rateDiagnosticStatistics.overshootPercent.transpose() << ']'
                  << " max_tail_error_radps=[" << maxTailErrorRadps.transpose() << ']';
      }
    }
    else if (caseDefinition.validateAntiWindup)
    {
      const BodyRateSample &releaseSample = samples[caseDefinition.referenceEndStep];
      const RigidBodyInput releaseActualWrench = rotorSpeedsToWrench(
          releaseSample.state.tail<4>(), caseDefinition.model.actuator);
      // 四元组顺序明确为原始、控制器限幅后、静态重构、实际电机力矩，均为 N*m。
      std::cout << " anti_windup_enabled=" << (caseDefinition.controller.enableAntiWindup ? "true" : "false")
                << " initial_state_ok=" << (initialStateOk ? "true" : "false")
                << " reference_start_time_s=" << firstStepSample.timeS
                << " reference_release_time_s=" << releaseSample.timeS
                << " yaw_moment_order=[raw limited static actual]"
                << " first_yaw_moments_nm=[" << firstStepSample.control.command.rawMomentNm(2) << ' '
                << firstStepSample.control.command.limitedMomentNm(2) << ' '
                << firstStepSample.control.allocation.reconstructedWrench.momentBodyNm(2) << ' '
                << firstActualWrench.momentBodyNm(2) << ']'
                << " release_yaw_moments_nm=[" << releaseSample.control.command.rawMomentNm(2) << ' '
                << releaseSample.control.command.limitedMomentNm(2) << ' '
                << releaseSample.control.allocation.reconstructedWrench.momentBodyNm(2) << ' '
                << releaseActualWrench.momentBodyNm(2) << ']'
                << " first_yaw_integral_before_after_nm=[" << firstStepSample.control.integralBeforeNm(2) << ' '
                << firstStepSample.control.integralAfterNm(2) << ']'
                << " release_yaw_integral_before_after_nm=[" << antiWindupStatistics.yawIntegralBeforeReleaseNm << ' '
                << releaseSample.control.integralAfterNm(2) << ']'
                << " max_abs_yaw_integral_before_release_nm=" << antiWindupStatistics.maxAbsYawIntegralBeforeReleaseNm
                << " release_actual_yaw_rate_radps=" << releaseSample.state(12)
                << " yaw_rate_band_radps=0.05"
                << " post_release_samples=" << antiWindupStatistics.postReleaseSamples
                << " recovered=" << (antiWindupStatistics.recovered ? "true" : "false")
                << " recovered_at_time_s=" << antiWindupStatistics.recoveredAtTimeS
                << " recovery_duration_s=" << antiWindupStatistics.recoveryDurationS
                << " recovery_within_3s=" << (antiWindupRecoveryOk ? "true" : "false");
    }
    else
    {
      std::cout << " max_tail_error_radps=[" << maxTailErrorRadps.transpose() << ']';
    }

    // 最后附上首拍请求、实际力矩、范数诊断以及两类内环约束计数。
    std::cout << " final_rate_radps=[" << samples.back().state.segment<3>(10).transpose() << ']'
              << " first_raw_moment_nm=[" << firstStepSample.control.command.rawMomentNm.transpose() << ']'
              << " first_actual_moment_nm=[" << firstActualWrench.momentBodyNm.transpose() << ']'
              << " max_quaternion_norm_error=" << maxQuaternionNormError
              << " max_raw_quaternion_norm_error=" << maxRawQuaternionNormError
              << " max_command_hold_difference_radps=" << maxCommandHoldDifferenceRadps
              << " controller_limited_updates=" << controllerLimitedUpdates
              << " allocation_clipped_updates=" << allocationClippedUpdates;
    if (caseDefinition.compareWithLegacyRollP)
    {
      std::cout << " max_legacy_request_difference_nm=" << maxLegacyRequestDifferenceNm;
    }
    // --validate 将累计检查结果显示为 PASS/FAIL，普通摘要模式显示 NOT_REQUESTED。
    // checksOk 返回给 main，由入口决定启用验收时的最终退出码。
    std::cout << " validation=" << (validate ? (checksOk ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';
    return checksOk;
  }

  // 原周五 B 的两组比较外围按本次明确委托补齐（G），只读同一次运行返回的统计。
  bool summarizeAntiWindupComparison(
      const BodyRateCase &onCase, const AntiWindupStatistics &onStatistics,
      const BodyRateCase &offCase, const AntiWindupStatistics &offStatistics,
      bool individualChecksOk, bool validate)
  {
    const BodyRatePiParameters &onController = onCase.controller;
    const BodyRatePiParameters &offController = offCase.controller;
    const ActuatedRigidBodyParameters &onModel = onCase.model;
    const ActuatedRigidBodyParameters &offModel = offCase.model;
    // 名称及冻结开关以外，实际使用的模型、控制、参考、初态与调度须相同。
    const bool sameInputs =
        onCase.validateAntiWindup && offCase.validateAntiWindup &&
        onController.enableAntiWindup && !offController.enableAntiWindup &&
        (onController.kpNmPerRadps - offController.kpNmPerRadps).norm() <= 1e-12 &&
        (onController.kiNmPerRad - offController.kiNmPerRad).norm() <= 1e-12 &&
        (onController.maxAbsMomentNm - offController.maxAbsMomentNm).norm() <= 1e-12 &&
        (onController.maxAbsIntegralMomentNm - offController.maxAbsIntegralMomentNm).norm() <= 1e-12 &&
        onController.momentGapToleranceNm == offController.momentGapToleranceNm &&
        onModel.rigidBody.translation.massKg == offModel.rigidBody.translation.massKg &&
        (onModel.rigidBody.rotation.principalInertiaKgM2 - offModel.rigidBody.rotation.principalInertiaKgM2).norm() <= 1e-12 &&
        onModel.motor.timeConstantS == offModel.motor.timeConstantS &&
        onModel.actuator.armLengthM == offModel.actuator.armLengthM &&
        onModel.actuator.thrustCoefficientNPerRadpsSquared == offModel.actuator.thrustCoefficientNPerRadpsSquared &&
        onModel.actuator.torqueCoefficientNmPerRadpsSquared == offModel.actuator.torqueCoefficientNmPerRadpsSquared &&
        onModel.actuator.maxRotorSpeedRadps == offModel.actuator.maxRotorSpeedRadps &&
        (onCase.initialPositionNedM - offCase.initialPositionNedM).norm() <= 1e-12 &&
        (onCase.initialVelocityNedMps - offCase.initialVelocityNedMps).norm() <= 1e-12 &&
        shortestAttitudeErrorRad(onCase.initialQNb, offCase.initialQNb) <= 1e-12 &&
        (onCase.referenceAfterStepRadps - offCase.referenceAfterStepRadps).norm() <= 1e-12 &&
        onCase.referenceStartStep == offCase.referenceStartStep &&
        onCase.referenceEndStep == offCase.referenceEndStep &&
        onCase.numIntegrationSteps == offCase.numIntegrationSteps &&
        onCase.integrationStepS == offCase.integrationStepS &&
        onCase.controlEveryNSteps == offCase.controlEveryNSteps;
    // 本人此前选择 Before；比较撤回前累计积分的绝对值，峰值同时输出作诊断。
    const double onIntegralMagnitudeNm = std::abs(onStatistics.yawIntegralBeforeReleaseNm);
    const double offIntegralMagnitudeNm = std::abs(offStatistics.yawIntegralBeforeReleaseNm);
    constexpr double integralComparisonToleranceNm = 1e-12;
    const bool integralAccumulationSmaller =
        onIntegralMagnitudeNm + integralComparisonToleranceNm < offIntegralMagnitudeNm;
    const bool onRecoveryOk = onStatistics.recovered &&
                              onStatistics.recoveryDurationS >= 0.0 &&
                              onStatistics.recoveryDurationS <= 3.0 + 1e-12;
    // 关闭组未恢复仍按原计划记录；它的结构与限幅检查须通过。
    const bool checksOk = individualChecksOk && sameInputs &&
                          integralAccumulationSmaller && onRecoveryOk;
    std::cout << std::setprecision(10)
              << "comparison=anti_windup"
              << " individual_cases_ok=" << (individualChecksOk ? "true" : "false")
              << " same_inputs=" << (sameInputs ? "true" : "false")
              << " on_abs_integral_before_release_nm=" << onIntegralMagnitudeNm
              << " off_abs_integral_before_release_nm=" << offIntegralMagnitudeNm
              << " on_peak_abs_integral_before_release_nm=" << onStatistics.maxAbsYawIntegralBeforeReleaseNm
              << " off_peak_abs_integral_before_release_nm=" << offStatistics.maxAbsYawIntegralBeforeReleaseNm
              << " integral_accumulation_smaller=" << (integralAccumulationSmaller ? "true" : "false")
              << " on_recovered=" << (onStatistics.recovered ? "true" : "false")
              << " on_recovery_duration_s=" << onStatistics.recoveryDurationS
              << " off_recovered=" << (offStatistics.recovered ? "true" : "false")
              << " off_recovery_duration_s=" << offStatistics.recoveryDurationS
              << " validation=" << (validate ? (checksOk ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';
    return checksOk;
  }

  // 原周六 A 共同向量的导出外围（G）。调用已有函数，记录输入与实际返回值。
  // 三组加速度、三组姿态、一组三轴请求和两组饱和积分；此处只导出实际返回值。
  void writeCascadeCommonVectorsJson(const std::filesystem::path &outputPath)
  {
    if (outputPath.empty() || std::filesystem::exists(outputPath))
    {
      throw std::invalid_argument("common-vector JSON requires a new output file path");
    }
    struct AccelerationInput
    {
      const char *name;
      Eigen::Vector3d requestedAccelerationNedMps2;
    };
    const std::vector<AccelerationInput> inputs{
        {"acceleration_hover", Eigen::Vector3d{0.0, 0.0, 0.0}},
        {"acceleration_east", Eigen::Vector3d{0.0, 1.0, 0.0}},
        {"acceleration_up", Eigen::Vector3d{0.0, 0.0, -1.0}}};
    const double massKg = 1.5;
    const double yawRefRad = 0.0;
    const AccelerationAttitudeParameters parameters;
    const AttitudePParameters attitudeParameters;
    const AttitudePController attitudeController(attitudeParameters);
    struct AttitudeInput
    {
      const char *name;
      Eigen::Quaterniond actualQNb;
      Eigen::Quaterniond referenceQNb;
    };
    // 当前机头朝东；右乘正 8 度滚转，表示绕当前机体前轴转动。
    const Eigen::Quaterniond actualQNb{Eigen::AngleAxisd(90.0 * kDegreesToRadians, Eigen::Vector3d::UnitZ())};
    const Eigen::Quaterniond bodyRoll{Eigen::AngleAxisd(8.0 * kDegreesToRadians, Eigen::Vector3d::UnitX())};
    const Eigen::Quaterniond referenceQNb = actualQNb * bodyRoll;
    Eigen::Quaterniond negativeActualQNb = actualQNb;
    negativeActualQNb.coeffs() *= -1.0; // 四个分量整体换号，不是改变物理姿态。
    Eigen::Quaterniond negativeReferenceQNb = referenceQNb;
    negativeReferenceQNb.coeffs() *= -1.0;
    const std::vector<AttitudeInput> attitudeInputs{
        {"attitude_yaw90_body_roll8", actualQNb, referenceQNb},
        {"attitude_yaw90_neg_actual", negativeActualQNb, referenceQNb},
        {"attitude_yaw90_neg_reference", actualQNb, negativeReferenceQNb}};

    // 先在内存中组织完整数据；全部调用和有限值检查完成后才创建输出文件。
    std::ostringstream json;
    json << std::setprecision(17);
    const auto writeVector = [&json](const Eigen::Vector3d &value)
    {
      json << '[' << value(0) << ',' << value(1) << ',' << value(2) << ']';
    };
    const auto writeQuaternion = [&json](const Eigen::Quaterniond &value)
    {
      // 文件显式使用 w/x/y/z；Eigen coeffs() 的存储顺序是 x/y/z/w。
      json << '[' << value.w() << ',' << value.x() << ',' << value.y() << ',' << value.z() << ']';
    };
    const auto writeMatrix = [&json](const Eigen::Matrix3d &value)
    {
      json << '[';
      for (int row = 0; row < 3; ++row)
      {
        if (row > 0)
        {
          json << ',';
        }
        json << '[' << value(row, 0) << ',' << value(row, 1) << ',' << value(row, 2) << ']';
      }
      json << ']';
    };
    const auto writeRotorVector = [&json](const Eigen::Vector4d &value)
    {
      json << '[' << value(0) << ',' << value(1) << ',' << value(2) << ',' << value(3) << ']';
    };
    const auto writeRateInput = [&json, &writeVector](const BodyRatePiParameters &controllerParameters,
                                                    const Eigen::Vector3d &referenceRateRadps,
                                                    const Eigen::Vector3d &measuredRateRadps)
    {
      json << "\"reference_rate_radps\":";
      writeVector(referenceRateRadps);
      json << ",\"measured_rate_radps\":";
      writeVector(measuredRateRadps);
      json << ",\"controller_parameters\":{\"kp_nm_per_radps\":";
      writeVector(controllerParameters.kpNmPerRadps);
      json << ",\"ki_nm_per_rad\":";
      writeVector(controllerParameters.kiNmPerRad);
      json << ",\"max_abs_moment_nm\":";
      writeVector(controllerParameters.maxAbsMomentNm);
      json << ",\"max_abs_integral_moment_nm\":";
      writeVector(controllerParameters.maxAbsIntegralMomentNm);
      json << ",\"moment_gap_tolerance_nm\":" << controllerParameters.momentGapToleranceNm
           << ",\"enable_anti_windup\":" << (controllerParameters.enableAntiWindup ? "true" : "false") << '}';
    };
    const auto writeRateOutput = [&json, &writeVector](const BodyRateMomentCommand &command,
                                                     const Eigen::Vector3d &integralBeforeNm,
                                                     const Eigen::Vector3d &integralAfterComputeNm)
    {
      if (!command.rateErrorRadps.allFinite() || !command.rawMomentNm.allFinite() ||
          !command.limitedMomentNm.allFinite() || !integralBeforeNm.allFinite() || !integralAfterComputeNm.allFinite())
      {
        throw std::runtime_error("common-vector rate outputs must remain finite");
      }
      json << "\"rate_error_radps\":";
      writeVector(command.rateErrorRadps);
      json << ",\"raw_moment_nm\":";
      writeVector(command.rawMomentNm);
      json << ",\"limited_moment_nm\":";
      writeVector(command.limitedMomentNm);
      json << ",\"integral_before_nm\":";
      writeVector(integralBeforeNm);
      json << ",\"integral_after_compute_nm\":";
      writeVector(integralAfterComputeNm);
    };
    json << "{\n  \"schema_version\":3,\n  \"scope\":\"cascade_common_vectors\",\n"
         << "  \"gravity_mps2\":" << kStandardGravityMps2 << ",\n"
         << "  \"limits\":{\"max_horizontal_acceleration_mps2\":" << parameters.maxHorizontalAccelerationMps2
         << ",\"max_abs_down_acceleration_mps2\":" << parameters.maxAbsDownAccelerationMps2
         << ",\"max_tilt_rad\":" << parameters.maxTiltRad << "},\n"
         << "  \"attitude_parameters\":{\"kp_per_s\":";
    writeVector(attitudeParameters.kpPerS);
    json << ",\"max_abs_reference_rate_radps\":";
    writeVector(attitudeParameters.maxAbsReferenceRateRadps);
    json << "},\n  \"cases\":[\n";
    for (std::size_t index = 0U; index < inputs.size(); ++index)
    {
      const AccelerationInput &input = inputs[index];
      const AccelerationAttitudeCommand command = accelerationToAttitude(
          input.requestedAccelerationNedMps2, yawRefRad, massKg, parameters);
      const Eigen::Matrix3d rotationNb = command.qNbRef.toRotationMatrix();
      if (!command.limitedAccelerationNedMps2.allFinite() || !rotationNb.allFinite() ||
          !std::isfinite(command.totalThrustN) || command.totalThrustN <= 0.0)
      {
        throw std::runtime_error("common-vector outputs must be finite with positive thrust");
      }
      json << "    {\"name\":\"" << input.name << "\",\"input\":{\"requested_acceleration_ned_mps2\":";
      writeVector(input.requestedAccelerationNedMps2);
      json << ",\"yaw_ref_rad\":" << yawRefRad << ",\"mass_kg\":" << massKg
           << "},\"output\":{\"limited_acceleration_ned_mps2\":";
      writeVector(command.limitedAccelerationNedMps2);
      json << ",\"total_thrust_n\":" << command.totalThrustN << ",\"rotation_nb\":";
      // 按行输出 B->N 矩阵；第三列仍是机体 Down 轴在 NED 中的方向。
      writeMatrix(rotationNb);
      json << "}},\n"; // 后面还接三组姿态输入。
    }
    for (std::size_t index = 0U; index < attitudeInputs.size(); ++index)
    {
      const AttitudeInput &input = attitudeInputs[index];
      // compute 的参数顺序为目标在前、当前在后；直接记录控制器的实际返回值。
      const AttitudeRateCommand command = attitudeController.compute(input.referenceQNb, input.actualQNb);
      const Eigen::Matrix3d errorRotationBody = command.errorQuaternion.toRotationMatrix();
      if (!command.errorQuaternion.coeffs().allFinite() || !errorRotationBody.allFinite() ||
          !command.rawReferenceRateRadps.allFinite() || !command.limitedReferenceRateRadps.allFinite())
      {
        throw std::runtime_error("common-vector attitude outputs must remain finite");
      }
      json << "    {\"name\":\"" << input.name << "\",\"input\":{\"q_nb_wxyz\":";
      writeQuaternion(input.actualQNb);
      json << ",\"q_nb_ref_wxyz\":";
      writeQuaternion(input.referenceQNb);
      json << "},\"output\":{\"error_quaternion_wxyz\":";
      writeQuaternion(command.errorQuaternion);
      json << ",\"error_rotation_body\":";
      writeMatrix(errorRotationBody);
      json << ",\"raw_reference_rate_radps\":";
      writeVector(command.rawReferenceRateRadps);
      json << ",\"limited_reference_rate_radps\":";
      writeVector(command.limitedReferenceRateRadps);
      json << "}},\n"; // 后面还接三轴请求与饱和积分。
    }

    // 三轴请求只调用 compute，前后都记录积分成员，以核对 compute 没有更新积分。
    const BodyRatePiParameters rateParameters;
    BodyRatePiController rateController(rateParameters);
    const Eigen::Vector3d rateReferenceRadps{0.18, -0.14, 0.10};
    const Eigen::Vector3d rateMeasurementRadps{0.02, -0.04, 0.01};
    const Eigen::Vector3d rateIntegralBeforeNm = rateController.integralMomentNm();
    const BodyRateMomentCommand rateCommand = rateController.compute(rateReferenceRadps, rateMeasurementRadps);
    const Eigen::Vector3d rateIntegralAfterComputeNm = rateController.integralMomentNm();
    json << "    {\"name\":\"rate_mixed_request\",\"input\":{";
    writeRateInput(rateParameters, rateReferenceRadps, rateMeasurementRadps);
    json << "},\"output\":{";
    writeRateOutput(rateCommand, rateIntegralBeforeNm, rateIntegralAfterComputeNm);
    json << "}},\n";

    // 首拍静态链：每组新建 PI，compute -> 实际静态分配 -> updateIntegral，仅更新一次。
    // 复用原周五 B 参数；不推进动力学，也不把实际电机滞后力矩当作饱和判据。
    const double controlPeriodS = 0.020;
    for (std::size_t index = 0U; index < 2U; ++index)
    {
      const bool enableAntiWindup = index == 0U;
      const BodyRateCase caseDefinition = makeAntiWindupCase(enableAntiWindup);
      const char *name = enableAntiWindup ? "integral_saturation_on" : "integral_saturation_off";
      const QuadrotorActuatorParameters &actuator = caseDefinition.model.actuator;
      const Eigen::Vector3d measuredRateRadps = Eigen::Vector3d::Zero();
      BodyRatePiController controller(caseDefinition.controller);
      const Eigen::Vector3d integralBeforeNm = controller.integralMomentNm();
      const BodyRateMomentCommand command = controller.compute(caseDefinition.referenceAfterStepRadps, measuredRateRadps);
      const Eigen::Vector3d integralAfterComputeNm = controller.integralMomentNm();
      RigidBodyInput requestedWrench;
      requestedWrench.totalThrustN = caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;
      requestedWrench.momentBodyNm = command.limitedMomentNm;
      const StaticAllocationResult allocation = allocateStaticWrench(requestedWrench, actuator);
      controller.updateIntegral(command, allocation.reconstructedWrench.momentBodyNm, controlPeriodS);
      const Eigen::Vector3d integralAfterUpdateNm = controller.integralMomentNm();
      if (!allocation.rawRotorThrustN.allFinite() || !allocation.limitedRotorThrustN.allFinite() ||
          !allocation.commandRotorSpeedRadps.allFinite() || !allocation.reconstructedWrench.momentBodyNm.allFinite() ||
          !std::isfinite(allocation.reconstructedWrench.totalThrustN) || !integralAfterUpdateNm.allFinite())
      {
        throw std::runtime_error("common-vector allocation and integral outputs must remain finite");
      }
      json << "    {\"name\":\"" << name << "\",\"input\":{";
      writeRateInput(caseDefinition.controller, caseDefinition.referenceAfterStepRadps, measuredRateRadps);
      json << ",\"control_period_s\":" << controlPeriodS
           << ",\"mass_kg\":" << caseDefinition.model.rigidBody.translation.massKg
           << ",\"requested_total_thrust_n\":" << requestedWrench.totalThrustN
           << ",\"actuator_parameters\":{\"arm_length_m\":" << actuator.armLengthM
           << ",\"thrust_coefficient_n_per_radps_squared\":" << actuator.thrustCoefficientNPerRadpsSquared
           << ",\"torque_coefficient_nm_per_radps_squared\":" << actuator.torqueCoefficientNmPerRadpsSquared
           << ",\"max_rotor_speed_radps\":" << actuator.maxRotorSpeedRadps << "}},\"output\":{";
      writeRateOutput(command, integralBeforeNm, integralAfterComputeNm);
      json << ",\"integral_after_update_nm\":";
      writeVector(integralAfterUpdateNm);
      json << ",\"raw_rotor_thrust_n\":";
      writeRotorVector(allocation.rawRotorThrustN);
      json << ",\"limited_rotor_thrust_n\":";
      writeRotorVector(allocation.limitedRotorThrustN);
      json << ",\"command_rotor_speed_radps\":";
      writeRotorVector(allocation.commandRotorSpeedRadps);
      json << ",\"reconstructed_total_thrust_n\":" << allocation.reconstructedWrench.totalThrustN
           << ",\"reconstructed_moment_nm\":";
      writeVector(allocation.reconstructedWrench.momentBodyNm);
      json << ",\"allocation_is_feasible\":" << (allocation.isFeasible ? "true" : "false")
           << "}}" << (index + 1U < 2U ? ",\n" : "\n");
    }
    json << "  ]\n}\n";
    if (outputPath.has_parent_path())
    {
      std::filesystem::create_directories(outputPath.parent_path());
    }
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(outputPath);
    output << json.str();
    output.close();
    // 导出成功不等于跨语言比较通过；PASS 由独立比较脚本读取真实导出文件后给出。
    std::cout << "common_vectors_json=" << std::filesystem::absolute(outputPath).string()
              << " common_vectors=" << inputs.size() + attitudeInputs.size() + 3U << " scope=cascade_common_vectors\n";
  }

  // 按本人本次查看演化曲线的要求添加（G）。仅导出已生成的样本，不重新推进动力学。
  // state 是整步真值，control 是该时刻控制更新后的保持量；终点只保留最后一拍的控制记录。
  void writeBodyRateTrajectoryCsv(const std::filesystem::path &outputPath,
                                  const BodyRateCase &caseDefinition,
                                  const std::vector<BodyRateSample> &samples)
  {
    if (std::filesystem::exists(outputPath))
    {
      throw std::runtime_error("trajectory CSV already exists; choose a new output path");
    }
    if (outputPath.has_parent_path())
    {
      std::filesystem::create_directories(outputPath.parent_path());
    }
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(outputPath);
    output << std::setprecision(17)
           << "case_name,time_s,position_n_m,position_e_m,position_d_m,"
           << "velocity_n_mps,velocity_e_mps,velocity_d_mps,q_w,q_x,q_y,q_z,"
           << "rate_x_radps,rate_y_radps,rate_z_radps,"
           << "rotor_1_radps,rotor_2_radps,rotor_3_radps,rotor_4_radps,"
           << "reference_position_n_m,reference_position_e_m,reference_position_d_m,"
           << "reference_velocity_n_mps,reference_velocity_e_mps,reference_velocity_d_mps,"
           << "reference_q_w,reference_q_x,reference_q_y,reference_q_z,"
           << "reference_rate_x_radps,reference_rate_y_radps,reference_rate_z_radps,"
           << "command_rotor_1_radps,command_rotor_2_radps,command_rotor_3_radps,command_rotor_4_radps,"
           << "requested_thrust_n,actual_thrust_n\n";
    for (std::size_t index = 0U; index < samples.size(); ++index)
    {
      const BodyRateSample &sample = samples[index];
      Eigen::Vector3d referencePositionNedM = Eigen::Vector3d::Zero();
      if (caseDefinition.enablePositionControl)
      {
        const std::size_t loopStep = std::min(index, caseDefinition.numIntegrationSteps - 1U);
        const std::size_t latestOuterStep = loopStep - loopStep % caseDefinition.velocityEveryNSteps;
        if (caseDefinition.enableCircleTrajectory)
        {
          // 导出控制拍保持的位置参考；当前理想轨迹误差仍由摘要按 sample.timeS 单独计算。
          const double latestOuterTimeS = static_cast<double>(latestOuterStep) * caseDefinition.integrationStepS;
          referencePositionNedM = makeCircleTrajectoryReference(latestOuterTimeS).positionNedM;
        }
        else if (latestOuterStep >= caseDefinition.referenceStartStep)
        {
          referencePositionNedM = caseDefinition.referencePositionAfterStepNedM;
        }
      }
      output << caseDefinition.name << ',' << sample.timeS;
      for (int stateIndex = 0; stateIndex < 17; ++stateIndex)
      {
        output << ',' << sample.state(stateIndex);
      }
      for (int axis = 0; axis < 3; ++axis)
      {
        output << ',' << referencePositionNedM(axis);
      }
      for (int axis = 0; axis < 3; ++axis)
      {
        output << ',' << sample.control.referenceVelocityNedMps(axis);
      }
      const Eigen::Quaterniond &qRef = sample.control.qNbRef;
      output << ',' << qRef.w() << ',' << qRef.x() << ',' << qRef.y() << ',' << qRef.z();
      for (int axis = 0; axis < 3; ++axis)
      {
        output << ',' << sample.control.referenceRateRadps(axis);
      }
      for (int rotor = 0; rotor < 4; ++rotor)
      {
        output << ',' << sample.control.allocation.commandRotorSpeedRadps(rotor);
      }
      const RigidBodyInput actualWrench = rotorSpeedsToWrench(sample.state.tail<4>(), caseDefinition.model.actuator);
      output << ',' << sample.control.totalThrustN << ',' << actualWrench.totalThrustN << '\n';
    }
    output.close();
    std::cout << "trajectory_csv=" << std::filesystem::absolute(outputPath).string()
              << " trajectory_rows=" << samples.size() << '\n';
  }

} // namespace aerial_control

int main(int argc, char *argv[])
{
  try
  {
    // --case hover_recovery 只运行 30 s 悬停恢复。加上 --validate 时，摘要显示 PASS/FAIL，
    // 且有任何选中工况检查失败便返回非零退出码。
    bool validate = false;
    std::string selectedCase;
    std::filesystem::path trajectoryCsvPath;
    std::filesystem::path commonVectorsJsonPath;
    // 从 argv[1] 开始解析选项，argv[0] 是程序名称。
    for (int index = 1; index < argc; ++index)
    {
      const std::string argument = argv[index];
      if (argument == "--help")
      {
        std::cout << "quadrotor_cascade_demo [--case NAME] [--validate] [--trajectory-csv OUTPUT.csv]\n"
                  << "quadrotor_cascade_demo --common-vectors OUTPUT.json\n"
                  << "Cases: rate_p_compatibility, body_rate_step, attitude_step, velocity_step, position_direction, "
                  << "hover_recovery, position_step, circle_ff_on, circle_ff_off, gust_recovery, anti_windup_on, anti_windup_off, "
                  << "body_rate_gain_1p5, body_rate_delay_20ms, roll_noise_raw, roll_noise_lpf_40ms\n"
                  << "Group: --case anti_windup_comparison runs both anti-windup cases and their comparison.\n"
                  << "Group: --case rate_diagnostics runs the baseline, gain, delay and two noise cases.\n"
                  << "--common-vectors exports nine acceleration, attitude, rate and integral cases without a simulation.\n"
                  << "No arguments: body_rate_step summary. --validate alone: all cases.\n";
        return 0;
      }
      if (argument == "--validate")
      {
        validate = true;
      }
      else if (argument == "--case" && index + 1 < argc)
      {
        // 将下一个参数读取为工况名，递增索引使主循环继续处理后续选项。
        selectedCase = argv[++index];
      }
      else if (argument == "--common-vectors" && commonVectorsJsonPath.empty() && index + 1 < argc)
      {
        const std::string outputArgument = argv[++index];
        if (outputArgument.empty() || outputArgument.rfind("--", 0U) == 0U)
        {
          throw std::invalid_argument("--common-vectors requires an output JSON path");
        }
        commonVectorsJsonPath = outputArgument;
      }
      else if (argument == "--trajectory-csv" && trajectoryCsvPath.empty() && index + 1 < argc)
      {
        const std::string outputArgument = argv[++index];
        if (outputArgument.empty() || outputArgument.rfind("--", 0U) == 0U)
        {
          throw std::invalid_argument("--trajectory-csv requires an output CSV path");
        }
        trajectoryCsvPath = outputArgument;
      }
      else
      {
        throw std::invalid_argument("unknown or incomplete argument: " + argument);
      }
    }
    if (!commonVectorsJsonPath.empty())
    {
      if (!selectedCase.empty() || validate || !trajectoryCsvPath.empty())
      {
        throw std::invalid_argument("--common-vectors must be used without --case, --validate or --trajectory-csv");
      }
      aerial_control::writeCascadeCommonVectorsJson(commonVectorsJsonPath);
      return 0;
    }
    const bool runAntiWindupComparison = selectedCase == "anti_windup_comparison";
    const bool runRateDiagnostics = selectedCase == "rate_diagnostics";
    const bool runNamedGroup = runAntiWindupComparison || runRateDiagnostics;
    if (!trajectoryCsvPath.empty() && (selectedCase.empty() || runNamedGroup))
    {
      throw std::invalid_argument("--trajectory-csv requires a single explicit --case NAME");
    }
    // 无参数时打印 body_rate_step 摘要。
    // 单独使用 --validate 时工况名保持为空，下方循环依次运行全部工况。
    if (selectedCase.empty() && !validate)
    {
      selectedCase = "body_rate_step";
    }
    bool found = false; // 是否找到了需要运行的命名工况。
    bool allPassed = true; // 汇总所有选中工况的检查结果。
    // cases 在比较结束前保持存在，两个指针只引用此只读列表中的配置。
    const std::vector<aerial_control::BodyRateCase> cases = aerial_control::makeBodyRateCases();
    const aerial_control::BodyRateCase *antiWindupOnCase = nullptr;
    const aerial_control::BodyRateCase *antiWindupOffCase = nullptr;
    aerial_control::AntiWindupStatistics antiWindupOnStatistics;
    aerial_control::AntiWindupStatistics antiWindupOffStatistics;
    bool antiWindupOnPassed = false;
    bool antiWindupOffPassed = false;
    // caseDefinition 引用工况列表中的当前配置，再以 const 引用传给仿真函数。
    // 主调用链在这里连接，先生成样本，再交给摘要函数验收。
    for (const aerial_control::BodyRateCase &caseDefinition : cases)
    {
      // 命名组按诊断类别选择；普通名称选择单个工况，空名称运行全部。
      if (runAntiWindupComparison && !caseDefinition.validateAntiWindup)
      {
        continue;
      }
      if (runRateDiagnostics && caseDefinition.rateDiagnostic == aerial_control::RateDiagnosticKind::None)
      {
        continue;
      }
      if (!runNamedGroup && !selectedCase.empty() && selectedCase != caseDefinition.name)
      {
        continue;
      }
      found = true;
      const std::vector<aerial_control::BodyRateSample> samples = aerial_control::runBodyRateCase(caseDefinition);
      aerial_control::AntiWindupStatistics antiWindupStatistics;
      const bool passed = aerial_control::summarizeBodyRateCase(
          caseDefinition, samples, validate, &antiWindupStatistics);
      allPassed = allPassed && passed;
      if (caseDefinition.validateAntiWindup)
      {
        if (caseDefinition.controller.enableAntiWindup)
        {
          antiWindupOnCase = &caseDefinition;
          antiWindupOnStatistics = antiWindupStatistics;
          antiWindupOnPassed = passed;
        }
        else
        {
          antiWindupOffCase = &caseDefinition;
          antiWindupOffStatistics = antiWindupStatistics;
          antiWindupOffPassed = passed;
        }
      }
      if (!trajectoryCsvPath.empty())
      {
        aerial_control::writeBodyRateTrajectoryCsv(trajectoryCsvPath, caseDefinition, samples);
      }
    }
    // 名称拼写错误时给出异常，避免将空运行当作一次有效验收。
    if (!found)
    {
      throw std::invalid_argument("unknown case: " + selectedCase);
    }
    if (antiWindupOnCase != nullptr && antiWindupOffCase != nullptr)
    {
      const bool comparisonPassed = aerial_control::summarizeAntiWindupComparison(
          *antiWindupOnCase, antiWindupOnStatistics,
          *antiWindupOffCase, antiWindupOffStatistics,
          antiWindupOnPassed && antiWindupOffPassed, validate);
      allPassed = allPassed && comparisonPassed;
    }
    else if (antiWindupOnCase != nullptr || antiWindupOffCase != nullptr)
    {
      std::cout << "comparison=anti_windup validation=NOT_RUN reason=both_cases_required\n";
      if (runAntiWindupComparison)
      {
        throw std::runtime_error("anti-windup comparison requires both cases");
      }
    }
    // 显式验收中任一工况或两组比较失败则返回 1，全部通过返回 0。
    return validate && !allPassed ? 1 : 0;
  }
  catch (const std::exception &error)
  {
    // 参数错误、非法数值或仿真异常统一写入标准错误，并以失败退出码结束。
    std::cerr << "quadrotor_cascade_demo: " << error.what() << '\n';
    return 1;
  }
}
