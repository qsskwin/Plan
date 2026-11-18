// 第十二周固定工况演示，使用 NED 世界系、FRD 机体系和 B->N 姿态四元数。
// 阅读调用顺序为 main -> makeBodyRateCases -> runBodyRateCase -> summarizeBodyRateCase。
// 在 runBodyRateCase 内，速度 P 生成目标姿态与推力，姿态 P 生成角速度参考，角速度 PI 生成力矩，
// 分配器将总推力与力矩转换成四桨命令，RK4 推进电机和刚体的真实状态。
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
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace aerial_control
{

  // 工况用度表达目标，Eigen 的轴角构造接收弧度，摘要再将转角转换成度。
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kDegreesToRadians = kPi / 180.0;
  constexpr double kRadiansToDegrees = 180.0 / kPi;

  // 一个命名工况的只读配置。运行时由 caseDefinition 引用当前选中的这一份。
  // controller、attitudeController、velocityController 保存参数，实际控制器对象在仿真函数内构造。
  struct BodyRateCase
  {
    std::string name; // --case 使用的名称，同时写入输出摘要。
    ActuatedRigidBodyParameters model; // 质量、惯量、电机滞后和旋翼分配参数。
    BodyRatePiParameters controller; // 三轴角速度 PI 的增益、力矩上限和积分设置。
    Eigen::Vector3d referenceAfterStepRadps = Eigen::Vector3d::Zero(); // 直接角速度工况的阶跃目标，FRD，rad/s。
    std::size_t referenceStartStep = 0U; // 从这个积分步起切换参考，在对应控制采样时刻生效。
    std::size_t numIntegrationSteps = 0U; // 执行的完整 RK4 步数，状态样本数为它加一。
    double integrationStepS = 0.001; // 一次动力学积分推进的时间，单位 s。
    std::size_t controlEveryNSteps = 20U; // 内环每隔多少个积分步更新，默认 20 ms。
    bool compareWithLegacyRollP = false; // 在相同测量输入上核对旧滚转 P 的力矩请求。

    // 启用姿态外环后，内环参考由姿态控制结果提供。
    // 直接角速度工况则读取上面的 referenceAfterStepRadps。
    bool enableAttitudeControl = false;
    AttitudePParameters attitudeController; // 姿态 P 的三轴增益和角速度参考上限。
    Eigen::Quaterniond qNbRefAfterStep = Eigen::Quaterniond::Identity(); // 姿态阶跃目标，目标机体系到 NED。
    std::size_t attitudeEveryNSteps = 40U; // 外环每隔多少个积分步更新，默认 40 ms。

    // 速度层每 80 ms 生成目标姿态与总推力，参数由工况提供。
    bool enableVelocityControl = false;
    VelocityPParameters velocityController;
    AccelerationAttitudeParameters accelerationAttitude;
    Eigen::Vector3d referenceVelocityAfterStepNedMps = Eigen::Vector3d::Zero(); // 阶跃后的 NED 速度目标，m/s。
    Eigen::Vector3d accelerationFeedforwardNedMps2 = Eigen::Vector3d::Zero(); // 轨迹给定的加速度前馈，m/s^2。
    double yawRefRad = 0.0; // 期望机头航向，rad。
    std::size_t velocityEveryNSteps = 80U;
  };

  // 最近一次控制更新的结果与诊断记录。速度、姿态和角速度拍各自刷新相应成员。
  // referenceRateRadps 是两层控制器的连接量，姿态拍写入，角速度拍读取。
  // command 是内环的力矩结果，attitudeCommand 是外环的角速度参考结果。
  struct HeldBodyRateControl
  {
    Eigen::Vector3d referenceRateRadps = Eigen::Vector3d::Zero(); // 当前保持的 FRD 三轴角速度参考，rad/s。
    BodyRateMomentCommand command; // 内环误差，以及原始、限幅后的力矩请求。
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
    std::size_t numVelocityControlUpdates = 0U;
  };

  // 一个时刻的值拷贝。记录后，后续积分及控制更新继续操作外层的 state 和 heldControl。
  // state 的零起算索引依次为
  // 0-2 位置 NED，m；3-5 速度 NED，m/s；6-9 姿态 q_NB，wxyz；
  // 10-12 机体系角速度，rad/s；13-16 四个电机的实际转速，rad/s。
  struct BodyRateSample
  {
    double timeS; // 当前样本的仿真时间，单位 s。
    StateVector state; // 本时刻完整的十七维真实状态，四元数已完成整步归一化。
    HeldBodyRateControl control; // 本时刻完成控制更新后的保持记录。
    bool controlUpdated; // 当前时刻是否执行了内环更新，供摘要核对调度。
    double rawQuaternionNormError; // 推进到本时刻时，归一化前的 |norm(q)-1|；初态读取自身范数。
    bool attitudeUpdated; // 当前时刻是否执行了姿态更新，终点样本为 false。
    bool velocityUpdated; // 当前时刻是否执行了速度更新，终点样本为 false。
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

  StateVector makeBodyRateInitialState(const ActuatedRigidBodyParameters &parameters)
  {
    // 水平悬停时四个电机转速相同，由 4*k_F*Omega_h^2=mg 求悬停实际转速。
    const double hoverThrustN = parameters.rigidBody.translation.massKg * kStandardGravityMps2;
    const double hoverRotorSpeedRadps = std::sqrt(hoverThrustN / (4.0 * parameters.actuator.thrustCoefficientNPerRadpsSquared));
    // 先将位置、速度和角速度置零，再设置单位姿态和四个悬停转速。
    // 这组初态使参考切换前的飞机处于水平平衡，便于观察控制请求出现后的响应。
    StateVector state = StateVector::Zero(17);
    state(6) = 1.0; // q_NB=[1,0,0,0]，机体系与 NED 轴对齐。
    state.tail<4>().setConstant(hoverRotorSpeedRadps);
    return state;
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
    BodyRateCase mixedStep;
    mixedStep.name = "body_rate_step";
    mixedStep.model = makeBodyRateModelParameters();
    mixedStep.referenceAfterStepRadps = Eigen::Vector3d{0.18, -0.14, 0.10};
    mixedStep.referenceStartStep = 1000U;
    mixedStep.numIntegrationSteps = 4000U;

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

    return {compatibility, mixedStep, attitudeStep, velocityStep};
  }

  // 将外层当前状态与保持记录复制成一个样本，调用位置在控制更新之后、RK4 推进之前。
    // timeS、三个更新标记和累计计数共同描述“这个时刻发生了哪些更新”。
  // rawQuaternionNormError 从上一次整步积分结果传入，保留归一化前的数值诊断。
  BodyRateSample makeBodyRateSample(double timeS, const StateVector &state, const HeldBodyRateControl &control, bool controlUpdated, double rawQuaternionNormError, bool attitudeUpdated, bool velocityUpdated)
  {
    if (!std::isfinite(timeS) || state.size() != 17 || !state.allFinite() || !std::isfinite(rawQuaternionNormError) || rawQuaternionNormError < 0.0)
    {
      throw std::invalid_argument("body-rate sample requires finite time and a finite 17-state vector");
    }
    return BodyRateSample{timeS, state, control, controlUpdated, rawQuaternionNormError, attitudeUpdated, velocityUpdated};
  }

  std::vector<BodyRateSample> runBodyRateCase(const BodyRateCase &caseDefinition)
  {
    // 这个函数是各层控制器的调度中心，caseDefinition 通过 const 引用提供当前工况。
    // 每轮先在当前时刻执行到期的控制更新，再记录样本，最后将动力学推进一个完整步。
    // 同拍执行顺序为速度 P -> 姿态 P -> 角速度 PI -> 分配 -> 积分贡献更新 -> RK4。
    // 控制器对象在每个工况开始时重新构造，因此 PI 累计积分从零开始。
    if (caseDefinition.enableVelocityControl &&
        (!caseDefinition.enableAttitudeControl || caseDefinition.velocityEveryNSteps == 0U))
    {
      throw std::invalid_argument("velocity control requires attitude control and a positive update interval");
    }
    StateVector state = makeBodyRateInitialState(caseDefinition.model);
    BodyRatePiController controller(caseDefinition.controller);
    // 右侧 caseDefinition.attitudeController 是参数成员，左侧是可调用 compute 的控制器对象。
    AttitudePController attitudeController(caseDefinition.attitudeController);
    // 参数与对象分别属于工况、当前这次仿真；调用接线位于下方速度更新分支。
    VelocityPController velocityController(caseDefinition.velocityController);
    // PI 的积分增量按内环周期累计，默认 0.001 s*20=0.020 s。
    // RK4 的积分步长由 integrationStepS 单独提供。
    const double controlPeriodS =
        caseDefinition.integrationStepS *
        static_cast<double>(caseDefinition.controlEveryNSteps);

    // 悬停总推力用于初始化保持值，速度拍后续更新这份保持请求。
    const double totalThrustN =
        caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;

    // 初始命令从悬停实际转速复制得到，随后由分配器在内环控制拍写入。
    // heldCommandRadps 保存命令，state 的最后四项保存动力学推进得到的实际转速。
    Eigen::Vector4d heldCommandRadps = state.tail<4>();

    // 控制记录对象跨积分步存在，供内环读取上次外环生成的参考，并用于样本快照。
    HeldBodyRateControl heldControl;
    heldControl.totalThrustN = totalThrustN;

    // N 个积分步对应 N+1 个状态时刻，预留初态、各步状态和最终终点的存储。
    std::vector<BodyRateSample> samples;
    samples.reserve(caseDefinition.numIntegrationSteps + 1U);
    // 初态尚无前一次 RK4 结果，这一项先记录初态自身的四元数范数误差。
    double sampleRawQuaternionNormError =
        std::abs(state.segment<4>(6).norm() - 1.0);

    // rk4Step 会调用此回调四次，并传入各阶段的 evaluationTimeS、evaluationState。
    // 引用捕获使回调读取同一份模型配置和最近分配得到的四桨保持命令。
    // 组合导数从本阶段状态中读取实际转速，计算实际受力以及刚体、电机导数。
    // 控制器计算、命令分配和积分贡献更新集中在下方循环的采样分支中。
    const DerivativeFunction dynamicsCallback =
        [&caseDefinition, &heldCommandRadps](
            double evaluationTimeS, const StateVector &evaluationState) -> StateVector
    {
      return actuatedRigidBodyDerivative(
          evaluationTimeS,
          evaluationState,
          heldCommandRadps,
          caseDefinition.model);
    };

    // 执行步索引 0 至 N-1。第 N 次推进到达终点，终点在循环外追加。
    for (std::size_t step = 0U;
         step < caseDefinition.numIntegrationSteps;
         ++step)
    {
      // 由整数步索引构造时间，避免不断累加浮点时间带来的控制时刻漂移。
      // 默认每步 1 ms，因此 step=1000 对应 1 s。
      const double timeS =
          static_cast<double>(step) * caseDefinition.integrationStepS;
      // 内环每 20 步更新一次，step=0 也满足取余条件。
      const bool controlUpdated =
          step % caseDefinition.controlEveryNSteps == 0U;

      // 80 步取余更新来自本人回答（H），字段、开关与接线外围为 G。
      // 同拍先生成目标姿态与推力，供下方 40 ms 姿态环和 20 ms 分配读取。
      const bool velocityUpdated =
          caseDefinition.enableVelocityControl &&
          step % caseDefinition.velocityEveryNSteps == 0U;
      if (velocityUpdated)
      {
        if (step >= caseDefinition.referenceStartStep)
        {
          heldControl.referenceVelocityNedMps = caseDefinition.referenceVelocityAfterStepNedMps;
        }
        else
        {
          heldControl.referenceVelocityNedMps.setZero();
        }
        // 当前整步状态的 3—5 项是 NED 真实速度，单位 m/s。
        const Eigen::Vector3d measuredVelocityNedMps = state.segment<3>(3);

        // 原 TODO 15 按本人本次明确委托接入（G）。
        // 在本拍参考和真实速度上计算比例修正，再叠加工况给定的加速度前馈。
        heldControl.velocityCommand = velocityController.compute(
            heldControl.referenceVelocityNedMps,
            measuredVelocityNedMps,
            caseDefinition.accelerationFeedforwardNedMps2);

        // 原 TODO 16 按本人本次明确委托接入（G）。
        // 将含前馈的加速度请求转换为配套的目标姿态与总推力。
        heldControl.accelerationCommand = accelerationToAttitude(
            heldControl.velocityCommand.requestedAccelerationNedMps2,
            caseDefinition.yawRefRad,
            caseDefinition.model.rigidBody.translation.massKg,
            caseDefinition.accelerationAttitude);

        // 原 TODO 17 按本人本次明确委托接入（G）。
        // 目标姿态供 40 ms 姿态拍读取，总推力供 20 ms 分配读取，保持到下次速度更新。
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

        // 参数顺序为目标、当前。返回 AttitudeRateCommand，内部包含误差四元数、
        // 原始角速度参考和逐轴限幅后的角速度参考。
        // 内部依次完成输入归一化、相对旋转、标量部符号选择、
        // 两倍向量部的比例映射和逐轴限幅。
        // 可从此处跳入 cascade_control.cpp 的 AttitudePController::compute 阅读控制律。
        heldControl.attitudeCommand = attitudeController.compute(
            heldControl.qNbRef, qNb);

        // 两层控制器的连接点。将限幅后的 rad/s 参考保存到保持记录。
        // 例如 1.02 s 只有内环更新时，会继续读取 1.00 s 姿态拍写入的这一份值。
        heldControl.referenceRateRadps =
            heldControl.attitudeCommand.limitedReferenceRateRadps;
        ++heldControl.numAttitudeControlUpdates; // 本拍外环结果已生成，累计执行次数加一。
      }

      if (controlUpdated)
      {
        // 直接角速度工况在本分支选择固定阶跃参考。
        // 姿态工况则由上方外环写 referenceRateRadps，内环在此读取保持值。
        if (!caseDefinition.enableAttitudeControl)
        {
          if (step >= caseDefinition.referenceStartStep)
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
        const Eigen::Vector3d measuredRateRadps = state.segment<3>(10);
        heldControl.integralBeforeNm = controller.integralMomentNm();

        // 参数顺序为角速度参考、测量。返回 BodyRateMomentCommand，
        // 包含 rad/s 误差以及 N*m 原始、限幅力矩。
        // 姿态环返回值保存在 attitudeCommand，内环返回值保存在这里的 command。
        heldControl.command = controller.compute(
            heldControl.referenceRateRadps, measuredRateRadps);

        // 分配器输入为 RigidBodyInput，两个字段分别是总推力大小 N 和机体系力矩 N*m。
        // 将内环限幅后的力矩与当前保持的总推力组成分配请求。
        RigidBodyInput requestedWrench;
        requestedWrench.totalThrustN = heldControl.totalThrustN;
        requestedWrench.momentBodyNm = heldControl.command.limitedMomentNm;

        // 静态分配依据当前模型的旋翼参数求四桨推力与转速命令，并返回重构诊断。
        heldControl.allocation = allocateStaticWrench(
            requestedWrench, caseDefinition.model.actuator);
        // 复制四桨命令，供接下来的动力学求值读取，保持到下一个内环分配时刻。
        heldCommandRadps = heldControl.allocation.commandRotorSpeedRadps;
        // 分配后每拍更新一次积分。比较原始力矩请求与静态重构力矩，
        // 判断本次积分增量是否扩大不可实现的差距；更新值供下一拍 compute 使用。
        controller.updateIntegral(
            heldControl.command,
            heldControl.allocation.reconstructedWrench.momentBodyNm,
            controlPeriodS);

        // 这份副本用于核对积分冻结、累加和保护界，实际累计值保存在 controller 内部。
        heldControl.integralAfterNm = controller.integralMomentNm();
        ++heldControl.numControlUpdates;
      }

      // 记录 t 时刻。控制记录已经完成本拍更新，真实状态仍对应当前积分步起点。
      // 即使本步没有控制更新，也记录真实状态以及此前保持的参考和命令。
      samples.push_back(makeBodyRateSample(
          timeS, state, heldControl, controlUpdated, sampleRawQuaternionNormError, attitudeUpdated, velocityUpdated));

      // 使用当前状态从 t 推进到 t+dt。四次阶段求值共享当前四桨命令，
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

    // 循环已完成 N 次推进。追加 t=N*dt 的最终状态，三个更新标记均为 false。
    // 累计控制次数保留最后一次有效更新后的数值。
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

  // 对已生成的样本做离线汇总，返回全部检查是否通过，并打印一行摘要。
  // 各工况共用时刻、调度、保持、有限值和边界检查，各自再使用对应的性能门槛。
  // 速度工况使用末 1 s 真实速度误差范数，姿态工况使用姿态误差与角速度范数。
  bool summarizeBodyRateCase(const BodyRateCase &caseDefinition, const std::vector<BodyRateSample> &samples, bool validate)
  {
    // 先校验样本数量，再按索引访问初态、阶跃时刻及终点。
    if (samples.size() != caseDefinition.numIntegrationSteps + 1U)
    {
      throw std::runtime_error("sample count must include the initial state and endpoint");
    }
    // 旧 P 对照在同一份采样状态上重新计算请求，供兼容工况比较。
    const RollRatePController legacyController(RollRatePParameters{0.08, 0.1});
    // 控制点位于 0,间隔,2*间隔,... 且小于 N，整数上取整给出理论更新次数。
    // 姿态阶跃 N=10000，预期内环 500 次、外环 250 次，终点采样另计。
    const std::size_t expectedUpdates = (caseDefinition.numIntegrationSteps + caseDefinition.controlEveryNSteps - 1U) / caseDefinition.controlEveryNSteps;
    const std::size_t expectedAttitudeUpdates = caseDefinition.enableAttitudeControl
                                                  ? (caseDefinition.numIntegrationSteps + caseDefinition.attitudeEveryNSteps - 1U) / caseDefinition.attitudeEveryNSteps
                                                  : 0U;
    const std::size_t expectedVelocityUpdates = caseDefinition.enableVelocityControl
                                                  ? (caseDefinition.numIntegrationSteps + caseDefinition.velocityEveryNSteps - 1U) / caseDefinition.velocityEveryNSteps
                                                  : 0U;
    const double durationS = static_cast<double>(caseDefinition.numIntegrationSteps) * caseDefinition.integrationStepS;
    // 末段性能指标。直接角速度工况逐轴记录误差，姿态和速度工况记录对应范数。
    Eigen::Vector3d maxTailErrorRadps = Eigen::Vector3d::Zero();
    double maxTailAttitudeErrorRad = 0.0;
    double maxTailRateNormRadps = 0.0;
    double maxTailVelocityErrorMps = 0.0;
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
    // 按采样网格逐点累加预期次数，并与每个样本保存的标记和累计计数核对。
    // 限幅计数按发生限幅的更新次数统计，一次更新中多个轴受限仍计一次。
    std::size_t observedUpdates = 0U;
    std::size_t observedAttitudeUpdates = 0U;
    std::size_t observedVelocityUpdates = 0U;
    std::size_t accelerationLimitedUpdates = 0U;
    std::size_t attitudeLimitedUpdates = 0U;
    std::size_t controllerLimitedUpdates = 0U;
    std::size_t allocationClippedUpdates = 0U;
    // 数值门槛或结构条件失败时累计为 false，非法状态和非有限值则抛出异常。
    bool checksOk = true;

    for (std::size_t index = 0U; index < samples.size(); ++index)
    {
      const BodyRateSample &sample = samples[index];
      // 校验真实状态和控制记录中的数值，随后才进行范数、差值和边界计算。
      if (sample.state.size() != 17 || !sample.state.allFinite() || !std::isfinite(sample.timeS) || !std::isfinite(sample.rawQuaternionNormError) || sample.rawQuaternionNormError < 0.0 || !sample.control.referenceRateRadps.allFinite() || !sample.control.command.rateErrorRadps.allFinite() || !sample.control.command.rawMomentNm.allFinite() || !sample.control.command.limitedMomentNm.allFinite() || !sample.control.integralBeforeNm.allFinite() || !sample.control.integralAfterNm.allFinite() || !sample.control.allocation.commandRotorSpeedRadps.allFinite() || !std::isfinite(sample.control.totalThrustN) || sample.control.totalThrustN <= 0.0)
      {
        throw std::runtime_error("sample state and control diagnostics must be finite");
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
        // 从最近的速度控制时刻独立选择参考，终点沿用最后一次控制结果。
        const std::size_t latestVelocityStep = referenceIndex - referenceIndex % caseDefinition.velocityEveryNSteps;
        Eigen::Vector3d expectedVelocityReferenceNedMps = Eigen::Vector3d::Zero();
        if (latestVelocityStep >= caseDefinition.referenceStartStep)
        {
          expectedVelocityReferenceNedMps = caseDefinition.referenceVelocityAfterStepNedMps;
        }
        checksOk = checksOk && (sample.control.referenceVelocityNedMps - expectedVelocityReferenceNedMps).norm() <= 1e-12;
        checksOk = checksOk && shortestAttitudeErrorRad(sample.control.accelerationCommand.qNbRef, sample.control.qNbRef) <= 1e-12 &&
                   std::abs(sample.control.totalThrustN - sample.control.accelerationCommand.totalThrustN) <= 1e-12 &&
                   std::abs(sample.control.qNbRef.norm() - 1.0) <= 1e-12;

        // 用目标姿态与推力重新计算 NED 加速度，核对转换的物理方向和单位。
        const Eigen::Quaterniond targetQNb = normalizeQuaternion(sample.control.qNbRef);
        const Eigen::Vector3d targetDownNed = targetQNb * Eigen::Vector3d::UnitZ();
        const Eigen::Vector3d targetForwardNed = targetQNb * Eigen::Vector3d::UnitX();
        const Eigen::Vector3d accelerationFromTargetNedMps2 =
            Eigen::Vector3d{0.0, 0.0, kStandardGravityMps2} -
            (sample.control.totalThrustN / caseDefinition.model.rigidBody.translation.massKg) * targetDownNed;
        maxAccelerationConversionErrorMps2 = std::max(
            maxAccelerationConversionErrorMps2,
            (accelerationFromTargetNedMps2 - sample.control.accelerationCommand.limitedAccelerationNedMps2).norm());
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
          const Eigen::Vector3d expectedVelocityErrorNedMps = expectedVelocityReferenceNedMps - sample.state.segment<3>(3);
          const Eigen::Vector3d expectedFeedbackNedMps2 = caseDefinition.velocityController.kpPerS.cwiseProduct(expectedVelocityErrorNedMps);
          checksOk = checksOk && (sample.control.velocityCommand.velocityErrorNedMps - expectedVelocityErrorNedMps).norm() <= 1e-12 &&
                     (sample.control.velocityCommand.feedbackAccelerationNedMps2 - expectedFeedbackNedMps2).norm() <= 1e-12 &&
                     (sample.control.velocityCommand.requestedAccelerationNedMps2 - expectedFeedbackNedMps2 - caseDefinition.accelerationFeedforwardNedMps2).norm() <= 1e-12;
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
        if (referenceIndex >= caseDefinition.referenceStartStep)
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
      // 末 1 s 按所有 1 ms 样本取最大值，并包含最终终点。
      if (sample.timeS >= durationS - 1.0)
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
        // 从本样本的参考和真实状态重新计算误差，核对内环 compute 的两份输入。
        // 在外环、内环同时更新的时刻，此条件也核对新参考是否及时交给内环。
        const Eigen::Vector3d expectedRateErrorRadps = sample.control.referenceRateRadps - sample.state.segment<3>(10);
        checksOk = checksOk && (sample.control.command.rateErrorRadps - expectedRateErrorRadps).norm() <= 1e-12;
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

    // 阶跃首拍的样本在控制更新后、动力学推进前记录。
    // 请求已经改变，而实际转速仍来自阶跃前的水平悬停状态，因此实际力矩应为零。
    const BodyRateSample &firstStepSample = samples[caseDefinition.referenceStartStep];
    const RigidBodyInput firstActualWrench = rotorSpeedsToWrench(firstStepSample.state.tail<4>(), caseDefinition.model.actuator);
    // 所有工况共同验收计数、原始及归一化后的姿态范数、四桨命令保持。
    checksOk = checksOk && firstActualWrench.momentBodyNm.norm() <= 1e-10 &&
               observedUpdates == expectedUpdates && observedAttitudeUpdates == expectedAttitudeUpdates &&
               observedVelocityUpdates == expectedVelocityUpdates &&
               maxQuaternionNormError <= 1e-12 && maxRawQuaternionNormError <= 1e-12 &&
               maxCommandHoldDifferenceRadps <= 1e-12;
    if (caseDefinition.enableVelocityControl)
    {
      // 原周三 C 门槛为末 1 s 速度误差范数不超过 0.06 m/s。
      // 同时检查速度层生成的目标姿态、推力和转换结果，以及各层之间的保持。
      checksOk = checksOk && maxTailVelocityErrorMps <= 0.06 &&
                 maxRateReferenceHoldDifferenceRadps <= 1e-12 &&
                 maxAttitudeReferenceHoldDifferenceRad <= 1e-12 &&
                 maxTotalThrustHoldDifferenceN <= 1e-12 &&
                 maxAccelerationConversionErrorMps2 <= 1e-10 &&
                 maxReferenceTiltRad <= caseDefinition.accelerationAttitude.maxTiltRad + 1e-12;
    }
    else if (caseDefinition.enableAttitudeControl)
    {
      // 原周二 C 门槛为末 1 s 姿态误差不超过 1.5 度、角速度范数不超过 0.06 rad/s。
      // 内部角度统一用 rad 比较，打印时再转为度。
      checksOk = checksOk && maxTailAttitudeErrorRad <= 1.5 * kDegreesToRadians && maxTailRateNormRadps <= 0.06 && maxRateReferenceHoldDifferenceRadps <= 1e-12;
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

    // 一次工况输出一行。先打印公共计数，再打印对应工况的性能与保持指标。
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
                << " expected_velocity_updates=" << expectedVelocityUpdates
                << " max_tail_velocity_error_mps=" << maxTailVelocityErrorMps
                << " final_velocity_ned_mps=[" << finalVelocityNedMps.transpose() << ']'
                << " final_velocity_error_mps=" << (caseDefinition.referenceVelocityAfterStepNedMps - finalVelocityNedMps).norm()
                << " first_reference_velocity_ned_mps=[" << firstStepSample.control.referenceVelocityNedMps.transpose() << ']'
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

} // namespace aerial_control

int main(int argc, char *argv[])
{
  try
  {
    // --case NAME 选择工况，--validate 启用显式通过判定和对应的失败退出码。
    bool validate = false;
    std::string selectedCase;
    // 从 argv[1] 开始解析选项，argv[0] 是程序名称。
    for (int index = 1; index < argc; ++index)
    {
      const std::string argument = argv[index];
      if (argument == "--help")
      {
        std::cout << "quadrotor_cascade_demo [--case NAME] [--validate]\n"
                  << "Cases: rate_p_compatibility, body_rate_step, attitude_step, velocity_step\n"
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
      else
      {
        throw std::invalid_argument("unknown or incomplete argument: " + argument);
      }
    }
    // 无参数时打印 body_rate_step 摘要。
    // 单独使用 --validate 时工况名保持为空，下方循环依次运行全部工况。
    if (selectedCase.empty() && !validate)
    {
      selectedCase = "body_rate_step";
    }
    bool found = false; // 是否找到了需要运行的命名工况。
    bool allPassed = true; // 汇总所有选中工况的检查结果。
    // caseDefinition 引用工况列表中的当前配置，再以 const 引用传给仿真函数。
    // 主调用链在这里连接，先生成样本，再交给摘要函数验收。
    for (const aerial_control::BodyRateCase &caseDefinition : aerial_control::makeBodyRateCases())
    {
      // 指定名称时筛选一个工况，空名称表示运行整个工况列表。
      if (!selectedCase.empty() && selectedCase != caseDefinition.name)
      {
        continue;
      }
      found = true;
      const std::vector<aerial_control::BodyRateSample> samples = aerial_control::runBodyRateCase(caseDefinition);
      const bool passed = aerial_control::summarizeBodyRateCase(caseDefinition, samples, validate);
      allPassed = allPassed && passed;
    }
    // 名称拼写错误时给出异常，避免将空运行当作一次有效验收。
    if (!found)
    {
      throw std::invalid_argument("unknown case: " + selectedCase);
    }
    // 显式验收中任一工况失败则返回 1，全部通过返回 0。
    return validate && !allPassed ? 1 : 0;
  }
  catch (const std::exception &error)
  {
    // 参数错误、非法数值或仿真异常统一写入标准错误，并以失败退出码结束。
    std::cerr << "quadrotor_cascade_demo: " << error.what() << '\n';
    return 1;
  }
}
