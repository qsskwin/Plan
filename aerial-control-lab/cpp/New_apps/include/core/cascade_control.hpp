#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace aerial_control
{

  // 第十二周骨架由 Codex 提供（G）；控制核心由本人分步填写。
  struct BodyRatePiParameters
  {
    Eigen::Vector3d kpNmPerRadps{0.24, 0.18, 0.24}; // N*m/(rad/s)，允许为零。
    Eigen::Vector3d kiNmPerRad{0.12, 0.09, 0.12};   // N*m/rad，允许为零以退化到 P。
    Eigen::Vector3d maxAbsMomentNm{0.15, 0.15, 0.10};
    Eigen::Vector3d maxAbsIntegralMomentNm{0.5, 0.5, 0.5};
    double momentGapToleranceNm = 1e-10;
    bool enableAntiWindup = true;
  };

  struct BodyRateMomentCommand
  {
    Eigen::Vector3d rateErrorRadps = Eigen::Vector3d::Zero();
    Eigen::Vector3d rawMomentNm = Eigen::Vector3d::Zero();
    Eigen::Vector3d limitedMomentNm = Eigen::Vector3d::Zero();
  };

  class BodyRatePiController
  {
  public:
    explicit BodyRatePiController(BodyRatePiParameters parameters);

    // TODO 1：由本人填写。只计算本拍请求，不修改积分状态。
    // 两个输入均为 FRD 三轴角速度，单位 rad/s。
    BodyRateMomentCommand compute(const Eigen::Vector3d &referenceRateRadps,
                                  const Eigen::Vector3d &measuredRateRadps) const;

    // 积分增量与差距为本人 H 实现，冻结和累加按本次委托由 Codex 补齐（G）。
    // 分配完成后每个控制拍只调用一次。
    // staticallyAchievedMomentNm 来自 allocation.reconstructedWrench.momentBodyNm，
    // 不传实际电机力矩。更新后的积分贡献从下一次 compute 开始生效。
    void updateIntegral(const BodyRateMomentCommand &command,
                        const Eigen::Vector3d &staticallyAchievedMomentNm,
                        double controlPeriodS);

    void reset();
    const Eigen::Vector3d &integralMomentNm() const;

  private:
    BodyRatePiParameters parameters_;
    // 已经包含 Ki 的力矩贡献，单位 N*m；不保存未乘 Ki 的误差积分。
    Eigen::Vector3d integralMomentNm_ = Eigen::Vector3d::Zero();
  };

  // 周二姿态环的参数和接口骨架由 Codex 提供（G）。
  struct AttitudePParameters
  {
    Eigen::Vector3d kpPerS{2.0, 2.0, 1.5};
    Eigen::Vector3d maxAbsReferenceRateRadps{0.8, 0.8, 0.6};
  };

  struct AttitudeRateCommand
  {
    Eigen::Quaterniond errorQuaternion = Eigen::Quaterniond::Identity();
    Eigen::Vector3d rawReferenceRateRadps = Eigen::Vector3d::Zero();
    Eigen::Vector3d limitedReferenceRateRadps = Eigen::Vector3d::Zero();
  };

  class AttitudePController
  {
  public:
    explicit AttitudePController(AttitudePParameters parameters);

    // 输入均为 B->N 四元数，内部归一化；输出为当前 FRD 机体系角速度参考。
    // 由仿真调度在每个 40 ms 姿态控制拍调用一次。
    AttitudeRateCommand compute(const Eigen::Quaterniond &qNbRef,
                                const Eigen::Quaterniond &qNb) const;

  private:
    AttitudePParameters parameters_;
  };

  // 原周三位置 P 的参数、接口与检查骨架由 Codex 提供（G）。
  struct PositionPParameters
  {
    Eigen::Vector3d kpPerS{0.5, 0.5, 0.7}; // North、East、Down 三轴增益，单位 s^-1。
    double maxHorizontalSpeedMps = 1.0; // 水平速度模长上限，单位 m/s。
    double maxAbsDownSpeedMps = 0.6;    // Down 速度分量的对称限值，单位 m/s。
  };

  struct PositionVelocityCommand
  {
    Eigen::Vector3d positionErrorNedM = Eigen::Vector3d::Zero();
    Eigen::Vector3d feedbackVelocityNedMps = Eigen::Vector3d::Zero();  // 位置误差产生的比例速度修正。
    Eigen::Vector3d requestedVelocityNedMps = Eigen::Vector3d::Zero(); // 比例修正与速度前馈之和。
    Eigen::Vector3d limitedVelocityNedMps = Eigen::Vector3d::Zero();   // 交给速度环的速度参考。
  };

  class PositionPController
  {
  public:
    explicit PositionPController(PositionPParameters parameters);

    // 三个输入均为 NED 向量，目标和实测位置的单位为 m，速度前馈为 m/s。
    // 仿真将在 80 ms 外层控制拍先计算位置 P，再用限幅后的速度参考更新速度 P。
    PositionVelocityCommand compute(
        const Eigen::Vector3d &referencePositionNedM,
        const Eigen::Vector3d &measuredPositionNedM,
        const Eigen::Vector3d &feedforwardVelocityNedMps) const;

  private:
    PositionPParameters parameters_;
  };

  // 原周三速度 P 的参数、接口与检查骨架由 Codex 提供（G）。
  struct VelocityPParameters
  {
    Eigen::Vector3d kpPerS{1.1, 1.1, 2.0}; // North、East、Down 三轴增益，单位 s^-1。
  };

  struct VelocityAccelerationCommand
  {
    Eigen::Vector3d velocityErrorNedMps = Eigen::Vector3d::Zero();
    Eigen::Vector3d feedbackAccelerationNedMps2 = Eigen::Vector3d::Zero(); // 速度误差产生的比例修正。
    Eigen::Vector3d requestedAccelerationNedMps2 = Eigen::Vector3d::Zero(); // 比例修正加轨迹加速度前馈。
  };

  class VelocityPController
  {
  public:
    explicit VelocityPController(VelocityPParameters parameters);

    // 三个输入均用 NED 表达，前两个单位为 m/s，第三个单位为 m/s^2。
    // 后续由 80 ms 外层控制拍调用，输出交给 accelerationToAttitude 限幅并转换。
    // 误差、比例修正与前馈相加按本人本次明确委托由 Codex 实现（G）。
    VelocityAccelerationCommand compute(
        const Eigen::Vector3d &referenceVelocityNedMps,
        const Eigen::Vector3d &measuredVelocityNedMps,
        const Eigen::Vector3d &feedforwardAccelerationNedMps2) const;

  private:
    VelocityPParameters parameters_;
  };

  // 原周三加速度转换的参数、接口与检查骨架由 Codex 提供（G）。
  struct AccelerationAttitudeParameters
  {
    double maxHorizontalAccelerationMps2 = 2.0; // 水平加速度模长上限，允许为零。
    double maxAbsDownAccelerationMps2 = 2.0; // Down 加速度的对称上限，取小于 g，使本周的 s_D 始终为正。
    double maxTiltRad = 15.0 * 3.14159265358979323846 / 180.0; // 两根 Down 轴之间的总倾角上限。
  };

  struct AccelerationAttitudeCommand
  {
    Eigen::Vector3d limitedAccelerationNedMps2 = Eigen::Vector3d::Zero(); // 完成加速度与倾角限制后的 NED 请求。
    Eigen::Quaterniond qNbRef = Eigen::Quaterniond::Identity(); // 期望机体系到 NED 的姿态。
    double totalThrustN = 0.0; // 与该期望姿态配套的非负总推力大小，单位 N。
  };

  // 输入期望 NED 加速度、参考航向 rad、质量 kg 与限幅参数。
  // 这是无内部积分状态的转换函数，后续由 80 ms 位置/速度控制拍调用。
  // qNbRef 供姿态环读取，totalThrustN 供分配器读取，两者都由限制后的同一请求产生。
  // TODO 9—13 按本人本次明确委托由 Codex 实现（G）。
  // 参数采用本周 s_D>0、总倾角小于 90 度的近悬停范围，具体检查位于实现中。
  AccelerationAttitudeCommand accelerationToAttitude(
      const Eigen::Vector3d &requestedAccelerationNedMps2,
      double yawRefRad,
      double massKg,
      const AccelerationAttitudeParameters &parameters);

} // namespace aerial_control
