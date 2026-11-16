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

} // namespace aerial_control
