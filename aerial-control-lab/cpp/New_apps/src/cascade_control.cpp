#include "core/cascade_control.hpp"
#include "core/rotation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace aerial_control
{

  // 参数、输入保护与访问函数由 Codex 提供（G）。
  BodyRatePiController::BodyRatePiController(BodyRatePiParameters parameters) : parameters_(parameters)
  {
    if (!parameters_.kpNmPerRadps.allFinite() || !parameters_.kiNmPerRad.allFinite() || (parameters_.kpNmPerRadps.array() < 0.0).any() || (parameters_.kiNmPerRad.array() < 0.0).any())
    {
      throw std::invalid_argument("body-rate PI gains must be finite and nonnegative");
    }
    if (!parameters_.maxAbsMomentNm.allFinite() || !parameters_.maxAbsIntegralMomentNm.allFinite() || (parameters_.maxAbsMomentNm.array() <= 0.0).any() || (parameters_.maxAbsIntegralMomentNm.array() <= 0.0).any())
    {
      throw std::invalid_argument("body-rate PI limits must be positive and finite");
    }
    if (!std::isfinite(parameters_.momentGapToleranceNm) || parameters_.momentGapToleranceNm < 0.0)
    {
      throw std::invalid_argument("moment gap tolerance must be finite and nonnegative");
    }
  }

  BodyRateMomentCommand BodyRatePiController::compute(const Eigen::Vector3d &referenceRateRadps, const Eigen::Vector3d &measuredRateRadps) const
  {
    if (!referenceRateRadps.allFinite() || !measuredRateRadps.allFinite())
    {
      throw std::invalid_argument("reference and measured body rates must be finite");
    }

    BodyRateMomentCommand command;
    // ===== TODO 1：本人核心，先只填写这个区域 =====
    // 1. 填写 command.rateErrorRadps。
    // 2. 填写 command.rawMomentNm；使用 parameters_.kpNmPerRadps
    //    和当前 integralMomentNm_。不要在 compute 内更新积分。
    // 3. 用逐轴循环和 std::clamp 填写 command.limitedMomentNm；
    //    上限来自 parameters_.maxAbsMomentNm。
    // 填完后移除下面的 TODO 异常；不要通过返回全零值绕过核心。
    command.rateErrorRadps = referenceRateRadps - measuredRateRadps;
    command.rawMomentNm = parameters_.kpNmPerRadps.cwiseProduct(command.rateErrorRadps) + integralMomentNm_;
    for (int i = 0; i < 3; ++i)
    {
      command.limitedMomentNm(i) = std::clamp(command.rawMomentNm(i), -parameters_.maxAbsMomentNm(i), parameters_.maxAbsMomentNm(i));
    }
    // ===== TODO 1 结束 =====

    // G：拒绝有限输入运算溢出，避免被限幅掩盖。
    if (!command.rateErrorRadps.allFinite() || !command.rawMomentNm.allFinite() || !command.limitedMomentNm.allFinite())
    {
      throw std::invalid_argument("computed body-rate request must be finite");
    }
    return command;
  }

  void BodyRatePiController::updateIntegral(const BodyRateMomentCommand &command, const Eigen::Vector3d &staticallyAchievedMomentNm, double controlPeriodS)
  {
    if (!command.rateErrorRadps.allFinite() || !command.rawMomentNm.allFinite() || !command.limitedMomentNm.allFinite() || !staticallyAchievedMomentNm.allFinite() || !std::isfinite(controlPeriodS) || controlPeriodS <= 0.0)
    {
      throw std::invalid_argument("integral update requires finite vectors and a positive period");
    }

    // 本拍积分增量与静态力矩差距由本人在提示后填写（H）。
    Eigen::Vector3d integralIncrementNm = parameters_.kiNmPerRad.cwiseProduct(command.rateErrorRadps) * controlPeriodS;
    Eigen::Vector3d momentGapNm = command.rawMomentNm - staticallyAchievedMomentNm;

    // G 普通运算检查，后续逐轴更新使用有限的增量和力矩差距。
    if (!integralIncrementNm.allFinite() || !momentGapNm.allFinite())
    {
      throw std::invalid_argument("integral increment and moment gap must be finite");
    }

    // 冻结、累加和积分保护由 Codex 按本次明确委托补齐（G）。
    const double toleranceNm = parameters_.momentGapToleranceNm;
    Eigen::Vector3d nextIntegralMomentNm = integralMomentNm_;
    for (int axis = 0; axis < 3; ++axis)
    {
      const double gapNm = momentGapNm(axis);
      const double incrementNm = integralIncrementNm(axis);
      const double integralLimitNm = parameters_.maxAbsIntegralMomentNm(axis);
      const bool freezeIntegral = parameters_.enableAntiWindup && ((gapNm > toleranceNm && incrementNm > 0.0) || (gapNm < -toleranceNm && incrementNm < 0.0));

      if (!freezeIntegral)
      {
        const double candidateMomentNm = integralMomentNm_(axis) + incrementNm;
        if (!std::isfinite(candidateMomentNm))
        {
          throw std::invalid_argument("updated integral moment must be finite");
        }
        nextIntegralMomentNm(axis) = std::clamp(candidateMomentNm, -integralLimitNm, integralLimitNm);
      }
    }
    // 三轴计算完成后统一写回，供下一次 compute 使用。
    integralMomentNm_ = nextIntegralMomentNm;
  }

  void BodyRatePiController::reset() { integralMomentNm_.setZero(); }

  const Eigen::Vector3d &BodyRatePiController::integralMomentNm() const { return integralMomentNm_; }

  // G 参数检查；控制律核心由本人分步填写。
  AttitudePController::AttitudePController(AttitudePParameters parameters) : parameters_(parameters)
  {
    if (!parameters_.kpPerS.allFinite() || (parameters_.kpPerS.array() < 0.0).any())
    {
      throw std::invalid_argument("attitude P gains must be finite and nonnegative");
    }
    if (!parameters_.maxAbsReferenceRateRadps.allFinite() || (parameters_.maxAbsReferenceRateRadps.array() <= 0.0).any())
    {
      throw std::invalid_argument("attitude reference rate limits must be positive and finite");
    }
  }

  AttitudeRateCommand AttitudePController::compute(const Eigen::Quaterniond &qNbRef, const Eigen::Quaterniond &qNb) const
  {
    // G 复用已有四元数输入检查和归一化。
    const Eigen::Quaterniond qNbUnit = normalizeQuaternion(qNb);
    const Eigen::Quaterniond qNbRefUnit = normalizeQuaternion(qNbRef);

    // 相对旋转、乘积归一化和符号选择沿用 Codex 参考（G），由本人写入。
    Eigen::Quaterniond errorQuaternion = normalizeQuaternion(qNbUnit.inverse() * qNbRefUnit);
    if (errorQuaternion.w() < 0.0)
    {
      errorQuaternion.coeffs() *= -1.0;
    }

    // 返回对象准备和误差快照为 G；比例映射和逐轴限幅由本人在提示后填写（H）。
    AttitudeRateCommand command;
    command.errorQuaternion = errorQuaternion;
    command.rawReferenceRateRadps = parameters_.kpPerS.cwiseProduct(2.0 * errorQuaternion.vec());
    command.limitedReferenceRateRadps = command.rawReferenceRateRadps.cwiseMin(parameters_.maxAbsReferenceRateRadps).cwiseMax(-parameters_.maxAbsReferenceRateRadps);

    // G 检查原始请求，避免运算溢出被限幅掩盖，并返回本拍结果。
    if (!command.rawReferenceRateRadps.allFinite() || !command.limitedReferenceRateRadps.allFinite())
    {
      throw std::invalid_argument("computed attitude rate request must be finite");
    }
    return command;
  }

} // namespace aerial_control
