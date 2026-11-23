#include "core/cascade_control.hpp"
#include "core/point_mass.hpp"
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

  // 原周三位置 P 参数与输入检查为 G，核心由本人按 TODO 分步填写。
  PositionPController::PositionPController(PositionPParameters parameters) : parameters_(parameters)
  {
    if (!parameters_.kpPerS.allFinite() || (parameters_.kpPerS.array() < 0.0).any())
    {
      throw std::invalid_argument("position P gains must be finite and nonnegative");
    }
    if (!std::isfinite(parameters_.maxHorizontalSpeedMps) || parameters_.maxHorizontalSpeedMps < 0.0 ||
        !std::isfinite(parameters_.maxAbsDownSpeedMps) || parameters_.maxAbsDownSpeedMps < 0.0)
    {
      throw std::invalid_argument("position P speed limits must be finite and nonnegative");
    }
  }

  PositionVelocityCommand PositionPController::compute(
      const Eigen::Vector3d &referencePositionNedM,
      const Eigen::Vector3d &measuredPositionNedM,
      const Eigen::Vector3d &feedforwardVelocityNedMps) const
  {
    if (!referencePositionNedM.allFinite() || !measuredPositionNedM.allFinite() || !feedforwardVelocityNedMps.allFinite())
    {
      throw std::invalid_argument("position references, measurements and velocity feedforward must be finite");
    }

    // 原 TODO 18—20 按本人本次委托完成（G）。
    PositionVelocityCommand command;
    command.positionErrorNedM = referencePositionNedM - measuredPositionNedM;
    command.feedbackVelocityNedMps = parameters_.kpPerS.cwiseProduct(command.positionErrorNedM);
    command.requestedVelocityNedMps = command.feedbackVelocityNedMps + feedforwardVelocityNedMps;

    const Eigen::Vector2d requestedHorizontalNedMps = command.requestedVelocityNedMps.head<2>();
    const double requestedHorizontalSpeedMps = std::hypot(requestedHorizontalNedMps(0), requestedHorizontalNedMps(1));
    if (!command.positionErrorNedM.allFinite() || !command.feedbackVelocityNedMps.allFinite() ||
        !command.requestedVelocityNedMps.allFinite() || !std::isfinite(requestedHorizontalSpeedMps))
    {
      throw std::invalid_argument("computed position error and speed request must be finite");
    }

    // 原 TODO 21 的限幅实现按本人委托完成（G）；水平等比例缩放由本人正确给出（H）。
    command.limitedVelocityNedMps(2) = std::clamp(
        command.requestedVelocityNedMps(2),
        -parameters_.maxAbsDownSpeedMps,
        parameters_.maxAbsDownSpeedMps);

    command.limitedVelocityNedMps.head<2>() = requestedHorizontalNedMps;
    if (requestedHorizontalSpeedMps > parameters_.maxHorizontalSpeedMps)
    {
      const double horizontalScale = parameters_.maxHorizontalSpeedMps / requestedHorizontalSpeedMps;
      command.limitedVelocityNedMps.head<2>() *= horizontalScale;
    }
    return command;
  }

  // 参数与输入检查为 G，速度 P 核心按本人本次明确委托由 Codex 补齐（G）。
  VelocityPController::VelocityPController(VelocityPParameters parameters) : parameters_(parameters)
  {
    if (!parameters_.kpPerS.allFinite() || (parameters_.kpPerS.array() < 0.0).any())
    {
      throw std::invalid_argument("velocity P gains must be finite and nonnegative");
    }
  }

  VelocityAccelerationCommand VelocityPController::compute(const Eigen::Vector3d &referenceVelocityNedMps, const Eigen::Vector3d &measuredVelocityNedMps, const Eigen::Vector3d &feedforwardAccelerationNedMps2) const
  {
    if (!referenceVelocityNedMps.allFinite() || !measuredVelocityNedMps.allFinite() || !feedforwardAccelerationNedMps2.allFinite())
    {
      throw std::invalid_argument("velocity references, measurements and acceleration feedforward must be finite");
    }

    // 原 TODO 14 按本次委托完成（G），三个向量均用 NED 表达。
    VelocityAccelerationCommand command;
    // 1. 速度误差，单位 m/s；正负号决定各轴修正方向。
    command.velocityErrorNedMps = referenceVelocityNedMps - measuredVelocityNedMps;
    // 2. 各轴增益 s^-1 分别乘各轴速度误差，得到 m/s^2 的反馈修正。
    command.feedbackAccelerationNedMps2 = parameters_.kpPerS.cwiseProduct(command.velocityErrorNedMps);
    // 3. 叠加轨迹给定的加速度前馈，形成交给下一层的加速度请求。
    command.requestedAccelerationNedMps2 = command.feedbackAccelerationNedMps2 + feedforwardAccelerationNedMps2;
    // 重力补偿、加速度和倾角限幅由后续 accelerationToAttitude 处理。
    if (!command.velocityErrorNedMps.allFinite() || !command.feedbackAccelerationNedMps2.allFinite() || !command.requestedAccelerationNedMps2.allFinite())
    {
      throw std::invalid_argument("computed velocity error and acceleration request must be finite");
    }
    return command;
  }

  AccelerationAttitudeCommand accelerationToAttitude(const Eigen::Vector3d &requestedAccelerationNedMps2, double yawRefRad, double massKg, const AccelerationAttitudeParameters &parameters)
  {
    // G 普通输入与参数检查。重力沿用已有平动模块的标准值。
    if (!requestedAccelerationNedMps2.allFinite() || !std::isfinite(yawRefRad) || !std::isfinite(massKg) || massKg <= 0.0)
    {
      throw std::invalid_argument("acceleration conversion requires finite inputs and positive mass");
    }
    if (!std::isfinite(parameters.maxHorizontalAccelerationMps2) || parameters.maxHorizontalAccelerationMps2 < 0.0 || !std::isfinite(parameters.maxAbsDownAccelerationMps2) || parameters.maxAbsDownAccelerationMps2 < 0.0 || parameters.maxAbsDownAccelerationMps2 >= kStandardGravityMps2)
    {
      throw std::invalid_argument("acceleration limits must be nonnegative, with Down limit below gravity");
    }
    constexpr double halfPiRad = 1.57079632679489661923;
    if (!std::isfinite(parameters.maxTiltRad) || parameters.maxTiltRad < 0.0 || parameters.maxTiltRad >= halfPiRad)
    {
      throw std::invalid_argument("tilt limit must be finite and in [0, pi/2)");
    }

    // TODO 9—13 按本人本次明确委托由 Codex 完成（G）。
    // 9. 先限制 Down 加速度，再计算 s_N = g*e_D - a_cmd,N。
    AccelerationAttitudeCommand command;
    command.limitedAccelerationNedMps2 = requestedAccelerationNedMps2;
    command.limitedAccelerationNedMps2(2) = std::clamp(requestedAccelerationNedMps2(2), -parameters.maxAbsDownAccelerationMps2, parameters.maxAbsDownAccelerationMps2);
    const Eigen::Vector3d gravityNedMps2{0.0, 0.0, kStandardGravityMps2};
    Eigen::Vector3d gravityMinusAccelerationNedMps2 = gravityNedMps2 - command.limitedAccelerationNedMps2;

    // 10. s_H <= s_D*tan(maxTiltRad)，同时满足水平加速度模长上限。
    // s_N 的水平分量与加速度请求反向，二者水平模长相同。
    const double tiltLimitedHorizontalAccelerationMps2 = gravityMinusAccelerationNedMps2(2) * std::tan(parameters.maxTiltRad);
    const double allowedHorizontalAccelerationMps2 = std::min(parameters.maxHorizontalAccelerationMps2, tiltLimitedHorizontalAccelerationMps2);

    // 水平向量超限时，沿原方向将模长缩到允许上限。
    const Eigen::Vector2d horizontalRequestNedMps2 = gravityMinusAccelerationNedMps2.head<2>();
    const double horizontalAccelerationMps2 = std::hypot(horizontalRequestNedMps2(0), horizontalRequestNedMps2(1));
    if (horizontalAccelerationMps2 > allowedHorizontalAccelerationMps2)
    {
      // 超限时水平向量非零。先除以最大绝对分量再归一化，兼顾很大的有限输入。
      const double largestHorizontalComponentMps2 = horizontalRequestNedMps2.cwiseAbs().maxCoeff();
      const Eigen::Vector2d horizontalDirection = (horizontalRequestNedMps2 / largestHorizontalComponentMps2).normalized();
      gravityMinusAccelerationNedMps2.head<2>() = allowedHorizontalAccelerationMps2 * horizontalDirection;
    }

    // 11. 同一份限制后的 s_N 同时决定总推力大小与期望 Down 轴。
    const double thrustAccelerationMps2 = gravityMinusAccelerationNedMps2.norm();
    if (!std::isfinite(thrustAccelerationMps2) || thrustAccelerationMps2 <= 0.0)
    {
      throw std::invalid_argument("required thrust acceleration must have a positive finite norm");
    }
    command.totalThrustN = massKg * thrustAccelerationMps2;
    const Eigen::Vector3d bodyDownAxisNed = gravityMinusAccelerationNedMps2 / thrustAccelerationMps2;

    // 12. 水平右向辅助向量由参考航向给出，叉乘结果为未归一化的期望前轴。
    // 输入的近悬停限制保证 Down 轴具有正的 NED Down 分量。
    const Eigen::Vector3d horizontalRightNed{-std::sin(yawRefRad), std::cos(yawRefRad), 0.0};
    const Eigen::Vector3d forwardAxisBeforeNormalization = horizontalRightNed.cross(bodyDownAxisNed);
    const double forwardAxisNorm = forwardAxisBeforeNormalization.norm();
    if (!std::isfinite(forwardAxisNorm) || forwardAxisNorm <= 0.0)
    {
      throw std::invalid_argument("reference heading and Down axis must define a valid forward axis");
    }
    const Eigen::Vector3d bodyForwardAxisNed = forwardAxisBeforeNormalization / forwardAxisNorm;
    const Eigen::Vector3d bodyRightAxisNed = bodyDownAxisNed.cross(bodyForwardAxisNed);

    // 13. B->N 矩阵的三列依次为前、右、Down 轴，均在 NED 中表达。
    Eigen::Matrix3d rotationNbRef;
    rotationNbRef.col(0) = bodyForwardAxisNed;
    rotationNbRef.col(1) = bodyRightAxisNed;
    rotationNbRef.col(2) = bodyDownAxisNed;
    command.qNbRef = normalizeQuaternion(Eigen::Quaterniond(rotationNbRef));
    // 从最终 s_N 反算加速度，返回的诊断请求与姿态、推力相互一致。
    command.limitedAccelerationNedMps2 = gravityNedMps2 - gravityMinusAccelerationNedMps2;
    if (!command.limitedAccelerationNedMps2.allFinite() || !std::isfinite(command.totalThrustN) || command.totalThrustN <= 0.0)
    {
      throw std::invalid_argument("converted acceleration and thrust must be finite with positive thrust");
    }
    return command;
  }

} // namespace aerial_control
