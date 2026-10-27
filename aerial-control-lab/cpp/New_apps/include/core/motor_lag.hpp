#pragma once

#include <Eigen/Core>

#include "core/integrators.hpp"

namespace aerial_control
{

  struct MotorLagParameters
  {
    double timeConstantS; // 电机时间常数，单位：s
  };

  // 状态按电机编号排列：[Omega1, Omega2, Omega3, Omega4]。
  // 实际转速与命令转速单位均为 rad/s。
  // 返回四维转速导数，单位为 rad/s²，不修改输入状态。
  StateVector motorSpeedDerivative(
      double timeS,
      const StateVector &rotorSpeedRadps,
      const Eigen::Vector4d &heldCommandRadps,
      const MotorLagParameters &parameters);

} // namespace aerial_control