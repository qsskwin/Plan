#include "core/motor_lag.hpp"

#include <cmath>
#include <stdexcept>

namespace aerial_control
{

  StateVector motorSpeedDerivative(
      double timeS,
      const StateVector &rotorSpeedRadps,
      const Eigen::Vector4d &heldCommandRadps,
      const MotorLagParameters &parameters)
  {
    // 状态必须包含四个电机的实际转速。
    if (rotorSpeedRadps.size() != 4)
    {
      throw std::invalid_argument("rotor speed state must have exactly 4 elements");
    }

    // 时间、实际转速及命令转速均须为有限值。
    if (!std::isfinite(timeS) || !rotorSpeedRadps.allFinite() || !heldCommandRadps.allFinite())
    {
      throw std::invalid_argument("time, rotor speeds and held commands must be finite");
    }

    // 时间常数必须为正有限值。
    if (!std::isfinite(parameters.timeConstantS) || parameters.timeConstantS <= 0.0)
    {
      throw std::invalid_argument("motor time constant must be positive and finite");
    }

    // 按电机编号计算四个通道的实际转速变化率。
    StateVector speedDerivative(4);
    for (Eigen::Index i = 0; i < 4; ++i)
    {
      speedDerivative[i] = (heldCommandRadps[i] - rotorSpeedRadps[i]) / parameters.timeConstantS;
    }

    // 有限输入仍可能在运算中溢出，返回前检查导数。
    if (!speedDerivative.allFinite())
    {
      throw std::invalid_argument("motor speed derivative must be finite");
    }

    return speedDerivative;
  }

} // namespace aerial_control
