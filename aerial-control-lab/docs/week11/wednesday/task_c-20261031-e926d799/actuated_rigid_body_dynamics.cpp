#include "core/actuated_rigid_body_dynamics.hpp"

#include <cmath>
#include <stdexcept>

namespace aerial_control
{

  StateVector actuatedRigidBodyDerivative(double timeS, const StateVector &state, const Eigen::Vector4d &heldCommandRadps, const ActuatedRigidBodyParameters &parameters)
  {
    // 保护性检查由 Codex 提供（G），先检查维数，再读取状态切片。
    if (state.size() != 17)
    {
      throw std::invalid_argument("actuated rigid body state must have exactly 17 elements");
    }

    if (!std::isfinite(timeS) || !state.allFinite() || !heldCommandRadps.allFinite())
    {
      throw std::invalid_argument("time, actuated state and held commands must be finite");
    }

    const double maxCommandSpeedRadps = parameters.actuator.maxRotorSpeedRadps;
    if (!std::isfinite(maxCommandSpeedRadps) || maxCommandSpeedRadps <= 0.0)
    {
      throw std::invalid_argument("maximum command speed must be positive and finite");
    }

    if ((state.tail<4>().array() < 0.0).any())
    {
      throw std::invalid_argument("actual rotor speed magnitudes must be non-negative");
    }

    if ((heldCommandRadps.array() < 0.0).any() ||
        (heldCommandRadps.array() > maxCommandSpeedRadps).any())
    {
      throw std::invalid_argument("held commands must be within the allowed rotor speed range");
    }

    // 计算核心由本人在提示后完成（H）；接口和普通保护性检查由 Codex 提供（G）。
    // 1：从本次求值状态拆出刚体状态与四个实际转速。
    StateVector rigidBodyState = state.head<13>();
    Eigen::Vector4d actualRotorSpeedsRadps = state.tail<4>();

    // 2：由本阶段实际转速计算实际输入，不裁剪实际状态。
    RigidBodyInput actualWrench = rotorSpeedsToWrench(actualRotorSpeedsRadps, parameters.actuator);

    // 3：分别计算刚体与电机导数，其余参数检查沿用原有模块。
    StateVector rigidBodyStateDerivative = rigidBodyDerivative(timeS, rigidBodyState, parameters.rigidBody, actualWrench);

    StateVector motorSpeedStateDerivative = motorSpeedDerivative(timeS, actualRotorSpeedsRadps, heldCommandRadps, parameters.motor);

    // 4：按原状态顺序组合导数；不积分或归一化传入状态。
    StateVector stateDerivative(17);
    stateDerivative.head<13>() = rigidBodyStateDerivative;
    stateDerivative.tail<4>() = motorSpeedStateDerivative;

    // 输出有限性检查由 Codex 提供（G）。
    if (!stateDerivative.allFinite())
    {
      throw std::invalid_argument("actuated rigid body derivative must be finite");
    }

    return stateDerivative;
  }

} // namespace aerial_control
