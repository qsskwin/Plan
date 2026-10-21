#include "core/rigid_body_dynamics.hpp"

#include "core/attitude_rate_dynamics.hpp"

#include <cmath>
#include <stdexcept>

namespace aerial_control
{

  StateVector rigidBodyDerivative(double timeS, const StateVector &state, const RigidBodyParameters &parameters, const RigidBodyInput &input)
  {
    if (state.size() != 13)
    {
      throw std::invalid_argument("state must have exactly 13 elements");
    }

    if (!std::isfinite(timeS) || !state.allFinite())
    {
      throw std::invalid_argument("time and rigid body state must be finite");
    }

    // 从同一份十三维求值状态读取平动状态和旋转状态。

    StateVector translationState = state.head(6); // 前6个元素是平动状态
    StateVector rotationState = state.tail(7);    // 后7个元素是旋转状态（四元数+角速度）
    PointMassInput translationInput{input.totalThrustN, Eigen::Quaterniond(rotationState(0), rotationState(1), rotationState(2), rotationState(3))};
    StateVector translationDerivative = pointMassDerivative(timeS, translationState, parameters.translation, translationInput);
    RotationalInput rotationInput{input.momentBodyNm};
    StateVector rotationDerivative = attitudeRateDerivative(timeS, rotationState, parameters.rotation, rotationInput);
    StateVector stateDerivative(13);
    stateDerivative.head(6) = translationDerivative;
    stateDerivative.tail(7) = rotationDerivative;

    if (!stateDerivative.allFinite())
    {
      throw std::invalid_argument("rigid body derivative must be finite");
    }

    return stateDerivative;
  }

} // namespace aerial_control
