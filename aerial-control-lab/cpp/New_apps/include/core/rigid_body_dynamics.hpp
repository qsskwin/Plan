#pragma once

#include <Eigen/Core>

#include "core/integrators.hpp"
#include "core/point_mass.hpp"
#include "core/rotational_dynamics.hpp"

namespace aerial_control
{

  struct RigidBodyParameters
  {
    PointMassParameters translation;
    RotationalParameters rotation;
  };

  struct RigidBodyInput
  {
    double totalThrustN;
    Eigen::Vector3d momentBodyNm;
  };

  /// State order: [position_N(3), velocity_N(3), q_NB(w,x,y,z), angular_rate_B(3)].
  /// Uses the current state attitude for thrust rotation and returns a new derivative.
  /// Does not modify the input state; non-unit RK4 intermediate quaternions are allowed.
  StateVector rigidBodyDerivative(double timeS, const StateVector &state,
                                 const RigidBodyParameters &parameters, const RigidBodyInput &input);

} // namespace aerial_control
