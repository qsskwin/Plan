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

  StateVector rigidBodyDerivative(double timeS, const StateVector &state,
                                 const RigidBodyParameters &parameters, const RigidBodyInput &input);

} // namespace aerial_control
