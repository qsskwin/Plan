#include "core/attitude_rate_dynamics.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace aerial_control
{
  namespace
  {

    TEST(AttitudeRateDynamicsTest, ZeroRateAndZeroMomentGiveZeroDerivative)
    {
      StateVector state(7);
      state << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
      const RotationalParameters parameters{Eigen::Vector3d{0.02, 0.03, 0.04}};
      const RotationalInput input{Eigen::Vector3d::Zero()};

      const StateVector stateDerivative = attitudeRateDerivative(0.0, state, parameters, input);

      ASSERT_EQ(stateDerivative.size(), 7);
      EXPECT_TRUE(stateDerivative.isZero(0.0));
    }

    TEST(AttitudeRateDynamicsTest, MixedAngularRateGivesExpectedDerivative)
    {
      StateVector state(7);
      state << 1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0;
      const RotationalParameters parameters{Eigen::Vector3d{0.02, 0.03, 0.04}};
      const RotationalInput input{Eigen::Vector3d::Zero()};
      StateVector expectedDerivative(7);
      expectedDerivative << 0.0, 0.5, 1.0, 1.5, -3.0, 2.0, -0.5;

      const StateVector stateDerivative = attitudeRateDerivative(0.0, state, parameters, input);

      ASSERT_EQ(stateDerivative.size(), 7);
      EXPECT_TRUE(stateDerivative.isApprox(expectedDerivative, 1e-12));
    }

    TEST(AttitudeRateDynamicsTest, DoublingQuaternionDoublesOnlyQuaternionDerivative)
    {
      StateVector state(7);
      state << 1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0;
      StateVector doubledQuaternionState = state;
      doubledQuaternionState.head<4>() *= 2.0;
      const RotationalParameters parameters{Eigen::Vector3d{0.02, 0.03, 0.04}};
      const RotationalInput input{Eigen::Vector3d::Zero()};

      const StateVector stateDerivative = attitudeRateDerivative(0.0, state, parameters, input);
      const StateVector doubledQuaternionDerivative =
          attitudeRateDerivative(0.0, doubledQuaternionState, parameters, input);

      ASSERT_EQ(stateDerivative.size(), 7);
      ASSERT_EQ(doubledQuaternionDerivative.size(), 7);
      EXPECT_TRUE(doubledQuaternionDerivative.head<4>().isApprox(2.0 * stateDerivative.head<4>(), 1e-12));
      EXPECT_TRUE(doubledQuaternionDerivative.tail<3>().isApprox(stateDerivative.tail<3>(), 1e-12));
    }

    TEST(AttitudeRateDynamicsTest, RejectsIncorrectStateDimension)
    {
      const RotationalParameters parameters{Eigen::Vector3d{0.02, 0.03, 0.04}};
      const RotationalInput input{Eigen::Vector3d::Zero()};

      EXPECT_THROW(
          attitudeRateDerivative(0.0, StateVector::Zero(6), parameters, input),
          std::invalid_argument);
    }

    TEST(AttitudeRateDynamicsTest, RejectsZeroQuaternion)
    {
      const RotationalParameters parameters{Eigen::Vector3d{0.02, 0.03, 0.04}};
      const RotationalInput input{Eigen::Vector3d::Zero()};

      EXPECT_THROW(
          attitudeRateDerivative(0.0, StateVector::Zero(7), parameters, input),
          std::invalid_argument);
    }

    TEST(AttitudeRateDynamicsTest, RejectsNonfiniteTimeStateAndMoment)
    {
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const double infinity = std::numeric_limits<double>::infinity();
      StateVector state(7);
      state << 1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0;
      const RotationalParameters parameters{Eigen::Vector3d{0.02, 0.03, 0.04}};
      const RotationalInput zeroMoment{Eigen::Vector3d::Zero()};

      EXPECT_THROW(attitudeRateDerivative(nan, state, parameters, zeroMoment), std::invalid_argument);

      StateVector nonfiniteState = state;
      nonfiniteState(6) = nan;
      EXPECT_THROW(
          attitudeRateDerivative(0.0, nonfiniteState, parameters, zeroMoment),
          std::invalid_argument);

      RotationalInput nonfiniteMoment = zeroMoment;
      nonfiniteMoment.momentBodyNm(0) = infinity;
      EXPECT_THROW(
          attitudeRateDerivative(0.0, state, parameters, nonfiniteMoment),
          std::invalid_argument);
    }

    TEST(AttitudeRateDynamicsTest, RejectsInvalidPrincipalInertia)
    {
      StateVector state(7);
      state << 1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0;
      const RotationalInput input{Eigen::Vector3d::Zero()};
      RotationalParameters nonpositiveInertia{Eigen::Vector3d{0.02, 0.03, 0.04}};
      nonpositiveInertia.principalInertiaKgM2(0) = 0.0;
      RotationalParameters nonfiniteInertia{Eigen::Vector3d{0.02, 0.03, 0.04}};
      nonfiniteInertia.principalInertiaKgM2(2) =
          std::numeric_limits<double>::infinity();

      EXPECT_THROW(
          attitudeRateDerivative(0.0, state, nonpositiveInertia, input),
          std::invalid_argument);
      EXPECT_THROW(
          attitudeRateDerivative(0.0, state, nonfiniteInertia, input),
          std::invalid_argument);
    }

    TEST(AttitudeRateDynamicsTest, RejectsNonfiniteDerivativeFromFiniteInputs)
    {
      StateVector state(7);
      state << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
      const RotationalParameters parameters{Eigen::Vector3d{0.02, 0.03, 0.04}};
      const RotationalInput input{
          Eigen::Vector3d{std::numeric_limits<double>::max(), 0.0, 0.0}};

      EXPECT_THROW(
          attitudeRateDerivative(0.0, state, parameters, input),
          std::invalid_argument);
    }

    TEST(AttitudeRateDynamicsTest, DoesNotModifyStateParametersOrInput)
    {
      StateVector state(7);
      state << 1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0;
      RotationalParameters parameters{Eigen::Vector3d{0.02, 0.03, 0.04}};
      RotationalInput input{Eigen::Vector3d{0.01, -0.02, 0.03}};
      const StateVector originalState = state;
      const Eigen::Vector3d originalInertia = parameters.principalInertiaKgM2;
      const Eigen::Vector3d originalMoment = input.momentBodyNm;

      static_cast<void>(attitudeRateDerivative(0.0, state, parameters, input));

      EXPECT_TRUE((state.array() == originalState.array()).all());
      EXPECT_TRUE((parameters.principalInertiaKgM2.array() == originalInertia.array()).all());
      EXPECT_TRUE((input.momentBodyNm.array() == originalMoment.array()).all());
    }

  } // namespace
} // namespace aerial_control
