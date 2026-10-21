#include "core/rigid_body_dynamics.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace aerial_control
{
  namespace
  {

    RigidBodyParameters makeParameters()
    {
      return RigidBodyParameters{
          PointMassParameters{1.5},
          RotationalParameters{Eigen::Vector3d{0.02, 0.03, 0.04}}};
    }

    StateVector makeIdentityState()
    {
      StateVector state = StateVector::Zero(13);
      state(6) = 1.0;
      return state;
    }

    StateVector makeMixedState()
    {
      StateVector state = makeIdentityState();
      state.head<3>() = Eigen::Vector3d{10.0, -20.0, 30.0};
      state.segment<3>(3) = Eigen::Vector3d{1.0, 2.0, 3.0};
      state.tail<3>() = Eigen::Vector3d{1.0, 2.0, 3.0};
      return state;
    }

    TEST(RigidBodyDynamicsTest, MixedStateMatchesThirteenElementReference)
    {
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{
          parameters.translation.massKg * kStandardGravityMps2, Eigen::Vector3d::Zero()};
      StateVector expected(13);
      expected << 1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.5, -3.0, 2.0, -0.5;

      const StateVector stateDerivative = rigidBodyDerivative(0.0, makeMixedState(), parameters, input);

      ASSERT_EQ(stateDerivative.size(), 13);
      EXPECT_LE((stateDerivative - expected).cwiseAbs().maxCoeff(), 1e-12);
    }

    TEST(RigidBodyDynamicsTest, ZeroThrustGivesGravityAndLevelThrustBalancesIt)
    {
      const StateVector state = makeIdentityState();
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput zeroThrust{0.0, Eigen::Vector3d::Zero()};
      const RigidBodyInput hoverThrust{
          parameters.translation.massKg * kStandardGravityMps2, Eigen::Vector3d::Zero()};
      StateVector freeFallReference = StateVector::Zero(13);
      freeFallReference(5) = kStandardGravityMps2;

      const StateVector freeFall = rigidBodyDerivative(0.0, state, parameters, zeroThrust);
      const StateVector hover = rigidBodyDerivative(0.0, state, parameters, hoverThrust);

      EXPECT_LE((freeFall - freeFallReference).cwiseAbs().maxCoeff(), 1e-12);
      EXPECT_LE(hover.cwiseAbs().maxCoeff(), 1e-12);
    }

    TEST(RigidBodyDynamicsTest, CurrentTiltedAttitudeChangesThrustProjection)
    {
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{
          parameters.translation.massKg * kStandardGravityMps2, Eigen::Vector3d::Zero()};
      StateVector state = makeIdentityState();
      const StateVector levelDerivative = rigidBodyDerivative(0.0, state, parameters, input);
      const double halfSqrtTwo = std::sqrt(0.5);
      state.segment<4>(6) << halfSqrtTwo, halfSqrtTwo, 0.0, 0.0;
      StateVector tiltedReference = StateVector::Zero(13);
      tiltedReference(4) = kStandardGravityMps2;
      tiltedReference(5) = kStandardGravityMps2;

      const StateVector tiltedDerivative = rigidBodyDerivative(0.0, state, parameters, input);
      const StateVector tiltedFreeFall = rigidBodyDerivative(
          0.0, state, parameters, RigidBodyInput{0.0, Eigen::Vector3d::Zero()});

      EXPECT_LE(levelDerivative.cwiseAbs().maxCoeff(), 1e-12);
      EXPECT_LE((tiltedDerivative - tiltedReference).cwiseAbs().maxCoeff(), 1e-12);
      EXPECT_NEAR(tiltedFreeFall(3), 0.0, 1e-12);
      EXPECT_NEAR(tiltedFreeFall(4), 0.0, 1e-12);
      EXPECT_NEAR(tiltedFreeFall(5), kStandardGravityMps2, 1e-12);
    }

    TEST(RigidBodyDynamicsTest, ChangingPositionDoesNotChangeDerivative)
    {
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{7.0, Eigen::Vector3d{0.01, -0.02, 0.03}};
      StateVector state = makeMixedState();
      const StateVector baseline = rigidBodyDerivative(0.0, state, parameters, input);
      state.head<3>() = Eigen::Vector3d{100.0, -50.0, 20.0};

      const StateVector changed = rigidBodyDerivative(0.0, state, parameters, input);

      EXPECT_LE((changed - baseline).cwiseAbs().maxCoeff(), 1e-12);
    }

    TEST(RigidBodyDynamicsTest, ChangingVelocityChangesOnlyPositionDerivative)
    {
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{7.0, Eigen::Vector3d{0.01, -0.02, 0.03}};
      StateVector state = makeMixedState();
      StateVector expected = rigidBodyDerivative(0.0, state, parameters, input);
      const Eigen::Vector3d newVelocity{-2.0, 0.0, 4.0};
      state.segment<3>(3) = newVelocity;
      expected.head<3>() = newVelocity;

      const StateVector changed = rigidBodyDerivative(0.0, state, parameters, input);

      EXPECT_LE((changed - expected).cwiseAbs().maxCoeff(), 1e-12);
    }

    TEST(RigidBodyDynamicsTest, NonunitQuaternionScalesOnlyQuaternionDerivative)
    {
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{7.0, Eigen::Vector3d::Zero()};
      StateVector state = makeMixedState();
      StateVector expected = rigidBodyDerivative(0.0, state, parameters, input);
      state.segment<4>(6) *= 2.0;
      expected.segment<4>(6) *= 2.0;

      const StateVector stateDerivative = rigidBodyDerivative(0.0, state, parameters, input);

      EXPECT_LE((stateDerivative - expected).cwiseAbs().maxCoeff(), 1e-12);
    }

    TEST(RigidBodyDynamicsTest, DoesNotModifyStateParametersOrInput)
    {
      StateVector state = makeMixedState();
      state.segment<4>(6) *= 2.0;
      RigidBodyParameters parameters = makeParameters();
      RigidBodyInput input{7.0, Eigen::Vector3d{0.01, -0.02, 0.03}};
      const StateVector originalState = state;
      const RigidBodyParameters originalParameters = parameters;
      const RigidBodyInput originalInput = input;

      static_cast<void>(rigidBodyDerivative(0.0, state, parameters, input));

      EXPECT_TRUE((state.array() == originalState.array()).all());
      EXPECT_DOUBLE_EQ(parameters.translation.massKg, originalParameters.translation.massKg);
      EXPECT_TRUE((parameters.rotation.principalInertiaKgM2.array() ==
                   originalParameters.rotation.principalInertiaKgM2.array()).all());
      EXPECT_DOUBLE_EQ(input.totalThrustN, originalInput.totalThrustN);
      EXPECT_TRUE((input.momentBodyNm.array() == originalInput.momentBodyNm.array()).all());
    }

    TEST(RigidBodyDynamicsTest, RejectsIncorrectDimensionsAndNonfiniteState)
    {
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{0.0, Eigen::Vector3d::Zero()};

      EXPECT_THROW(rigidBodyDerivative(0.0, StateVector::Zero(0), parameters, input), std::invalid_argument);
      EXPECT_THROW(rigidBodyDerivative(0.0, StateVector::Zero(12), parameters, input), std::invalid_argument);
      EXPECT_THROW(rigidBodyDerivative(0.0, StateVector::Zero(14), parameters, input), std::invalid_argument);

      for (const Eigen::Index index : {0, 3, 6, 10})
      {
        StateVector state = makeIdentityState();
        state(index) = std::numeric_limits<double>::quiet_NaN();
        EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, input), std::invalid_argument);
      }
    }

    TEST(RigidBodyDynamicsTest, RejectsNonfiniteTime)
    {
      const StateVector state = makeIdentityState();
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{0.0, Eigen::Vector3d::Zero()};

      EXPECT_THROW(rigidBodyDerivative(std::numeric_limits<double>::quiet_NaN(), state, parameters, input), std::invalid_argument);
      EXPECT_THROW(rigidBodyDerivative(std::numeric_limits<double>::infinity(), state, parameters, input), std::invalid_argument);
    }

    TEST(RigidBodyDynamicsTest, RejectsInvalidMassAndThrust)
    {
      const StateVector state = makeIdentityState();
      RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{0.0, Eigen::Vector3d::Zero()};
      parameters.translation.massKg = 0.0;
      EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, input), std::invalid_argument);
      parameters.translation.massKg = std::numeric_limits<double>::infinity();
      EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, input), std::invalid_argument);
      parameters = makeParameters();

      const RigidBodyInput negativeThrust{-1.0, Eigen::Vector3d::Zero()};
      const RigidBodyInput infiniteThrust{std::numeric_limits<double>::infinity(), Eigen::Vector3d::Zero()};
      EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, negativeThrust), std::invalid_argument);
      EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, infiniteThrust), std::invalid_argument);
    }

    TEST(RigidBodyDynamicsTest, RejectsInvalidInertiaAndMoment)
    {
      const StateVector state = makeIdentityState();
      RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{0.0, Eigen::Vector3d::Zero()};
      parameters.rotation.principalInertiaKgM2(0) = 0.0;
      EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, input), std::invalid_argument);
      parameters.rotation.principalInertiaKgM2(0) = std::numeric_limits<double>::infinity();
      EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, input), std::invalid_argument);
      parameters = makeParameters();
      RigidBodyInput nonfiniteMoment = input;
      nonfiniteMoment.momentBodyNm(1) = std::numeric_limits<double>::quiet_NaN();

      EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, nonfiniteMoment), std::invalid_argument);
    }

    TEST(RigidBodyDynamicsTest, RejectsZeroQuaternion)
    {
      const RigidBodyParameters parameters = makeParameters();
      const RigidBodyInput input{0.0, Eigen::Vector3d::Zero()};

      EXPECT_THROW(rigidBodyDerivative(0.0, StateVector::Zero(13), parameters, input), std::invalid_argument);
    }

    TEST(RigidBodyDynamicsTest, RejectsTranslationalOverflowFromFiniteInputs)
    {
      const StateVector state = makeIdentityState();
      RigidBodyParameters parameters = makeParameters();
      parameters.translation.massKg = std::numeric_limits<double>::min();
      const RigidBodyInput input{std::numeric_limits<double>::max(), Eigen::Vector3d::Zero()};

      EXPECT_THROW(rigidBodyDerivative(0.0, state, parameters, input), std::invalid_argument);
    }

  } // namespace
} // namespace aerial_control
