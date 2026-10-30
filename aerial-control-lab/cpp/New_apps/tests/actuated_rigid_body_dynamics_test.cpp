#include "core/actuated_rigid_body_dynamics.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace aerial_control
{
  namespace
  {

    // 测试、参数夹具及独立参考由 Codex 提供（G），尚待本人通过插件构建和运行。
    ActuatedRigidBodyParameters makeParameters()
    {
      return ActuatedRigidBodyParameters{
          RigidBodyParameters{PointMassParameters{1.5}, RotationalParameters{Eigen::Vector3d{0.04, 0.03, 0.04}}},
          MotorLagParameters{0.05},
          QuadrotorActuatorParameters{0.2, 1e-5, 2e-7, 1000.0}};
    }

    double hoverSpeedRadps(const ActuatedRigidBodyParameters &parameters)
    {
      return std::sqrt(parameters.rigidBody.translation.massKg * kStandardGravityMps2 /
                       (4.0 * parameters.actuator.thrustCoefficientNPerRadpsSquared));
    }

    StateVector makeState(double actualSpeedRadps = 0.0)
    {
      StateVector state = StateVector::Zero(17);
      state(6) = 1.0;
      state.tail<4>().setConstant(actualSpeedRadps);
      return state;
    }

    void expectDerivativeNear(const StateVector &actual, const StateVector &expected)
    {
      ASSERT_EQ(actual.size(), 17);
      ASSERT_EQ(expected.size(), 17);
      for (Eigen::Index index = 0; index < 17; ++index)
      {
        EXPECT_NEAR(actual(index), expected(index), 1e-10) << "derivative component " << index;
      }
    }

    TEST(ActuatedRigidBodyDynamicsTest, HoverSpeedsAndCommandsGiveZeroDerivative)
    {
      const ActuatedRigidBodyParameters parameters = makeParameters();
      const double speedRadps = hoverSpeedRadps(parameters);
      const StateVector state = makeState(speedRadps);
      const Eigen::Vector4d command = Eigen::Vector4d::Constant(speedRadps);

      const StateVector derivative = actuatedRigidBodyDerivative(0.0, state, command, parameters);

      // 水平推力抵消重力；机体和四个电机都处于平衡。
      expectDerivativeNear(derivative, StateVector::Zero(17));
    }

    TEST(ActuatedRigidBodyDynamicsTest, ZeroSpeedStartupHasGravityAndPositiveMotorDerivative)
    {
      const ActuatedRigidBodyParameters parameters = makeParameters();
      const double speedRadps = hoverSpeedRadps(parameters);
      const StateVector state = makeState();
      const Eigen::Vector4d command = Eigen::Vector4d::Constant(speedRadps);
      StateVector expected = StateVector::Zero(17);
      expected(5) = kStandardGravityMps2;
      expected.tail<4>().setConstant(speedRadps / parameters.motor.timeConstantS);

      const StateVector derivative = actuatedRigidBodyDerivative(0.0, state, command, parameters);

      // 初始实际推力为零，重力存在；非零转速导数不能冒充当前实际转速。
      expectDerivativeNear(derivative, expected);
    }

    TEST(ActuatedRigidBodyDynamicsTest, ChangingCommandOnlyChangesMotorDerivativeAtSameState)
    {
      const ActuatedRigidBodyParameters parameters = makeParameters();
      StateVector state = makeState(400.0);
      state.head<3>() = Eigen::Vector3d{1.0, -2.0, 0.5};
      state.segment<3>(3) = Eigen::Vector3d{0.4, -0.3, 0.2};
      state.segment<3>(10) = Eigen::Vector3d{1.0, 2.0, 3.0};
      const Eigen::Vector4d commandA = Eigen::Vector4d::Constant(400.0);
      const Eigen::Vector4d commandB = Eigen::Vector4d::Constant(500.0);

      // 独立分量参考：T=6.4 N、q_dot=[0,0.5,1,1.5]，
      // J=[0.04,0.03,0.04] 下的无外力矩角加速度为 [-1.5,0,0.5]。
      StateVector expectedA = StateVector::Zero(17);
      expectedA.head<3>() = Eigen::Vector3d{0.4, -0.3, 0.2};
      expectedA(5) = kStandardGravityMps2 - 6.4 / 1.5;
      expectedA.segment<4>(6) << 0.0, 0.5, 1.0, 1.5;
      expectedA.segment<3>(10) << -1.5, 0.0, 0.5;
      StateVector expectedB = expectedA;
      expectedB.tail<4>().setConstant(2000.0);

      const StateVector derivativeA = actuatedRigidBodyDerivative(0.3, state, commandA, parameters);
      const StateVector derivativeB = actuatedRigidBodyDerivative(0.3, state, commandB, parameters);

      expectDerivativeNear(derivativeA, expectedA);
      expectDerivativeNear(derivativeB, expectedB);
    }

    TEST(ActuatedRigidBodyDynamicsTest, ActualRotorPatternControlsRigidBodyDerivative)
    {
      const ActuatedRigidBodyParameters parameters = makeParameters();
      StateVector state = makeState();
      state(13) = 400.0; // 仅 1 号前右桨有实际转速。
      const Eigen::Vector4d command = Eigen::Vector4d::Constant(400.0);
      const double rotorThrustN = 1.6;
      const double leverArmM = 0.2 / std::sqrt(2.0);
      const double reactionMomentNm = 0.032;

      // 按旋翼位置 r cross F 和反扭矩符号独立给出答案，不调用生产映射器。
      StateVector expected = StateVector::Zero(17);
      expected(5) = kStandardGravityMps2 - rotorThrustN / 1.5;
      expected(10) = -leverArmM * rotorThrustN / 0.04;
      expected(11) = leverArmM * rotorThrustN / 0.03;
      expected(12) = reactionMomentNm / 0.04;
      expected.tail<4>() << 0.0, 8000.0, 8000.0, 8000.0;
      expectDerivativeNear(actuatedRigidBodyDerivative(0.0, state, command, parameters), expected);

      // 命令保持不变，只改变当前实际转速，刚体导数必须随之改变。
      state(13) = 0.0;
      StateVector stoppedExpected = StateVector::Zero(17);
      stoppedExpected(5) = kStandardGravityMps2;
      stoppedExpected.tail<4>().setConstant(8000.0);
      expectDerivativeNear(actuatedRigidBodyDerivative(0.0, state, command, parameters), stoppedExpected);
    }

    TEST(ActuatedRigidBodyDynamicsTest, AllowsNonunitStageQuaternionWithoutModifyingInputs)
    {
      const ActuatedRigidBodyParameters parameters = makeParameters();
      const double speedRadps = hoverSpeedRadps(parameters);
      StateVector state = makeState(speedRadps);
      state(6) = 2.0;
      state.segment<3>(10) << 1.0, 2.0, 3.0;
      const StateVector originalState = state;
      const Eigen::Vector4d command = Eigen::Vector4d::Constant(speedRadps);
      const Eigen::Vector4d originalCommand = command;
      StateVector expected = StateVector::Zero(17);
      expected.segment<4>(6) << 0.0, 1.0, 2.0, 3.0;
      expected.segment<3>(10) << -1.5, 0.0, 0.5;

      expectDerivativeNear(actuatedRigidBodyDerivative(0.0, state, command, parameters), expected);
      EXPECT_TRUE((state.array() == originalState.array()).all());
      EXPECT_TRUE((command.array() == originalCommand.array()).all());
    }

    TEST(ActuatedRigidBodyDynamicsTest, EnforcesCommandBoundsWithoutClampingActualSpeed)
    {
      const ActuatedRigidBodyParameters parameters = makeParameters();
      const StateVector state = makeState(1100.0);
      const Eigen::Vector4d command{0.0, 1000.0, 0.0, 1000.0};
      StateVector expected = StateVector::Zero(17);
      expected(5) = kStandardGravityMps2 - 48.4 / 1.5;
      expected.tail<4>() << -22000.0, -2000.0, -22000.0, -2000.0;
      expectDerivativeNear(actuatedRigidBodyDerivative(0.0, state, command, parameters), expected);

      StateVector negativeState = state;
      negativeState(13) = -1.0;
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, negativeState, command, parameters), std::invalid_argument);
      Eigen::Vector4d invalidCommand = command;
      invalidCommand(0) = -1.0;
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, invalidCommand, parameters), std::invalid_argument);
      invalidCommand = command;
      invalidCommand(1) = 1001.0;
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, invalidCommand, parameters), std::invalid_argument);

      const std::array<double, 4> invalidMaxima{
          0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};
      for (const double invalidMaximum : invalidMaxima)
      {
        ActuatedRigidBodyParameters invalidParameters = parameters;
        invalidParameters.actuator.maxRotorSpeedRadps = invalidMaximum;
        EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, command, invalidParameters), std::invalid_argument);
      }
    }

    TEST(ActuatedRigidBodyDynamicsTest, RejectsWrongDimensionsAndNonfiniteInputs)
    {
      const ActuatedRigidBodyParameters parameters = makeParameters();
      const StateVector state = makeState();
      const Eigen::Vector4d command = Eigen::Vector4d::Constant(600.0);
      const std::array<Eigen::Index, 4> invalidSizes{0, 13, 16, 18};
      for (const Eigen::Index invalidSize : invalidSizes)
      {
        const StateVector invalidState = StateVector::Zero(invalidSize);
        EXPECT_THROW(actuatedRigidBodyDerivative(0.0, invalidState, command, parameters), std::invalid_argument);
      }

      const std::array<double, 3> invalidValues{
          std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
      const std::array<Eigen::Index, 3> checkedStateIndices{0, 6, 13};
      for (const double invalidValue : invalidValues)
      {
        EXPECT_THROW(actuatedRigidBodyDerivative(invalidValue, state, command, parameters), std::invalid_argument);
        for (const Eigen::Index index : checkedStateIndices)
        {
          StateVector invalidState = state;
          invalidState(index) = invalidValue;
          EXPECT_THROW(actuatedRigidBodyDerivative(0.0, invalidState, command, parameters), std::invalid_argument);
        }
        for (Eigen::Index index = 0; index < 4; ++index)
        {
          Eigen::Vector4d invalidCommand = command;
          invalidCommand(index) = invalidValue;
          EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, invalidCommand, parameters), std::invalid_argument);
        }
      }
    }

    TEST(ActuatedRigidBodyDynamicsTest, RejectsInvalidSubmodelParametersAndOverflow)
    {
      const ActuatedRigidBodyParameters parameters = makeParameters();
      const StateVector state = makeState();
      const Eigen::Vector4d command = Eigen::Vector4d::Constant(600.0);

      ActuatedRigidBodyParameters invalidParameters = parameters;
      invalidParameters.motor.timeConstantS = 0.0;
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, command, invalidParameters), std::invalid_argument);
      invalidParameters = parameters;
      invalidParameters.rigidBody.translation.massKg = 0.0;
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, command, invalidParameters), std::invalid_argument);
      invalidParameters = parameters;
      invalidParameters.rigidBody.rotation.principalInertiaKgM2(0) = 0.0;
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, command, invalidParameters), std::invalid_argument);
      invalidParameters = parameters;
      invalidParameters.actuator.thrustCoefficientNPerRadpsSquared = 0.0;
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, command, invalidParameters), std::invalid_argument);

      const StateVector zeroQuaternionState = StateVector::Zero(17);
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, zeroQuaternionState, command, parameters), std::invalid_argument);
      const StateVector hugeSpeedState = makeState(1e200);
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, hugeSpeedState, command, parameters), std::invalid_argument);
      invalidParameters = parameters;
      invalidParameters.motor.timeConstantS = std::numeric_limits<double>::min();
      EXPECT_THROW(actuatedRigidBodyDerivative(0.0, state, command, invalidParameters), std::invalid_argument);
    }

  } // 匿名命名空间
} // namespace aerial_control
