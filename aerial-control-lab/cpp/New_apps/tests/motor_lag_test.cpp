#include "core/motor_lag.hpp"

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>

namespace aerial_control
{
  namespace
  {

    TEST(MotorLagTest, ComputesEachRotorDerivativeAndTimeConstantScaling)
    {
      StateVector rotorSpeedRadps(4);
      rotorSpeedRadps << 100.0, 600.0, 900.0, 0.0;
      const StateVector initialState = rotorSpeedRadps;
      const Eigen::Vector4d heldCommandRadps{600.0, 600.0, 300.0, 200.0};

      const StateVector fastDerivative = motorSpeedDerivative(
          0.2, rotorSpeedRadps, heldCommandRadps, MotorLagParameters{0.05});
      const StateVector slowDerivative = motorSpeedDerivative(
          0.2, rotorSpeedRadps, heldCommandRadps, MotorLagParameters{0.10});

      // 独立给定数值答案，覆盖加速、平衡、减速及各通道不同命令。
      const Eigen::Vector4d expectedFast{10000.0, 0.0, -12000.0, 4000.0};
      const Eigen::Vector4d expectedSlow{5000.0, 0.0, -6000.0, 2000.0};
      ASSERT_EQ(fastDerivative.size(), 4);
      ASSERT_EQ(slowDerivative.size(), 4);
      for (Eigen::Index index = 0; index < 4; ++index)
      {
        EXPECT_DOUBLE_EQ(fastDerivative(index), expectedFast(index));
        EXPECT_DOUBLE_EQ(slowDerivative(index), expectedSlow(index));
      }
      EXPECT_TRUE((rotorSpeedRadps.array() == initialState.array()).all());
    }

    TEST(MotorLagTest, EqualCommandsAndSpeedsProduceZeroDerivative)
    {
      const Eigen::Vector4d heldCommandRadps{0.0, 200.0, 600.0, 1000.0};
      const StateVector rotorSpeedRadps = heldCommandRadps;

      const StateVector derivative = motorSpeedDerivative(
          0.0, rotorSpeedRadps, heldCommandRadps, MotorLagParameters{0.05});

      ASSERT_EQ(derivative.size(), 4);
      EXPECT_TRUE(derivative.isZero(0.0));
    }

    TEST(MotorLagTest, RejectsWrongStateDimension)
    {
      const Eigen::Vector4d heldCommandRadps = Eigen::Vector4d::Constant(600.0);
      const std::array<Eigen::Index, 3> invalidSizes{0, 3, 5};

      for (const Eigen::Index invalidSize : invalidSizes)
      {
        const StateVector invalidState = StateVector::Zero(invalidSize);
        EXPECT_THROW(motorSpeedDerivative(
                         0.0, invalidState, heldCommandRadps, MotorLagParameters{0.05}),
                     std::invalid_argument);
      }
    }

    TEST(MotorLagTest, RejectsNonPositiveOrNonFiniteTimeConstant)
    {
      const StateVector rotorSpeedRadps = StateVector::Zero(4);
      const Eigen::Vector4d heldCommandRadps = Eigen::Vector4d::Constant(600.0);
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const double infinity = std::numeric_limits<double>::infinity();
      const std::array<double, 5> invalidValues{0.0, -0.05, nan, infinity, -infinity};

      for (const double invalidValue : invalidValues)
      {
        EXPECT_THROW(motorSpeedDerivative(
                         0.0, rotorSpeedRadps, heldCommandRadps, MotorLagParameters{invalidValue}),
                     std::invalid_argument);
      }
    }

    TEST(MotorLagTest, RejectsNonFiniteTimeStateOrCommand)
    {
      const StateVector rotorSpeedRadps = StateVector::Zero(4);
      const Eigen::Vector4d heldCommandRadps = Eigen::Vector4d::Constant(600.0);
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const double infinity = std::numeric_limits<double>::infinity();
      const std::array<double, 3> invalidValues{nan, infinity, -infinity};

      for (const double invalidValue : invalidValues)
      {
        EXPECT_THROW(motorSpeedDerivative(
                         invalidValue, rotorSpeedRadps, heldCommandRadps, MotorLagParameters{0.05}),
                     std::invalid_argument);
        for (Eigen::Index index = 0; index < 4; ++index)
        {
          StateVector invalidState = rotorSpeedRadps;
          invalidState(index) = invalidValue;
          EXPECT_THROW(motorSpeedDerivative(
                           0.0, invalidState, heldCommandRadps, MotorLagParameters{0.05}),
                       std::invalid_argument);

          Eigen::Vector4d invalidCommand = heldCommandRadps;
          invalidCommand(index) = invalidValue;
          EXPECT_THROW(motorSpeedDerivative(
                           0.0, rotorSpeedRadps, invalidCommand, MotorLagParameters{0.05}),
                       std::invalid_argument);
        }
      }
    }

    TEST(MotorLagTest, RejectsDerivativeOverflowFromFiniteInputs)
    {
      const StateVector rotorSpeedRadps = StateVector::Zero(4);
      const Eigen::Vector4d heldCommandRadps =
          Eigen::Vector4d::Constant(std::numeric_limits<double>::max());

      EXPECT_THROW(motorSpeedDerivative(
                       0.0, rotorSpeedRadps, heldCommandRadps, MotorLagParameters{0.05}),
                   std::invalid_argument);
    }

  } // 匿名命名空间
} // aerial_control 命名空间
