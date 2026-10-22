#include "core/roll_rate_p.hpp"

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>

namespace aerial_control
{
  namespace
  {

    TEST(RollRatePControllerTest, ZeroErrorProducesZeroMoment)
    {
      const RollRatePController controller{RollRatePParameters{0.08, 0.1}};

      const RollMomentCommand command = controller.compute(0.5, 0.5);

      EXPECT_DOUBLE_EQ(command.rawMomentNm, 0.0);
      EXPECT_DOUBLE_EQ(command.appliedMomentNm, 0.0);
    }

    TEST(RollRatePControllerTest, TracksErrorSignWithoutSaturation)
    {
      const RollRatePController controller{RollRatePParameters{0.08, 0.1}};

      const RollMomentCommand positiveCommand = controller.compute(0.5, 0.0);
      const RollMomentCommand negativeCommand = controller.compute(0.5, 0.8);

      EXPECT_NEAR(positiveCommand.rawMomentNm, 0.04, 1e-12);
      EXPECT_NEAR(positiveCommand.appliedMomentNm, 0.04, 1e-12);
      EXPECT_NEAR(negativeCommand.rawMomentNm, -0.024, 1e-12);
      EXPECT_NEAR(negativeCommand.appliedMomentNm, -0.024, 1e-12);
    }

    TEST(RollRatePControllerTest, SaturatesBothDirectionsAndPreservesRawMoment)
    {
      const RollRatePController controller{RollRatePParameters{0.08, 0.1}};

      const RollMomentCommand upperCommand = controller.compute(0.5, -1.5);
      const RollMomentCommand lowerCommand = controller.compute(0.5, 2.5);

      // 原始力矩保留控制请求，实际力矩限制在正负上限内。
      EXPECT_NEAR(upperCommand.rawMomentNm, 0.16, 1e-12);
      EXPECT_DOUBLE_EQ(upperCommand.appliedMomentNm, 0.1);
      EXPECT_NEAR(lowerCommand.rawMomentNm, -0.16, 1e-12);
      EXPECT_DOUBLE_EQ(lowerCommand.appliedMomentNm, -0.1);
    }

    TEST(RollRatePControllerTest, PreservesCommandsExactlyAtBothLimits)
    {
      const RollRatePController controller{RollRatePParameters{0.5, 0.1}};

      const RollMomentCommand upperCommand = controller.compute(0.2, 0.0);
      const RollMomentCommand lowerCommand = controller.compute(-0.2, 0.0);

      EXPECT_DOUBLE_EQ(upperCommand.rawMomentNm, 0.1);
      EXPECT_DOUBLE_EQ(upperCommand.appliedMomentNm, 0.1);
      EXPECT_DOUBLE_EQ(lowerCommand.rawMomentNm, -0.1);
      EXPECT_DOUBLE_EQ(lowerCommand.appliedMomentNm, -0.1);
    }

    TEST(RollRatePControllerTest, SavesItsOwnParameterValues)
    {
      RollRatePParameters parameters{0.08, 0.1};
      const RollRatePController controller{parameters};
      parameters = RollRatePParameters{0.16, 0.01};

      const RollMomentCommand command = controller.compute(0.5, 0.0);

      EXPECT_NEAR(command.rawMomentNm, 0.04, 1e-12);
      EXPECT_NEAR(command.appliedMomentNm, 0.04, 1e-12);
    }

    TEST(RollRatePControllerTest, RejectsNonPositiveOrNonFiniteParameters)
    {
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const double infinity = std::numeric_limits<double>::infinity();
      const std::array<double, 5> invalidValues{0.0, -1.0, nan, infinity, -infinity};

      for (const double invalidValue : invalidValues)
      {
        const RollRatePParameters invalidGain{invalidValue, 0.1};
        const RollRatePParameters invalidLimit{0.08, invalidValue};
        EXPECT_THROW(static_cast<void>(RollRatePController{invalidGain}), std::invalid_argument);
        EXPECT_THROW(static_cast<void>(RollRatePController{invalidLimit}), std::invalid_argument);
      }
    }

    TEST(RollRatePControllerTest, RejectsNonFiniteComputeInputs)
    {
      const RollRatePController controller{RollRatePParameters{0.08, 0.1}};
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const double infinity = std::numeric_limits<double>::infinity();
      const std::array<double, 3> invalidValues{nan, infinity, -infinity};

      for (const double invalidValue : invalidValues)
      {
        EXPECT_THROW(controller.compute(invalidValue, 0.0), std::invalid_argument);
        EXPECT_THROW(controller.compute(0.5, invalidValue), std::invalid_argument);
      }
    }

    TEST(RollRatePControllerTest, RejectsErrorOverflowFromFiniteInputs)
    {
      const RollRatePController controller{RollRatePParameters{0.08, 0.1}};
      const double largestFinite = std::numeric_limits<double>::max();

      EXPECT_THROW(controller.compute(largestFinite, -largestFinite), std::invalid_argument);
      EXPECT_THROW(controller.compute(-largestFinite, largestFinite), std::invalid_argument);
    }

    TEST(RollRatePControllerTest, RejectsRawMomentOverflowBeforeSaturation)
    {
      const RollRatePController controller{RollRatePParameters{4.0, 0.1}};
      const double largeFiniteRate = std::numeric_limits<double>::max() / 2.0;

      EXPECT_THROW(controller.compute(largeFiniteRate, 0.0), std::invalid_argument);
      EXPECT_THROW(controller.compute(-largeFiniteRate, 0.0), std::invalid_argument);
    }

  } // 匿名命名空间
} // aerial_control 命名空间
