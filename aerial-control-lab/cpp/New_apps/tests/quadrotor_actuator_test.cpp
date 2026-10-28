#include "core/quadrotor_actuator.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

namespace aerial_control
{
  namespace
  {

    QuadrotorActuatorParameters makeTeachingParameters()
    {
      return {0.2, 1e-5, 2e-7, 1000.0};
    }

    TEST(QuadrotorActuatorTest, ZeroSpeedsProduceZeroThrustAndMoment)
    {
      const Eigen::Vector4d rotorSpeedRadps = Eigen::Vector4d::Zero();

      const RigidBodyInput wrench = rotorSpeedsToWrench(
          rotorSpeedRadps, makeTeachingParameters());

      EXPECT_DOUBLE_EQ(wrench.totalThrustN, 0.0);
      EXPECT_TRUE(wrench.momentBodyNm.isZero(0.0));
    }

    TEST(QuadrotorActuatorTest, EqualSpeedsProduceExpectedThrustAndCancelMoments)
    {
      const Eigen::Vector4d rotorSpeedRadps = Eigen::Vector4d::Constant(600.0);

      const RigidBodyInput wrench = rotorSpeedsToWrench(
          rotorSpeedRadps, makeTeachingParameters());

      // 每桨 3.6 N，四桨合计 14.4 N；对称力臂和相反旋向的反扭矩抵消。
      EXPECT_NEAR(wrench.totalThrustN, 14.4, 1e-12);
      for (Eigen::Index axis = 0; axis < 3; ++axis)
      {
        EXPECT_NEAR(wrench.momentBodyNm(axis), 0.0, 1e-12);
      }
    }

    TEST(QuadrotorActuatorTest, EachRotorMatchesIndependentGeometryAndReactionMoment)
    {
      QuadrotorActuatorParameters parameters = makeTeachingParameters();
      parameters.armLengthM = std::sqrt(2.0);

      // 此处四个电机的坐标投影为正负 1 m，独立手算期望值。
      // 单独一个电机以 500 rad/s 转动：推力为 2.5 N，反扭矩大小为 0.05 N*m。
      // 前右、后右、后左、前左的位置依次为 [1,1]、[-1,1]、[-1,-1]、[1,-1]。
      // 向上推力的力臂力矩按这些位置手算，偏航项再按机体反扭矩符号加入。
      const std::array<Eigen::Vector3d, 4> expectedMoments{
          Eigen::Vector3d{-2.5, 2.5, 0.05},
          Eigen::Vector3d{-2.5, -2.5, -0.05},
          Eigen::Vector3d{2.5, -2.5, 0.05},
          Eigen::Vector3d{2.5, 2.5, -0.05}};

      for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
      {
        SCOPED_TRACE(rotor);
        Eigen::Vector4d rotorSpeedRadps = Eigen::Vector4d::Zero();
        rotorSpeedRadps(rotor) = 500.0;

        const RigidBodyInput wrench = rotorSpeedsToWrench(rotorSpeedRadps, parameters);

        EXPECT_NEAR(wrench.totalThrustN, 2.5, 1e-12);
        const Eigen::Vector3d &expectedMoment = expectedMoments.at(static_cast<std::size_t>(rotor));
        for (Eigen::Index axis = 0; axis < 3; ++axis)
        {
          EXPECT_NEAR(wrench.momentBodyNm(axis), expectedMoment(axis), 1e-12);
        }
      }
    }

    TEST(QuadrotorActuatorTest, MapsUnequalActualSpeedsWithoutCommandClipping)
    {
      QuadrotorActuatorParameters parameters = makeTeachingParameters();
      parameters.armLengthM = std::sqrt(2.0);
      parameters.maxRotorSpeedRadps = 200.0;
      const Eigen::Vector4d rotorSpeedRadps{100.0, 200.0, 300.0, 400.0};

      const RigidBodyInput wrench = rotorSpeedsToWrench(rotorSpeedRadps, parameters);

      // 实际转速不按分配器的命令上限裁剪；对应推力为 [0.1,0.4,0.9,1.6] N。
      // 在投影力臂 1 m 的几何条件下，独立合成为 T=3、Mx=2、My=0.4、Mz=-0.02。
      EXPECT_NEAR(wrench.totalThrustN, 3.0, 1e-12);
      EXPECT_NEAR(wrench.momentBodyNm(0), 2.0, 1e-12);
      EXPECT_NEAR(wrench.momentBodyNm(1), 0.4, 1e-12);
      EXPECT_NEAR(wrench.momentBodyNm(2), -0.02, 1e-12);
    }

    TEST(QuadrotorActuatorTest, RejectsInvalidParameters)
    {
      const Eigen::Vector4d rotorSpeedRadps = Eigen::Vector4d::Zero();
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const double infinity = std::numeric_limits<double>::infinity();
      const std::array<double, 5> invalidValues{0.0, -1.0, nan, infinity, -infinity};

      for (const double invalidValue : invalidValues)
      {
        const std::array<QuadrotorActuatorParameters, 4> invalidParameters{
            QuadrotorActuatorParameters{invalidValue, 1e-5, 2e-7, 1000.0},
            QuadrotorActuatorParameters{0.2, invalidValue, 2e-7, 1000.0},
            QuadrotorActuatorParameters{0.2, 1e-5, invalidValue, 1000.0},
            QuadrotorActuatorParameters{0.2, 1e-5, 2e-7, invalidValue}};

        for (const QuadrotorActuatorParameters &parameters : invalidParameters)
        {
          EXPECT_THROW(rotorSpeedsToWrench(rotorSpeedRadps, parameters), std::invalid_argument);
        }
      }
    }

    TEST(QuadrotorActuatorTest, RejectsNegativeOrNonFiniteActualSpeeds)
    {
      const QuadrotorActuatorParameters parameters = makeTeachingParameters();
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const double infinity = std::numeric_limits<double>::infinity();
      const std::array<double, 4> invalidValues{-1.0, nan, infinity, -infinity};

      for (const double invalidValue : invalidValues)
      {
        for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
        {
          Eigen::Vector4d rotorSpeedRadps = Eigen::Vector4d::Zero();
          rotorSpeedRadps(rotor) = invalidValue;
          EXPECT_THROW(rotorSpeedsToWrench(rotorSpeedRadps, parameters), std::invalid_argument);
        }
      }
    }

    TEST(QuadrotorActuatorTest, RejectsNonFiniteComputedResultsFromFiniteInputs)
    {
      // 第一种：有限转速在平方时溢出。
      const Eigen::Vector4d overflowingSpeed = Eigen::Vector4d::Constant(
          std::numeric_limits<double>::max());
      EXPECT_THROW(rotorSpeedsToWrench(overflowingSpeed, makeTeachingParameters()), std::invalid_argument);

      // 第二种：单独的有限正系数在求比值时溢出。
      QuadrotorActuatorParameters overflowingRatio = makeTeachingParameters();
      overflowingRatio.thrustCoefficientNPerRadpsSquared = std::numeric_limits<double>::min();
      overflowingRatio.torqueCoefficientNmPerRadpsSquared = std::numeric_limits<double>::max();
      const Eigen::Vector4d zeroSpeeds = Eigen::Vector4d::Zero();
      EXPECT_THROW(rotorSpeedsToWrench(zeroSpeeds, overflowingRatio), std::invalid_argument);

      // 第三种：各桨推力仍有限，但合推力在求和时溢出。
      QuadrotorActuatorParameters overflowingTotal = makeTeachingParameters();
      overflowingTotal.thrustCoefficientNPerRadpsSquared = 1.0;
      const Eigen::Vector4d largeFiniteSpeeds = Eigen::Vector4d::Constant(1e154);
      EXPECT_THROW(rotorSpeedsToWrench(largeFiniteSpeeds, overflowingTotal), std::invalid_argument);
    }

    // 静态分配专项测试由 Codex 提供（G），运行仍由本人通过 CMake 插件完成。
    TEST(StaticAllocationTest, FeasibleRequestsMatchIndependentThrustPatterns)
    {
      struct ReferenceCase
      {
        const char *name;
        RigidBodyInput requestedWrench;
        Eigen::Vector4d expectedRotorThrustN;
      };

      // 期望推力按对称性和各轴力矩手算，不调用生产映射生成参考。
      // 平衡时每桨 3.67749375 N；滚转/俯仰增减 0.1767766952966369 N，偏航增减 0.25 N。
      const double hoverThrustN = 3.67749375;
      const double rollPitchDeltaN = 0.1767766952966369;
      const std::array<ReferenceCase, 5> referenceCases{{
          {"zero", {0.0, Eigen::Vector3d::Zero()}, Eigen::Vector4d::Zero()},
          {"hover", {14.709975, Eigen::Vector3d::Zero()}, Eigen::Vector4d::Constant(hoverThrustN)},
          {"roll", {14.709975, Eigen::Vector3d{0.1, 0.0, 0.0}},
           Eigen::Vector4d{hoverThrustN - rollPitchDeltaN, hoverThrustN - rollPitchDeltaN,
                           hoverThrustN + rollPitchDeltaN, hoverThrustN + rollPitchDeltaN}},
          {"pitch", {14.709975, Eigen::Vector3d{0.0, 0.1, 0.0}},
           Eigen::Vector4d{hoverThrustN + rollPitchDeltaN, hoverThrustN - rollPitchDeltaN,
                           hoverThrustN - rollPitchDeltaN, hoverThrustN + rollPitchDeltaN}},
          {"yaw", {14.709975, Eigen::Vector3d{0.0, 0.0, 0.02}},
           Eigen::Vector4d{hoverThrustN + 0.25, hoverThrustN - 0.25,
                           hoverThrustN + 0.25, hoverThrustN - 0.25}}}};

      for (const ReferenceCase &reference : referenceCases)
      {
        SCOPED_TRACE(reference.name);
        const StaticAllocationResult result = allocateStaticWrench(
            reference.requestedWrench, makeTeachingParameters());

        EXPECT_TRUE(result.isFeasible);
        EXPECT_DOUBLE_EQ(result.requestedWrench.totalThrustN, reference.requestedWrench.totalThrustN);
        EXPECT_NEAR(result.reconstructedWrench.totalThrustN, reference.requestedWrench.totalThrustN, 1e-10);
        EXPECT_NEAR(result.thrustResidualN, 0.0, 1e-10);
        for (Eigen::Index axis = 0; axis < 3; ++axis)
        {
          EXPECT_DOUBLE_EQ(result.requestedWrench.momentBodyNm(axis), reference.requestedWrench.momentBodyNm(axis));
          EXPECT_NEAR(result.reconstructedWrench.momentBodyNm(axis), reference.requestedWrench.momentBodyNm(axis), 1e-10);
          EXPECT_NEAR(result.momentResidualNm(axis), 0.0, 1e-10);
        }
        for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
        {
          SCOPED_TRACE(rotor);
          const double expectedThrustN = reference.expectedRotorThrustN(rotor);
          EXPECT_NEAR(result.rawRotorThrustN(rotor), expectedThrustN, 1e-12);
          EXPECT_NEAR(result.limitedRotorThrustN(rotor), expectedThrustN, 1e-12);
          EXPECT_NEAR(result.commandRotorSpeedRadps(rotor), std::sqrt(expectedThrustN / 1e-5), 1e-9);
          EXPECT_GE(result.limitedRotorThrustN(rotor), 0.0);
          EXPECT_LE(result.limitedRotorThrustN(rotor), 10.0);
          EXPECT_GE(result.commandRotorSpeedRadps(rotor), 0.0);
          EXPECT_LE(result.commandRotorSpeedRadps(rotor), 1000.0);
        }
      }
    }

    TEST(StaticAllocationTest, NegativeRawThrustIsClippedAndResidualKeepsItsSign)
    {
      const RigidBodyInput requestedWrench{4.0, Eigen::Vector3d{1.0, 0.0, 0.0}};
      const StaticAllocationResult result = allocateStaticWrench(requestedWrench, makeTeachingParameters());

      // 独立手算：前两桨需负推力，后两桨各为 2.767766952966369 N。
      for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
      {
        if (rotor < 2)
        {
          EXPECT_NEAR(result.rawRotorThrustN(rotor), -0.7677669529663689, 1e-12);
          EXPECT_DOUBLE_EQ(result.limitedRotorThrustN(rotor), 0.0);
          EXPECT_DOUBLE_EQ(result.commandRotorSpeedRadps(rotor), 0.0);
        }
        else
        {
          EXPECT_NEAR(result.rawRotorThrustN(rotor), 2.767766952966369, 1e-12);
          EXPECT_NEAR(result.limitedRotorThrustN(rotor), 2.767766952966369, 1e-12);
          EXPECT_NEAR(result.commandRotorSpeedRadps(rotor), std::sqrt(2.767766952966369 / 1e-5), 1e-9);
        }
      }
      EXPECT_FALSE(result.isFeasible);
      EXPECT_NEAR(result.reconstructedWrench.totalThrustN, 5.535533905932738, 1e-12);
      EXPECT_NEAR(result.reconstructedWrench.momentBodyNm(0), 0.782842712474619, 1e-12);
      EXPECT_NEAR(result.reconstructedWrench.momentBodyNm(1), 0.0, 1e-12);
      EXPECT_NEAR(result.reconstructedWrench.momentBodyNm(2), 0.0, 1e-12);
      EXPECT_NEAR(result.thrustResidualN, -1.5355339059327378, 1e-12);
      EXPECT_NEAR(result.momentResidualNm(0), 0.217157287525381, 1e-12);
      EXPECT_NEAR(result.momentResidualNm(1), 0.0, 1e-12);
      EXPECT_NEAR(result.momentResidualNm(2), 0.0, 1e-12);
    }

    TEST(StaticAllocationTest, ExcessiveCollectiveThrustIsClippedAtUpperLimit)
    {
      const RigidBodyInput requestedWrench{44.0, Eigen::Vector3d::Zero()};
      const StaticAllocationResult result = allocateStaticWrench(requestedWrench, makeTeachingParameters());

      for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
      {
        EXPECT_NEAR(result.rawRotorThrustN(rotor), 11.0, 1e-12);
        EXPECT_NEAR(result.limitedRotorThrustN(rotor), 10.0, 1e-12);
        EXPECT_NEAR(result.commandRotorSpeedRadps(rotor), 1000.0, 1e-10);
      }
      EXPECT_FALSE(result.isFeasible);
      EXPECT_NEAR(result.reconstructedWrench.totalThrustN, 40.0, 1e-12);
      EXPECT_NEAR(result.thrustResidualN, 4.0, 1e-12);
      for (Eigen::Index axis = 0; axis < 3; ++axis)
      {
        EXPECT_NEAR(result.reconstructedWrench.momentBodyNm(axis), 0.0, 1e-12);
        EXPECT_NEAR(result.momentResidualNm(axis), 0.0, 1e-12);
      }
    }

    TEST(StaticAllocationTest, NonzeroMomentResidualIsInfeasibleEvenWhenThrustResidualIsZero)
    {
      QuadrotorActuatorParameters parameters = makeTeachingParameters();
      parameters.armLengthM = std::sqrt(2.0);
      const RigidBodyInput requestedWrench{20.0, Eigen::Vector3d{0.0, -24.0, 0.0}};
      const StaticAllocationResult result = allocateStaticWrench(requestedWrench, parameters);

      // 投影力臂为 1 m；原始推力 [-1,11,11,-1] 变为 [0,10,10,0]。
      const Eigen::Vector4d expectedRaw{-1.0, 11.0, 11.0, -1.0};
      const Eigen::Vector4d expectedLimited{0.0, 10.0, 10.0, 0.0};
      for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
      {
        EXPECT_NEAR(result.rawRotorThrustN(rotor), expectedRaw(rotor), 1e-12);
        EXPECT_NEAR(result.limitedRotorThrustN(rotor), expectedLimited(rotor), 1e-12);
      }
      EXPECT_NEAR(result.thrustResidualN, 0.0, 1e-12);
      EXPECT_NEAR(result.reconstructedWrench.momentBodyNm(1), -20.0, 1e-12);
      EXPECT_NEAR(result.momentResidualNm(1), -4.0, 1e-12);
      EXPECT_FALSE(result.isFeasible);
    }

    TEST(StaticAllocationTest, FeasibilityUsesPerComponentTolerance)
    {
      // 仅用于检查容差的简单参数：投影力臂、gamma 和单桨推力上限均为 1。
      const QuadrotorActuatorParameters parameters{std::sqrt(2.0), 1.0, 1.0, 1.0};
      const std::array<double, 2> excessThrustsN{0.75e-10, 1.25e-10};
      for (std::size_t caseIndex = 0; caseIndex < excessThrustsN.size(); ++caseIndex)
      {
        SCOPED_TRACE(caseIndex);
        const double requestedRotorThrustN = 1.0 + excessThrustsN[caseIndex];
        const RigidBodyInput requestedWrench{
            requestedRotorThrustN,
            Eigen::Vector3d{-requestedRotorThrustN, requestedRotorThrustN, requestedRotorThrustN}};
        const StaticAllocationResult result = allocateStaticWrench(requestedWrench, parameters);

        // 一号桨发生微小上限裁剪；四个残差的绝对值都等于该裁剪量。
        // 第一组每个分量都在容差内，应返回 true；第二组超出容差，应返回 false。
        const double representedExcessN = requestedRotorThrustN - 1.0;
        const Eigen::Vector3d expectedMomentResidual{
            -representedExcessN, representedExcessN, representedExcessN};
        EXPECT_GT(result.rawRotorThrustN(0), result.limitedRotorThrustN(0));
        EXPECT_NEAR(result.limitedRotorThrustN(0), 1.0, 1e-15);
        EXPECT_NEAR(result.thrustResidualN, representedExcessN, 1e-15);
        for (Eigen::Index axis = 0; axis < 3; ++axis)
        {
          EXPECT_NEAR(result.momentResidualNm(axis), expectedMomentResidual(axis), 1e-15);
        }
        EXPECT_EQ(result.isFeasible, caseIndex == 0);
      }
    }

    TEST(StaticAllocationTest, RejectsInvalidParameters)
    {
      const RigidBodyInput requestedWrench{0.0, Eigen::Vector3d::Zero()};
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const double infinity = std::numeric_limits<double>::infinity();
      const std::array<double, 5> invalidValues{0.0, -1.0, nan, infinity, -infinity};
      for (const double invalidValue : invalidValues)
      {
        const std::array<QuadrotorActuatorParameters, 4> invalidParameters{
            QuadrotorActuatorParameters{invalidValue, 1e-5, 2e-7, 1000.0},
            QuadrotorActuatorParameters{0.2, invalidValue, 2e-7, 1000.0},
            QuadrotorActuatorParameters{0.2, 1e-5, invalidValue, 1000.0},
            QuadrotorActuatorParameters{0.2, 1e-5, 2e-7, invalidValue}};
        for (const QuadrotorActuatorParameters &parameters : invalidParameters)
        {
          EXPECT_THROW(allocateStaticWrench(requestedWrench, parameters), std::invalid_argument);
        }
      }
    }

    TEST(StaticAllocationTest, RejectsNonFiniteRequests)
    {
      const std::array<double, 3> invalidValues{
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::infinity(),
          -std::numeric_limits<double>::infinity()};
      for (const double invalidValue : invalidValues)
      {
        for (Eigen::Index component = 0; component < 4; ++component)
        {
          RigidBodyInput requestedWrench{0.0, Eigen::Vector3d::Zero()};
          if (component == 0)
          {
            requestedWrench.totalThrustN = invalidValue;
          }
          else
          {
            requestedWrench.momentBodyNm(component - 1) = invalidValue;
          }
          EXPECT_THROW(allocateStaticWrench(requestedWrench, makeTeachingParameters()), std::invalid_argument);
        }
      }
    }

    TEST(StaticAllocationTest, RejectsDegenerateAndOverflowingCalculations)
    {
      const RigidBodyInput zeroRequest{0.0, Eigen::Vector3d::Zero()};

      QuadrotorActuatorParameters overflowingRatio = makeTeachingParameters();
      overflowingRatio.thrustCoefficientNPerRadpsSquared = std::numeric_limits<double>::min();
      overflowingRatio.torqueCoefficientNmPerRadpsSquared = std::numeric_limits<double>::max();
      EXPECT_THROW(allocateStaticWrench(zeroRequest, overflowingRatio), std::invalid_argument);

      QuadrotorActuatorParameters degenerateRatio = makeTeachingParameters();
      degenerateRatio.thrustCoefficientNPerRadpsSquared = std::numeric_limits<double>::max();
      degenerateRatio.torqueCoefficientNmPerRadpsSquared = std::numeric_limits<double>::denorm_min();
      EXPECT_THROW(allocateStaticWrench(zeroRequest, degenerateRatio), std::invalid_argument);

      QuadrotorActuatorParameters overflowingLimit = makeTeachingParameters();
      overflowingLimit.maxRotorSpeedRadps = 1e200;
      EXPECT_THROW(allocateStaticWrench(zeroRequest, overflowingLimit), std::invalid_argument);

      QuadrotorActuatorParameters underflowingLimit = makeTeachingParameters();
      underflowingLimit.thrustCoefficientNPerRadpsSquared = std::numeric_limits<double>::denorm_min();
      underflowingLimit.torqueCoefficientNmPerRadpsSquared = std::numeric_limits<double>::denorm_min();
      underflowingLimit.maxRotorSpeedRadps = 0.1;
      EXPECT_THROW(allocateStaticWrench(zeroRequest, underflowingLimit), std::invalid_argument);

      const RigidBodyInput overflowingSolution{
          0.0, Eigen::Vector3d{0.0, 0.0, std::numeric_limits<double>::max()}};
      EXPECT_THROW(allocateStaticWrench(overflowingSolution, makeTeachingParameters()), std::invalid_argument);
    }

  } // 匿名命名空间
} // aerial_control 命名空间
