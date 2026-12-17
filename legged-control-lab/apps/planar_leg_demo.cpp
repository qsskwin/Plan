#include "planar_leg.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace
{

  struct PoseCase
  {
    const char *name;
    double hipAngleRad;
    double kneeAngleRad;
    std::array<double, 2> expectedFootM;
  };

  // 演示与逐分量核对由 Codex 提供（G）。
  // 期望坐标来自几何判断，用于核对实现中的坐标顺序及角度符号。
  constexpr double halfPi = 1.57079632679489661923;
  constexpr double positionToleranceM = 1e-12;
  constexpr std::array<PoseCase, 3> poseCases{{
      {"straight", 0.0, 0.0, {0.4, 0.0}},
      {"downward", -halfPi, 0.0, {0.0, -0.4}},
      {"bent_forward", -halfPi, halfPi, {0.2, -0.2}},
  }};

  struct JacobianPoseCase
  {
    const char *name;
    double hipAngleRad;
    double kneeAngleRad;
  };

  // 三个计划弯腿姿态和伸直姿态；角度单位 rad。
  constexpr double pi = 3.14159265358979323846;
  constexpr double differenceStepRad = 1e-6;
  constexpr double jacobianToleranceMPerRad = 1e-8;
  constexpr std::array<JacobianPoseCase, 4> jacobianPoseCases{{
      {"bent_1", -pi / 3.0, pi / 3.0},
      {"bent_2", -pi / 4.0, pi / 2.0},
      {"bent_3", -halfPi, pi / 4.0},
      {"straight", 0.0, 0.0},
  }};

  bool checkJacobianCases(const legged_control::PlanarLegParameters &parameters)
  {
    // 差分与输出为 Codex 提供（G）；独立调用已有 FK，不复用解析导数生成参考。
    bool allMatch = true;
    for (const JacobianPoseCase &pose : jacobianPoseCases)
    {
      const auto analytic = legged_control::legFootJacobian(parameters, pose.hipAngleRad, pose.kneeAngleRad);
      legged_control::PlanarLegJacobian difference{};
      double maxComponentErrorMPerRad = 0.0;
      for (std::size_t joint = 0; joint < 2; ++joint)
      {
        // 一次只扰动一个角度，另一角度保持不变；列顺序为髋、膝。
        std::array<double, 2> plusAngles{pose.hipAngleRad, pose.kneeAngleRad};
        std::array<double, 2> minusAngles = plusAngles;
        plusAngles[joint] += differenceStepRad;
        minusAngles[joint] -= differenceStepRad;
        const auto plusFoot = legged_control::legForwardKinematics(parameters, plusAngles[0], plusAngles[1]);
        const auto minusFoot = legged_control::legForwardKinematics(parameters, minusAngles[0], minusAngles[1]);
        for (std::size_t coordinate = 0; coordinate < 2; ++coordinate)
        {
          // 位置差单位 m，除以角度差 rad 后与解析雅可比同为 m/rad。
          difference[coordinate][joint] = (plusFoot[coordinate] - minusFoot[coordinate]) / (2.0 * differenceStepRad);
          const double error = std::abs(analytic[coordinate][joint] - difference[coordinate][joint]);
          if (!std::isfinite(error))
          {
            throw std::runtime_error("Jacobian component difference must be finite");
          }
          maxComponentErrorMPerRad = std::max(maxComponentErrorMPerRad, error);
        }
      }
      const bool matches = maxComponentErrorMPerRad <= jacobianToleranceMPerRad;
      allMatch = allMatch && matches;
      std::cout << "jacobian_case=" << pose.name
                << " angles_rad=[" << pose.hipAngleRad << ' ' << pose.kneeAngleRad << ']'
                << " analytic_m_per_rad=[[" << analytic[0][0] << ' ' << analytic[0][1]
                << "][" << analytic[1][0] << ' ' << analytic[1][1] << "]]"
                << " central_difference_m_per_rad=[[" << difference[0][0] << ' ' << difference[0][1]
                << "][" << difference[1][0] << ' ' << difference[1][1] << "]]"
                << " max_component_error_m_per_rad=" << maxComponentErrorMPerRad << '\n';
    }
    std::cout << "difference_step_rad=" << differenceStepRad << '\n'
              << "jacobian_tolerance_m_per_rad=" << jacobianToleranceMPerRad << '\n';
    return allMatch;
  }

  bool checkVelocityAndVirtualWork(const legged_control::PlanarLegParameters &parameters)
  {
    // 原周五 C 固定算例，由 Codex 按本人委托完成（G）。
    const auto &pose = jacobianPoseCases.front();
    constexpr double hipRateRadPerS = 0.2;
    constexpr double kneeRateRadPerS = -0.1;
    constexpr double forceXN = 5.0;
    constexpr double forceZN = -10.0; // 环境作用在足端，z 向上为正。
    constexpr double timeOffsetS = 1e-3;
    constexpr double velocityToleranceMPerS = 1e-8;
    constexpr double powerToleranceW = 1e-12;

    const auto jacobian = legged_control::legFootJacobian(parameters, pose.hipAngleRad, pose.kneeAngleRad);
    // J 的行按足端 x/z 排列，列按髋角/膝相对角排列。
    const double velocityXMPerS = jacobian[0][0] * hipRateRadPerS + jacobian[0][1] * kneeRateRadPerS;
    const double velocityZMPerS = jacobian[1][0] * hipRateRadPerS + jacobian[1][1] * kneeRateRadPerS;

    // 两个关节同时沿各自的速度扰动，直接用正运动学给出速度参考。
    const auto plusFoot = legged_control::legForwardKinematics(
        parameters, pose.hipAngleRad + timeOffsetS * hipRateRadPerS,
        pose.kneeAngleRad + timeOffsetS * kneeRateRadPerS);
    const auto minusFoot = legged_control::legForwardKinematics(
        parameters, pose.hipAngleRad - timeOffsetS * hipRateRadPerS,
        pose.kneeAngleRad - timeOffsetS * kneeRateRadPerS);
    const double differenceXMPerS = (plusFoot[0] - minusFoot[0]) / (2.0 * timeOffsetS);
    const double differenceZMPerS = (plusFoot[1] - minusFoot[1]) / (2.0 * timeOffsetS);
    const double xErrorMPerS = std::abs(velocityXMPerS - differenceXMPerS);
    const double zErrorMPerS = std::abs(velocityZMPerS - differenceZMPerS);

    // J^T * F：每个关节的广义外力矩来自 J 对应列与足端力的点乘。
    const double hipExternalTorqueNm = jacobian[0][0] * forceXN + jacobian[1][0] * forceZN;
    const double kneeExternalTorqueNm = jacobian[0][1] * forceXN + jacobian[1][1] * forceZN;
    const double footPowerW = forceXN * velocityXMPerS + forceZN * velocityZMPerS;
    const double jointPowerW = hipExternalTorqueNm * hipRateRadPerS + kneeExternalTorqueNm * kneeRateRadPerS;
    const double powerErrorW = std::abs(footPowerW - jointPowerW);

    std::cout << "virtual_work_case=" << pose.name
              << " angles_rad=[" << pose.hipAngleRad << ' ' << pose.kneeAngleRad << ']'
              << " joint_rates_rad_per_s=[" << hipRateRadPerS << ' ' << kneeRateRadPerS << ']'
              << " external_force_xz_n=[" << forceXN << ' ' << forceZN << "]\n"
              << "velocity_xz_m_per_s=[" << velocityXMPerS << ' ' << velocityZMPerS << "]\n"
              << "central_difference_velocity_xz_m_per_s=[" << differenceXMPerS << ' ' << differenceZMPerS << "]\n"
              << "absolute_velocity_error_xz_m_per_s=[" << xErrorMPerS << ' ' << zErrorMPerS << "]\n"
              << "external_joint_torque_nm=[" << hipExternalTorqueNm << ' ' << kneeExternalTorqueNm << "]\n"
              << "foot_power_w=" << footPowerW << '\n'
              << "joint_power_w=" << jointPowerW << '\n'
              << "absolute_power_error_w=" << powerErrorW << '\n'
              << "difference_time_offset_s=" << timeOffsetS << '\n'
              << "velocity_tolerance_m_per_s=" << velocityToleranceMPerS << '\n'
              << "power_tolerance_w=" << powerToleranceW << '\n';

    return xErrorMPerS <= velocityToleranceMPerS && zErrorMPerS <= velocityToleranceMPerS &&
           powerErrorW <= powerToleranceW;
  }

  double jointDistanceSquared(const std::array<double, 2> &candidateRad,
                              const std::array<double, 2> &currentRad)
  {
    const double hipDeltaRad = std::remainder(candidateRad[0] - currentRad[0], 2.0 * pi);
    const double kneeDeltaRad = std::remainder(candidateRad[1] - currentRad[1], 2.0 * pi);
    return hipDeltaRad * hipDeltaRad + kneeDeltaRad * kneeDeltaRad;
  }

  bool checkIkBranchSelection(const legged_control::PlanarLegIkResult &result)
  {
    struct SelectionCase
    {
      const char *name;
      std::array<double, 2> currentRad;
      std::size_t expectedBranch;
    };

    constexpr std::array<SelectionCase, 4> selectionCases{{
        {"near_positive_knee", {-1.50, 1.40}, 0},
        {"near_negative_knee", {-0.10, -1.40}, 1},
        {"wrap_across_pi", {-1.50, -3.10}, 0},
        {"equal_distance", {-pi / 4.0, 0.0}, 0},
    }};

    const auto &positiveKnee = result.anglesRad[0];
    const auto &negativeKnee = result.anglesRad[1];
    bool allMatch = positiveKnee[1] > 0.0 && negativeKnee[1] < 0.0 &&
                    jointDistanceSquared(positiveKnee, negativeKnee) > 0.0;
    for (const auto &test : selectionCases)
    {
      const double positiveCost = jointDistanceSquared(positiveKnee, test.currentRad);
      const double negativeCost = jointDistanceSquared(negativeKnee, test.currentRad);
      const std::size_t selectedBranch = negativeCost < positiveCost ? 1 : 0;
      allMatch = (selectedBranch == test.expectedBranch) && allMatch;
      std::cout << "ik_selection_case=" << test.name
                << " current_angles_rad=[" << test.currentRad[0] << ' ' << test.currentRad[1] << ']'
                << " cost_rad2=[" << positiveCost << ' ' << negativeCost << ']'
                << " selected_knee_sign=" << (selectedBranch == 0 ? "positive" : "negative")
                << " expected_knee_sign=" << (test.expectedBranch == 0 ? "positive" : "negative") << '\n';
    }
    return allMatch;
  }

  bool checkInverseKinematics(const legged_control::PlanarLegParameters &parameters)
  {
    using Status = legged_control::PlanarLegIkStatus;
    struct IkCase
    {
      const char *name;
      std::array<double, 2> targetFootM;
      Status expectedStatus;
    };

    constexpr double ikToleranceM = 1e-9;
    constexpr std::array<IkCase, 4> ikCases{{
        {"two_solutions", {0.2, -0.2}, Status::TwoSolutions},
        {"straight_singular_boundary", {0.4, 0.0}, Status::Boundary},
        {"unreachable", {0.41, 0.0}, Status::Unreachable},
        {"folded_degenerate", {0.0, 0.0}, Status::Degenerate},
    }};

    bool allMatch = true;
    for (const auto &test : ikCases)
    {
      const auto result = legged_control::legInverseKinematics(parameters, test.targetFootM);
      std::size_t solutionCount = 0;
      if (result.status == Status::TwoSolutions)
      {
        solutionCount = 2;
      }
      else if (result.status == Status::Boundary)
      {
        solutionCount = 1;
      }
      const bool statusMatches = result.status == test.expectedStatus;
      allMatch = statusMatches && allMatch;
      std::cout << "ik_case=" << test.name
                << " target_xz_m=[" << test.targetFootM[0] << ' ' << test.targetFootM[1] << ']'
                << " solution_count=" << solutionCount
                << " status_matches=" << (statusMatches ? "true" : "false") << '\n';
      for (std::size_t branch = 0; branch < solutionCount; ++branch)
      {
        const auto [hipRad, kneeRad] = result.anglesRad[branch];
        const auto footM = legged_control::legForwardKinematics(parameters, hipRad, kneeRad);
        const double errorM = std::hypot(footM[0] - test.targetFootM[0], footM[1] - test.targetFootM[1]);
        allMatch = (errorM <= ikToleranceM) && allMatch;
        std::cout << "ik_solution=" << branch
                  << " angles_rad=[" << hipRad << ' ' << kneeRad << ']'
                  << " foot_xz_m=[" << footM[0] << ' ' << footM[1] << ']'
                  << " position_error_m=" << errorM << '\n';
      }
      if (test.expectedStatus == Status::TwoSolutions && statusMatches)
      {
        allMatch = checkIkBranchSelection(result) && allMatch;
      }
    }
    std::cout << "ik_position_tolerance_m=" << ikToleranceM << '\n';
    return allMatch;
  }

} // namespace

int main(int argc, char *argv[])
{
  bool validate = false;
  bool checkJacobian = false;
  bool checkVirtualWork = false;
  bool checkIk = false;
  constexpr const char *usage = "Usage: planar_leg_demo [--jacobian] [--virtual-work] [--ik] [--validate]\n";
  for (int argumentIndex = 1; argumentIndex < argc; ++argumentIndex)
  {
    const std::string_view option = argv[argumentIndex];
    if (option == "--validate")
    {
      validate = true;
    }
    else if (option == "--jacobian")
    {
      checkJacobian = true;
    }
    else if (option == "--virtual-work")
    {
      checkVirtualWork = true;
    }
    else if (option == "--ik")
    {
      checkIk = true;
    }
    else if (option == "--help")
    {
      std::cout << usage
                << "Position cases run by default; --jacobian also checks four Jacobians.\n"
                << "--virtual-work also checks foot velocity and external-force power.\n"
                << "--ik also checks inverse kinematics and joint-angle branch selection.\n";
      return 0;
    }
    else
    {
      std::cerr << usage;
      return 2;
    }
  }

  try
  {
    const legged_control::PlanarLegParameters parameters{};
    bool allPosesMatch = true;
    std::cout << std::setprecision(17);
    for (const PoseCase &pose : poseCases)
    {
      const auto footM = legged_control::legForwardKinematics(
          parameters, pose.hipAngleRad, pose.kneeAngleRad);
      const double xErrorM = std::abs(footM[0] - pose.expectedFootM[0]);
      const double zErrorM = std::abs(footM[1] - pose.expectedFootM[1]);
      const bool poseMatches = xErrorM <= positionToleranceM && zErrorM <= positionToleranceM;
      allPosesMatch = allPosesMatch && poseMatches;

      std::cout << "case=" << pose.name
                << " angles_rad=[" << pose.hipAngleRad << ' ' << pose.kneeAngleRad << ']'
                << " foot_xz_m=[" << footM[0] << ' ' << footM[1] << ']'
                << " expected_xz_m=[" << pose.expectedFootM[0] << ' ' << pose.expectedFootM[1] << ']'
                << " absolute_error_xz_m=[" << xErrorM << ' ' << zErrorM << "]\n";
    }

    bool allChecksMatch = allPosesMatch;
    std::string_view scope = "position";
    if (checkJacobian)
    {
      allChecksMatch = checkJacobianCases(parameters) && allChecksMatch;
      scope = "position_and_jacobian";
    }
    if (checkVirtualWork)
    {
      allChecksMatch = checkVelocityAndVirtualWork(parameters) && allChecksMatch;
      scope = checkJacobian ? "position_jacobian_and_virtual_work" : "position_and_virtual_work";
    }
    if (checkIk)
    {
      allChecksMatch = checkInverseKinematics(parameters) && allChecksMatch;
    }
    std::cout << "position_tolerance_m=" << positionToleranceM << '\n'
              << "validation_scope=" << scope << (checkIk ? "_and_inverse_kinematics" : "") << '\n'
              << "validation=" << (validate ? (allChecksMatch ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';
    return validate && !allChecksMatch ? 1 : 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "planar_leg_demo: " << error.what() << '\n';
    return 1;
  }
}
