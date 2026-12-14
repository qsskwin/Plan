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

} // namespace

int main(int argc, char *argv[])
{
  bool validate = false;
  bool checkJacobian = false;
  bool checkVirtualWork = false;
  constexpr const char *usage = "Usage: planar_leg_demo [--jacobian] [--virtual-work] [--validate]\n";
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
    else if (option == "--help")
    {
      std::cout << usage
                << "Position cases run by default; --jacobian also checks four Jacobians.\n"
                << "--virtual-work also checks foot velocity and external-force power.\n";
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
    std::cout << "position_tolerance_m=" << positionToleranceM << '\n'
              << "validation_scope=" << scope << '\n'
              << "validation=" << (validate ? (allChecksMatch ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';
    return validate && !allChecksMatch ? 1 : 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "planar_leg_demo: " << error.what() << '\n';
    return 1;
  }
}
