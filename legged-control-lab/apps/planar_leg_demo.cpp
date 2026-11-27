#include "planar_leg.hpp"

#include <array>
#include <cmath>
#include <exception>
#include <iomanip>
#include <iostream>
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

} // namespace

int main(int argc, char *argv[])
{
  const std::string_view option = argc == 2 ? argv[1] : "";
  if (argc > 2 || (argc == 2 && option != "--validate" && option != "--help"))
  {
    std::cerr << "Usage: planar_leg_demo [--validate | --help]\n";
    return 2;
  }
  if (option == "--help")
  {
    std::cout << "Usage: planar_leg_demo [--validate | --help]\n";
    return 0;
  }
  const bool validate = option == "--validate";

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

    std::cout << "position_tolerance_m=" << positionToleranceM << '\n'
              << "validation=" << (validate ? (allPosesMatch ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';
    return validate && !allPosesMatch ? 1 : 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "planar_leg_demo: " << error.what() << '\n';
    return 1;
  }
}
