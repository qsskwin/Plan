#pragma once

#include <array>

namespace legged_control
{

  struct PlanarLegParameters
  {
    double thighLengthM = 0.2; // l1：髋到膝的长度，单位 m。
    double shankLengthM = 0.2; // l2：膝到足端的长度，单位 m。
  };

  // 髋关节固定在原点，x 向前、z 向上。返回足端坐标 {x, z}，单位 m。
  // hipAngleRad：大腿相对固定 +x 轴的有向角。
  // kneeAngleRad：从大腿越过膝关节的延长方向转向小腿的有向角。
  // 角度以 rad 输入，从 +x 转向 +z 为正。
  std::array<double, 2> legForwardKinematics(
      const PlanarLegParameters &parameters,
      double hipAngleRad,
      double kneeAngleRad);

} // namespace legged_control
