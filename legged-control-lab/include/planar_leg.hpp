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

  // 二维足端雅可比，元素单位均为 m/rad。
  // 第 0/1 行对应足端 x/z，第 0/1 列对应髋角/膝相对角。
  // 因而 J[0][1] 表示髋角固定时，足端 x 对膝相对角的偏导。
  using PlanarLegJacobian = std::array<std::array<double, 2>, 2>;

  // 返回当前姿态处的局部变化率；不积分，不改变关节角，不求矩阵逆。
  // 接口与保护性检查为 Codex 提供（G），两列核心按本人各次明确委托完成（G）。
  PlanarLegJacobian legFootJacobian(
      const PlanarLegParameters &parameters,
      double hipAngleRad,
      double kneeAngleRad);

} // namespace legged_control
