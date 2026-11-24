#pragma once

#include <Eigen/Core>

namespace aerial_control
{

  // 本周的悬停附近局部模型：x = [真实滚转角速度, 实际滚转力矩]^T。
  // 状态分量单位依次为 rad/s、N*m；输入是保持的力矩请求 u，单位 N*m。
  // 类型与接口由 Codex 提供（G）；矩阵构造按本人本轮明确委托由 Codex 完成（G）。
  struct RollRateLinearModel
  {
    double inertiaXKgM2;       // 滚转转动惯量 Jx，单位 kg*m^2。
    double motorTimeConstantS; // 局部执行器时间常数 tau_m，单位 s。
    double controlPeriodS;     // 离散模型的采样周期 Tc，单位 s。

    // 连续模型：stateDerivative = continuousA * state + continuousB * u。
    // 返回的是导数，分量单位依次为 rad/s^2、N*m/s。
    Eigen::Matrix2d continuousA;
    Eigen::Vector2d continuousB;

    // 精确 ZOH 离散模型：nextState = discreteA * state + discreteB * u。
    // u 在一个 controlPeriodS 区间内保持，nextState 对应区间终点。
    Eigen::Matrix2d discreteA;
    Eigen::Vector2d discreteB;
  };

  // 构造上述固定两状态对象；不执行控制计算，不推进状态，不读写文件。
  // 三个参数均须为正有限值。函数按值返回模型，不修改已有状态或参数。
  RollRateLinearModel makeRollRateLinearModel(
      double inertiaXKgM2,
      double motorTimeConstantS,
      double controlPeriodS);

} // namespace aerial_control
