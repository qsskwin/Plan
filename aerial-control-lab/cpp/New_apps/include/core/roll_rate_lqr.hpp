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

  // 控制器接口与外围检查由 Codex 提供（G）；核心计算按本人明确委托完成（G）。
  struct RollRateLqrParameters
  {
    // 物理状态反馈增益 K，顺序对应角速度偏差、实际力矩。
    // 两项单位分别为 N*m/(rad/s)、无量纲；不能直接填写归一化增益 Kn。
    Eigen::RowVector2d stateFeedbackGain;
    double maxAbsMomentNm; // 请求力矩绝对值上限，须为正且有限，单位 N*m。
  };

  struct RollRateLqrCommand
  {
    // 实际减参考，顺序为 [角速度偏差 rad/s，实际力矩偏差 N*m]。
    Eigen::Vector2d stateDeviation;
    double rawMomentNm;     // 限幅前请求，单位 N*m。
    double appliedMomentNm; // 限幅后请求，单位 N*m；不会直接覆盖实际力矩状态。
  };

  class RollRateLqrController
  {
  public:
    explicit RollRateLqrController(RollRateLqrParameters parameters);

    // 在控制采样时刻调用，返回本采样区间应保持的请求。
    // measuredState 顺序为 [omega_x, Mx]；本周由完整仿真真值提供。
    // 此函数不积分、不保持输入、不修改外部状态；采样调度由演示负责。
    RollRateLqrCommand compute(double referenceRateRadps,
                               const Eigen::Vector2d &measuredState) const;

  private:
    RollRateLqrParameters parameters_;
  };

} // namespace aerial_control
