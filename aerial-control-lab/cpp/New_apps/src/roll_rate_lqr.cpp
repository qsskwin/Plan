#include "core/roll_rate_lqr.hpp"

#include <cmath>
#include <stdexcept>

namespace aerial_control
{

  RollRateLinearModel makeRollRateLinearModel(
      double inertiaXKgM2,
      double motorTimeConstantS,
      double controlPeriodS)
  {
    // 普通参数检查由 Codex 提供（G）。不把非法参数静默替换为默认值。
    if (!std::isfinite(inertiaXKgM2) || inertiaXKgM2 <= 0.0)
    {
      throw std::invalid_argument("makeRollRateLinearModel: inertia must be positive and finite");
    }
    if (!std::isfinite(motorTimeConstantS) || motorTimeConstantS <= 0.0)
    {
      throw std::invalid_argument("makeRollRateLinearModel: time constant must be positive and finite");
    }
    if (!std::isfinite(controlPeriodS) || controlPeriodS <= 0.0)
    {
      throw std::invalid_argument("makeRollRateLinearModel: control period must be positive and finite");
    }

    RollRateLinearModel model;
    model.inertiaXKgM2 = inertiaXKgM2;
    model.motorTimeConstantS = motorTimeConstantS;
    model.controlPeriodS = controlPeriodS;

    // 1：连续矩阵构造按本人本轮明确委托由 Codex 完成（G）。
    // omega_dot = Mx / Jx；Mx_dot = -Mx / tau_m + u / tau_m。
    // 行对应两项导数，列对应当前状态 [omega_x, Mx]；输入 u 是一个标量。
    const double inverseInertia = 1.0 / inertiaXKgM2;
    const double inverseTimeConstant = 1.0 / motorTimeConstantS;
    model.continuousA << 0.0, inverseInertia,
                         0.0, -inverseTimeConstant;
    model.continuousB << 0.0, inverseTimeConstant;

    // 2：精确 ZOH 离散矩阵构造按同次委托由 Codex 完成（G）。
    // 输入在 Tc 内保持；输出是 Tc 后的状态，不是瞬时导数。
    // 衰减系数 rho = exp(-Tc / tau_m)，这里只使用控制周期，不使用 RK4 步长。
    const double decayFactor = std::exp(-controlPeriodS / motorTimeConstantS);
    const double oneMinusDecay = 1.0 - decayFactor;
    // 对区间内的指数衰减积分，得到 tau_m * (1-rho)，单位为 s。
    const double decayIntegralS = motorTimeConstantS * oneMinusDecay;
    model.discreteA << 1.0, decayIntegralS / inertiaXKgM2,
                       0.0, decayFactor;
    model.discreteB << (controlPeriodS - decayIntegralS) / inertiaXKgM2,
                       oneMinusDecay;

    // 有限性检查由 Codex 提供（G）；拒绝有限参数在除法等运算中产生的溢出。
    if (!model.continuousA.allFinite() || !model.continuousB.allFinite() ||
        !model.discreteA.allFinite() || !model.discreteB.allFinite())
    {
      throw std::invalid_argument(
          "makeRollRateLinearModel: continuous and discrete matrices must be finite");
    }

    return model;
  }

} // namespace aerial_control
