#include "core/roll_rate_lqr.hpp"

#include <algorithm>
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

  RollRateLqrController::RollRateLqrController(RollRateLqrParameters parameters)
      : parameters_(parameters)
  {
    // 参数检查由 Codex 提供（G）；增益必须有限，限幅必须为正有限值。
    if (!parameters_.stateFeedbackGain.allFinite())
    {
      throw std::invalid_argument("RollRateLqrController: physical feedback gain must be finite");
    }
    if (!std::isfinite(parameters_.maxAbsMomentNm) || parameters_.maxAbsMomentNm <= 0.0)
    {
      throw std::invalid_argument("RollRateLqrController: moment limit must be positive and finite");
    }
  }

  RollRateLqrCommand RollRateLqrController::compute(
      double referenceRateRadps,
      const Eigen::Vector2d &measuredState) const
  {
    if (!std::isfinite(referenceRateRadps) || !measuredState.allFinite())
    {
      throw std::invalid_argument("RollRateLqrController: reference and feedback state must be finite");
    }

    // 无外扰、恒定角速度参考下，平衡实际力矩为零。
    const Eigen::Vector2d referenceState{referenceRateRadps, 0.0};

    RollRateLqrCommand command;

    // 原 TODO 6：按本人本次明确委托完成（G）。偏差始终采用实际减参考。
    // 第二项为 Mx - 0；保留实际力矩的正负方向，不与请求混用。
    command.stateDeviation = measuredState - referenceState;
    if (!command.stateDeviation.allFinite())
    {
      throw std::invalid_argument("RollRateLqrController: state deviation must be finite");
    }

    // 原 TODO 7：按同次委托完成（G）。逐项展开 u_raw = -K * delta_x。
    // 两个反馈贡献的单位均为 N*m，再相加得到标量请求。
    const double rateFeedbackMomentNm = -parameters_.stateFeedbackGain(0) * command.stateDeviation(0);
    const double actuatorFeedbackMomentNm = -parameters_.stateFeedbackGain(1) * command.stateDeviation(1);
    command.rawMomentNm = rateFeedbackMomentNm + actuatorFeedbackMomentNm;
    if (!std::isfinite(command.rawMomentNm))
    {
      throw std::invalid_argument("RollRateLqrController: raw request must be finite");
    }

    // 原 TODO 8：按同次委托完成（G）。只夹紧请求，实际力矩状态由模型演化。
    command.appliedMomentNm = std::clamp(command.rawMomentNm,
                                       -parameters_.maxAbsMomentNm,
                                       parameters_.maxAbsMomentNm);
    if (!std::isfinite(command.appliedMomentNm) ||
        std::abs(command.appliedMomentNm) > parameters_.maxAbsMomentNm)
    {
      throw std::invalid_argument("RollRateLqrController: limited request must be finite and within bounds");
    }

    return command;
  }

} // namespace aerial_control
