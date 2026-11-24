#include "core/integrators.hpp"
#include "core/roll_rate_lqr.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{

  using aerial_control::StateVector;

  // 周二 B 只核对一个保持区间。固定设置与外围检查由 Codex 提供（G）。
  constexpr double controlPeriodS = 0.02;
  constexpr double integrationStepS = 0.001;
  constexpr int integrationStepCount = 20;
  // 两个状态的误差分别比较，不把 rad/s 与 N*m 混合成一个误差范数。
  constexpr double rateDifferenceToleranceRadps = 1e-10;
  constexpr double momentDifferenceToleranceNm = 1e-10;

  void runOneHoldInterval(bool validate)
  {
    const aerial_control::RollRateLinearModel model = aerial_control::makeRollRateLinearModel(0.04, 0.05, controlPeriodS);
    if (std::abs(model.controlPeriodS - integrationStepCount * integrationStepS) > 1e-15)
    {
      throw std::logic_error("the RK4 interval must equal the discrete model control period");
    }

    // 状态分量：[真实滚转角速度 rad/s，实际滚转力矩 N*m]。
    // 以下是同一局部对象的状态计算，不是传感器测量或观测器输出。
    const Eigen::Vector2d initialState{0.10, 0.004};
    // 这里的请求在整个 20 ms 内保持；没有在 RK4 中间阶段重新计算控制。
    const double heldMomentRequestNm = 0.020;

    // 路线一：一次精确离散推进，直接计算 20 ms 后的状态。
    // 本次按本人明确要求由 Codex 完成原 TODO 3（G）。
    // Ad * x0 + Bd * u 已包含一个控制周期内的积分，直接返回区间终点状态。
    const Eigen::Vector2d discreteNextState = model.discreteA * initialState + model.discreteB * heldMomentRequestNm;
    if (!discreteNextState.allFinite())
    {
      throw std::runtime_error("discrete next state must be finite");
    }

    // 路线二：给现有 RK4 提供连续导数。捕获同一模型和保持请求。
    // evaluationState 是 RK4 本次求导传入的阶段状态，不能改用外层 initialState。
    const aerial_control::DerivativeFunction dynamicsCallback = [&model, heldMomentRequestNm](double evaluationTimeS, const StateVector &evaluationState) -> StateVector
    {
      if (!std::isfinite(evaluationTimeS) || evaluationState.size() != 2 || !evaluationState.allFinite())
      {
        throw std::invalid_argument("local roll callback requires a finite time and two finite states");
      }

      // 本次按本人明确要求由 Codex 完成原 TODO 4（G）。
      // 使用本次阶段状态求 Ax+Bu，返回导数，不在回调中推进状态。
      // 两项单位依次为 rad/s^2、N*m/s；先存为向量，再按值返回。
      const StateVector stateDerivative = model.continuousA * evaluationState + model.continuousB * heldMomentRequestNm;
      if (!stateDerivative.allFinite())
      {
        throw std::invalid_argument("local roll derivative must be finite");
      }
      return stateDerivative;
    };

    // StateVector 是 Eigen::VectorXd。先复制相同初态，再独立走 RK4 路线。
    StateVector rk4State = initialState;
    int integrationStepsTaken = 0;
    // 固定区间的循环外壳为 G；RK4 调用按本人本次明确委托补齐（G）。
    for (int stepIndex = 0; stepIndex < integrationStepCount; ++stepIndex)
    {
      const double timeS = static_cast<double>(stepIndex) * integrationStepS;
      // 原 TODO 5：以本步起点状态推进 1 ms；RK4 内部四次求导共享同一保持请求。
      const StateVector nextState = aerial_control::rk4Step(dynamicsCallback, timeS, rk4State, integrationStepS);
      if (nextState.size() != 2 || !nextState.allFinite())
      {
        throw std::runtime_error("RK4 next state must contain two finite values");
      }
      rk4State = nextState;
      ++integrationStepsTaken;
    }

    const double rateDifferenceRadps = std::abs(discreteNextState(0) - rk4State(0));
    const double momentDifferenceNm = std::abs(discreteNextState(1) - rk4State(1));
    const bool passed = integrationStepsTaken == integrationStepCount && rateDifferenceRadps <= rateDifferenceToleranceRadps && momentDifferenceNm <= momentDifferenceToleranceNm;

    // 摘要与判据由 Codex 提供（G），默认不导出全量 CSV。
    std::cout << std::setprecision(17) << "case=zoh_one_interval\n"
              << "control_period_s=" << model.controlPeriodS << '\n'
              << "integration_step_s=" << integrationStepS << '\n'
              << "integration_steps=" << integrationStepsTaken << '\n'
              << "held_moment_request_nm=" << heldMomentRequestNm << '\n'
              << "initial_state=[" << initialState.transpose() << "]\n"
              << "continuous_a:\n"
              << model.continuousA << '\n'
              << "continuous_b=[" << model.continuousB.transpose() << "]\n"
              << "discrete_a:\n"
              << model.discreteA << '\n'
              << "discrete_b=[" << model.discreteB.transpose() << "]\n"
              << "discrete_endpoint=[" << discreteNextState.transpose() << "]\n"
              << "rk4_endpoint=[" << rk4State.transpose() << "]\n"
              << "rate_difference_radps=" << rateDifferenceRadps << '\n'
              << "moment_difference_nm=" << momentDifferenceNm << '\n'
              << "rate_difference_tolerance_radps=" << rateDifferenceToleranceRadps << '\n'
              << "moment_difference_tolerance_nm=" << momentDifferenceToleranceNm << '\n'
              << "validation=" << (validate ? (passed ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';

    if (validate && !passed)
    {
      throw std::runtime_error("one held interval: discrete and RK4 endpoints do not agree");
    }
  }

} // namespace

int main(int argc, char **argv)
{
  try
  {
    bool validate = false;
    for (int argumentIndex = 1; argumentIndex < argc; ++argumentIndex)
    {
      const std::string argument = argv[argumentIndex];
      if (argument == "--validate")
      {
        validate = true;
      }
      else if (argument == "--help")
      {
        std::cout << "Usage: roll_rate_lqr_demo [--validate]\n"
                  << "Compare one 20 ms held-input interval with twenty 1 ms RK4 steps.\n";
        return 0;
      }
      else
      {
        throw std::invalid_argument("unknown option: " + argument);
      }
    }
    runOneHoldInterval(validate);
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "roll_rate_lqr_demo: " << error.what() << '\n';
    return 1;
  }
}
