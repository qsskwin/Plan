#include "core/integrators.hpp"
#include "core/roll_rate_lqr.hpp"
#include "core/roll_rate_p.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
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

  void runControllerSample(bool validate)
  {
    // 周三 C 的单次调用入口；参数设置、输出和核对由 Codex 提供（G）。
    // 两个物理增益来自 docs/week13/lqr_design/design_20261203.json 的 R=1 设计。
    aerial_control::RollRateLqrParameters parameters;
    parameters.stateFeedbackGain << 0.18971815698197847, 0.24795732884363408;
    parameters.maxAbsMomentNm = 0.1;
    const aerial_control::RollRateLqrController controller(parameters);

    const double referenceRateRadps = 0.2;
    // 本周读取完整仿真真值；这两项分别是实际角速度 rad/s、实际力矩 N*m。
    const Eigen::Vector2d measuredState{0.1, 0.02};

    // 原 TODO 9：按本人本次明确委托完成（G）。用当前参考和完整状态调用控制器。
    // 返回值同时包含偏差、原始请求和限幅请求；此处只验一次调用，不推进状态。
    const aerial_control::RollRateLqrCommand command = controller.compute(referenceRateRadps, measuredState);
    if (!command.stateDeviation.allFinite() ||
        !std::isfinite(command.rawMomentNm) || !std::isfinite(command.appliedMomentNm))
    {
      throw std::runtime_error("controller sample requires a finite result");
    }

    // 固定参考来自先前按归一化设计计算的 B 案例，不用被测控制器生成期望值。
    // 不同单位逐分量核对；未接入闭环，不把单次通过当作采样调度验收。
    constexpr double expectedRateDeviationRadps = -0.1;
    constexpr double expectedMomentDeviationNm = 0.02;
    constexpr double expectedRawMomentNm = 0.014012669121325165;
    constexpr double expectedAppliedMomentNm = 0.014012669121325165;
    constexpr double rateToleranceRadps = 1e-12;
    constexpr double momentToleranceNm = 1e-12;
    const bool passed =
        std::abs(command.stateDeviation(0) - expectedRateDeviationRadps) <= rateToleranceRadps &&
        std::abs(command.stateDeviation(1) - expectedMomentDeviationNm) <= momentToleranceNm &&
        std::abs(command.rawMomentNm - expectedRawMomentNm) <= momentToleranceNm &&
        std::abs(command.appliedMomentNm - expectedAppliedMomentNm) <= momentToleranceNm;

    std::cout << std::setprecision(17) << "case=controller_sample\n"
              << "reference_rate_radps=" << referenceRateRadps << '\n'
              << "physical_gain=[" << parameters.stateFeedbackGain << "]\n"
              << "measured_state=[" << measuredState.transpose() << "]\n"
              << "state_deviation=[" << command.stateDeviation.transpose() << "]\n"
              << "raw_moment_nm=" << command.rawMomentNm << '\n'
              << "applied_moment_nm=" << command.appliedMomentNm << '\n'
              << "expected_raw_moment_nm=" << expectedRawMomentNm << '\n'
              << "expected_applied_moment_nm=" << expectedAppliedMomentNm << '\n'
              << "rate_tolerance_radps=" << rateToleranceRadps << '\n'
              << "moment_tolerance_nm=" << momentToleranceNm << '\n'
              << "validation=" << (validate ? (passed ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';
    if (validate && !passed)
    {
      throw std::runtime_error("controller sample does not agree with the fixed reference");
    }
  }

  void runSampledCase(const std::string &caseName, bool validate, const std::string &reportPath)
  {
    // 四组共用已建立的采样／积分流程；配置、指标与输出由 Codex 提供（G）。
    // 原 LQR 调用和请求保持的 G 来源不变；P 调用按本人本次明确委托完成（G）。
    constexpr int totalIntegrationSteps = 6000;
    constexpr int referenceStepIndex = 1000; // 第 1000 个步起点为 1 s。
    constexpr int lastSecondStartIndex = 5000;
    constexpr double stepReferenceRateRadps = 0.2;
    constexpr double lastSecondErrorLimitRadps = 0.001;
    const aerial_control::RollRateLinearModel model = aerial_control::makeRollRateLinearModel(0.04, 0.05, controlPeriodS);
    if (std::abs(model.controlPeriodS - integrationStepCount * integrationStepS) > 1e-15)
    {
      throw std::logic_error("the sampled control period must equal twenty integration steps");
    }

    aerial_control::RollRateLqrParameters parameters;
    parameters.stateFeedbackGain << 0.18971815698197847, 0.24795732884363408;
    parameters.maxAbsMomentNm = 0.1;
    const bool usePController = caseName == "p_legacy" || caseName == "p_matched";
    double designInputWeight = 1.0;
    if (caseName == "p_legacy")
    {
      parameters.stateFeedbackGain << 0.08, 0.0;
    }
    else if (caseName == "p_matched")
    {
      parameters.stateFeedbackGain << 0.18971815698197847, 0.0;
    }
    else if (caseName == "lqr_effort4")
    {
      parameters.stateFeedbackGain << 0.09745492093290933, 0.12492215153305795;
      designInputWeight = 4.0;
    }
    else if (caseName != "lqr_nominal")
    {
      throw std::invalid_argument("unknown sampled control case: " + caseName);
    }
    const aerial_control::RollRateLqrController controller(parameters);
    // P 控制器的接口只接收角速度；实际力矩仍保留在同一被控对象的状态中。
    const aerial_control::RollRatePParameters pParameters{parameters.stateFeedbackGain(0), parameters.maxAbsMomentNm};
    const aerial_control::RollRatePController pController(pParameters);

    // 只有这两个分量是模型状态；保持请求单独保存，单位 N*m。
    StateVector state = Eigen::Vector2d::Zero();
    double rawMomentRequestNm = 0.0;
    double heldMomentRequestNm = 0.0;
    int controlUpdatesTaken = 0;
    int integrationStepsTaken = 0;
    int stateSamplesSeen = 1; // 包含初态；只计数，不默认导出 1 ms 全轨迹。
    double lastSecondMaxRateErrorRadps = 0.0;
    double positiveOvershootRadps = 0.0;
    double peakRawMomentRequestNm = 0.0;
    double peakHeldMomentRequestNm = 0.0;
    double inputSquaredIntegralNm2S = 0.0;
    int saturationUpdates = 0;
    bool firstStepRequestCaptured = false;
    double firstStepRawMomentNm = 0.0;
    double firstStepAppliedMomentNm = 0.0;
    double commonCostSumR1 = 0.0;
    double designCostSum = 0.0;

    // 可选的控制网格记录。终点沿用最后一拍的请求。
    std::ofstream report;
    if (!reportPath.empty())
    {
      report.exceptions(std::ios::failbit | std::ios::badbit);
      report.open(reportPath);
      report << std::setprecision(17) << "{\"case\":\"" << caseName << "\",\"samples\":[\n";
    }
    const auto writeSample = [&](int stepIndex, double referenceRateRadps, bool controlUpdated)
    {
      report << "{\"step\":" << stepIndex << ",\"time_s\":" << stepIndex * integrationStepS
             << ",\"reference_rate_radps\":" << referenceRateRadps
             << ",\"rate_radps\":" << state(0) << ",\"actual_moment_nm\":" << state(1)
             << ",\"raw_moment_nm\":" << rawMomentRequestNm << ",\"held_moment_nm\":" << heldMomentRequestNm
             << ",\"control_updated\":" << (controlUpdated ? "true" : "false") << '}';
    };

    // 按引用读取保持请求：外层每 20 ms 更新它，同一次 RK4 四次求导期间不变。
    // 回调不调用控制器，只使用 RK4 本次传入的阶段状态计算连续导数。
    const aerial_control::DerivativeFunction dynamicsCallback = [&model, &heldMomentRequestNm](double evaluationTimeS, const StateVector &evaluationState) -> StateVector
    {
      if (!std::isfinite(evaluationTimeS) || evaluationState.size() != 2 || !evaluationState.allFinite() ||
          !std::isfinite(heldMomentRequestNm))
      {
        throw std::invalid_argument("sampled roll callback requires finite time, two states and held request");
      }
      const StateVector stateDerivative = model.continuousA * evaluationState + model.continuousB * heldMomentRequestNm;
      if (!stateDerivative.allFinite())
      {
        throw std::invalid_argument("sampled roll derivative must be finite");
      }
      return stateDerivative;
    };

    // 起点为 0..5999 ms，终点 6000 ms 只参与结果记录，不额外更新控制器。
    for (int stepIndex = 0; stepIndex < totalIntegrationSteps; ++stepIndex)
    {
      const double timeS = static_cast<double>(stepIndex) * integrationStepS;
      if (stepIndex % integrationStepCount == 0)
      {
        const double referenceRateRadps = stepIndex >= referenceStepIndex ? stepReferenceRateRadps : 0.0;
        const Eigen::Vector2d feedbackState = state;

        if (usePController)
        {
          // 原 TODO 11：按本人本次明确委托完成（G）。P 只反馈第 0 项角速度。
          // 输入顺序为参考、实际角速度；增益和请求上限已保存在 pController 中。
          const aerial_control::RollMomentCommand command = pController.compute(referenceRateRadps, feedbackState(0));
          rawMomentRequestNm = command.rawMomentNm;
          heldMomentRequestNm = command.appliedMomentNm;
        }
        else
        {
          // 原 TODO 10 的调用与请求保持（G）；使用各组的物理增益。
          const aerial_control::RollRateLqrCommand command = controller.compute(referenceRateRadps, feedbackState);
          rawMomentRequestNm = command.rawMomentNm;
          heldMomentRequestNm = command.appliedMomentNm;
        }
        if (!std::isfinite(rawMomentRequestNm) || !std::isfinite(heldMomentRequestNm) ||
            std::abs(heldMomentRequestNm) > parameters.maxAbsMomentNm)
        {
          throw std::runtime_error("sampled request must be finite and within bounds");
        }
        ++controlUpdatesTaken;
        peakRawMomentRequestNm = std::max(peakRawMomentRequestNm, std::abs(rawMomentRequestNm));
        peakHeldMomentRequestNm = std::max(peakHeldMomentRequestNm, std::abs(heldMomentRequestNm));
        if (std::abs(rawMomentRequestNm) > parameters.maxAbsMomentNm)
        {
          ++saturationUpdates;
        }
        if (stepIndex == referenceStepIndex)
        {
          firstStepRawMomentNm = rawMomentRequestNm;
          firstStepAppliedMomentNm = heldMomentRequestNm;
          firstStepRequestCaptured = true;
        }

        // 用本控制拍起点的状态和将要保持的请求评分；四组统一采用 Q=diag(1,0.1)、R=1。
        // 这是 300 拍阶段代价的有限和，不乘周期，不包含终点代价，不称为电功耗。
        const double normalizedRateError = (feedbackState(0) - referenceRateRadps) / 0.2;
        const double normalizedActualMoment = feedbackState(1) / 0.04;
        const double normalizedRequest = heldMomentRequestNm / 0.04;
        const double stateCost = normalizedRateError * normalizedRateError +
                                 0.1 * normalizedActualMoment * normalizedActualMoment;
        const double requestCost = normalizedRequest * normalizedRequest;
        commonCostSumR1 += stateCost + requestCost;
        // 只有 effort4 的自身设计使用 R=4；与统一评分分开输出。
        designCostSum += stateCost + designInputWeight * requestCost;
        if (report.is_open())
        {
          writeSample(stepIndex, referenceRateRadps, true);
          report << ",\n";
        }
      }

      // 请求在本 1 ms 区间内保持，故该段输入平方积分可直接累加 u^2*dt。
      inputSquaredIntegralNm2S += heldMomentRequestNm * heldMomentRequestNm * integrationStepS;
      // 每步推进 1 ms；整个步内四次导数求值使用同一个保持请求。
      const StateVector nextState = aerial_control::rk4Step(dynamicsCallback, timeS, state, integrationStepS);
      if (nextState.size() != 2 || !nextState.allFinite())
      {
        throw std::runtime_error("sampled RK4 state must contain two finite values");
      }
      state = nextState;
      ++integrationStepsTaken;
      ++stateSamplesSeen;
      if (stepIndex + 1 >= referenceStepIndex)
      {
        // 正超调按 [1,6] s 的 1 ms 状态网格统计，未越过目标时为零。
        positiveOvershootRadps = std::max(positiveOvershootRadps, state(0) - stepReferenceRateRadps);
      }
      if (stepIndex + 1 >= lastSecondStartIndex)
      {
        // 核对 [5,6] s，包括两端；最后一秒参考已固定为 0.2 rad/s。
        lastSecondMaxRateErrorRadps = std::max(lastSecondMaxRateErrorRadps, std::abs(state(0) - stepReferenceRateRadps));
      }
    }

    if (report.is_open())
    {
      writeSample(totalIntegrationSteps, stepReferenceRateRadps, false);
      report << "\n]}\n";
      report.close();
    }
    if (!std::isfinite(commonCostSumR1) || !std::isfinite(designCostSum) || !std::isfinite(inputSquaredIntegralNm2S))
    {
      throw std::runtime_error("sampled control metrics must be finite");
    }
    const bool passed = integrationStepsTaken == 6000 && stateSamplesSeen == 6001 &&
                        controlUpdatesTaken == 300 && firstStepRequestCaptured && saturationUpdates == 0 &&
                        lastSecondMaxRateErrorRadps <= lastSecondErrorLimitRadps;
    std::cout << std::setprecision(17) << "case=" << caseName << '\n'
              << "controller_type=" << (usePController ? "P" : "LQR") << '\n'
              << "physical_feedback_gain=[" << parameters.stateFeedbackGain << "]\n"
              << "control_period_s=" << controlPeriodS << '\n'
              << "integration_step_s=" << integrationStepS << '\n'
              << "integration_steps=" << integrationStepsTaken << '\n'
              << "state_samples=" << stateSamplesSeen << '\n'
              << "control_updates=" << controlUpdatesTaken << '\n'
              << "final_time_s=" << totalIntegrationSteps * integrationStepS << '\n'
              << "final_state=[" << state.transpose() << "]\n"
              << "last_held_moment_request_nm=" << heldMomentRequestNm << '\n'
              << "last_second_max_rate_error_radps=" << lastSecondMaxRateErrorRadps << '\n'
              << "last_second_error_limit_radps=" << lastSecondErrorLimitRadps << '\n'
              << "first_step_raw_moment_nm=" << firstStepRawMomentNm << '\n'
              << "first_step_applied_moment_nm=" << firstStepAppliedMomentNm << '\n'
              << "positive_overshoot_radps=" << positiveOvershootRadps << '\n'
              << "peak_raw_moment_request_nm=" << peakRawMomentRequestNm << '\n'
              << "peak_held_moment_request_nm=" << peakHeldMomentRequestNm << '\n'
              << "input_squared_integral_nm2_s=" << inputSquaredIntegralNm2S << '\n'
              << "saturation_control_updates=" << saturationUpdates << '\n'
              << "common_cost_sum_r1=" << commonCostSumR1 << '\n'
              << "design_input_weight=" << designInputWeight << '\n'
              << "design_cost_sum=" << designCostSum << '\n'
              << "cost_sampling=300_control_start_states_and_held_requests_no_terminal_cost\n"
              << "validation_scope=sampled_counts_no_saturation_and_last_second_error\n"
              << "validation=" << (validate ? (passed ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';
    if (validate && !passed)
    {
      throw std::runtime_error("sampled counts, saturation or last-second rate error failed");
    }
  }

} // namespace

int main(int argc, char **argv)
{
  try
  {
    bool validate = false;
    std::string caseName = "zoh_one_interval";
    std::string reportPath;
    for (int argumentIndex = 1; argumentIndex < argc; ++argumentIndex)
    {
      const std::string argument = argv[argumentIndex];
      if (argument == "--validate")
      {
        validate = true;
      }
      else if (argument == "--case")
      {
        if (++argumentIndex >= argc)
        {
          throw std::invalid_argument("--case requires a case name");
        }
        caseName = argv[argumentIndex];
      }
      else if (argument == "--report-json")
      {
        if (++argumentIndex >= argc || argv[argumentIndex][0] == '\0' ||
            std::string(argv[argumentIndex]).rfind("--", 0) == 0)
        {
          throw std::invalid_argument("--report-json requires an output path");
        }
        reportPath = argv[argumentIndex];
      }
      else if (argument == "--help")
      {
        std::cout << "Usage: roll_rate_lqr_demo [--case NAME] [--validate] [--report-json PATH]\n"
                  << "Cases: zoh_one_interval (default), controller_sample, p_legacy, p_matched, lqr_nominal, lqr_effort4.\n"
                  << "zoh_one_interval compares exact ZOH with twenty 1 ms RK4 steps.\n"
                  << "controller_sample checks one LQR control calculation.\n"
                  << "The four control cases each run a fresh six-second sampled simulation.\n"
                  << "--report-json saves the selected control case's sampling grid, including the terminal state.\n";
        return 0;
      }
      else
      {
        throw std::invalid_argument("unknown option: " + argument);
      }
    }
    if (!reportPath.empty() && (caseName == "zoh_one_interval" || caseName == "controller_sample"))
    {
      throw std::invalid_argument("--report-json requires a sampled control case");
    }
    if (caseName == "zoh_one_interval")
    {
      runOneHoldInterval(validate);
    }
    else if (caseName == "controller_sample")
    {
      runControllerSample(validate);
    }
    else if (caseName == "p_legacy" || caseName == "p_matched" ||
             caseName == "lqr_nominal" || caseName == "lqr_effort4")
    {
      runSampledCase(caseName, validate, reportPath);
    }
    else
    {
      throw std::invalid_argument("unknown case: " + caseName);
    }
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "roll_rate_lqr_demo: " << error.what() << '\n';
    return 1;
  }
}
