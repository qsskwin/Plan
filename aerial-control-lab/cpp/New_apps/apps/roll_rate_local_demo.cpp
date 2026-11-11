#include "core/integrators.hpp"
#include "core/roll_rate_p.hpp"

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

  using aerial_control::StateVector;

  constexpr double integrationStepS = 0.001;
  constexpr int integrationStepCount = 6000;
  constexpr int controlIntervalSteps = 20;

  // 两状态悬停附近局部模型；接口、实现与普通检查按本人要求由 Codex 提供（G）。
  struct LocalRollParameters
  {
    double inertiaXKgM2;
    double motorTimeConstantS;
  };

  // 状态顺序：[真实滚转角速度 rad/s，实际滚转力矩 N*m]。
  // 请求与外扰均为 N*m；返回对应导数，不修改或积分输入状态。
  StateVector localRollDerivative(
      double timeS,
      const StateVector &state,
      double heldMomentRequestNm,
      double externalMomentNm,
      const LocalRollParameters &parameters)
  {
    // 先检查维数，再读取状态；实际力矩与角速度均允许为负。
    if (state.size() != 2)
    {
      throw std::invalid_argument("local roll state must have exactly 2 elements");
    }

    if (!std::isfinite(timeS) || !state.allFinite() ||
        !std::isfinite(heldMomentRequestNm) || !std::isfinite(externalMomentNm))
    {
      throw std::invalid_argument("time, local roll state, held request and external moment must be finite");
    }

    if (!std::isfinite(parameters.inertiaXKgM2) || parameters.inertiaXKgM2 <= 0.0 ||
        !std::isfinite(parameters.motorTimeConstantS) || parameters.motorTimeConstantS <= 0.0)
    {
      throw std::invalid_argument("roll inertia and motor time constant must be positive and finite");
    }

    // 当前模型的两项导数均不直接依赖角速度；实际力矩从本次求值状态读取。
    const double actualMomentXNm = state(1);

    // 外扰直接作用于刚体；保持请求通过一阶响应改变实际力矩。
    const double rollAccelerationRadps2 =
        (actualMomentXNm + externalMomentNm) / parameters.inertiaXKgM2;
    const double actualMomentDerivativeNmPerS =
        (heldMomentRequestNm - actualMomentXNm) / parameters.motorTimeConstantS;

    StateVector stateDerivative(2);
    stateDerivative(0) = rollAccelerationRadps2;
    stateDerivative(1) = actualMomentDerivativeNmPerS;

    if (!stateDerivative.allFinite())
    {
      throw std::invalid_argument("local roll derivative must be finite");
    }

    return stateDerivative;
  }

  // 样本与结果记录由 Codex 提供（G）；逐项保存数值，不引用随后会更新的 state。
  struct LocalRollSample
  {
    double timeS;
    double referenceRateRadps;
    double trueRateRadps;
    double measuredRateRadps;
    double actualMomentXNm;
    double heldRawMomentRequestNm;
    double heldMomentRequestNm;
    double externalMomentNm;
    double measurementBiasRadps;
    bool controlUpdated;
  };

  struct LocalRollResult
  {
    std::vector<LocalRollSample> samples;
    int controlUpdateCount = 0;
    int limitedControlUpdateCount = 0;
    double initialRollAccelerationRadps2 = 0.0;
    double initialMomentDerivativeNmPerS = 0.0;
  };

  // 三个固定局部工况及摘要支持由 Codex 提供（G）；分别设置外扰与测量偏差。
  struct LocalRollCase
  {
    std::string name;
    double externalMomentNm;
    double measurementBiasRadps;
  };

  LocalRollCase makeLocalRollCase(const std::string &caseName)
  {
    if (caseName == "baseline")
    {
      return {caseName, 0.0, 0.0};
    }
    if (caseName == "constant_disturbance")
    {
      return {caseName, 0.001, 0.0};
    }
    if (caseName == "measurement_bias")
    {
      return {caseName, 0.0, 0.02};
    }
    // 周六个人新调用：本人先预测稳态（H），独立工况配置由 Codex 补充（G）。
    if (caseName == "measurement_bias_small")
    {
      return {caseName, 0.0, 0.01};
    }
    throw std::invalid_argument(
        "case must be baseline, constant_disturbance, measurement_bias or measurement_bias_small");
  }

  LocalRollResult runLocalCase(const LocalRollCase &experiment)
  {
    const LocalRollParameters localParameters{0.04, 0.05};
    const aerial_control::RollRatePParameters controlParameters{0.08, 0.1};
    const aerial_control::RollRatePController controller(controlParameters);
    const double referenceRateRadps = 0.5;
    const double externalMomentNm = experiment.externalMomentNm;
    const double measurementBiasRadps = experiment.measurementBiasRadps;

    StateVector state = StateVector::Zero(2);
    double heldMomentRequestNm = 0.0;
    aerial_control::RollMomentCommand command{0.0, 0.0};

    LocalRollResult result;
    result.samples.reserve(static_cast<std::size_t>(integrationStepCount + 1));

    // 回调适配由 Codex 给出（G）。读取 RK4 传入的求值状态和最新保持请求。
    const aerial_control::DerivativeFunction dynamicsCallback =
        [&heldMomentRequestNm, localParameters, externalMomentNm](
            double evaluationTimeS, const StateVector &evaluationState)
    {
      return localRollDerivative(
          evaluationTimeS, evaluationState, heldMomentRequestNm,
          externalMomentNm, localParameters);
    };

    // 记录辅助由 Codex 提供（G）；时间与当前状态在推进之前配对保存。
    const auto recordSample = [&](int stepIndex, bool controlUpdated)
    {
      const double timeS = static_cast<double>(stepIndex) * integrationStepS;
      const double measuredRateRadps = state(0) + measurementBiasRadps;
      result.samples.push_back({
          timeS, referenceRateRadps, state(0), measuredRateRadps, state(1),
          command.rawMomentNm, heldMomentRequestNm,
          externalMomentNm, measurementBiasRadps, controlUpdated});
    };

    // 本人先说明局部顺序与依赖（H）；控制调用、回调和循环代码由 Codex 整理（G）。
    for (int stepIndex = 0; stepIndex < integrationStepCount; ++stepIndex)
    {
      const double timeS = static_cast<double>(stepIndex) * integrationStepS;
      const bool controlUpdated = (stepIndex % controlIntervalSteps == 0);

      // 1：仅在控制时刻读取测量并更新请求；实际力矩状态不被请求覆盖。
      if (controlUpdated)
      {
        const double measuredRateRadps = state(0) + measurementBiasRadps;
        command = controller.compute(referenceRateRadps, measuredRateRadps);
        heldMomentRequestNm = command.appliedMomentNm;
        ++result.controlUpdateCount;
        if (command.rawMomentNm != command.appliedMomentNm)
        {
          ++result.limitedControlUpdateCount;
        }
      }

      if (stepIndex == 0)
      {
        const StateVector initialDerivative = localRollDerivative(
            timeS, state, heldMomentRequestNm, externalMomentNm, localParameters);
        result.initialRollAccelerationRadps2 = initialDerivative(0);
        result.initialMomentDerivativeNmPerS = initialDerivative(1);
      }

      // 2：记录当前时刻；两个请求字段均为最近一次控制计算的保持值。
      recordSample(stepIndex, controlUpdated);

      // 3：每步积分一次。四次导数求值都读取同一保持请求。
      state = aerial_control::rk4Step(dynamicsCallback, timeS, state, integrationStepS);
    }

    // 4：单独保存 6 s 终点，不再次调用控制器，也不多积分一步。
    recordSample(integrationStepCount, false);
    return result;
  }

  void printLocalSummary(const LocalRollResult &result, const LocalRollCase &experiment)
  {
    const LocalRollSample &initialSample = result.samples.front();
    const LocalRollSample &twoSecondSample = result.samples.at(2000);
    const LocalRollSample &finalSample = result.samples.back();

    // 最后一秒按已记录的 5.000 至 6.000 s 样本（含两端）取算术平均。
    std::size_t lastSecondSampleCount = 0;
    double trueRateSumRadps = 0.0;
    double measuredRateSumRadps = 0.0;
    double actualMomentSumNm = 0.0;
    double netMomentSumNm = 0.0;
    for (const LocalRollSample &sample : result.samples)
    {
      if (sample.timeS >= finalSample.timeS - 1.0)
      {
        ++lastSecondSampleCount;
        trueRateSumRadps += sample.trueRateRadps;
        measuredRateSumRadps += sample.measuredRateRadps;
        actualMomentSumNm += sample.actualMomentXNm;
        netMomentSumNm += sample.actualMomentXNm + sample.externalMomentNm;
      }
    }
    const double lastSecondCount = static_cast<double>(lastSecondSampleCount);

    std::cout << std::setprecision(17)
              << "case=" << experiment.name << '\n'
              << "state_dimension=2\n"
              << "integration_step_s=" << integrationStepS << '\n'
              << "control_period_s=" << controlIntervalSteps * integrationStepS << '\n'
              << "integration_steps=" << integrationStepCount << '\n'
              << "samples=" << result.samples.size() << '\n'
              << "control_updates=" << result.controlUpdateCount << '\n'
              << "limited_control_updates=" << result.limitedControlUpdateCount << '\n'
              << "initial_held_moment_request_nm=" << initialSample.heldMomentRequestNm << '\n'
              << "initial_actual_moment_x_nm=" << initialSample.actualMomentXNm << '\n'
              << "external_moment_nm=" << initialSample.externalMomentNm << '\n'
              << "measurement_bias_radps=" << initialSample.measurementBiasRadps << '\n'
              << "initial_roll_acceleration_radps2=" << result.initialRollAccelerationRadps2 << '\n'
              << "initial_moment_derivative_nm_per_s=" << result.initialMomentDerivativeNmPerS << '\n'
              << "true_rate_at_2s_radps=" << twoSecondSample.trueRateRadps << '\n'
              << "final_time_s=" << finalSample.timeS << '\n'
              << "final_true_rate_radps=" << finalSample.trueRateRadps << '\n'
              << "final_measured_rate_radps=" << finalSample.measuredRateRadps << '\n'
              << "final_held_moment_request_nm=" << finalSample.heldMomentRequestNm << '\n'
              << "final_actual_moment_x_nm=" << finalSample.actualMomentXNm << '\n'
              << "last_second_samples=" << lastSecondSampleCount << '\n'
              << "last_second_mean_true_rate_radps=" << trueRateSumRadps / lastSecondCount << '\n'
              << "last_second_mean_measured_rate_radps=" << measuredRateSumRadps / lastSecondCount << '\n'
              << "last_second_mean_actual_moment_x_nm=" << actualMomentSumNm / lastSecondCount << '\n'
              << "last_second_mean_net_moment_x_nm=" << netMomentSumNm / lastSecondCount << '\n';
  }

  // CSV 外围支持由 Codex 提供（G）；不覆盖已经保存的轨迹。
  void writeTrajectoryCsv(const std::filesystem::path &outputPath,
                          const std::vector<LocalRollSample> &samples)
  {
    if (std::filesystem::exists(outputPath))
    {
      throw std::runtime_error("trajectory CSV already exists; choose a new output path");
    }
    if (outputPath.has_parent_path())
    {
      std::filesystem::create_directories(outputPath.parent_path());
    }

    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(outputPath);
    output << std::setprecision(17)
           << "time_s,reference_rate_radps,true_rate_radps,measured_rate_radps,"
           << "actual_moment_x_nm,held_raw_moment_request_nm,held_moment_request_nm,"
           << "external_moment_nm,measurement_bias_radps,control_updated\n";
    for (const LocalRollSample &sample : samples)
    {
      output << sample.timeS << ',' << sample.referenceRateRadps << ','
             << sample.trueRateRadps << ',' << sample.measuredRateRadps << ','
             << sample.actualMomentXNm << ',' << sample.heldRawMomentRequestNm << ','
             << sample.heldMomentRequestNm << ',' << sample.externalMomentNm << ','
             << sample.measurementBiasRadps << ',' << (sample.controlUpdated ? 1 : 0) << '\n';
    }
    output.close();
  }

  // 周六普通验收由 Codex 提供（G）；独立全轨迹参考另由 Python 验收器计算。
  void validateLocalRollDemo()
  {
    const auto require = [](bool condition, const std::string &message)
    {
      if (!condition)
      {
        throw std::runtime_error("local validation failed: " + message);
      }
    };

    // 原计划给定导数点值，并确认导数求值没有改写输入状态。
    const LocalRollParameters parameters{0.04, 0.05};
    StateVector pointState(2);
    pointState << 0.1, 0.004;
    const StateVector savedPointState = pointState;
    const StateVector pointDerivative =
        localRollDerivative(0.0, pointState, 0.02, 0.001, parameters);
    require(pointDerivative.size() == 2, "derivative dimension");
    require(std::abs(pointDerivative(0) - 0.125) <= 1e-14, "roll derivative point");
    require(std::abs(pointDerivative(1) - 0.32) <= 1e-14, "moment derivative point");
    require((pointState - savedPointState).norm() == 0.0, "input state was modified");

    // 角速度和力矩允许取负值；检查相反力矩与外扰的物理符号。
    pointState << -0.1, -0.004;
    const StateVector negativeDerivative =
        localRollDerivative(0.0, pointState, -0.02, -0.001, parameters);
    require(std::abs(negativeDerivative(0) + 0.125) <= 1e-14, "negative roll derivative");
    require(std::abs(negativeDerivative(1) + 0.32) <= 1e-14, "negative moment derivative");
    std::cout << "derivative_point_check=PASS\n";

    const std::vector<LocalRollCase> experiments{
        makeLocalRollCase("baseline"),
        makeLocalRollCase("constant_disturbance"),
        makeLocalRollCase("measurement_bias")};
    for (const LocalRollCase &experiment : experiments)
    {
      const LocalRollResult result = runLocalCase(experiment);
      const std::string prefix = experiment.name + ": ";
      require(result.samples.size() == static_cast<std::size_t>(integrationStepCount + 1),
              prefix + "sample count");
      require(result.controlUpdateCount == integrationStepCount / controlIntervalSteps,
              prefix + "control count");
      require(result.limitedControlUpdateCount == 0, prefix + "unexpected clipping");
      require(result.samples.front().actualMomentXNm == 0.0, prefix + "initial actual moment");

      std::size_t lastSecondCount = 0;
      double lastSecondTrueRateSum = 0.0;
      double lastSecondNetMomentSum = 0.0;
      for (std::size_t index = 0; index < result.samples.size(); ++index)
      {
        const LocalRollSample &sample = result.samples[index];
        const bool expectedUpdate = index < static_cast<std::size_t>(integrationStepCount) &&
                                    index % static_cast<std::size_t>(controlIntervalSteps) == 0;
        require(sample.controlUpdated == expectedUpdate, prefix + "control timing");
        require(std::abs(sample.timeS - static_cast<double>(index) * integrationStepS) <= 1e-12,
                prefix + "time grid");
        require(std::isfinite(sample.trueRateRadps) && std::isfinite(sample.measuredRateRadps) &&
                    std::isfinite(sample.actualMomentXNm) &&
                    std::isfinite(sample.heldRawMomentRequestNm) &&
                    std::isfinite(sample.heldMomentRequestNm),
                prefix + "non-finite sample");
        require(std::abs(sample.measuredRateRadps - sample.trueRateRadps -
                         experiment.measurementBiasRadps) <= 1e-14,
                prefix + "measurement model");
        require(std::abs(sample.heldMomentRequestNm) <= 0.1, prefix + "request limit");
        if (sample.controlUpdated)
        {
          require(std::abs(sample.heldRawMomentRequestNm -
                           0.08 * (sample.referenceRateRadps - sample.measuredRateRadps)) <= 1e-14,
                  prefix + "P request");
        }
        else if (index > 0)
        {
          require(sample.heldMomentRequestNm == result.samples[index - 1].heldMomentRequestNm &&
                      sample.heldRawMomentRequestNm == result.samples[index - 1].heldRawMomentRequestNm,
                  prefix + "request changed between updates");
        }
        if (sample.timeS >= 5.0)
        {
          ++lastSecondCount;
          lastSecondTrueRateSum += sample.trueRateRadps;
          lastSecondNetMomentSum += sample.actualMomentXNm + experiment.externalMomentNm;
        }
      }
      require(lastSecondCount == 1001U, prefix + "last-second sample count");
      const double meanTrueRate = lastSecondTrueRateSum / static_cast<double>(lastSecondCount);
      const double meanNetMoment = lastSecondNetMomentSum / static_cast<double>(lastSecondCount);
      const double expectedTrueRate =
          0.5 + experiment.externalMomentNm / 0.08 - experiment.measurementBiasRadps;
      require(std::abs(meanTrueRate - expectedTrueRate) <= 1e-4, prefix + "steady true rate");
      require(std::abs(meanNetMoment) <= 1e-6, prefix + "steady net moment");
      std::cout << "[PASS] " << experiment.name << " samples=" << result.samples.size()
                << " control_updates=" << result.controlUpdateCount << '\n';
    }
    std::cout << "local_validation=PASS\n"
                 "full_trajectory_reference=run_analyze_roll_rate_local_trajectory.py\n";
  }

} // namespace

int main(int argc, char *argv[])
{
  try
  {
    if (argc == 2 && std::string(argv[1]) == "--validate")
    {
      validateLocalRollDemo();
      return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "--help")
    {
      std::cout << "Usage: roll_rate_local_demo [--case baseline|constant_disturbance|"
                   "measurement_bias|measurement_bias_small] "
                   "[--trajectory-csv OUTPUT.csv]\n"
                   "       roll_rate_local_demo --validate\n";
      return 0;
    }

    std::string caseName = "baseline";
    bool caseSelected = false;
    bool exportCsv = false;
    std::filesystem::path outputPath;
    for (int argumentIndex = 1; argumentIndex < argc; ++argumentIndex)
    {
      const std::string option = argv[argumentIndex];
      if (option == "--case" && !caseSelected && argumentIndex + 1 < argc)
      {
        caseName = argv[++argumentIndex];
        caseSelected = true;
      }
      else if (option == "--trajectory-csv" && !exportCsv && argumentIndex + 1 < argc)
      {
        outputPath = argv[++argumentIndex];
        exportCsv = true;
      }
      else
      {
        throw std::invalid_argument(
            "usage: roll_rate_local_demo [--case baseline|constant_disturbance|"
            "measurement_bias|measurement_bias_small] "
            "[--trajectory-csv OUTPUT.csv]");
      }
    }

    const LocalRollCase experiment = makeLocalRollCase(caseName);
    const LocalRollResult result = runLocalCase(experiment);
    if (exportCsv)
    {
      writeTrajectoryCsv(outputPath, result.samples);
    }
    printLocalSummary(result, experiment);
    if (exportCsv)
    {
      std::cout << "trajectory_csv=" << outputPath.string() << '\n';
    }
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "roll_rate_local_demo: " << error.what() << '\n';
    return 1;
  }
}
