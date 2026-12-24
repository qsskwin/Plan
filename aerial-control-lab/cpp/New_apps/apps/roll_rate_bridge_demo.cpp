#include "core/actuated_rigid_body_dynamics.hpp"
#include "core/cascade_control.hpp"
#include "core/integrators.hpp"
#include "core/roll_rate_lqr.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace
{
  using namespace aerial_control;

  // Week 15 固定滚转对照演示，由 Codex 按本人委托实现（G）。
  constexpr double kStepS = 0.001;
  constexpr int kStepsPerControl = 20;
  constexpr double kControlPeriodS = kStepS * kStepsPerControl;
  constexpr int kIntegrationSteps = 3000;
  constexpr int kPulseStart = 500;
  constexpr int kPulseEnd = 1500;
  constexpr int kFinalWindowStart = 2800;
  constexpr double kPulseRateRadps = 0.1;
  constexpr double kMomentLimitNm = 0.1;
  constexpr double kRecoveryBandRadps = 0.005;

  enum class Controller { pi, lqr };

  struct RollRateBridgeCase
  {
    std::string_view name;
    Controller controller;
  };

  constexpr RollRateBridgeCase kPi{"pi", Controller::pi};
  constexpr RollRateBridgeCase kLqr{"lqr", Controller::lqr};

  struct MomentRequest
  {
    double rawNm;
    double limitedNm;
  };

  struct ControlSample
  {
    int step;
    double referenceRadps;
    Eigen::Vector2d feedback;
    Eigen::Vector4d actualSpeedsRadps;
    std::optional<MomentRequest> request;
    std::optional<double> staticMomentNm;
  };

  struct RollRateBridgeMetrics
  {
    int integrationSteps = 0;
    int stateCount = 0;
    int controlUpdates = 0;
    int controllerLimits = 0;
    int allocationClips = 0;
    double pulseRmseRadps = 0.0;
    double overshootRadps = 0.0;
    std::optional<double> recoveryTimeS;
    double finalRollRateRadps = 0.0;
    double finalWindowPeakRadps = 0.0;
    double rawRequestPeakNm = 0.0;
    double requestSquareIntegralNm2S = 0.0;
    double maxQuaternionNormError = 0.0;
  };

  struct RunResult
  {
    std::string_view name;
    RollRateBridgeMetrics metrics;
    std::vector<ControlSample> samples;
  };

  Eigen::Vector2d readRollFeedback(
      const StateVector &state, const QuadrotorActuatorParameters &actuator)
  {
    if (state.size() != 17 || !state.allFinite())
    {
      throw std::invalid_argument("expected a finite 17-element state");
    }

    const double rollRateRadps = state(10);
    const Eigen::Vector4d actualSpeedsRadps = state.tail<4>();
    const RigidBodyInput actualWrench = rotorSpeedsToWrench(actualSpeedsRadps, actuator);
    return Eigen::Vector2d{rollRateRadps, actualWrench.momentBodyNm(0)};
  }

  RunResult runRollRateBridgeCase(const RollRateBridgeCase &scenario)
  {
    const ActuatedRigidBodyParameters model{
        RigidBodyParameters{PointMassParameters{1.5},
                            RotationalParameters{Eigen::Vector3d{0.04, 0.03, 0.04}}},
        MotorLagParameters{0.05},
        QuadrotorActuatorParameters{0.2, 1e-5, 2e-7, 1000.0}};
    const double hoverThrustN = model.rigidBody.translation.massKg * kStandardGravityMps2;
    const double hoverSpeedRadps =
        std::sqrt(hoverThrustN / (4.0 * model.actuator.thrustCoefficientNPerRadpsSquared));
    StateVector state = StateVector::Zero(17);
    state(6) = 1.0;
    state.tail<4>().setConstant(hoverSpeedRadps);
    Eigen::Vector4d heldCommandRadps = state.tail<4>();

    BodyRatePiParameters piParameters;
    piParameters.kpNmPerRadps = Eigen::Vector3d{0.24, 0.0, 0.0};
    piParameters.kiNmPerRad = Eigen::Vector3d{0.12, 0.0, 0.0};
    piParameters.maxAbsMomentNm(0) = kMomentLimitNm;
    BodyRatePiController pi(piParameters);
    const RollRateLqrController lqr(RollRateLqrParameters{
        Eigen::RowVector2d{0.18971815698197847, 0.24795732884363408}, kMomentLimitNm});

    const DerivativeFunction dynamics = [&](double timeS, const StateVector &evaluationState)
    {
      return actuatedRigidBodyDerivative(timeS, evaluationState, heldCommandRadps, model);
    };

    RunResult result{scenario.name, {}, {}};
    result.samples.reserve(kIntegrationSteps / kStepsPerControl + 1);
    auto &metrics = result.metrics;
    double pulseSquaredError = 0.0;
    int pulseSamples = 0;
    int lastOutsideRecoveryBand = kPulseEnd - 1;

    for (int step = 0; step <= kIntegrationSteps; ++step)
    {
      const bool inPulse = step >= kPulseStart && step < kPulseEnd;
      const double referenceRadps = inPulse ? kPulseRateRadps : 0.0;
      const double rollRateRadps = state(10);
      const double absRollRateRadps = std::abs(rollRateRadps);
      ++metrics.stateCount;
      metrics.maxQuaternionNormError = std::max(
          metrics.maxQuaternionNormError, std::abs(state.segment<4>(6).norm() - 1.0));

      if (inPulse)
      {
        metrics.overshootRadps = std::max(metrics.overshootRadps, rollRateRadps - referenceRadps);
      }
      if (step >= kPulseEnd && absRollRateRadps > kRecoveryBandRadps)
      {
        lastOutsideRecoveryBand = step;
      }
      if (step >= kFinalWindowStart)
      {
        metrics.finalWindowPeakRadps = std::max(metrics.finalWindowPeakRadps, absRollRateRadps);
      }

      if (step == kIntegrationSteps)
      {
        result.samples.push_back(ControlSample{
            step, referenceRadps, readRollFeedback(state, model.actuator), state.tail<4>(),
            std::nullopt, std::nullopt});
        break;
      }

      if (step % kStepsPerControl == 0)
      {
        const Eigen::Vector2d feedback = readRollFeedback(state, model.actuator);
        const bool usePi = scenario.controller == Controller::pi;
        BodyRateMomentCommand piCommand;
        MomentRequest request;
        if (usePi)
        {
          piCommand = pi.compute(Eigen::Vector3d{referenceRadps, 0.0, 0.0},
                                 Eigen::Vector3d{feedback(0), 0.0, 0.0});
          request = {piCommand.rawMomentNm(0), piCommand.limitedMomentNm(0)};
        }
        else
        {
          const auto command = lqr.compute(referenceRadps, feedback);
          request = {command.rawMomentNm, command.appliedMomentNm};
        }

        const auto allocation = allocateStaticWrench(
            RigidBodyInput{hoverThrustN, Eigen::Vector3d{request.limitedNm, 0.0, 0.0}},
            model.actuator);
        heldCommandRadps = allocation.commandRotorSpeedRadps;
        if (usePi)
        {
          pi.updateIntegral(piCommand, allocation.reconstructedWrench.momentBodyNm, kControlPeriodS);
        }

        ++metrics.controlUpdates;
        if (request.rawNm != request.limitedNm)
        {
          ++metrics.controllerLimits;
        }
        if ((allocation.rawRotorThrustN.array() != allocation.limitedRotorThrustN.array()).any())
        {
          ++metrics.allocationClips;
        }
        metrics.rawRequestPeakNm = std::max(metrics.rawRequestPeakNm, std::abs(request.rawNm));
        metrics.requestSquareIntegralNm2S += request.limitedNm * request.limitedNm * kControlPeriodS;
        if (inPulse)
        {
          const double error = referenceRadps - feedback(0);
          pulseSquaredError += error * error;
          ++pulseSamples;
        }
        result.samples.push_back(ControlSample{
            step, referenceRadps, feedback, state.tail<4>(), request,
            allocation.reconstructedWrench.momentBodyNm(0)});
      }

      state = rk4Step(dynamics, step * kStepS, state, kStepS);
      const double quaternionNorm = state.segment<4>(6).norm();
      if (!std::isfinite(quaternionNorm) || quaternionNorm <= 0.0)
      {
        throw std::runtime_error("integrated quaternion must have a positive finite norm");
      }
      state.segment<4>(6) /= quaternionNorm;
      ++metrics.integrationSteps;
    }

    if (pulseSamples != (kPulseEnd - kPulseStart) / kStepsPerControl)
    {
      throw std::runtime_error("incorrect number of pulse samples");
    }
    metrics.pulseRmseRadps = std::sqrt(pulseSquaredError / pulseSamples);
    if (lastOutsideRecoveryBand < kIntegrationSteps)
    {
      metrics.recoveryTimeS = (lastOutsideRecoveryBand + 1 - kPulseEnd) * kStepS;
    }
    metrics.finalRollRateRadps = state(10);
    return result;
  }

  void validate(const RunResult &run)
  {
    const auto &m = run.metrics;
    const auto &first = run.samples.at(kPulseStart / kStepsPerControl);
    const auto &next = run.samples.at(kPulseStart / kStepsPerControl + 1);
    const bool isPi = run.name == kPi.name;
    const double expectedRequest = isPi ? 0.024 : 0.01897181569819785;
    if (m.integrationSteps != kIntegrationSteps || m.stateCount != kIntegrationSteps + 1 ||
        m.controlUpdates != 150 || run.samples.size() != 151 || run.samples.back().request ||
        first.step != kPulseStart || next.step != kPulseStart + kStepsPerControl ||
        std::abs(first.feedback(1)) > 1e-10 ||
        std::abs(first.request.value().rawNm - expectedRequest) > 1e-10 ||
        std::abs(first.request.value().limitedNm - expectedRequest) > 1e-10 ||
        std::abs(first.staticMomentNm.value() - expectedRequest) > 1e-10 ||
        (!isPi && std::abs(next.feedback(1) - 0.006254670915) > 1e-8) ||
        m.maxQuaternionNormError > 1e-12 || m.pulseRmseRadps >= 0.05 ||
        m.finalWindowPeakRadps >= kRecoveryBandRadps)
    {
      throw std::runtime_error("bridge validation failed");
    }
  }

  void printSummary(const RunResult &run)
  {
    const auto &m = run.metrics;
    const auto &first = run.samples.at(kPulseStart / kStepsPerControl);
    const auto &next = run.samples.at(kPulseStart / kStepsPerControl + 1);
    std::cout << "case=" << run.name
              << " integration_steps=" << m.integrationSteps
              << " state_count=" << m.stateCount << " control_updates=" << m.controlUpdates
              << " first_pulse_actual_nm=" << first.feedback(1)
              << " first_pulse_raw_nm=" << first.request.value().rawNm
              << " first_pulse_limited_nm=" << first.request.value().limitedNm
              << " first_pulse_static_nm=" << first.staticMomentNm.value()
              << " next_actual_nm=" << next.feedback(1)
              << " pulse_rmse_radps=" << m.pulseRmseRadps
              << " overshoot_radps=" << m.overshootRadps << " recovery_s=";
    if (m.recoveryTimeS)
    {
      std::cout << *m.recoveryTimeS;
    }
    else
    {
      std::cout << "unrecovered";
    }
    std::cout << " final_roll_rate_radps=" << m.finalRollRateRadps
              << " final_window_peak_radps=" << m.finalWindowPeakRadps
              << " raw_request_peak_nm=" << m.rawRequestPeakNm
              << " request_square_integral_nm2_s=" << m.requestSquareIntegralNm2S
              << " controller_limits=" << m.controllerLimits << " allocation_clips=" << m.allocationClips
              << " max_quaternion_norm_error=" << m.maxQuaternionNormError << '\n';
  }

  void printSamplesJson(const RunResult &run)
  {
    std::cout << "{\"case\":\"" << run.name << "\",\"samples\":[\n";
    bool first = true;
    for (const auto &sample : run.samples)
    {
      if (!first)
      {
        std::cout << ",\n";
      }
      first = false;
      const auto &speed = sample.actualSpeedsRadps;
      std::cout << "{\"step\":" << sample.step << ",\"time_s\":" << sample.step * kStepS
                << ",\"reference_radps\":" << sample.referenceRadps
                << ",\"roll_rate_radps\":" << sample.feedback(0)
                << ",\"actual_roll_moment_nm\":" << sample.feedback(1)
                << ",\"actual_rotor_speeds_radps\":[" << speed(0) << ',' << speed(1) << ','
                << speed(2) << ',' << speed(3) << ']';
      if (sample.request)
      {
        std::cout << ",\"raw_request_nm\":" << sample.request->rawNm
                  << ",\"limited_request_nm\":" << sample.request->limitedNm
                  << ",\"static_roll_moment_nm\":" << sample.staticMomentNm.value();
      }
      std::cout << '}';
    }
    std::cout << "\n]}";
  }
} // namespace

int main(int argc, char **argv)
{
  try
  {
    std::optional<Controller> selected;
    bool validateRun = false;
    bool printJson = false;
    for (int i = 1; i < argc; ++i)
    {
      const std::string_view arg(argv[i]);
      if (arg == "--validate")
      {
        validateRun = true;
      }
      else if (arg == "--report-json")
      {
        printJson = true;
      }
      else if (arg == "--case" && i + 1 < argc && !selected)
      {
        const std::string_view name(argv[++i]);
        if (name != kPi.name && name != kLqr.name)
        {
          throw std::invalid_argument("--case must be pi or lqr");
        }
        selected = name == kPi.name ? Controller::pi : Controller::lqr;
      }
      else
      {
        throw std::invalid_argument("usage: roll_rate_bridge_demo [--case pi|lqr] [--validate] [--report-json]");
      }
    }

    std::vector<RunResult> runs;
    for (const auto &scenario : {kPi, kLqr})
    {
      if (!selected || scenario.controller == *selected)
      {
        runs.push_back(runRollRateBridgeCase(scenario));
      }
    }
    std::cout << std::setprecision(17);
    if (printJson)
    {
      std::cout << "[\n";
    }
    for (const auto &run : runs)
    {
      if (printJson)
      {
        if (&run != &runs.front())
        {
          std::cout << ",\n";
        }
        printSamplesJson(run);
      }
      else
      {
        printSummary(run);
      }
    }
    if (printJson)
    {
      std::cout << "\n]\n";
    }
    if (validateRun)
    {
      for (const auto &run : runs)
      {
        validate(run);
      }
    }
  }
  catch (const std::exception &error)
  {
    std::cerr << "roll_rate_bridge_demo: " << error.what() << '\n';
    return 1;
  }
}
