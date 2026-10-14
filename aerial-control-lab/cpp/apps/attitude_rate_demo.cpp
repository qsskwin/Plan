#include "core/attitude_rate_dynamics.hpp"
#include "core/integrators.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace aerial_control
{

  struct AttitudeRateCase
  {
    std::string name;
    StateVector initialState;
    RotationalParameters parameters;
    RotationalInput input;
    double dtS;
    std::size_t numIntegrationSteps;
  };

  struct AttitudeRateSample
  {
    double timeS;
    StateVector state;
    double rawQuaternionNormError;
  };

  struct TrajectoryMetrics
  {
    bool sampleCountMatches;
    bool allSamplesFinite;
    bool allSampleTimesAligned;
    bool finalTimeMatches;
    double maxNormalizedQuaternionNormError;
    double maxRawQuaternionNormError;
  };

  std::vector<AttitudeRateSample> runAttitudeRateCase(const AttitudeRateCase &attitudeRateCase)
  {
    StateVector state = attitudeRateCase.initialState;
    if (state.size() != 7)
    {
      throw std::invalid_argument("initial state must have exactly 7 elements");
    }

    if (!state.allFinite())
    {
      throw std::invalid_argument("initial state must be finite");
    }

    const double initialQuaternionNorm = state.head<4>().norm();
    const double initialQuaternionNormError = std::abs(initialQuaternionNorm - 1.0);
    if (initialQuaternionNormError > 1e-10)
    {
      throw std::invalid_argument("initial quaternion norm error must not exceed 1e-10");
    }
    state.head<4>() /= initialQuaternionNorm;

    const RotationalParameters parameters = attitudeRateCase.parameters;
    const RotationalInput input = attitudeRateCase.input;

    const DerivativeFunction derivative =
        [parameters, input](double timeS, const StateVector &evaluationState) -> StateVector
    {
      return attitudeRateDerivative(timeS, evaluationState, parameters, input);
    };

    std::vector<AttitudeRateSample> samples;
    samples.reserve(attitudeRateCase.numIntegrationSteps + 1U);
    samples.push_back({0.0, state, initialQuaternionNormError});

    for (std::size_t i = 0; i < attitudeRateCase.numIntegrationSteps; ++i)
    {
      const double timeS = static_cast<double>(i) * attitudeRateCase.dtS;
      const StateVector rawNextState = rk4Step(derivative, timeS, state, attitudeRateCase.dtS);
      const double rawQuaternionNorm = rawNextState.head<4>().norm();
      if (!std::isfinite(rawQuaternionNorm) || rawQuaternionNorm == 0.0)
      {
        throw std::invalid_argument("RK4 quaternion must have a finite nonzero norm");
      }
      const double rawQuaternionNormError = std::abs(rawQuaternionNorm - 1.0);

      state = rawNextState;
      state.head<4>() /= rawQuaternionNorm;

      const double nextTimeS = static_cast<double>(i + 1U) * attitudeRateCase.dtS;
      samples.push_back({nextTimeS, state, rawQuaternionNormError});
    }

    return samples;
  }

  TrajectoryMetrics summarizeTrajectory(const AttitudeRateCase &attitudeRateCase,
                                         const std::vector<AttitudeRateSample> &samples)
  {
    TrajectoryMetrics metrics{samples.size() == attitudeRateCase.numIntegrationSteps + 1U,
                              true,
                              true,
                              false,
                              0.0,
                              0.0};

    for (std::size_t i = 0; i < samples.size(); ++i)
    {
      const AttitudeRateSample &sample = samples[i];
      const double expectedTimeS = static_cast<double>(i) * attitudeRateCase.dtS;
      if (!std::isfinite(sample.timeS) || std::abs(sample.timeS - expectedTimeS) > 1e-12)
      {
        metrics.allSampleTimesAligned = false;
      }

      if (sample.state.size() != 7 || !sample.state.allFinite() ||
          !std::isfinite(sample.rawQuaternionNormError) || sample.rawQuaternionNormError < 0.0)
      {
        metrics.allSamplesFinite = false;
        continue;
      }

      const double normalizedQuaternionNormError = std::abs(sample.state.head<4>().norm() - 1.0);
      if (!std::isfinite(normalizedQuaternionNormError))
      {
        metrics.allSamplesFinite = false;
        continue;
      }

      metrics.maxNormalizedQuaternionNormError =
          std::max(metrics.maxNormalizedQuaternionNormError, normalizedQuaternionNormError);
      metrics.maxRawQuaternionNormError =
          std::max(metrics.maxRawQuaternionNormError, sample.rawQuaternionNormError);
    }

    const double expectedFinalTimeS =
        static_cast<double>(attitudeRateCase.numIntegrationSteps) * attitudeRateCase.dtS;
    metrics.finalTimeMatches =
        !samples.empty() && std::abs(samples.back().timeS - expectedFinalTimeS) <= 1e-12;
    return metrics;
  }

  bool commonTrajectoryChecksPass(const TrajectoryMetrics &metrics)
  {
    return metrics.sampleCountMatches && metrics.allSamplesFinite &&
           metrics.allSampleTimesAligned && metrics.finalTimeMatches &&
           metrics.maxNormalizedQuaternionNormError <= 1e-12;
  }

  double maximumStateError(const std::vector<AttitudeRateSample> &samples,
                           const StateVector &expectedState)
  {
    double maximumError = 0.0;
    for (const AttitudeRateSample &sample : samples)
    {
      if (sample.state.size() != expectedState.size())
      {
        return std::numeric_limits<double>::infinity();
      }
      maximumError =
          std::max(maximumError, (sample.state - expectedState).cwiseAbs().maxCoeff());
    }
    return maximumError;
  }

  double maximumAngularRateError(const std::vector<AttitudeRateSample> &samples,
                                 const Eigen::Vector3d &expectedAngularRateBodyRadps)
  {
    double maximumErrorRadps = 0.0;
    for (const AttitudeRateSample &sample : samples)
    {
      if (sample.state.size() != 7)
      {
        return std::numeric_limits<double>::infinity();
      }
      maximumErrorRadps =
          std::max(maximumErrorRadps,
                   (sample.state.tail<3>() - expectedAngularRateBodyRadps)
                       .cwiseAbs()
                       .maxCoeff());
    }
    return maximumErrorRadps;
  }

} // namespace aerial_control

int main()
{
  try
  {
    const aerial_control::RotationalParameters parameters{
        Eigen::Vector3d{0.02, 0.03, 0.04}};
    const aerial_control::RotationalInput zeroMoment{Eigen::Vector3d::Zero()};
    constexpr double dtS = 0.01;
    constexpr std::size_t numIntegrationSteps = 200U;

    aerial_control::StateVector stationaryInitialState(7);
    stationaryInitialState << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    const aerial_control::AttitudeRateCase stationary{
        "stationary", stationaryInitialState, parameters, zeroMoment, dtS, numIntegrationSteps};

    const double pi = std::acos(-1.0);
    const double sqrtOneHalf = std::sqrt(0.5);
    const Eigen::Vector3d rollRateBodyRadps{pi / 4.0, 0.0, 0.0};
    aerial_control::StateVector yawRollInitialState(7);
    yawRollInitialState << sqrtOneHalf, 0.0, 0.0, sqrtOneHalf,
        rollRateBodyRadps(0), rollRateBodyRadps(1), rollRateBodyRadps(2);
    const aerial_control::AttitudeRateCase yawRoll{
        "initial yaw 90 then body roll", yawRollInitialState, parameters, zeroMoment, dtS,
        numIntegrationSteps};

    const std::vector<aerial_control::AttitudeRateSample> stationarySamples =
        aerial_control::runAttitudeRateCase(stationary);
    const std::vector<aerial_control::AttitudeRateSample> yawRollSamples =
        aerial_control::runAttitudeRateCase(yawRoll);

    const aerial_control::TrajectoryMetrics stationaryMetrics =
        aerial_control::summarizeTrajectory(stationary, stationarySamples);
    const double stationaryMaximumStateError =
        aerial_control::maximumStateError(stationarySamples, stationaryInitialState);
    const bool stationaryPassed =
        aerial_control::commonTrajectoryChecksPass(stationaryMetrics) &&
        stationaryMaximumStateError <= 1e-12;

    const aerial_control::TrajectoryMetrics yawRollMetrics =
        aerial_control::summarizeTrajectory(yawRoll, yawRollSamples);
    const double yawRollMaximumAngularRateError =
        aerial_control::maximumAngularRateError(yawRollSamples, rollRateBodyRadps);

    // The returned vectors own their samples. These references only borrow elements and remain
    // valid because the vectors stay alive and are not modified while the references are used.
    const aerial_control::AttitudeRateSample &stationaryFinalSample = stationarySamples.back();
    const aerial_control::AttitudeRateSample &yawRollFinalSample = yawRollSamples.back();

    const Eigen::Vector4d expectedFinalQuaternionWxyz{0.5, 0.5, 0.5, 0.5};
    const Eigen::Vector4d actualFinalQuaternionWxyz = yawRollFinalSample.state.head<4>();
    const double finalQuaternionError =
        std::min((actualFinalQuaternionWxyz - expectedFinalQuaternionWxyz).norm(),
                 (actualFinalQuaternionWxyz + expectedFinalQuaternionWxyz).norm());

    const Eigen::Quaterniond finalQuaternion{actualFinalQuaternionWxyz(0),
                                             actualFinalQuaternionWxyz(1),
                                             actualFinalQuaternionWxyz(2),
                                             actualFinalQuaternionWxyz(3)};
    const Eigen::Matrix3d bodyToNed = finalQuaternion.toRotationMatrix();
    const Eigen::Vector3d bodyXInNed = bodyToNed.col(0);
    const Eigen::Vector3d bodyYInNed = bodyToNed.col(1);
    const Eigen::Vector3d bodyZInNed = bodyToNed.col(2);
    const double maximumAxisDirectionError =
        std::max({(bodyXInNed - Eigen::Vector3d::UnitY()).norm(),
                  (bodyYInNed - Eigen::Vector3d::UnitZ()).norm(),
                  (bodyZInNed - Eigen::Vector3d::UnitX()).norm()});

    const bool yawRollPassed =
        aerial_control::commonTrajectoryChecksPass(yawRollMetrics) &&
        yawRollMaximumAngularRateError <= 1e-10 && finalQuaternionError <= 1e-8 &&
        maximumAxisDirectionError <= 1e-8;

    std::cout << std::setprecision(17);
    std::cout << "case=" << stationary.name << '\n'
              << "integrations=" << stationary.numIntegrationSteps << '\n'
              << "samples=" << stationarySamples.size() << '\n'
              << "final_time_s=" << stationaryFinalSample.timeS << '\n'
              << "max_state_error=" << stationaryMaximumStateError << '\n'
              << "max_raw_quaternion_norm_error="
              << stationaryMetrics.maxRawQuaternionNormError << '\n'
              << "max_normalized_quaternion_norm_error="
              << stationaryMetrics.maxNormalizedQuaternionNormError << '\n'
              << "validation=" << (stationaryPassed ? "PASS" : "FAIL") << "\n\n";

    std::cout << "case=" << yawRoll.name << '\n'
              << "integrations=" << yawRoll.numIntegrationSteps << '\n'
              << "samples=" << yawRollSamples.size() << '\n'
              << "final_time_s=" << yawRollFinalSample.timeS << '\n'
              << "final_q_NB_wxyz=" << actualFinalQuaternionWxyz.transpose() << '\n'
              << "final_angular_rate_body_radps="
              << yawRollFinalSample.state.tail<3>().transpose() << '\n'
              << "body_x_in_NED=" << bodyXInNed.transpose() << '\n'
              << "body_y_in_NED=" << bodyYInNed.transpose() << '\n'
              << "body_z_in_NED=" << bodyZInNed.transpose() << '\n'
              << "max_angular_rate_error_radps=" << yawRollMaximumAngularRateError << '\n'
              << "final_quaternion_error_sign_invariant=" << finalQuaternionError << '\n'
              << "max_axis_direction_error=" << maximumAxisDirectionError << '\n'
              << "max_raw_quaternion_norm_error="
              << yawRollMetrics.maxRawQuaternionNormError << '\n'
              << "max_normalized_quaternion_norm_error="
              << yawRollMetrics.maxNormalizedQuaternionNormError << '\n'
              << "validation=" << (yawRollPassed ? "PASS" : "FAIL") << '\n';

    return stationaryPassed && yawRollPassed ? 0 : 1;
  }
  catch (const std::exception &exception)
  {
    std::cerr << "attitude_rate_demo error: " << exception.what() << '\n';
    return 1;
  }
}
