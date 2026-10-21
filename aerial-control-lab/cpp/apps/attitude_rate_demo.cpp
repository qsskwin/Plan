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

  struct ConstantRollErrors
  {
    double angularRateRadps;
    double rollAngleRad;
    double quaternionSignInvariant;
    double axisDirection;
  };

  struct TorqueFreeMetrics
  {
    double maxRelativeEnergyChange;
    double maxRelativeAngularMomentumChange;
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

    const DerivativeFunction dynamicsCallback =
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
      const StateVector rawNextState = rk4Step(dynamicsCallback, timeS, state, attitudeRateCase.dtS);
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

  TorqueFreeMetrics summarizeTorqueFreeCoupling(
      const AttitudeRateCase &attitudeRateCase,
      const std::vector<AttitudeRateSample> &samples)
  {
    if (samples.empty())
    {
      throw std::invalid_argument("torque-free samples must not be empty");
    }

    const Eigen::Vector3d principalInertiaKgM2 =
        attitudeRateCase.parameters.principalInertiaKgM2;
    const AttitudeRateSample &initialSample = samples.front();
    if (initialSample.state.size() != 7 || !initialSample.state.allFinite())
    {
      throw std::invalid_argument("initial torque-free sample must contain a finite 7-state");
    }

    const Eigen::Vector3d initialAngularRateBodyRadps = initialSample.state.tail<3>();
    const Eigen::Vector3d initialAngularMomentumBodyKgM2ps =
        principalInertiaKgM2.cwiseProduct(initialAngularRateBodyRadps);
    const Eigen::Vector4d initialQuaternionWxyz = initialSample.state.head<4>();
    const Eigen::Quaterniond initialQuaternionNB{initialQuaternionWxyz(0),
                                                  initialQuaternionWxyz(1),
                                                  initialQuaternionWxyz(2),
                                                  initialQuaternionWxyz(3)};
    const Eigen::Vector3d initialAngularMomentumNedKgM2ps =
        initialQuaternionNB.toRotationMatrix() * initialAngularMomentumBodyKgM2ps;
    const double initialAngularMomentumNormKgM2ps = initialAngularMomentumNedKgM2ps.norm();
    const double initialEnergyJ =
        0.5 * initialAngularRateBodyRadps.dot(initialAngularMomentumBodyKgM2ps);

    if (!std::isfinite(initialAngularMomentumNormKgM2ps) ||
        initialAngularMomentumNormKgM2ps == 0.0 || !std::isfinite(initialEnergyJ) ||
        initialEnergyJ == 0.0)
    {
      throw std::invalid_argument("relative conservation metrics require finite nonzero references");
    }

    TorqueFreeMetrics metrics{0.0, 0.0};
    for (const AttitudeRateSample &sample : samples)
    {
      if (sample.state.size() != 7 || !sample.state.allFinite())
      {
        throw std::invalid_argument("torque-free sample must contain a finite 7-state");
      }

      const Eigen::Vector3d angularRateBodyRadps = sample.state.tail<3>();
      const Eigen::Vector3d angularMomentumBodyKgM2ps =
          principalInertiaKgM2.cwiseProduct(angularRateBodyRadps);
      const Eigen::Vector4d quaternionWxyz = sample.state.head<4>();
      const Eigen::Quaterniond quaternionNB{
          quaternionWxyz(0), quaternionWxyz(1), quaternionWxyz(2), quaternionWxyz(3)};
      const Eigen::Vector3d angularMomentumNedKgM2ps =
          quaternionNB.toRotationMatrix() * angularMomentumBodyKgM2ps;
      const double energyJ = 0.5 * angularRateBodyRadps.dot(angularMomentumBodyKgM2ps);

      const double relativeAngularMomentumChange =
          (angularMomentumNedKgM2ps - initialAngularMomentumNedKgM2ps).norm() /
          initialAngularMomentumNormKgM2ps;
      const double relativeEnergyChange = std::abs(energyJ - initialEnergyJ) / initialEnergyJ;

      metrics.maxRelativeAngularMomentumChange =
          std::max(metrics.maxRelativeAngularMomentumChange, relativeAngularMomentumChange);
      metrics.maxRelativeEnergyChange =
          std::max(metrics.maxRelativeEnergyChange, relativeEnergyChange);
    }

    return metrics;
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

  ConstantRollErrors constantRollErrors(const AttitudeRateSample &sample)
  {
    if (!std::isfinite(sample.timeS) || sample.state.size() != 7 || !sample.state.allFinite())
    {
      throw std::invalid_argument("constant roll sample must be finite and seven-dimensional");
    }

    // Independent analytic reference for Jx=0.04, Mx=-0.01, and zero initial state.
    const double expectedRollAngleRad = -0.125 * sample.timeS * sample.timeS;
    const Eigen::Vector3d expectedAngularRateBodyRadps{-0.25 * sample.timeS, 0.0, 0.0};
    const Eigen::Vector4d expectedQuaternionWxyz{std::cos(0.5 * expectedRollAngleRad),
                                                 std::sin(0.5 * expectedRollAngleRad), 0.0, 0.0};
    const Eigen::Vector4d actualQuaternionWxyz = sample.state.head<4>();

    const double angularRateErrorRadps =
        (sample.state.tail<3>() - expectedAngularRateBodyRadps).cwiseAbs().maxCoeff();
    const double actualRollAngleRad =
        2.0 * std::atan2(actualQuaternionWxyz(1), actualQuaternionWxyz(0));
    const double rollAngleErrorRad = std::abs(actualRollAngleRad - expectedRollAngleRad);
    const double quaternionError =
        std::min((actualQuaternionWxyz - expectedQuaternionWxyz).norm(),
                 (actualQuaternionWxyz + expectedQuaternionWxyz).norm());

    const Eigen::Quaterniond actualQuaternion{actualQuaternionWxyz(0), actualQuaternionWxyz(1),
                                              actualQuaternionWxyz(2), actualQuaternionWxyz(3)};
    const Eigen::Matrix3d actualBodyToNed = actualQuaternion.toRotationMatrix();
    const Eigen::Matrix3d expectedBodyToNed =
        Eigen::AngleAxisd{expectedRollAngleRad, Eigen::Vector3d::UnitX()}.toRotationMatrix();
    double maximumAxisDirectionError = 0.0;
    for (int axisIndex = 0; axisIndex < 3; ++axisIndex)
    {
      maximumAxisDirectionError =
          std::max(maximumAxisDirectionError,
                   (actualBodyToNed.col(axisIndex) - expectedBodyToNed.col(axisIndex)).norm());
    }

    return {angularRateErrorRadps, rollAngleErrorRad, quaternionError, maximumAxisDirectionError};
  }

  ConstantRollErrors maximumConstantRollErrors(const std::vector<AttitudeRateSample> &samples)
  {
    ConstantRollErrors maximumErrors{0.0, 0.0, 0.0, 0.0};
    for (const AttitudeRateSample &sample : samples)
    {
      const ConstantRollErrors errors = constantRollErrors(sample);
      maximumErrors.angularRateRadps = std::max(maximumErrors.angularRateRadps, errors.angularRateRadps);
      maximumErrors.rollAngleRad = std::max(maximumErrors.rollAngleRad, errors.rollAngleRad);
      maximumErrors.quaternionSignInvariant =
          std::max(maximumErrors.quaternionSignInvariant, errors.quaternionSignInvariant);
      maximumErrors.axisDirection = std::max(maximumErrors.axisDirection, errors.axisDirection);
    }
    return maximumErrors;
  }

  void writeCsvField(std::ostream &output, const std::string &value)
  {
    output << '"';
    for (const char character : value)
    {
      if (character == '"')
      {
        output << '"';
      }
      output << character;
    }
    output << '"';
  }

  void writeTrajectoryCsv(const AttitudeRateCase &attitudeRateCase,
                          const std::vector<AttitudeRateSample> &samples)
  {
    for (const AttitudeRateSample &sample : samples)
    {
      if (sample.state.size() != 7)
      {
        throw std::invalid_argument("CSV trajectory sample must have exactly 7 state elements");
      }

      writeCsvField(std::cout, attitudeRateCase.name);
      std::cout << ',' << sample.timeS;
      for (Eigen::Index stateIndex = 0; stateIndex < sample.state.size(); ++stateIndex)
      {
        std::cout << ',' << sample.state(stateIndex);
      }
      std::cout << ',' << sample.rawQuaternionNormError << '\n';
    }
  }

} // namespace aerial_control

int main(int argc, char *argv[])
{
  const bool exportTrajectoryCsv =
      argc == 2 && std::string(argv[1]) == "--trajectory-csv";
  if (argc != 1 && !exportTrajectoryCsv)
  {
    std::cerr << "usage: attitude_rate_demo [--trajectory-csv]\n";
    return 2;
  }

  try
  {
    const aerial_control::RotationalParameters parameters{
        Eigen::Vector3d{0.02, 0.03, 0.04}};
    const aerial_control::RotationalParameters negativeRollParameters{
        Eigen::Vector3d{0.04, 0.03, 0.04}};
    const aerial_control::RotationalInput zeroMoment{Eigen::Vector3d::Zero()};
    const aerial_control::RotationalInput negativeRollMoment{Eigen::Vector3d{-0.01, 0.0, 0.0}};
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

    aerial_control::StateVector negativeRollInitialState(7);
    negativeRollInitialState << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    const aerial_control::AttitudeRateCase negativeRoll{
        "constant negative roll moment", negativeRollInitialState, negativeRollParameters,
        negativeRollMoment, dtS, numIntegrationSteps};

    aerial_control::StateVector torqueFreeCouplingInitialState(7);
    torqueFreeCouplingInitialState << 1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0;
    const aerial_control::AttitudeRateCase torqueFreeCoupling{
        "torque-free three-axis coupling", torqueFreeCouplingInitialState, parameters,
        zeroMoment, dtS, numIntegrationSteps};

    const std::vector<aerial_control::AttitudeRateSample> stationarySamples =
        aerial_control::runAttitudeRateCase(stationary);
    const std::vector<aerial_control::AttitudeRateSample> yawRollSamples =
        aerial_control::runAttitudeRateCase(yawRoll);
    const std::vector<aerial_control::AttitudeRateSample> negativeRollSamples =
        aerial_control::runAttitudeRateCase(negativeRoll);
    const std::vector<aerial_control::AttitudeRateSample> torqueFreeCouplingSamples =
        aerial_control::runAttitudeRateCase(torqueFreeCoupling);
    const aerial_control::AttitudeRateSample &torqueFreeSampleAtOneSecond =
        torqueFreeCouplingSamples.at(100U);
    const Eigen::Vector3d angularRateBodyRadps = torqueFreeSampleAtOneSecond.state.tail<3>();
    const Eigen::Vector3d angularMomentumBodyKgM2ps =
        torqueFreeCoupling.parameters.principalInertiaKgM2.cwiseProduct(angularRateBodyRadps);
    const Eigen::Vector4d quaternionWxyzAtOneSecond = torqueFreeSampleAtOneSecond.state.head<4>();
    const Eigen::Quaterniond quaternionNBAtOneSecond{
        quaternionWxyzAtOneSecond(0), quaternionWxyzAtOneSecond(1),
        quaternionWxyzAtOneSecond(2), quaternionWxyzAtOneSecond(3)};
    const Eigen::Matrix3d bodyToNedAtOneSecond = quaternionNBAtOneSecond.toRotationMatrix();
    const Eigen::Vector3d angularMomentumNedKgM2ps =
        bodyToNedAtOneSecond * angularMomentumBodyKgM2ps;
    const aerial_control::StateVector derivativeAtOneSecond =
        aerial_control::attitudeRateDerivative(
            torqueFreeSampleAtOneSecond.timeS, torqueFreeSampleAtOneSecond.state,
            torqueFreeCoupling.parameters, torqueFreeCoupling.input);
    const Eigen::Vector4d quaternionDerivativeWxyzPerS = derivativeAtOneSecond.head<4>();
    const Eigen::Vector3d angularAccelerationBodyRadps2 = derivativeAtOneSecond.tail<3>();
    const Eigen::Vector3d attitudeTransportTermNedNm =
        bodyToNedAtOneSecond * angularRateBodyRadps.cross(angularMomentumBodyKgM2ps);
    const Eigen::Vector3d bodyMomentumRateBodyNm =
        torqueFreeCoupling.parameters.principalInertiaKgM2.cwiseProduct(
            angularAccelerationBodyRadps2);
    const Eigen::Vector3d bodyMomentumRateTermNedNm =
        bodyToNedAtOneSecond * bodyMomentumRateBodyNm;
    const Eigen::Vector3d cancellationResidualNedNm =
        attitudeTransportTermNedNm + bodyMomentumRateTermNedNm;
    const double cancellationResidualNormNm = cancellationResidualNedNm.norm();
    const double normalizedQuaternionNormErrorAtOneSecond =
        std::abs(quaternionWxyzAtOneSecond.norm() - 1.0);
    const aerial_control::TrajectoryMetrics torqueFreeTrajectoryMetrics =
        aerial_control::summarizeTrajectory(torqueFreeCoupling, torqueFreeCouplingSamples);
    const aerial_control::TorqueFreeMetrics torqueFreeMetrics =
        aerial_control::summarizeTorqueFreeCoupling(torqueFreeCoupling,
                                                    torqueFreeCouplingSamples);
    const bool torqueFreePassed =
        aerial_control::commonTrajectoryChecksPass(torqueFreeTrajectoryMetrics) &&
        torqueFreeMetrics.maxRelativeEnergyChange <= 1e-6 &&
        torqueFreeMetrics.maxRelativeAngularMomentumChange <= 1e-6 &&
        cancellationResidualNormNm <= 1e-12;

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

    const aerial_control::TrajectoryMetrics negativeRollMetrics =
        aerial_control::summarizeTrajectory(negativeRoll, negativeRollSamples);
    const aerial_control::ConstantRollErrors negativeRollMaximumErrors =
        aerial_control::maximumConstantRollErrors(negativeRollSamples);
    const aerial_control::AttitudeRateSample &negativeRollAtOneSecond = negativeRollSamples.at(100U);
    const aerial_control::AttitudeRateSample &negativeRollAtTwoSeconds = negativeRollSamples.back();
    const aerial_control::ConstantRollErrors negativeRollAtOneSecondErrors =
        aerial_control::constantRollErrors(negativeRollAtOneSecond);
    const aerial_control::ConstantRollErrors negativeRollAtTwoSecondsErrors =
        aerial_control::constantRollErrors(negativeRollAtTwoSeconds);
    const Eigen::Vector4d negativeRollQuaternionAtOneSecond = negativeRollAtOneSecond.state.head<4>();
    const Eigen::Vector4d negativeRollQuaternionAtTwoSeconds = negativeRollAtTwoSeconds.state.head<4>();
    const double negativeRollAngleAtOneSecondRad =
        2.0 * std::atan2(negativeRollQuaternionAtOneSecond(1), negativeRollQuaternionAtOneSecond(0));
    const double negativeRollAngleAtTwoSecondsRad =
        2.0 * std::atan2(negativeRollQuaternionAtTwoSeconds(1), negativeRollQuaternionAtTwoSeconds(0));
    const bool negativeRollPassed =
        aerial_control::commonTrajectoryChecksPass(negativeRollMetrics) &&
        std::abs(negativeRollAtOneSecond.timeS - 1.0) <= 1e-12 &&
        std::abs(negativeRollAtTwoSeconds.timeS - 2.0) <= 1e-12 &&
        negativeRollMaximumErrors.angularRateRadps <= 1e-10 &&
        negativeRollMaximumErrors.rollAngleRad <= 1e-8 &&
        negativeRollMaximumErrors.quaternionSignInvariant <= 1e-8 &&
        negativeRollMaximumErrors.axisDirection <= 1e-8;

    const bool allCasesPassed =
        stationaryPassed && yawRollPassed && negativeRollPassed && torqueFreePassed;

    std::cout << std::setprecision(17);
    if (exportTrajectoryCsv)
    {
      std::cout << "case,time_s,q_w,q_x,q_y,q_z,omega_x_radps,omega_y_radps,"
                   "omega_z_radps,raw_quaternion_norm_error\n";
      aerial_control::writeTrajectoryCsv(stationary, stationarySamples);
      aerial_control::writeTrajectoryCsv(yawRoll, yawRollSamples);
      aerial_control::writeTrajectoryCsv(negativeRoll, negativeRollSamples);
      aerial_control::writeTrajectoryCsv(torqueFreeCoupling, torqueFreeCouplingSamples);
      return allCasesPassed ? 0 : 1;
    }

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
              << "validation=" << (yawRollPassed ? "PASS" : "FAIL") << "\n\n";

    std::cout << "case=" << negativeRoll.name << '\n'
              << "principal_inertia_kg_m2=" << negativeRoll.parameters.principalInertiaKgM2.transpose() << '\n'
              << "moment_body_nm=" << negativeRoll.input.momentBodyNm.transpose() << '\n'
              << "integrations=" << negativeRoll.numIntegrationSteps << '\n'
              << "samples=" << negativeRollSamples.size() << '\n'
              << "time_1_s=" << negativeRollAtOneSecond.timeS << '\n'
              << "angular_rate_body_1_radps=" << negativeRollAtOneSecond.state.tail<3>().transpose() << '\n'
              << "roll_angle_1_rad=" << negativeRollAngleAtOneSecondRad << '\n'
              << "q_NB_1_wxyz=" << negativeRollQuaternionAtOneSecond.transpose() << '\n'
              << "angular_rate_error_1_radps=" << negativeRollAtOneSecondErrors.angularRateRadps << '\n'
              << "roll_angle_error_1_rad=" << negativeRollAtOneSecondErrors.rollAngleRad << '\n'
              << "quaternion_error_1_sign_invariant="
              << negativeRollAtOneSecondErrors.quaternionSignInvariant << '\n'
              << "time_2_s=" << negativeRollAtTwoSeconds.timeS << '\n'
              << "angular_rate_body_2_radps=" << negativeRollAtTwoSeconds.state.tail<3>().transpose() << '\n'
              << "roll_angle_2_rad=" << negativeRollAngleAtTwoSecondsRad << '\n'
              << "q_NB_2_wxyz=" << negativeRollQuaternionAtTwoSeconds.transpose() << '\n'
              << "angular_rate_error_2_radps=" << negativeRollAtTwoSecondsErrors.angularRateRadps << '\n'
              << "roll_angle_error_2_rad=" << negativeRollAtTwoSecondsErrors.rollAngleRad << '\n'
              << "quaternion_error_2_sign_invariant="
              << negativeRollAtTwoSecondsErrors.quaternionSignInvariant << '\n'
              << "max_angular_rate_error_radps=" << negativeRollMaximumErrors.angularRateRadps << '\n'
              << "max_roll_angle_error_rad=" << negativeRollMaximumErrors.rollAngleRad << '\n'
              << "max_quaternion_error_sign_invariant="
              << negativeRollMaximumErrors.quaternionSignInvariant << '\n'
              << "max_axis_direction_error=" << negativeRollMaximumErrors.axisDirection << '\n'
              << "max_raw_quaternion_norm_error=" << negativeRollMetrics.maxRawQuaternionNormError << '\n'
              << "max_normalized_quaternion_norm_error="
              << negativeRollMetrics.maxNormalizedQuaternionNormError << '\n'
              << "validation=" << (negativeRollPassed ? "PASS" : "FAIL") << '\n';

    std::cout << "\ncase=" << torqueFreeCoupling.name << '\n'
              << "integrations=" << torqueFreeCoupling.numIntegrationSteps << '\n'
              << "samples=" << torqueFreeCouplingSamples.size() << '\n'
              << "final_time_s=" << torqueFreeCouplingSamples.back().timeS << '\n'
              << "sample_time_s=" << torqueFreeSampleAtOneSecond.timeS << '\n'
              << "q_NB_wxyz=" << quaternionWxyzAtOneSecond.transpose() << '\n'
              << "angular_rate_body_radps=" << angularRateBodyRadps.transpose() << '\n'
              << "q_NB_derivative_wxyz_per_s="
              << quaternionDerivativeWxyzPerS.transpose() << '\n'
              << "angular_acceleration_body_radps2="
              << angularAccelerationBodyRadps2.transpose() << '\n'
              << "angular_momentum_body_kg_m2ps=" << angularMomentumBodyKgM2ps.transpose() << '\n'
              << "angular_momentum_NED_kg_m2ps=" << angularMomentumNedKgM2ps.transpose() << '\n'
              << "attitude_transport_term_NED_nm="
              << attitudeTransportTermNedNm.transpose() << '\n'
              << "body_momentum_rate_term_NED_nm="
              << bodyMomentumRateTermNedNm.transpose() << '\n'
              << "cancellation_residual_NED_nm=" << cancellationResidualNedNm.transpose() << '\n'
              << "cancellation_residual_norm_nm=" << cancellationResidualNormNm << '\n'
              << "raw_quaternion_norm_error_at_sample="
              << torqueFreeSampleAtOneSecond.rawQuaternionNormError << '\n'
              << "normalized_quaternion_norm_error_at_sample="
              << normalizedQuaternionNormErrorAtOneSecond << '\n'
              << "max_relative_energy_change="
              << torqueFreeMetrics.maxRelativeEnergyChange << '\n'
              << "max_relative_angular_momentum_NED_vector_change="
              << torqueFreeMetrics.maxRelativeAngularMomentumChange << '\n'
              << "max_raw_quaternion_norm_error="
              << torqueFreeTrajectoryMetrics.maxRawQuaternionNormError << '\n'
              << "max_normalized_quaternion_norm_error="
              << torqueFreeTrajectoryMetrics.maxNormalizedQuaternionNormError << '\n'
              << "validation=" << (torqueFreePassed ? "PASS" : "FAIL") << '\n';

    return allCasesPassed ? 0 : 1;
  }
  catch (const std::exception &exception)
  {
    std::cerr << "attitude_rate_demo error: " << exception.what() << '\n';
    return 1;
  }
}
