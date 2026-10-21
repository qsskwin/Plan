#include "core/integrators.hpp"
#include "core/rigid_body_dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace aerial_control
{

  struct RigidBodyCase
  {
    std::string name;
    StateVector initialState;
    RigidBodyParameters parameters;
    RigidBodyInput input;
    double dtS;
    std::size_t numIntegrationSteps;
  };

  struct RigidBodySample
  {
    double timeS;
    StateVector state;
    double rawQuaternionNormError;
  };

  std::vector<RigidBodySample> runRigidBodyCase(const RigidBodyCase &caseDefinition)
  {
    if (!std::isfinite(caseDefinition.dtS) || caseDefinition.dtS <= 0.0 || caseDefinition.numIntegrationSteps == 0U)
    {
      throw std::invalid_argument("integration requires a positive finite step and a positive step count");
    }
    const double durationS = static_cast<double>(caseDefinition.numIntegrationSteps) * caseDefinition.dtS;
    if (!std::isfinite(durationS))
    {
      throw std::invalid_argument("integration duration must be finite");
    }

    StateVector state = caseDefinition.initialState;
    if (state.size() != 13 || !state.allFinite())
    {
      throw std::invalid_argument("initial state must contain exactly 13 finite elements");
    }

    const double initialQuaternionNorm = state.segment<4>(6).norm();
    const double initialQuaternionNormError = std::abs(initialQuaternionNorm - 1.0);
    if (!std::isfinite(initialQuaternionNorm) || initialQuaternionNormError > 1e-10)
    {
      throw std::invalid_argument("initial quaternion norm error must not exceed 1e-10");
    }
    state.segment<4>(6) /= initialQuaternionNorm; // 从6开始截取四个元素

    const RigidBodyParameters parameters = caseDefinition.parameters;
    const RigidBodyInput input = caseDefinition.input;

    const DerivativeFunction dynamicsCallback = [parameters, input](double timeS, const StateVector &evaluationState) -> StateVector { return rigidBodyDerivative(timeS, evaluationState, parameters, input); };

    std::vector<RigidBodySample> samples;
    if (caseDefinition.numIntegrationSteps >= samples.max_size())
    {
      throw std::invalid_argument("integration step count exceeds sample capacity");
    }
    samples.reserve(caseDefinition.numIntegrationSteps + 1U);
    samples.push_back({0.0, state, initialQuaternionNormError});

    // 每个完整 RK4 步结束后处理四元数，再按值保存步末样本。
    for (std::size_t step = 0; step < caseDefinition.numIntegrationSteps; ++step)
    {
      const double timeS = static_cast<double>(step) * caseDefinition.dtS;

      const StateVector rawNextState = rk4Step(dynamicsCallback, timeS, state, caseDefinition.dtS);
      // 记录归一化前的四元数范数误差
      const double rawQuaternionNorm = rawNextState.segment<4>(6).norm();
      if (!std::isfinite(rawQuaternionNorm) || rawQuaternionNorm <= 0.0)
      {
        throw std::runtime_error("integrated quaternion must have a positive finite norm");
      }

      const double rawQuaternionNormError = std::abs(rawQuaternionNorm - 1.0);

      // 更新完整十三维状态，只归一化其中的四元数
      state = rawNextState;
      state.segment<4>(6) /= rawQuaternionNorm;
      if (!state.allFinite())
      {
        throw std::runtime_error("normalized rigid-body state must be finite");
      }

      // 保存这一轮结束时的样本
      const double nextTimeS = static_cast<double>(step + 1) * caseDefinition.dtS;

      samples.push_back({nextTimeS, state, rawQuaternionNormError});
    }
    return samples;
  }

  namespace
  {

    struct LoopCheckMetrics
    {
      double maxRawQuaternionNormError;
      double maxQuaternionNormError;
    };

    struct TrajectoryCheckMetrics
    {
      double maxPositionErrorM;
      double maxVelocityErrorMps;
      double maxQuaternionSignInvariantError;
      double maxAngularRateErrorRadps;
    };

    std::vector<RigidBodyCase> makeOpenLoopCases()
    {
      StateVector initialState = StateVector::Zero(13);
      initialState(6) = 1.0;
      const RigidBodyParameters parameters{
          PointMassParameters{1.5},
          RotationalParameters{Eigen::Vector3d{0.02, 0.03, 0.04}}};

      const RigidBodyCase freeFall{
          "free_fall", initialState, parameters,
          RigidBodyInput{0.0, Eigen::Vector3d::Zero()}, 0.01, 200U};

      RigidBodyCase levelHover = freeFall;
      levelHover.name = "level_hover";
      levelHover.input.totalThrustN = parameters.translation.massKg * kStandardGravityMps2;

      RigidBodyCase constantRoll = levelHover;
      constantRoll.name = "constant_roll_thrust";
      constantRoll.initialState(10) = 0.5;

      return {freeFall, levelHover, constantRoll};
    }

    LoopCheckMetrics checkLoopSamples(const RigidBodyCase &caseDefinition,
                                     const std::vector<RigidBodySample> &samples)
    {
      if (samples.size() != caseDefinition.numIntegrationSteps + 1U)
      {
        throw std::runtime_error(caseDefinition.name + ": unexpected sample count");
      }

      LoopCheckMetrics metrics{0.0, 0.0};
      for (std::size_t index = 0; index < samples.size(); ++index)
      {
        const RigidBodySample &sample = samples[index];
        const double expectedTimeS = static_cast<double>(index) * caseDefinition.dtS;
        if (!std::isfinite(sample.timeS) || std::abs(sample.timeS - expectedTimeS) > 1e-12 ||
            (index > 0U && sample.timeS <= samples[index - 1U].timeS))
        {
          throw std::runtime_error(caseDefinition.name + ": invalid sample time grid");
        }
        if (sample.state.size() != 13 || !sample.state.allFinite())
        {
          throw std::runtime_error(caseDefinition.name + ": invalid saved state");
        }
        if (!std::isfinite(sample.rawQuaternionNormError) || sample.rawQuaternionNormError < 0.0)
        {
          throw std::runtime_error(caseDefinition.name + ": invalid raw quaternion norm error");
        }

        const double quaternionNormError = std::abs(sample.state.segment<4>(6).norm() - 1.0);
        if (!std::isfinite(quaternionNormError) || quaternionNormError > 1e-12)
        {
          throw std::runtime_error(caseDefinition.name + ": saved quaternion is not unit length");
        }
        metrics.maxRawQuaternionNormError = std::max(metrics.maxRawQuaternionNormError, sample.rawQuaternionNormError);
        metrics.maxQuaternionNormError = std::max(metrics.maxQuaternionNormError, quaternionNormError);
      }

      StateVector expectedInitialState = caseDefinition.initialState;
      expectedInitialState.segment<4>(6).normalize();
      if (!(samples.front().state.array() == expectedInitialState.array()).all())
      {
        throw std::runtime_error(caseDefinition.name + ": initial snapshot changed");
      }
      return metrics;
    }

    void checkTrajectoryTolerance(const RigidBodyCase &caseDefinition, const RigidBodySample &sample,
                                  const char *metricName, double error, double tolerance)
    {
      if (!std::isfinite(error) || error > tolerance)
      {
        std::ostringstream message;
        message << std::setprecision(12) << caseDefinition.name
                << ": analytical trajectory check failed at t_s=" << sample.timeS
                << " " << metricName << "=" << error << " tolerance=" << tolerance;
        throw std::runtime_error(message.str());
      }
    }

    TrajectoryCheckMetrics checkOpenLoopTrajectory(const RigidBodyCase &caseDefinition,
                                                  const std::vector<RigidBodySample> &samples)
    {
      const bool isFreeFall = caseDefinition.name == "free_fall";
      const bool isConstantRoll = caseDefinition.name == "constant_roll_thrust";
      if (!isFreeFall && !isConstantRoll && caseDefinition.name != "level_hover")
      {
        throw std::invalid_argument(caseDefinition.name + ": no open-loop analytical reference");
      }

      const double positionToleranceM = isConstantRoll ? 1e-8 : 1e-10;
      const double velocityToleranceMps = isConstantRoll ? 1e-8 : 1e-10;
      TrajectoryCheckMetrics metrics{};
      for (const RigidBodySample &sample : samples)
      {
        // 固定工况的独立解析参考，不调用待检查的动力学函数生成参考。
        StateVector expectedState = StateVector::Zero(13);
        expectedState(6) = 1.0;
        if (isFreeFall)
        {
          expectedState(2) = 0.5 * kStandardGravityMps2 * sample.timeS * sample.timeS;
          expectedState(5) = kStandardGravityMps2 * sample.timeS;
        }
        else if (isConstantRoll)
        {
          // 本周固定工况：单位初态、纯主轴滚转 Omega=0.5 rad/s、T=mg、零力矩。
          // 参考使用约定角速度，不从待检查的数值轨迹反推转角。
          constexpr double rollRateRadps = 0.5;
          const double timeS = sample.timeS;
          const double rollAngleRad = rollRateRadps * timeS;
          const double sineRoll = std::sin(rollAngleRad);
          const double cosineRoll = std::cos(rollAngleRad);
          const double rateSquared = rollRateRadps * rollRateRadps;

          expectedState(1) = kStandardGravityMps2 * (timeS / rollRateRadps - sineRoll / rateSquared);
          expectedState(2) = kStandardGravityMps2 * (0.5 * timeS * timeS + (cosineRoll - 1.0) / rateSquared);
          expectedState(4) = kStandardGravityMps2 * (1.0 - cosineRoll) / rollRateRadps;
          expectedState(5) = kStandardGravityMps2 * (timeS - sineRoll / rollRateRadps);
          expectedState(6) = std::cos(0.5 * rollAngleRad);
          expectedState(7) = std::sin(0.5 * rollAngleRad);
          expectedState(10) = rollRateRadps;
        }

        const double positionErrorM = (sample.state.head<3>() - expectedState.head<3>()).cwiseAbs().maxCoeff();
        const double velocityErrorMps = (sample.state.segment<3>(3) - expectedState.segment<3>(3)).cwiseAbs().maxCoeff();
        // q 与 -q 表示相同姿态；范数检查已由 checkLoopSamples 单独执行。
        const double quaternionError = std::min(
            (sample.state.segment<4>(6) - expectedState.segment<4>(6)).norm(),
            (sample.state.segment<4>(6) + expectedState.segment<4>(6)).norm());
        const double angularRateErrorRadps = (sample.state.tail<3>() - expectedState.tail<3>()).cwiseAbs().maxCoeff();

        checkTrajectoryTolerance(caseDefinition, sample, "position_error_m", positionErrorM, positionToleranceM);
        checkTrajectoryTolerance(caseDefinition, sample, "velocity_error_mps", velocityErrorMps, velocityToleranceMps);
        checkTrajectoryTolerance(caseDefinition, sample, "q_error_sign_invariant", quaternionError, 1e-8);
        checkTrajectoryTolerance(caseDefinition, sample, "angular_rate_error_radps", angularRateErrorRadps, 1e-10);

        metrics.maxPositionErrorM = std::max(metrics.maxPositionErrorM, positionErrorM);
        metrics.maxVelocityErrorMps = std::max(metrics.maxVelocityErrorMps, velocityErrorMps);
        metrics.maxQuaternionSignInvariantError = std::max(metrics.maxQuaternionSignInvariantError, quaternionError);
        metrics.maxAngularRateErrorRadps = std::max(metrics.maxAngularRateErrorRadps, angularRateErrorRadps);
      }
      return metrics;
    }

  } // namespace

  void runRigidBodyValidation()
  {
    std::cout << std::setprecision(12);
    for (const RigidBodyCase &caseDefinition : makeOpenLoopCases())
    {
      const std::vector<RigidBodySample> samples = runRigidBodyCase(caseDefinition);
      const LoopCheckMetrics metrics = checkLoopSamples(caseDefinition, samples);
      const TrajectoryCheckMetrics trajectoryMetrics = checkOpenLoopTrajectory(caseDefinition, samples);

      std::cout << "[PASS] " << caseDefinition.name
                << " steps=" << caseDefinition.numIntegrationSteps
                << " samples=" << samples.size()
                << " t_end_s=" << samples.back().timeS
                << " max_raw_q_norm_error=" << metrics.maxRawQuaternionNormError
                << " max_q_norm_error=" << metrics.maxQuaternionNormError
                << " validation=loop+analytical"
                << " max_position_error_m=" << trajectoryMetrics.maxPositionErrorM
                << " max_velocity_error_mps=" << trajectoryMetrics.maxVelocityErrorMps
                << " max_q_error_sign_invariant=" << trajectoryMetrics.maxQuaternionSignInvariantError
                << " max_angular_rate_error_radps=" << trajectoryMetrics.maxAngularRateErrorRadps
                << " p_e_end_m=" << samples.back().state(1)
                << " p_d_end_m=" << samples.back().state(2)
                << " v_e_end_mps=" << samples.back().state(4)
                << " v_d_end_mps=" << samples.back().state(5);
      if (caseDefinition.name == "constant_roll_thrust")
      {
        // 本工况始终为纯 x 轴转动，以连续四元数分支读取单轴转角。
        std::cout << " roll_angle_end_rad=" << 2.0 * std::atan2(samples.back().state(7), samples.back().state(6))
                  << " omega_x_end_radps=" << samples.back().state(10);
      }
      std::cout << '\n';
    }
    std::cout << "Loop and analytical trajectory checks passed for 3 open-loop cases.\n";
  }

} // namespace aerial_control

int main()
{
  try
  {
    aerial_control::runRigidBodyValidation();
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "[FAIL] rigid_body_demo: " << error.what() << '\n';
    return 1;
  }
}
