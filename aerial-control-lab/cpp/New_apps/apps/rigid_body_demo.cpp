#include "core/integrators.hpp"
#include "core/rigid_body_dynamics.hpp"
#include "core/roll_rate_p.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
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
    bool enableRollRateControl = false;
    RollRatePParameters rollRatePParameters{0.08, 0.1};
  };

  struct RigidBodySample
  {
    double timeS;
    StateVector state;
    double rawQuaternionNormError;
    double referenceRateRadps;
    RigidBodyInput heldInput;
    RollMomentCommand rollMomentCommand;
    bool controlUpdated;
    std::size_t numControlUpdates;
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
    RigidBodyInput heldInput = caseDefinition.input;
    const RollRatePController controller(caseDefinition.rollRatePParameters);
    constexpr double referenceRateRadps = 0.5;
    constexpr std::size_t controlIntervalSteps = 2U;
    RollMomentCommand heldCommand{heldInput.momentBodyNm(0), heldInput.momentBodyNm(0)};
    std::size_t numControlUpdates = 0U;
    const DerivativeFunction dynamicsCallback = [parameters, &heldInput](double timeS, const StateVector &evaluationState) -> StateVector { return rigidBodyDerivative(timeS, evaluationState, parameters, heldInput); };

    std::vector<RigidBodySample> samples;
    if (caseDefinition.numIntegrationSteps >= samples.max_size())
    {
      throw std::invalid_argument("integration step count exceeds sample capacity");
    }
    samples.reserve(caseDefinition.numIntegrationSteps + 1U);
    const double recordedReferenceRateRadps = caseDefinition.enableRollRateControl ? referenceRateRadps : 0.0;
    samples.push_back({0.0, state, initialQuaternionNormError, recordedReferenceRateRadps, heldInput, heldCommand, false, numControlUpdates});

    // 每个完整 RK4 步结束后处理四元数，再按值保存步末样本。
    for (std::size_t step = 0; step < caseDefinition.numIntegrationSteps; ++step)
    {
      const double timeS = static_cast<double>(step) * caseDefinition.dtS;

      if (caseDefinition.enableRollRateControl && step % controlIntervalSteps == 0U)
      {
        const double measuredRateRadps = state(10);
        const RollMomentCommand command = controller.compute(referenceRateRadps, measuredRateRadps);
        heldInput.momentBodyNm(0) = command.appliedMomentNm;
        heldCommand = command;
        ++numControlUpdates;
        samples.back().controlUpdated = true;
      }

      // 本时刻若更新了控制，状态样本记录新命令；不在求导回调内计算控制。
      samples.back().heldInput = heldInput;
      samples.back().rollMomentCommand = heldCommand;
      samples.back().numControlUpdates = numControlUpdates;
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

      // 终点保留最后一次保持命令，控制更新标记为 false，不再调用控制器。
      samples.push_back({nextTimeS, state, rawQuaternionNormError, recordedReferenceRateRadps, heldInput, heldCommand, false, numControlUpdates});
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

    struct RollRateCheckMetrics
    {
      std::size_t numControlUpdates;
      std::size_t numSaturatedUpdates;
      double lastControlUpdateTimeS;
      double errorMultiplier;
      double maxSampledRateErrorRadps;
      double maxTrajectoryRateErrorRadps;
      double maxAbsRawMomentNm;
      double maxAbsAppliedMomentNm;
      double expectedFinalRateRadps;
      double finalTrackingErrorRadps;
    };

    std::vector<RigidBodyCase> makeOpenLoopCases()
    {
      StateVector initialState = StateVector::Zero(13);
      initialState(6) = 1.0;
      const RigidBodyParameters parameters{PointMassParameters{1.5}, RotationalParameters{Eigen::Vector3d{0.02, 0.03, 0.04}}};

      const RigidBodyCase freeFall{"free_fall", initialState, parameters, RigidBodyInput{0.0, Eigen::Vector3d::Zero()}, 0.01, 200U};

      RigidBodyCase levelHover = freeFall;
      levelHover.name = "level_hover";
      levelHover.input.totalThrustN = parameters.translation.massKg * kStandardGravityMps2;

      RigidBodyCase constantRoll = levelHover;
      constantRoll.name = "constant_roll_thrust";
      constantRoll.initialState(10) = 0.5;

      return {freeFall, levelHover, constantRoll};
    }

    std::vector<RigidBodyCase> makeCoupledCases()
    {
      StateVector initialState = StateVector::Zero(13);
      initialState.segment<3>(0) = Eigen::Vector3d{1, -2, 0.5};
      initialState.segment<3>(3) = Eigen::Vector3d{0.4, -0.3, 0.2};
      initialState.segment<3>(10) = Eigen::Vector3d{1, 2, 3};

      // 1. 初始欧拉角：roll = 20°，pitch = -15°，yaw = 30°。
      const double degToRad = std::acos(-1.0) / 180.0;
      const double rollRad = 20.0 * degToRad;
      const double pitchRad = -15.0 * degToRad;
      const double yawRad = 30.0 * degToRad;

      // 2. 分别构造绕 Z、Y、X 轴旋转的单位四元数。
      // 构造参数顺序为 [w, x, y, z]，使用半角公式。
      const Eigen::Quaterniond qZ{std::cos(yawRad / 2.0), 0.0, 0.0, std::sin(yawRad / 2.0)};

      const Eigen::Quaterniond qY{std::cos(pitchRad / 2.0), 0.0, std::sin(pitchRad / 2.0), 0.0};

      const Eigen::Quaterniond qX{std::cos(rollRad / 2.0), std::sin(rollRad / 2.0), 0.0, 0.0};

      // 3. 按内禀 ZYX 组合姿态：q_NB = qZ ⊗ qY ⊗ qX。
      // 对应旋转矩阵 R_NB = Rz(yaw) * Ry(pitch) * Rx(roll)，将 B 系向量转换到 N 系。
      const Eigen::Quaterniond qNb = qZ * qY * qX;

      // 按项目约定的 w、x、y、z 顺序写入状态。
      initialState.segment<4>(6) << qNb.w(), qNb.x(), qNb.y(), qNb.z();
      RigidBodyParameters parameters{PointMassParameters{1.5}, RotationalParameters{Eigen::Vector3d{0.02, 0.03, 0.04}}};
      RigidBodyInput input{0.8 * parameters.translation.massKg * kStandardGravityMps2, Eigen::Vector3d::Zero()};

      // 三组共用初始状态、模型参数和输入，均为开环工况，仿真时长为 2 s。
      const RigidBodyCase base{
          "coupled_dt_0p01",
          initialState,
          parameters,
          input,
          0.01,
          200U};

      // 步长减半，积分次数加倍，保持相同仿真时长。
      RigidBodyCase halfStep = base;
      halfStep.name = "coupled_dt_0p005";
      halfStep.dtS = 0.005;
      halfStep.numIntegrationSteps = 400U;

      // 步长缩小至基准的四分之一，积分次数增加至四倍。
      RigidBodyCase quarterStep = base;
      quarterStep.name = "coupled_dt_0p0025";
      quarterStep.dtS = 0.0025;
      quarterStep.numIntegrationSteps = 800U;

      return {base, halfStep, quarterStep};
    }

    std::vector<RigidBodyCase> makeClosedLoopCases()
    {
      // 基准闭环从单位姿态、零位置、零线速度和零角速度开始。
      StateVector initialState = StateVector::Zero(13);
      initialState(6) = 1.0;
      const RigidBodyParameters parameters{PointMassParameters{1.5}, RotationalParameters{Eigen::Vector3d{0.04, 0.03, 0.04}}};
      const RigidBodyInput initialInput{parameters.translation.massKg * kStandardGravityMps2, Eigen::Vector3d::Zero()};

      const RigidBodyCase baseline{"roll_rate_p_baseline", initialState, parameters, initialInput, 0.01, 200U, true, RollRatePParameters{0.08, 0.1}};

      // 增益对照只改变名称和比例增益，其余实验条件沿用基准工况。
      RigidBodyCase doubleGain = baseline;
      doubleGain.name = "roll_rate_p_double_gain";
      doubleGain.rollRatePParameters.gainNmPerRadps = 0.16;

      return {baseline, doubleGain};
    }

    LoopCheckMetrics checkLoopSamples(const RigidBodyCase &caseDefinition, const std::vector<RigidBodySample> &samples)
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
        if (!std::isfinite(sample.timeS) || std::abs(sample.timeS - expectedTimeS) > 1e-12 || (index > 0U && sample.timeS <= samples[index - 1U].timeS))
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

    void checkTrajectoryTolerance(const RigidBodyCase &caseDefinition, const RigidBodySample &sample, const char *metricName, double error, double tolerance)
    {
      if (!std::isfinite(error) || error > tolerance)
      {
        std::ostringstream message;
        message << std::setprecision(12) << caseDefinition.name << ": analytical trajectory check failed at t_s=" << sample.timeS << " " << metricName << "=" << error << " tolerance=" << tolerance;
        throw std::runtime_error(message.str());
      }
    }

    TrajectoryCheckMetrics checkOpenLoopTrajectory(const RigidBodyCase &caseDefinition, const std::vector<RigidBodySample> &samples)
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
        const double quaternionError = std::min((sample.state.segment<4>(6) - expectedState.segment<4>(6)).norm(), (sample.state.segment<4>(6) + expectedState.segment<4>(6)).norm());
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

    RollRateCheckMetrics checkRollRateTrajectory(const RigidBodyCase &caseDefinition, const std::vector<RigidBodySample> &samples)
    {
      // 独立规定验收时间网格，避免用实际控制更新记录反推期望调度。
      constexpr double referenceRateRadps = 0.5;
      constexpr double integrationStepS = 0.01;
      constexpr double controlPeriodS = 0.02;
      constexpr std::size_t expectedIntegrationSteps = 200U;
      constexpr std::size_t expectedControlUpdates = 100U;
      constexpr std::size_t stepsPerControlPeriod = 2U;
      if (!caseDefinition.enableRollRateControl || caseDefinition.numIntegrationSteps != expectedIntegrationSteps || std::abs(caseDefinition.dtS - integrationStepS) > 1e-12 || samples.size() != expectedIntegrationSteps + 1U || !caseDefinition.initialState.tail<3>().isZero(0.0) || !caseDefinition.input.momentBodyNm.tail<2>().isZero(0.0))
      {
        throw std::invalid_argument(caseDefinition.name + ": rate reference requires the fixed single-axis closed-loop case");
      }

      const double gain = caseDefinition.rollRatePParameters.gainNmPerRadps;
      const double inertiaX = caseDefinition.parameters.rotation.principalInertiaKgM2(0);
      const double momentLimitNm = caseDefinition.rollRatePParameters.maxAbsMomentNm;
      const double initialErrorRadps = referenceRateRadps - caseDefinition.initialState(10);
      RollRateCheckMetrics metrics{};
      metrics.errorMultiplier = 1.0 - gain * controlPeriodS / inertiaX;
      if (!std::isfinite(metrics.errorMultiplier) || metrics.errorMultiplier <= 0.0 || metrics.errorMultiplier >= 1.0 || std::abs(gain * initialErrorRadps) > momentLimitNm)
      {
        throw std::invalid_argument(caseDefinition.name + ": rate reference requires monotone unsaturated tracking");
      }

      for (std::size_t index = 0; index < samples.size(); ++index)
      {
        const RigidBodySample &sample = samples[index];
        const bool expectedUpdate = index < expectedIntegrationSteps && index % stepsPerControlPeriod == 0U;
        const std::size_t expectedUpdateCount = std::min(index / stepsPerControlPeriod + 1U, expectedControlUpdates);
        if (sample.controlUpdated != expectedUpdate || sample.numControlUpdates != expectedUpdateCount)
        {
          throw std::runtime_error(caseDefinition.name + ": unexpected control update at t_s=" + std::to_string(sample.timeS));
        }
        if (sample.controlUpdated)
        {
          ++metrics.numControlUpdates;
          metrics.lastControlUpdateTimeS = sample.timeS;
          if (std::abs(sample.rollMomentCommand.rawMomentNm) > momentLimitNm)
          {
            ++metrics.numSaturatedUpdates;
          }
        }

        if (!std::isfinite(sample.referenceRateRadps) || !std::isfinite(sample.heldInput.totalThrustN) || !sample.heldInput.momentBodyNm.allFinite() || !std::isfinite(sample.rollMomentCommand.rawMomentNm) || !std::isfinite(sample.rollMomentCommand.appliedMomentNm))
        {
          throw std::runtime_error(caseDefinition.name + ": non-finite recorded control input");
        }

        // 控制时刻误差为 e0*r^k；两个控制时刻之间，保持力矩使角速度线性变化。
        // 参考不调用控制器或动力学，也不使用实际记录的命令计算。
        const std::size_t completedPeriods = index / stepsPerControlPeriod;
        const double periodStartErrorRadps = initialErrorRadps * std::pow(metrics.errorMultiplier, static_cast<double>(completedPeriods));
        const double elapsedInPeriodS = static_cast<double>(index % stepsPerControlPeriod) * integrationStepS;
        const double expectedRateRadps = referenceRateRadps - periodStartErrorRadps + gain * periodStartErrorRadps / inertiaX * elapsedInPeriodS;
        const double rateErrorRadps = std::abs(sample.state(10) - expectedRateRadps);
        checkTrajectoryTolerance(caseDefinition, sample, "held_rate_error_radps", rateErrorRadps, 1e-10);
        metrics.maxTrajectoryRateErrorRadps = std::max(metrics.maxTrajectoryRateErrorRadps, rateErrorRadps);
        if (index % stepsPerControlPeriod == 0U)
        {
          metrics.maxSampledRateErrorRadps = std::max(metrics.maxSampledRateErrorRadps, rateErrorRadps);
        }
        checkTrajectoryTolerance(caseDefinition, sample, "other_axis_rate_error_radps", sample.state.tail<2>().cwiseAbs().maxCoeff(), 1e-10);

        // 终点沿用第 99 个控制区间的命令，不使用终点误差再计算一次。
        const std::size_t commandIndex = std::min(completedPeriods, expectedControlUpdates - 1U);
        const double expectedMomentNm = gain * initialErrorRadps * std::pow(metrics.errorMultiplier, static_cast<double>(commandIndex));
        checkTrajectoryTolerance(caseDefinition, sample, "reference_rate_error_radps", std::abs(sample.referenceRateRadps - referenceRateRadps), 1e-12);
        checkTrajectoryTolerance(caseDefinition, sample, "raw_moment_error_nm", std::abs(sample.rollMomentCommand.rawMomentNm - expectedMomentNm), 1e-12);
        checkTrajectoryTolerance(caseDefinition, sample, "applied_moment_error_nm", std::abs(sample.rollMomentCommand.appliedMomentNm - expectedMomentNm), 1e-12);
        checkTrajectoryTolerance(caseDefinition, sample, "held_roll_moment_error_nm", std::abs(sample.heldInput.momentBodyNm(0) - sample.rollMomentCommand.appliedMomentNm), 1e-12);
        checkTrajectoryTolerance(caseDefinition, sample, "other_axis_moment_error_nm", sample.heldInput.momentBodyNm.tail<2>().cwiseAbs().maxCoeff(), 1e-12);
        checkTrajectoryTolerance(caseDefinition, sample, "thrust_error_n", std::abs(sample.heldInput.totalThrustN - caseDefinition.input.totalThrustN), 1e-12);
        if (std::abs(sample.rollMomentCommand.appliedMomentNm) > momentLimitNm + 1e-12)
        {
          throw std::runtime_error(caseDefinition.name + ": applied roll moment exceeds its limit");
        }
        metrics.maxAbsRawMomentNm = std::max(metrics.maxAbsRawMomentNm, std::abs(sample.rollMomentCommand.rawMomentNm));
        metrics.maxAbsAppliedMomentNm = std::max(metrics.maxAbsAppliedMomentNm, std::abs(sample.rollMomentCommand.appliedMomentNm));
      }

      metrics.expectedFinalRateRadps = referenceRateRadps - initialErrorRadps * std::pow(metrics.errorMultiplier, static_cast<double>(expectedControlUpdates));
      metrics.finalTrackingErrorRadps = std::abs(referenceRateRadps - samples.back().state(10));
      if (metrics.numControlUpdates != expectedControlUpdates || metrics.numSaturatedUpdates != 0U || samples.back().controlUpdated || metrics.finalTrackingErrorRadps >= 0.01)
      {
        throw std::runtime_error(caseDefinition.name + ": closed-loop count, saturation or final tracking check failed");
      }
      return metrics;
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

    void writeTrajectoryCsvHeader(std::ostream &output)
    {
      output.imbue(std::locale::classic());
      output << "case,time_s,p_n_m,p_e_m,p_d_m,v_n_mps,v_e_mps,v_d_mps,"
                "q_w,q_x,q_y,q_z,omega_x_radps,omega_y_radps,omega_z_radps,"
                "raw_quaternion_norm_error,reference_rate_radps,total_thrust_n,"
                "raw_roll_moment_nm,applied_roll_moment_nm,held_moment_x_nm,held_moment_y_nm,held_moment_z_nm,"
                "control_updated,control_update_count,roll_rate_control_enabled,gain_nm_per_radps,max_abs_moment_nm\n";
    }

    void writeTrajectoryCsvSamples(std::ostream &output, const RigidBodyCase &caseDefinition, const std::vector<RigidBodySample> &samples)
    {
      // 保存已验收样本，不为导出再次积分；开环没有启用的控制参数记录为零。
      output << std::setprecision(std::numeric_limits<double>::max_digits10);
      for (const RigidBodySample &sample : samples)
      {
        writeCsvField(output, caseDefinition.name);
        output << ',' << sample.timeS;
        for (Eigen::Index index = 0; index < 13; ++index)
        {
          output << ',' << sample.state(index);
        }
        output << ',' << sample.rawQuaternionNormError << ',' << sample.referenceRateRadps << ',' << sample.heldInput.totalThrustN << ',' << sample.rollMomentCommand.rawMomentNm << ',' << sample.rollMomentCommand.appliedMomentNm << ',' << sample.heldInput.momentBodyNm(0) << ',' << sample.heldInput.momentBodyNm(1) << ',' << sample.heldInput.momentBodyNm(2) << ',' << static_cast<int>(sample.controlUpdated) << ',' << sample.numControlUpdates << ',' << static_cast<int>(caseDefinition.enableRollRateControl) << ',' << (caseDefinition.enableRollRateControl ? caseDefinition.rollRatePParameters.gainNmPerRadps : 0.0) << ',' << (caseDefinition.enableRollRateControl ? caseDefinition.rollRatePParameters.maxAbsMomentNm : 0.0) << '\n';
      }
      if (!output)
      {
        throw std::runtime_error("failed to write rigid-body trajectory CSV");
      }
    }

    void writeCoupledTrajectoryCsvHeader(std::ostream &output)
    {
      output.imbue(std::locale::classic());
      // 新格式单独保存步长和模型参数，供后续独立参考核对；状态四元数仍为 B→N、wxyz。
      output << "case,time_s,integration_step_s,integration_steps,mass_kg,"
                "inertia_x_kg_m2,inertia_y_kg_m2,inertia_z_kg_m2,"
                "p_n_m,p_e_m,p_d_m,v_n_mps,v_e_mps,v_d_mps,"
                "q_w,q_x,q_y,q_z,omega_x_radps,omega_y_radps,omega_z_radps,"
                "total_thrust_n,held_moment_x_nm,held_moment_y_nm,held_moment_z_nm,"
                "raw_quaternion_norm_error\n";
    }

    void writeCoupledTrajectoryCsvSamples(std::ostream &output, const RigidBodyCase &caseDefinition,
                                         const std::vector<RigidBodySample> &samples)
    {
      output << std::setprecision(std::numeric_limits<double>::max_digits10);
      for (const RigidBodySample &sample : samples)
      {
        writeCsvField(output, caseDefinition.name);
        output << ',' << sample.timeS
               << ',' << caseDefinition.dtS
               << ',' << caseDefinition.numIntegrationSteps
               << ',' << caseDefinition.parameters.translation.massKg
               << ',' << caseDefinition.parameters.rotation.principalInertiaKgM2(0)
               << ',' << caseDefinition.parameters.rotation.principalInertiaKgM2(1)
               << ',' << caseDefinition.parameters.rotation.principalInertiaKgM2(2);

        for (Eigen::Index index = 0; index < 13; ++index)
        {
          output << ',' << sample.state(index);
        }
        // 导出实际保存的保持输入，不用配置值替代运行记录。
        output << ',' << sample.heldInput.totalThrustN
               << ',' << sample.heldInput.momentBodyNm(0)
               << ',' << sample.heldInput.momentBodyNm(1)
               << ',' << sample.heldInput.momentBodyNm(2)
               << ',' << sample.rawQuaternionNormError << '\n';
      }
      if (!output)
      {
        throw std::runtime_error("failed to write coupled rigid-body trajectory CSV");
      }
    }

  } // namespace

  void runCoupledTrajectoryExport(std::ostream &trajectoryOutput)
  {
    writeCoupledTrajectoryCsvHeader(trajectoryOutput);
    for (const RigidBodyCase &caseDefinition : makeCoupledCases())
    {
      if (caseDefinition.enableRollRateControl)
      {
        throw std::invalid_argument(caseDefinition.name + ": coupled export requires open-loop input");
      }

      // 每组只积分一次；通用检查覆盖时间网格、样本数、有限状态及初始快照。
      const std::vector<RigidBodySample> samples = runRigidBodyCase(caseDefinition);
      const LoopCheckMetrics metrics = checkLoopSamples(caseDefinition, samples);
      if (metrics.maxQuaternionNormError > 1e-12)
      {
        throw std::runtime_error(caseDefinition.name + ": saved quaternion norm error exceeds 1e-12");
      }
      for (const RigidBodySample &sample : samples)
      {
        if (sample.controlUpdated || sample.numControlUpdates != 0U ||
            !std::isfinite(sample.heldInput.totalThrustN) || !sample.heldInput.momentBodyNm.allFinite() ||
            sample.heldInput.totalThrustN != caseDefinition.input.totalThrustN ||
            !(sample.heldInput.momentBodyNm.array() == caseDefinition.input.momentBodyNm.array()).all())
        {
          throw std::runtime_error(caseDefinition.name + ": recorded open-loop input changed or is non-finite");
        }
      }

      // 此处完成导出前的基础检查；独立参考、收敛和守恒验收由后续分析器完成。
      writeCoupledTrajectoryCsvSamples(trajectoryOutput, caseDefinition, samples);
    }
  }

  void runRigidBodyValidation(std::ostream &summaryOutput, std::ostream *trajectoryOutput = nullptr)
  {
    summaryOutput << std::setprecision(12);
    if (trajectoryOutput != nullptr)
    {
      writeTrajectoryCsvHeader(*trajectoryOutput);
    }
    for (const RigidBodyCase &caseDefinition : makeOpenLoopCases())
    {
      const std::vector<RigidBodySample> samples = runRigidBodyCase(caseDefinition);
      const LoopCheckMetrics metrics = checkLoopSamples(caseDefinition, samples);
      const TrajectoryCheckMetrics trajectoryMetrics = checkOpenLoopTrajectory(caseDefinition, samples);
      if (trajectoryOutput != nullptr)
      {
        writeTrajectoryCsvSamples(*trajectoryOutput, caseDefinition, samples);
      }

      summaryOutput << "[PASS] " << caseDefinition.name << " mass_kg=" << caseDefinition.parameters.translation.massKg << " inertia_x_kg_m2=" << caseDefinition.parameters.rotation.principalInertiaKgM2(0) << " inertia_y_kg_m2=" << caseDefinition.parameters.rotation.principalInertiaKgM2(1) << " inertia_z_kg_m2=" << caseDefinition.parameters.rotation.principalInertiaKgM2(2) << " total_thrust_n=" << caseDefinition.input.totalThrustN << " integration_step_s=" << caseDefinition.dtS << " steps=" << caseDefinition.numIntegrationSteps << " samples=" << samples.size() << " t_end_s=" << samples.back().timeS << " max_raw_q_norm_error=" << metrics.maxRawQuaternionNormError << " max_q_norm_error=" << metrics.maxQuaternionNormError << " validation=loop+analytical"
                    << " max_position_error_m=" << trajectoryMetrics.maxPositionErrorM << " max_velocity_error_mps=" << trajectoryMetrics.maxVelocityErrorMps << " max_q_error_sign_invariant=" << trajectoryMetrics.maxQuaternionSignInvariantError << " max_angular_rate_error_radps=" << trajectoryMetrics.maxAngularRateErrorRadps << " p_e_end_m=" << samples.back().state(1) << " p_d_end_m=" << samples.back().state(2) << " v_e_end_mps=" << samples.back().state(4) << " v_d_end_mps=" << samples.back().state(5);
      if (caseDefinition.name == "constant_roll_thrust")
      {
        // 本工况始终为纯 x 轴转动，以连续四元数分支读取单轴转角。
        summaryOutput << " roll_angle_end_rad=" << 2.0 * std::atan2(samples.back().state(7), samples.back().state(6)) << " omega_x_end_radps=" << samples.back().state(10);
      }
      summaryOutput << '\n';
    }
    summaryOutput << "Loop and analytical trajectory checks passed for 3 open-loop cases.\n";

    const std::vector<RigidBodyCase> closedLoopCases = makeClosedLoopCases();
    for (const RigidBodyCase &caseDefinition : closedLoopCases)
    {
      const std::vector<RigidBodySample> samples = runRigidBodyCase(caseDefinition);
      const LoopCheckMetrics loopMetrics = checkLoopSamples(caseDefinition, samples);
      const RollRateCheckMetrics controlMetrics = checkRollRateTrajectory(caseDefinition, samples);
      if (trajectoryOutput != nullptr)
      {
        writeTrajectoryCsvSamples(*trajectoryOutput, caseDefinition, samples);
      }
      summaryOutput << "[PASS] " << caseDefinition.name << " mass_kg=" << caseDefinition.parameters.translation.massKg << " inertia_x_kg_m2=" << caseDefinition.parameters.rotation.principalInertiaKgM2(0) << " inertia_y_kg_m2=" << caseDefinition.parameters.rotation.principalInertiaKgM2(1) << " inertia_z_kg_m2=" << caseDefinition.parameters.rotation.principalInertiaKgM2(2) << " total_thrust_n=" << caseDefinition.input.totalThrustN << " integration_step_s=" << caseDefinition.dtS << " moment_limit_nm=" << caseDefinition.rollRatePParameters.maxAbsMomentNm << " steps=" << caseDefinition.numIntegrationSteps << " samples=" << samples.size() << " t_end_s=" << samples.back().timeS << " max_raw_q_norm_error=" << loopMetrics.maxRawQuaternionNormError << " max_q_norm_error=" << loopMetrics.maxQuaternionNormError << " validation=loop+sample_hold+discrete_reference"
                    << " gain_nm_per_radps=" << caseDefinition.rollRatePParameters.gainNmPerRadps << " reference_rate_radps=" << samples.front().referenceRateRadps << " control_period_s=0.02"
                    << " control_updates=" << controlMetrics.numControlUpdates << " first_control_t_s=" << samples.front().timeS << " last_control_t_s=" << controlMetrics.lastControlUpdateTimeS << " terminal_control_updated=" << samples.back().controlUpdated << " error_multiplier=" << controlMetrics.errorMultiplier << " max_sampled_rate_error_radps=" << controlMetrics.maxSampledRateErrorRadps << " max_trajectory_rate_error_radps=" << controlMetrics.maxTrajectoryRateErrorRadps << " initial_raw_moment_nm=" << samples.front().rollMomentCommand.rawMomentNm << " initial_applied_moment_nm=" << samples.front().rollMomentCommand.appliedMomentNm << " max_abs_raw_moment_nm=" << controlMetrics.maxAbsRawMomentNm << " max_abs_applied_moment_nm=" << controlMetrics.maxAbsAppliedMomentNm << " saturated_updates=" << controlMetrics.numSaturatedUpdates << " omega_x_reference_end_radps=" << controlMetrics.expectedFinalRateRadps << " omega_x_end_radps=" << samples.back().state(10)
                    << " final_tracking_error_radps=" << controlMetrics.finalTrackingErrorRadps << " p_e_end_m=" << samples.back().state(1) << " p_d_end_m=" << samples.back().state(2) << '\n';
    }
    summaryOutput << "Loop, sample-hold and discrete-reference checks passed for " << closedLoopCases.size() << " closed-loop case(s).\n";
  }

} // namespace aerial_control

int main(int argc, char *argv[])
{
  const bool trajectoryCsv = argc == 2 && std::string(argv[1]) == "--trajectory-csv";
  const bool coupledTrajectoryCsv = argc == 2 && std::string(argv[1]) == "--coupled-trajectory-csv";
  if (argc != 1 && !trajectoryCsv && !coupledTrajectoryCsv)
  {
    std::cerr << "usage: rigid_body_demo [--trajectory-csv | --coupled-trajectory-csv]\n";
    return 2;
  }
  try
  {
    if (coupledTrajectoryCsv)
    {
      // 新模式只导出一般三轴工况，标准输出不混入旧工况或人类可读摘要。
      aerial_control::runCoupledTrajectoryExport(std::cout);
    }
    else if (trajectoryCsv)
    {
      // CSV 模式沿用相同验收，只把人类可读摘要留在内存中，标准输出仅写 CSV。
      std::ostringstream suppressedSummary;
      aerial_control::runRigidBodyValidation(suppressedSummary, &std::cout);
    }
    else
    {
      aerial_control::runRigidBodyValidation(std::cout);
    }
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "[FAIL] rigid_body_demo: " << error.what() << '\n';
    return 1;
  }
}
