#include "core/actuated_rigid_body_dynamics.hpp"
#include "core/integrators.hpp"
#include "core/roll_rate_p.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <stdexcept>
#include <string>
#include <vector>

namespace aerial_control
{

  // 工况、样本、外围入口和普通检查由 Codex 提供（G）。
  struct ActuatedRigidBodyCase
  {
    std::string name;
    StateVector initialState;
    ActuatedRigidBodyParameters parameters;
    RigidBodyInput requestedWrench;
    double dtS;
    std::size_t numIntegrationSteps;
    bool enableRollRateControl = false; // 工况开关由 Codex 补充（G），原三个开环默认关闭。
  };

  struct ActuatedRigidBodySample
  {
    double timeS;
    StateVector state;
    double rawQuaternionNormError;
    StaticAllocationResult allocation;
    RigidBodyInput actualWrench;
    double rawRollMomentRequestNm = 0.0;
    double limitedRollMomentRequestNm = 0.0;
    double referenceRateRadps = 0.0;
    bool controlUpdated = false;
    std::size_t numControlUpdates = 0U;
  };

  // 样本按值保存；记录时重新从该样本的实际转速计算实际输入。
  ActuatedRigidBodySample makeActuatedRigidBodySample(
      double timeS, const StateVector &state, double rawQuaternionNormError,
      const StaticAllocationResult &allocation, const ActuatedRigidBodyParameters &parameters,
      const RollMomentCommand &heldRollMomentCommand, double referenceRateRadps,
      bool controlUpdated, std::size_t numControlUpdates)
  {
    if (!std::isfinite(timeS) || state.size() != 17 || !state.allFinite() ||
        !std::isfinite(rawQuaternionNormError) || rawQuaternionNormError < 0.0 ||
        !std::isfinite(heldRollMomentCommand.rawMomentNm) || !std::isfinite(heldRollMomentCommand.appliedMomentNm) ||
        !std::isfinite(referenceRateRadps))
    {
      throw std::invalid_argument("sample requires finite time, state, quaternion error and control diagnostics");
    }
    const Eigen::Vector4d actualRotorSpeedsRadps = state.tail<4>();
    const RigidBodyInput actualWrench = rotorSpeedsToWrench(actualRotorSpeedsRadps, parameters.actuator);
    // 记录保持的原始/限幅后请求与控制标记；实际输入仍由本样本实际转速计算（G）。
    return ActuatedRigidBodySample{timeS, state, rawQuaternionNormError, allocation, actualWrench,
                                   heldRollMomentCommand.rawMomentNm, heldRollMomentCommand.appliedMomentNm,
                                   referenceRateRadps, controlUpdated, numControlUpdates};
  }

  std::vector<ActuatedRigidBodySample> runActuatedRigidBodyCase(const ActuatedRigidBodyCase &caseDefinition)
  {
    const RollRatePController controller(RollRatePParameters{0.08, 0.1}); // 构造按本人要求由 Codex 修正（G）。
    const double referenceRateRadps = 0.5;
    const std::size_t controlEveryNSteps = 20U;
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
    if (state.size() != 17 || !state.allFinite())
    {
      throw std::invalid_argument("initial actuated state must contain exactly 17 finite elements");
    }
    const double initialQuaternionNorm = state.segment<4>(6).norm();
    const double initialQuaternionNormError = std::abs(initialQuaternionNorm - 1.0);
    if (!std::isfinite(initialQuaternionNorm) || initialQuaternionNormError > 1e-10)
    {
      throw std::invalid_argument("initial quaternion norm error must not exceed 1e-10");
    }
    state.segment<4>(6) /= initialQuaternionNorm;

    const ActuatedRigidBodyParameters parameters = caseDefinition.parameters;
    // 开环开始时分配一次；闭环由 step=0 的控制更新产生首条命令，避免额外分配（G）。
    StaticAllocationResult allocation{};
    Eigen::Vector4d heldCommandRadps = Eigen::Vector4d::Zero();
    if (!caseDefinition.enableRollRateControl)
    {
      allocation = allocateStaticWrench(caseDefinition.requestedWrench, parameters.actuator);
      heldCommandRadps = allocation.commandRotorSpeedRadps;
    }
    // 保存最近一次控制器输出，供后续采样记录使用；外围准备由 Codex 提供（G）。
    RollMomentCommand heldRollMomentCommand{caseDefinition.requestedWrench.momentBodyNm(0), caseDefinition.requestedWrench.momentBodyNm(0)};

    std::vector<ActuatedRigidBodySample> samples;
    if (caseDefinition.numIntegrationSteps >= samples.max_size())
    {
      throw std::invalid_argument("integration step count exceeds sample capacity");
    }
    samples.reserve(caseDefinition.numIntegrationSteps + 1U);

    // 回调及统一推进核心由本人按提示填写（H），外围与普通检查由 Codex 提供（G）。
    const DerivativeFunction dynamicsCallback = [parameters, &heldCommandRadps](double evaluationTimeS, const StateVector &evaluationState) -> StateVector { return actuatedRigidBodyDerivative(evaluationTimeS, evaluationState, heldCommandRadps, parameters); };
    // 样本在本时刻控制更新之后记录，包含初态；原始范数误差随整步结果传递（G）。
    double sampleRawQuaternionNormError = initialQuaternionNormError;
    const double loggedReferenceRateRadps = caseDefinition.enableRollRateControl ? referenceRateRadps : 0.0;
    std::size_t numControlUpdates = 0U;

    for (std::size_t step = 0; step < caseDefinition.numIntegrationSteps; ++step)
    {
      const double timeS = static_cast<double>(step) * caseDefinition.dtS;

      // 周四 A 核心按本人本次明确要求由 Codex 完成（G）；控制与分配在 RK4 外更新。
      const bool controlUpdated = caseDefinition.enableRollRateControl && step % controlEveryNSteps == 0U;
      if (controlUpdated)
      {
        const double measuredRateRadps = state(10);
        heldRollMomentCommand = controller.compute(referenceRateRadps, measuredRateRadps);
        RigidBodyInput requestedWrench = caseDefinition.requestedWrench;
        requestedWrench.momentBodyNm(0) = heldRollMomentCommand.appliedMomentNm;
        allocation = allocateStaticWrench(requestedWrench, parameters.actuator);
        heldCommandRadps = allocation.commandRotorSpeedRadps;
        ++numControlUpdates;
      }

      // 控制时刻记录新命令，实际状态保持连续；非控制时刻沿用上一条命令（G）。
      samples.push_back(makeActuatedRigidBodySample(
          timeS, state, sampleRawQuaternionNormError, allocation, parameters,
          heldRollMomentCommand, loggedReferenceRateRadps, controlUpdated, numControlUpdates));

      // 一次调用推进完整十七维状态。
      const StateVector rawNextState = rk4Step(dynamicsCallback, timeS, state, caseDefinition.dtS);

      const double rawQuaternionNorm = rawNextState.segment<4>(6).norm();
      // 普通范数检查由 Codex 补充（G），在除法前拒绝无效结果。
      if (!std::isfinite(rawQuaternionNorm) || rawQuaternionNorm <= 0.0)
      {
        throw std::runtime_error("integrated quaternion must have a positive finite norm");
      }
      const double rawQuaternionNormError = std::abs(rawQuaternionNorm - 1.0);

      // 更新完整状态，然后只归一化四元数。
      state = rawNextState;
      state.segment<4>(6) /= rawQuaternionNorm;

      sampleRawQuaternionNormError = rawQuaternionNormError;
    }

    // 终点只记录，不再调用控制器或分配器；实际输入从终点状态重新计算（G）。
    samples.push_back(makeActuatedRigidBodySample(
        durationS, state, sampleRawQuaternionNormError, allocation, parameters,
        heldRollMomentCommand, loggedReferenceRateRadps, false, numControlUpdates));
    return samples;
  }

  std::vector<ActuatedRigidBodyCase> makeActuatedOpenLoopCases()
  {
    const ActuatedRigidBodyParameters parameters{RigidBodyParameters{PointMassParameters{1.5}, RotationalParameters{Eigen::Vector3d{0.04, 0.03, 0.04}}}, MotorLagParameters{0.05}, QuadrotorActuatorParameters{0.2, 1e-5, 2e-7, 1000.0}};
    const double hoverThrustN = parameters.rigidBody.translation.massKg * kStandardGravityMps2;
    const double hoverSpeedRadps = std::sqrt(hoverThrustN / (4.0 * parameters.actuator.thrustCoefficientNPerRadpsSquared));
    const RigidBodyInput requestedWrench{hoverThrustN, Eigen::Vector3d::Zero()};
    const RigidBodyInput rollRequestedWrench{hoverThrustN, Eigen::Vector3d{0.04, 0.0, 0.0}};

    StateVector hoverState = StateVector::Zero(17);
    hoverState(6) = 1.0;
    hoverState.tail<4>().setConstant(hoverSpeedRadps);
    StateVector startupState = hoverState;
    startupState.tail<4>().setZero();

    // 固定滚转工况按本人明确要求接入（G），初始实际转速仍取悬停值。
    return {
        ActuatedRigidBodyCase{"hover_hold", hoverState, parameters, requestedWrench, 0.001, 2000U},
        ActuatedRigidBodyCase{"zero_speed_startup", startupState, parameters, requestedWrench, 0.001, 2000U},
        ActuatedRigidBodyCase{"open_loop_roll", hoverState, parameters, rollRequestedWrench, 0.001, 2000U}};
  }

  // 基准闭环工况与外围接入由 Codex 提供（G），原三个开环定义继续复用。
  std::vector<ActuatedRigidBodyCase> makeActuatedCases()
  {
    std::vector<ActuatedRigidBodyCase> cases = makeActuatedOpenLoopCases();
    ActuatedRigidBodyCase baselineClosedLoop = cases.front();
    baselineClosedLoop.name = "roll_rate_p_baseline";
    baselineClosedLoop.enableRollRateControl = true;
    cases.push_back(baselineClosedLoop);
    return cases;
  }

  // 下列检查、字段整理及导出由 Codex 提供（G），不代替独立数值参考。
  struct ActuatedLoopMetrics
  {
    double maxPositionChangeM = 0.0;
    double maxVelocityMps = 0.0;
    double maxQuaternionNormError = 0.0;
    double maxRawQuaternionNormError = 0.0;
    double maxActualMomentNm = 0.0;
    double maxAbsRollLagMomentNm = 0.0;
    std::size_t numControllerLimitedUpdates = 0U;
    std::size_t numAllocationClippedUpdates = 0U;
  };

  ActuatedLoopMetrics checkActuatedLoop(
      const ActuatedRigidBodyCase &caseDefinition,
      const std::vector<ActuatedRigidBodySample> &samples)
  {
    if (samples.size() != caseDefinition.numIntegrationSteps + 1U)
    {
      throw std::runtime_error(caseDefinition.name + ": sample count must include the initial state");
    }
    ActuatedLoopMetrics metrics;
    const Eigen::Vector3d initialPositionM = caseDefinition.initialState.head<3>();
    std::size_t previousControlCount = 0U;
    for (std::size_t index = 0U; index < samples.size(); ++index)
    {
      const ActuatedRigidBodySample &sample = samples[index];
      const double expectedTimeS = static_cast<double>(index) * caseDefinition.dtS;
      const double timeToleranceS = 16.0 * std::numeric_limits<double>::epsilon() * std::max(1.0, std::abs(expectedTimeS));
      if (!std::isfinite(sample.timeS) || std::abs(sample.timeS - expectedTimeS) > timeToleranceS ||
          sample.state.size() != 17 || !sample.state.allFinite() ||
          (sample.state.tail<4>().array() < 0.0).any())
      {
        throw std::runtime_error(caseDefinition.name + ": invalid state or sample time");
      }
      const double quaternionNormError = std::abs(sample.state.segment<4>(6).norm() - 1.0);
      if (!std::isfinite(quaternionNormError) || quaternionNormError > 1e-12 ||
          !std::isfinite(sample.rawQuaternionNormError) || sample.rawQuaternionNormError < 0.0)
      {
        throw std::runtime_error(caseDefinition.name + ": invalid recorded quaternion norm");
      }
      const Eigen::Vector4d &command = sample.allocation.commandRotorSpeedRadps;
      if (!command.allFinite() || (command.array() < 0.0).any() ||
          (command.array() > caseDefinition.parameters.actuator.maxRotorSpeedRadps).any() ||
          !std::isfinite(sample.actualWrench.totalThrustN) || sample.actualWrench.totalThrustN < 0.0 ||
          !sample.actualWrench.momentBodyNm.allFinite())
      {
        throw std::runtime_error(caseDefinition.name + ": invalid recorded command or actual wrench");
      }
      // 根据固定规格独立核对采样标记；终点即使是 20 的倍数也不更新（G）。
      const bool expectedControlUpdated = caseDefinition.enableRollRateControl &&
                                          index < caseDefinition.numIntegrationSteps && index % 20U == 0U;
      const std::size_t expectedControlCount = previousControlCount + (expectedControlUpdated ? 1U : 0U);
      const double expectedReferenceRateRadps = caseDefinition.enableRollRateControl ? 0.5 : 0.0;
      if (sample.controlUpdated != expectedControlUpdated || sample.numControlUpdates != expectedControlCount ||
          sample.referenceRateRadps != expectedReferenceRateRadps ||
          !std::isfinite(sample.rawRollMomentRequestNm) || !std::isfinite(sample.limitedRollMomentRequestNm) ||
          sample.limitedRollMomentRequestNm != sample.allocation.requestedWrench.momentBodyNm(0))
      {
        throw std::runtime_error(caseDefinition.name + ": inconsistent control update record");
      }
      if (index > 0U && !sample.controlUpdated &&
          (command.array() != samples[index - 1U].allocation.commandRotorSpeedRadps.array()).any())
      {
        throw std::runtime_error(caseDefinition.name + ": command changed without a control update");
      }
      previousControlCount = sample.numControlUpdates;
      if (sample.controlUpdated && sample.rawRollMomentRequestNm != sample.limitedRollMomentRequestNm)
      {
        ++metrics.numControllerLimitedUpdates;
      }
      // 开环只统计初次分配，闭环只统计实际更新时刻，避免把保持样本重复计数（G）。
      if ((index == 0U || sample.controlUpdated) &&
          (sample.allocation.rawRotorThrustN.array() != sample.allocation.limitedRotorThrustN.array()).any())
      {
        ++metrics.numAllocationClippedUpdates;
      }
      const double rollLagMomentNm = sample.allocation.reconstructedWrench.momentBodyNm(0) - sample.actualWrench.momentBodyNm(0);
      metrics.maxAbsRollLagMomentNm = std::max(metrics.maxAbsRollLagMomentNm, std::abs(rollLagMomentNm));
      metrics.maxPositionChangeM = std::max(metrics.maxPositionChangeM, (sample.state.head<3>() - initialPositionM).cwiseAbs().maxCoeff());
      metrics.maxVelocityMps = std::max(metrics.maxVelocityMps, sample.state.segment<3>(3).cwiseAbs().maxCoeff());
      metrics.maxQuaternionNormError = std::max(metrics.maxQuaternionNormError, quaternionNormError);
      metrics.maxRawQuaternionNormError = std::max(metrics.maxRawQuaternionNormError, sample.rawQuaternionNormError);
      metrics.maxActualMomentNm = std::max(metrics.maxActualMomentNm, sample.actualWrench.momentBodyNm.cwiseAbs().maxCoeff());
    }
    return metrics;
  }

  struct ActuatedDemoOptions
  {
    bool trajectoryCsv = false;
    bool help = false;
    std::filesystem::path outputRoot;
  };

  ActuatedDemoOptions parseActuatedDemoOptions(int argc, char *argv[])
  {
    ActuatedDemoOptions options;
    for (int index = 1; index < argc; ++index)
    {
      const std::string argument = argv[index];
      if (argument == "--trajectory-csv")
      {
        options.trajectoryCsv = true;
      }
      else if (argument == "--output-dir")
      {
        if (index + 1 >= argc || std::string{argv[index + 1]}.empty() ||
            std::string{argv[index + 1]}.rfind("--", 0U) == 0U)
        {
          throw std::invalid_argument("--output-dir requires an output root path");
        }
        options.outputRoot = argv[++index];
      }
      else if (argument == "--help")
      {
        options.help = true;
      }
      else
      {
        throw std::invalid_argument("unknown argument: " + argument);
      }
    }
    return options;
  }

  std::filesystem::path createActuatedResultDirectory(const std::filesystem::path &requestedRoot)
  {
    std::filesystem::path resultRoot = requestedRoot;
    if (resultRoot.empty())
    {
      const std::filesystem::path sourceFile = std::filesystem::absolute(__FILE__);
      const std::filesystem::path projectDirectory = sourceFile.parent_path().parent_path().parent_path().parent_path();
      if (!std::filesystem::is_regular_file(projectDirectory / "CMakeLists.txt"))
      {
        throw std::runtime_error("cannot locate project directory for actuated CSV export");
      }
      resultRoot = projectDirectory / "docs" / "week11" / "actuated";
    }
    resultRoot = std::filesystem::absolute(resultRoot);
    std::filesystem::create_directories(resultRoot);
    const auto runId = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    for (std::size_t attempt = 0U; attempt < 100U; ++attempt)
    {
      const std::filesystem::path candidate = resultRoot / ("run-" + std::to_string(runId) + "-" + std::to_string(attempt));
      if (std::filesystem::create_directory(candidate))
      {
        return candidate;
      }
    }
    throw std::runtime_error("cannot create a unique actuated result directory");
  }

  void writeActuatedCsvHeader(std::ostream &output)
  {
    output << "case_name,time_s,dt_s,mass_kg,inertia_x_kg_m2,inertia_y_kg_m2,inertia_z_kg_m2,gravity_mps2,tau_m_s,arm_length_m,k_f_n_per_radps_squared,k_q_nm_per_radps_squared,max_command_radps,"
              "p_n_m,p_e_m,p_d_m,v_n_mps,v_e_mps,v_d_mps,q_w,q_x,q_y,q_z,omega_x_radps,omega_y_radps,omega_z_radps,rotor_1_radps,rotor_2_radps,rotor_3_radps,rotor_4_radps,"
              "command_1_radps,command_2_radps,command_3_radps,command_4_radps,"
              "request_thrust_n,request_mx_nm,request_my_nm,request_mz_nm,static_thrust_n,static_mx_nm,static_my_nm,static_mz_nm,actual_thrust_n,actual_mx_nm,actual_my_nm,actual_mz_nm,"
              "raw_f1_n,raw_f2_n,raw_f3_n,raw_f4_n,limited_f1_n,limited_f2_n,limited_f3_n,limited_f4_n,allocation_feasible,"
              "allocation_thrust_residual_n,allocation_mx_residual_nm,allocation_my_residual_nm,allocation_mz_residual_nm,lag_thrust_residual_n,lag_mx_residual_nm,lag_my_residual_nm,lag_mz_residual_nm,"
              "raw_quaternion_norm_error,quaternion_norm_error,reference_rate_radps,raw_roll_moment_request_nm,limited_roll_moment_request_nm,control_updated,num_control_updates\n";
  }

  void writeWrenchCsv(std::ostream &output, const RigidBodyInput &wrench)
  {
    output << ',' << wrench.totalThrustN << ',' << wrench.momentBodyNm(0) << ',' << wrench.momentBodyNm(1) << ',' << wrench.momentBodyNm(2);
  }

  void writeRotorVectorCsv(std::ostream &output, const Eigen::Vector4d &values)
  {
    for (Eigen::Index index = 0; index < 4; ++index)
    {
      output << ',' << values(index);
    }
  }

  void writeActuatedCsvSamples(std::ostream &output, const ActuatedRigidBodyCase &caseDefinition,
                               const std::vector<ActuatedRigidBodySample> &samples)
  {
    const ActuatedRigidBodyParameters &parameters = caseDefinition.parameters;
    for (const ActuatedRigidBodySample &sample : samples)
    {
      output << '"';
      for (const char character : caseDefinition.name)
      {
        if (character == '"')
        {
          output << '"';
        }
        output << character;
      }
      output << '"' << ',' << sample.timeS << ',' << caseDefinition.dtS << ',' << parameters.rigidBody.translation.massKg
             << ',' << parameters.rigidBody.rotation.principalInertiaKgM2(0)
             << ',' << parameters.rigidBody.rotation.principalInertiaKgM2(1)
             << ',' << parameters.rigidBody.rotation.principalInertiaKgM2(2)
             << ',' << kStandardGravityMps2 << ',' << parameters.motor.timeConstantS
             << ',' << parameters.actuator.armLengthM << ',' << parameters.actuator.thrustCoefficientNPerRadpsSquared
             << ',' << parameters.actuator.torqueCoefficientNmPerRadpsSquared << ',' << parameters.actuator.maxRotorSpeedRadps;
      for (Eigen::Index index = 0; index < 17; ++index)
      {
        output << ',' << sample.state(index);
      }
      const StaticAllocationResult &allocation = sample.allocation;
      writeRotorVectorCsv(output, allocation.commandRotorSpeedRadps);
      writeWrenchCsv(output, allocation.requestedWrench);
      writeWrenchCsv(output, allocation.reconstructedWrench);
      writeWrenchCsv(output, sample.actualWrench);
      writeRotorVectorCsv(output, allocation.rawRotorThrustN);
      writeRotorVectorCsv(output, allocation.limitedRotorThrustN);
      output << ',' << (allocation.isFeasible ? 1 : 0) << ',' << allocation.thrustResidualN
             << ',' << allocation.momentResidualNm(0) << ',' << allocation.momentResidualNm(1) << ',' << allocation.momentResidualNm(2);
      const double lagThrustResidualN = allocation.reconstructedWrench.totalThrustN - sample.actualWrench.totalThrustN;
      const Eigen::Vector3d lagMomentResidualNm = allocation.reconstructedWrench.momentBodyNm - sample.actualWrench.momentBodyNm;
      output << ',' << lagThrustResidualN << ',' << lagMomentResidualNm(0) << ',' << lagMomentResidualNm(1) << ',' << lagMomentResidualNm(2)
             << ',' << sample.rawQuaternionNormError << ',' << std::abs(sample.state.segment<4>(6).norm() - 1.0)
             << ',' << sample.referenceRateRadps << ',' << sample.rawRollMomentRequestNm << ',' << sample.limitedRollMomentRequestNm
             << ',' << (sample.controlUpdated ? 1 : 0) << ',' << sample.numControlUpdates << '\n';
    }
  }

  int runActuatedRigidBodyDemo(int argc, char *argv[])
  {
    const ActuatedDemoOptions options = parseActuatedDemoOptions(argc, argv);
    if (options.help)
    {
      std::cout << "Usage: actuated_rigid_body_demo [--trajectory-csv] [--output-dir ROOT]\n"
                   "Each run saves trajectory.csv in a new child of ROOT (default: docs/week11/actuated).\n"
                   "--trajectory-csv also writes pure CSV to stdout; summaries go to stderr.\n";
      return EXIT_SUCCESS;
    }
    std::cout.imbue(std::locale::classic());
    std::cerr.imbue(std::locale::classic());
    std::cout << std::setprecision(17);
    std::cerr << std::setprecision(17);
    std::ostream &summaryOutput = options.trajectoryCsv ? std::cerr : std::cout;
    const std::filesystem::path resultDirectory = createActuatedResultDirectory(options.outputRoot);
    const std::filesystem::path partialCsvPath = resultDirectory / "trajectory.partial.csv";
    const std::filesystem::path finalCsvPath = resultDirectory / "trajectory.csv";
    std::ofstream csvOutput(partialCsvPath, std::ios::binary);
    if (!csvOutput)
    {
      throw std::runtime_error("cannot open actuated trajectory output: " + partialCsvPath.string());
    }
    csvOutput.imbue(std::locale::classic());
    csvOutput << std::setprecision(17);
    writeActuatedCsvHeader(csvOutput);
    if (options.trajectoryCsv)
    {
      writeActuatedCsvHeader(std::cout);
    }
    const std::vector<ActuatedRigidBodyCase> cases = makeActuatedCases();
    std::size_t totalSamples = 0U;
    for (const ActuatedRigidBodyCase &caseDefinition : cases)
    {
      const std::vector<ActuatedRigidBodySample> samples = runActuatedRigidBodyCase(caseDefinition);
      const ActuatedLoopMetrics metrics = checkActuatedLoop(caseDefinition, samples);
      writeActuatedCsvSamples(csvOutput, caseDefinition, samples);
      if (options.trajectoryCsv)
      {
        writeActuatedCsvSamples(std::cout, caseDefinition, samples);
      }
      totalSamples += samples.size();
      const ActuatedRigidBodySample &initial = samples.front();
      const ActuatedRigidBodySample &last = samples.back();
      summaryOutput << "[INFO] " << caseDefinition.name
                    << " mass_kg=" << caseDefinition.parameters.rigidBody.translation.massKg
                    << " tau_m_s=" << caseDefinition.parameters.motor.timeConstantS
                    << " integration_step_s=" << caseDefinition.dtS
                    << " integration_steps=" << caseDefinition.numIntegrationSteps
                    << " samples=" << samples.size() << " t_end_s=" << last.timeS
                    << " command_speed_1_radps=" << initial.allocation.commandRotorSpeedRadps(0)
                    << " initial_actual_speed_1_radps=" << initial.state(13)
                    << " final_actual_speed_1_radps=" << last.state(13)
                    << " initial_actual_thrust_n=" << initial.actualWrench.totalThrustN
                    << " final_actual_thrust_n=" << last.actualWrench.totalThrustN
                    << " final_down_position_m=" << last.state(2) << " final_down_velocity_mps=" << last.state(5)
                    << " max_position_change_m=" << metrics.maxPositionChangeM << " max_velocity_mps=" << metrics.maxVelocityMps
                    << " max_actual_moment_nm=" << metrics.maxActualMomentNm
                    << " command_speed_3_radps=" << initial.allocation.commandRotorSpeedRadps(2)
                    << " static_mx_nm=" << initial.allocation.reconstructedWrench.momentBodyNm(0)
                    << " initial_actual_mx_nm=" << initial.actualWrench.momentBodyNm(0)
                    << " final_actual_mx_nm=" << last.actualWrench.momentBodyNm(0)
                    << " final_omega_x_radps=" << last.state(10)
                    << " max_raw_q_norm_error=" << metrics.maxRawQuaternionNormError << " max_q_norm_error=" << metrics.maxQuaternionNormError
                    << " roll_rate_control_enabled=" << (caseDefinition.enableRollRateControl ? 1 : 0)
                    << " reference_rate_radps=" << last.referenceRateRadps
                    << " control_updates=" << last.numControlUpdates
                    << " controller_limited_updates=" << metrics.numControllerLimitedUpdates
                    << " allocation_clipped_updates=" << metrics.numAllocationClippedUpdates
                    << " initial_raw_roll_moment_request_nm=" << initial.rawRollMomentRequestNm
                    << " initial_limited_roll_moment_request_nm=" << initial.limitedRollMomentRequestNm
                    << " max_abs_roll_lag_moment_nm=" << metrics.maxAbsRollLagMomentNm;
      if (caseDefinition.enableRollRateControl)
      {
        summaryOutput << " final_rate_error_radps=" << last.referenceRateRadps - last.state(10);
      }
      summaryOutput << " loop_validation=PASS numerical_validation=pending\n";
    }
    csvOutput.flush();
    if (!csvOutput)
    {
      throw std::runtime_error("failed to write actuated trajectory CSV");
    }
    csvOutput.close();
    if (!csvOutput)
    {
      throw std::runtime_error("failed to close actuated trajectory CSV");
    }
    std::filesystem::rename(partialCsvPath, finalCsvPath);
    summaryOutput << "cases=" << cases.size() << " total_samples=" << totalSamples
                  << " trajectory_csv=" << finalCsvPath.generic_string() << '\n';
    return EXIT_SUCCESS;
  }

} // namespace aerial_control

int main(int argc, char *argv[])
{
  try
  {
    return aerial_control::runActuatedRigidBodyDemo(argc, argv);
  }
  catch (const std::exception &error)
  {
    std::cerr << "actuated_rigid_body_demo failed: " << error.what() << '\n';
    return EXIT_FAILURE;
  }
}
