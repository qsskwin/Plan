#include "core/actuated_rigid_body_dynamics.hpp"
#include "core/cascade_control.hpp"
#include "core/integrators.hpp"
#include "core/roll_rate_p.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace aerial_control
{

  // 本次仅准备周一的两个内环工况；参数、记录与普通验收外围为 G。
  struct BodyRateCase
  {
    std::string name;
    ActuatedRigidBodyParameters model;
    BodyRatePiParameters controller;
    Eigen::Vector3d referenceAfterStepRadps = Eigen::Vector3d::Zero();
    std::size_t referenceStartStep = 0U;
    std::size_t numIntegrationSteps = 0U;
    double integrationStepS = 0.001;
    std::size_t controlEveryNSteps = 20U;
    bool compareWithLegacyRollP = false;
  };

  // 记录最近一次控制更新的数据；两次更新之间保持这些量。
  struct HeldBodyRateControl
  {
    Eigen::Vector3d referenceRateRadps = Eigen::Vector3d::Zero();
    BodyRateMomentCommand command;
    StaticAllocationResult allocation{};
    Eigen::Vector3d integralBeforeNm = Eigen::Vector3d::Zero();
    Eigen::Vector3d integralAfterNm = Eigen::Vector3d::Zero();
    std::size_t numControlUpdates = 0U;
  };

  struct BodyRateSample
  {
    double timeS;
    StateVector state;
    HeldBodyRateControl control;
    bool controlUpdated;
    double rawQuaternionNormError;
  };

  ActuatedRigidBodyParameters makeBodyRateModelParameters()
  {
    const RigidBodyParameters rigidBody{PointMassParameters{1.5}, RotationalParameters{Eigen::Vector3d{0.04, 0.03, 0.04}}};
    const MotorLagParameters motor{0.05};
    const QuadrotorActuatorParameters actuator{0.2, 1e-5, 2e-7, 1000.0};
    return ActuatedRigidBodyParameters{rigidBody, motor, actuator};
  }

  StateVector makeBodyRateInitialState(const ActuatedRigidBodyParameters &parameters)
  {
    const double hoverThrustN = parameters.rigidBody.translation.massKg * kStandardGravityMps2;
    const double hoverRotorSpeedRadps = std::sqrt(hoverThrustN / (4.0 * parameters.actuator.thrustCoefficientNPerRadpsSquared));
    StateVector state = StateVector::Zero(17);
    state(6) = 1.0; // q_NB(wxyz) 为单位姿态。
    state.tail<4>().setConstant(hoverRotorSpeedRadps);
    return state;
  }

  std::vector<BodyRateCase> makeBodyRateCases()
  {
    BodyRateCase compatibility;
    compatibility.name = "rate_p_compatibility";
    compatibility.model = makeBodyRateModelParameters();
    compatibility.controller.kpNmPerRadps = Eigen::Vector3d{0.08, 0.0, 0.0};
    compatibility.controller.kiNmPerRad.setZero();
    compatibility.controller.maxAbsMomentNm.setConstant(0.1);
    compatibility.referenceAfterStepRadps = Eigen::Vector3d{0.5, 0.0, 0.0};
    compatibility.referenceStartStep = 0U;
    compatibility.numIntegrationSteps = 2000U;
    compatibility.compareWithLegacyRollP = true;

    BodyRateCase mixedStep;
    mixedStep.name = "body_rate_step";
    mixedStep.model = makeBodyRateModelParameters();
    mixedStep.referenceAfterStepRadps = Eigen::Vector3d{0.18, -0.14, 0.10};
    mixedStep.referenceStartStep = 1000U;
    mixedStep.numIntegrationSteps = 4000U;
    return {compatibility, mixedStep};
  }

  // G：只做状态快照，不推进状态，也不计算新的控制请求。
  BodyRateSample makeBodyRateSample(double timeS, const StateVector &state, const HeldBodyRateControl &control, bool controlUpdated, double rawQuaternionNormError)
  {
    if (!std::isfinite(timeS) || state.size() != 17 || !state.allFinite() || !std::isfinite(rawQuaternionNormError) || rawQuaternionNormError < 0.0)
    {
      throw std::invalid_argument("body-rate sample requires finite time and a finite 17-state vector");
    }
    return BodyRateSample{timeS, state, control, controlUpdated, rawQuaternionNormError};
  }

  std::vector<BodyRateSample> runBodyRateCase(const BodyRateCase &caseDefinition)
  {
    // ===== 周一内环仿真，H/G 来源见各段注释 =====
    // 准备：makeBodyRateInitialState、BodyRatePiController、HeldBodyRateControl、
    // 四桨保持命令、样本容器。每个工况的积分贡献从零开始。
    //
    // 循环步索引 [0, numIntegrationSteps)：
    // - 时间由步索引乘 integrationStepS 得到。
    // - 仅在 controlEveryNSteps 的整倍数步更新控制和分配；包含 step=0。
    // - 参考在 referenceStartStep 切换；之前为零。
    // - 测量来自 state.segment<3>(10)，读取积分更新前的贡献并调用 compute。
    // - 将固定 mg 总推力与限幅后力矩组成请求，调用已有静态分配器。
    // - 保存四桨命令，再传静态重构力矩给 updateIntegral，记录积分更新后值。
    // - 用 makeBodyRateSample 在控制更新后、积分推进前记录本时刻。
    // - RK4 回调仅调用已有十七维组合导数，读取保持的四桨命令。
    // - 用 rk4Step 推进完整十七维状态，保存原始四元数范数误差，
    //   检查范数有效后仅归一化四元数。
    //
    // 终点只追加一个样本，controlUpdated=false，不再控制、分配或更新积分。
    // 不在 RK4 回调中更新控制器，不把命令转速写入实际电机状态。

    StateVector state = makeBodyRateInitialState(caseDefinition.model);
    BodyRatePiController controller(caseDefinition.controller);
    const double controlPeriodS =
        caseDefinition.integrationStepS *
        static_cast<double>(caseDefinition.controlEveryNSteps);

    // G 本周内环工况使用固定的悬停总推力，单位 N。
    const double totalThrustN =
        caseDefinition.model.rigidBody.translation.massKg * kStandardGravityMps2;

    // G 初始保持命令取悬停转速，step=0 的控制分配会写入首条更新命令。
    Eigen::Vector4d heldCommandRadps = state.tail<4>();

    // G 保存最近一次控制更新的参考、力矩请求和分配诊断。
    HeldBodyRateControl heldControl;

    // G 样本容器包含初态与终点，并保留各时刻归一化前的范数误差。
    std::vector<BodyRateSample> samples;
    samples.reserve(caseDefinition.numIntegrationSteps + 1U);
    double sampleRawQuaternionNormError =
        std::abs(state.segment<4>(6).norm() - 1.0);

    // 本段回调按本人本次明确要求由 Codex 补齐（G）。
    // RK4 传入本阶段的时间和状态，引用捕获提供工况及最新的保持命令。
    const DerivativeFunction dynamicsCallback =
        [&caseDefinition, &heldCommandRadps](
            double evaluationTimeS, const StateVector &evaluationState) -> StateVector
    {
      return actuatedRigidBodyDerivative(
          evaluationTimeS,
          evaluationState,
          heldCommandRadps,
          caseDefinition.model);
    };

    // 本段循环、时间和控制更新判断按本次明确委托由 Codex 补齐（G）。
    for (std::size_t step = 0U;
         step < caseDefinition.numIntegrationSteps;
         ++step)
    {
      // step 是当前积分步索引，每步时间从本工况的参数中读取，单位 s。
      const double timeS =
          static_cast<double>(step) * caseDefinition.integrationStepS;
      const bool controlUpdated =
          step % caseDefinition.controlEveryNSteps == 0U;

      if (controlUpdated)
      {
        // 参考条件由 Codex 按工况配置补正（G）。
        if (step >= caseDefinition.referenceStartStep)
        {
          heldControl.referenceRateRadps = caseDefinition.referenceAfterStepRadps;
        }
        else
        {
          heldControl.referenceRateRadps.setZero();
        }

        // G 从整步状态读取真值反馈，并保存本拍积分更新前的快照。
        const Eigen::Vector3d measuredRateRadps = state.segment<3>(10);
        heldControl.integralBeforeNm = controller.integralMomentNm();

        // 两个实参沿用本人在聊天中填写并经审查的答案（H）。
        heldControl.command = controller.compute(
            heldControl.referenceRateRadps, measuredRateRadps);

        // G 组装已审查的推力与限幅后力矩请求。
        RigidBodyInput requestedWrench;
        requestedWrench.totalThrustN = totalThrustN;
        requestedWrench.momentBodyNm = heldControl.command.limitedMomentNm;

        // 调用参数与成员路径沿用本人聊天回答（H），变量拼写由 Codex 补正（G）。
        heldControl.allocation = allocateStaticWrench(
            requestedWrench, caseDefinition.model.actuator);
        heldCommandRadps = heldControl.allocation.commandRotorSpeedRadps;
        controller.updateIntegral(
            heldControl.command,
            heldControl.allocation.reconstructedWrench.momentBodyNm,
            controlPeriodS);

        // G 保存更新后的积分快照与控制更新计数。
        heldControl.integralAfterNm = controller.integralMomentNm();
        ++heldControl.numControlUpdates;
      }

      // G 保存本时刻状态与本拍控制快照。
      samples.push_back(makeBodyRateSample(
          timeS, state, heldControl, controlUpdated, sampleRawQuaternionNormError));

      // 前三个实参与步长含义由本人回答（H），步长成员名由 Codex 补全（G）。
      const StateVector rawNextState = rk4Step(
          dynamicsCallback, timeS, state, caseDefinition.integrationStepS);

      // 长度 4 与状态赋值沿用本人回答（H），零起算索引由 Codex 明确（G）。
      const double rawQuaternionNorm = rawNextState.segment<4>(6).norm();

      // G 在归一化除法前检查范数有效性。
      if (!std::isfinite(rawQuaternionNorm) || rawQuaternionNorm <= 0.0)
      {
        throw std::runtime_error("integrated quaternion must have a positive finite norm");
      }

      state = rawNextState;
      // 归一化除法由本人回答（H），就地赋值写法由 Codex 补全（G）。
      state.segment<4>(6) /= rawQuaternionNorm;

      // G 为下一时刻的样本保存本次积分的原始范数误差。
      sampleRawQuaternionNormError = std::abs(rawQuaternionNorm - 1.0);
    }

    // G 追加终点快照，控制更新标记为 false。
    const double durationS =
        static_cast<double>(caseDefinition.numIntegrationSteps) *
        caseDefinition.integrationStepS;
    samples.push_back(makeBodyRateSample(
        durationS, state, heldControl, false, sampleRawQuaternionNormError));
    return samples;
    // ===== 周一内环仿真结束 =====
  }

  // G：普通结构检查、旧 P 请求对照与计划中的末段指标；只输出摘要。
  bool summarizeBodyRateCase(const BodyRateCase &caseDefinition, const std::vector<BodyRateSample> &samples, bool validate)
  {
    if (samples.size() != caseDefinition.numIntegrationSteps + 1U)
    {
      throw std::runtime_error("sample count must include the initial state and endpoint");
    }
    const RollRatePController legacyController(RollRatePParameters{0.08, 0.1});
    const std::size_t expectedUpdates = (caseDefinition.numIntegrationSteps + caseDefinition.controlEveryNSteps - 1U) / caseDefinition.controlEveryNSteps;
    const double durationS = static_cast<double>(caseDefinition.numIntegrationSteps) * caseDefinition.integrationStepS;
    Eigen::Vector3d maxTailErrorRadps = Eigen::Vector3d::Zero();
    double maxQuaternionNormError = 0.0;
    double maxLegacyRequestDifferenceNm = 0.0;
    double maxCommandHoldDifferenceRadps = 0.0;
    std::size_t observedUpdates = 0U;
    std::size_t controllerLimitedUpdates = 0U;
    std::size_t allocationClippedUpdates = 0U;
    bool checksOk = true;

    for (std::size_t index = 0U; index < samples.size(); ++index)
    {
      const BodyRateSample &sample = samples[index];
      if (sample.state.size() != 17 || !sample.state.allFinite() || !std::isfinite(sample.timeS) || !std::isfinite(sample.rawQuaternionNormError) || sample.rawQuaternionNormError < 0.0 || !sample.control.referenceRateRadps.allFinite() || !sample.control.command.rateErrorRadps.allFinite() || !sample.control.command.rawMomentNm.allFinite() || !sample.control.command.limitedMomentNm.allFinite() || !sample.control.integralBeforeNm.allFinite() || !sample.control.integralAfterNm.allFinite() || !sample.control.allocation.commandRotorSpeedRadps.allFinite())
      {
        throw std::runtime_error("sample state and control diagnostics must be finite");
      }
      const bool expectedControlUpdated = index < caseDefinition.numIntegrationSteps && index % caseDefinition.controlEveryNSteps == 0U;
      if (expectedControlUpdated)
      {
        ++observedUpdates;
      }
      const double expectedTimeS = static_cast<double>(index) * caseDefinition.integrationStepS;
      checksOk = checksOk && std::abs(sample.timeS - expectedTimeS) <= 1e-12 && sample.controlUpdated == expectedControlUpdated && sample.control.numControlUpdates == observedUpdates;
      const std::size_t referenceIndex = index == caseDefinition.numIntegrationSteps ? index - 1U : index;
      Eigen::Vector3d expectedReferenceRadps = Eigen::Vector3d::Zero();
      if (referenceIndex >= caseDefinition.referenceStartStep)
      {
        expectedReferenceRadps = caseDefinition.referenceAfterStepRadps;
      }
      checksOk = checksOk && (sample.control.referenceRateRadps - expectedReferenceRadps).norm() <= 1e-12;
      const Eigen::Vector4d commandRadps = sample.control.allocation.commandRotorSpeedRadps;
      checksOk = checksOk && (commandRadps.array() >= 0.0).all() && (commandRadps.array() <= caseDefinition.model.actuator.maxRotorSpeedRadps).all() && (sample.state.tail<4>().array() >= 0.0).all() && (sample.control.command.limitedMomentNm.cwiseAbs().array() <= caseDefinition.controller.maxAbsMomentNm.array() + 1e-12).all() && (sample.control.integralAfterNm.cwiseAbs().array() <= caseDefinition.controller.maxAbsIntegralMomentNm.array() + 1e-12).all();
      if (index > 0U && !expectedControlUpdated)
      {
        const double holdDifferenceRadps = (commandRadps - samples[index - 1U].control.allocation.commandRotorSpeedRadps).cwiseAbs().maxCoeff();
        maxCommandHoldDifferenceRadps = std::max(maxCommandHoldDifferenceRadps, holdDifferenceRadps);
      }
      maxQuaternionNormError = std::max(maxQuaternionNormError, std::abs(sample.state.segment<4>(6).norm() - 1.0));
      if (sample.timeS >= durationS - 1.0)
      {
        const Eigen::Vector3d errorRadps = caseDefinition.referenceAfterStepRadps - sample.state.segment<3>(10);
        maxTailErrorRadps = maxTailErrorRadps.cwiseMax(errorRadps.cwiseAbs());
      }
      if (expectedControlUpdated)
      {
        if ((sample.control.command.rawMomentNm - sample.control.command.limitedMomentNm).cwiseAbs().maxCoeff() > 1e-10)
        {
          ++controllerLimitedUpdates;
        }
        if (!sample.control.allocation.isFeasible)
        {
          ++allocationClippedUpdates;
        }
        if (caseDefinition.compareWithLegacyRollP)
        {
          const RollMomentCommand oldCommand = legacyController.compute(sample.control.referenceRateRadps(0), sample.state(10));
          const double rawDifferenceNm = std::abs(sample.control.command.rawMomentNm(0) - oldCommand.rawMomentNm);
          const double limitedDifferenceNm = std::abs(sample.control.command.limitedMomentNm(0) - oldCommand.appliedMomentNm);
          maxLegacyRequestDifferenceNm = std::max(maxLegacyRequestDifferenceNm, std::max(rawDifferenceNm, limitedDifferenceNm));
          checksOk = checksOk && sample.control.command.rawMomentNm.tail<2>().norm() <= 1e-12 && sample.control.command.limitedMomentNm.tail<2>().norm() <= 1e-12 && sample.control.integralAfterNm.norm() <= 1e-12;
        }
      }
    }

    const BodyRateSample &firstStepSample = samples[caseDefinition.referenceStartStep];
    const RigidBodyInput firstActualWrench = rotorSpeedsToWrench(firstStepSample.state.tail<4>(), caseDefinition.model.actuator);
    Eigen::Vector3d expectedFirstRawMomentNm{0.0432, -0.0252, 0.0240};
    if (caseDefinition.compareWithLegacyRollP)
    {
      expectedFirstRawMomentNm = Eigen::Vector3d{0.04, 0.0, 0.0};
    }
    checksOk = checksOk && (firstStepSample.control.command.rawMomentNm - expectedFirstRawMomentNm).norm() <= 1e-10 && firstActualWrench.momentBodyNm.norm() <= 1e-10 && observedUpdates == expectedUpdates && maxQuaternionNormError <= 1e-12 && maxCommandHoldDifferenceRadps <= 1e-12;
    const std::size_t directionIndex = std::min(caseDefinition.referenceStartStep + caseDefinition.controlEveryNSteps, caseDefinition.numIntegrationSteps);
    for (int axis = 0; axis < 3; ++axis)
    {
      if (caseDefinition.referenceAfterStepRadps(axis) != 0.0)
      {
        checksOk = checksOk && samples[directionIndex].state(10 + axis) * caseDefinition.referenceAfterStepRadps(axis) > 0.0;
      }
    }
    if (caseDefinition.compareWithLegacyRollP)
    {
      checksOk = checksOk && maxLegacyRequestDifferenceNm <= 1e-12;
    }
    else
    {
      checksOk = checksOk && (maxTailErrorRadps.array() <= 0.025).all();
    }

    std::cout << std::setprecision(10) << "case=" << caseDefinition.name << " integration_steps=" << caseDefinition.numIntegrationSteps << " samples=" << samples.size() << " control_updates=" << observedUpdates << " expected_control_updates=" << expectedUpdates << " max_tail_error_radps=[" << maxTailErrorRadps.transpose() << ']' << " final_rate_radps=[" << samples.back().state.segment<3>(10).transpose() << ']' << " first_raw_moment_nm=[" << firstStepSample.control.command.rawMomentNm.transpose() << ']' << " first_actual_moment_nm=[" << firstActualWrench.momentBodyNm.transpose() << ']' << " max_quaternion_norm_error=" << maxQuaternionNormError << " max_command_hold_difference_radps=" << maxCommandHoldDifferenceRadps << " controller_limited_updates=" << controllerLimitedUpdates << " allocation_clipped_updates=" << allocationClippedUpdates;
    if (caseDefinition.compareWithLegacyRollP)
    {
      std::cout << " max_legacy_request_difference_nm=" << maxLegacyRequestDifferenceNm;
    }
    std::cout << " validation=" << (validate ? (checksOk ? "PASS" : "FAIL") : "NOT_REQUESTED") << '\n';
    return checksOk;
  }

} // namespace aerial_control

int main(int argc, char *argv[])
{
  try
  {
    bool validate = false;
    std::string selectedCase;
    for (int index = 1; index < argc; ++index)
    {
      const std::string argument = argv[index];
      if (argument == "--help")
      {
        std::cout << "quadrotor_cascade_demo [--case NAME] [--validate]\n"
                  << "Cases: rate_p_compatibility, body_rate_step\n"
                  << "No arguments: body_rate_step summary. --validate alone: both cases.\n";
        return 0;
      }
      if (argument == "--validate")
      {
        validate = true;
      }
      else if (argument == "--case" && index + 1 < argc)
      {
        selectedCase = argv[++index];
      }
      else
      {
        throw std::invalid_argument("unknown or incomplete argument: " + argument);
      }
    }
    if (selectedCase.empty() && !validate)
    {
      selectedCase = "body_rate_step";
    }
    bool found = false;
    bool allPassed = true;
    for (const aerial_control::BodyRateCase &caseDefinition : aerial_control::makeBodyRateCases())
    {
      if (!selectedCase.empty() && selectedCase != caseDefinition.name)
      {
        continue;
      }
      found = true;
      const std::vector<aerial_control::BodyRateSample> samples = aerial_control::runBodyRateCase(caseDefinition);
      const bool passed = aerial_control::summarizeBodyRateCase(caseDefinition, samples, validate);
      allPassed = allPassed && passed;
    }
    if (!found)
    {
      throw std::invalid_argument("unknown case: " + selectedCase);
    }
    return validate && !allPassed ? 1 : 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "quadrotor_cascade_demo: " << error.what() << '\n';
    return 1;
  }
}
