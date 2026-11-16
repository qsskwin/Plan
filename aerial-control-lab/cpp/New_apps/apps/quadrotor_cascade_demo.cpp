#include "core/actuated_rigid_body_dynamics.hpp"
#include "core/cascade_control.hpp"
#include "core/integrators.hpp"
#include "core/roll_rate_p.hpp"
#include "core/rotation.hpp"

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

  constexpr double kPi = 3.14159265358979323846;
  constexpr double kDegreesToRadians = kPi / 180.0;
  constexpr double kRadiansToDegrees = 180.0 / kPi;

  // 周一内环与周二姿态工况；参数、记录与普通验收外围为 G。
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
    // G 姿态外环的配置。
    bool enableAttitudeControl = false;
    AttitudePParameters attitudeController;
    Eigen::Quaterniond qNbRefAfterStep = Eigen::Quaterniond::Identity();
    std::size_t attitudeEveryNSteps = 40U;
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
    // G 保存最近一次姿态更新的目标与返回结果，供两次更新之间读取。
    Eigen::Quaterniond qNbRef = Eigen::Quaterniond::Identity();
    AttitudeRateCommand attitudeCommand;
    std::size_t numAttitudeControlUpdates = 0U;
  };

  struct BodyRateSample
  {
    double timeS;
    StateVector state;
    HeldBodyRateControl control;
    bool controlUpdated;
    double rawQuaternionNormError;
    bool attitudeUpdated;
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

    // G 按原周二 C 配置 ZYX 欧拉角目标，进入控制器前统一使用四元数。
    BodyRateCase attitudeStep;
    attitudeStep.name = "attitude_step";
    attitudeStep.model = makeBodyRateModelParameters();
    attitudeStep.enableAttitudeControl = true;
    attitudeStep.referenceStartStep = 1000U;
    attitudeStep.numIntegrationSteps = 10000U;
    const double rollRad = 8.0 * kDegreesToRadians;
    const double pitchRad = -6.0 * kDegreesToRadians;
    const double yawRad = 10.0 * kDegreesToRadians;
    attitudeStep.qNbRefAfterStep =
        Eigen::AngleAxisd(yawRad, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(pitchRad, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(rollRad, Eigen::Vector3d::UnitX());
    return {compatibility, mixedStep, attitudeStep};
  }

  // G：只做状态快照，不推进状态，也不计算新的控制请求。
  BodyRateSample makeBodyRateSample(double timeS, const StateVector &state, const HeldBodyRateControl &control, bool controlUpdated, double rawQuaternionNormError, bool attitudeUpdated)
  {
    if (!std::isfinite(timeS) || state.size() != 17 || !state.allFinite() || !std::isfinite(rawQuaternionNormError) || rawQuaternionNormError < 0.0)
    {
      throw std::invalid_argument("body-rate sample requires finite time and a finite 17-state vector");
    }
    return BodyRateSample{timeS, state, control, controlUpdated, rawQuaternionNormError, attitudeUpdated};
  }

  std::vector<BodyRateSample> runBodyRateCase(const BodyRateCase &caseDefinition)
  {
    // ===== 内环及姿态串级仿真，H/G 来源见各段注释 =====
    // 准备：makeBodyRateInitialState、BodyRatePiController、HeldBodyRateControl、
    // 四桨保持命令、样本容器。每个工况的积分贡献从零开始。
    //
    // 循环步索引 [0, numIntegrationSteps)：
    // - 时间由步索引乘 integrationStepS 得到。
    // - 姿态工况先按 attitudeEveryNSteps 更新外环，再按 controlEveryNSteps 更新内环。
    // - 两个更新周期均包含 step=0；只有角速度控制拍执行分配和积分更新。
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
    // G 准备外环对象。
    AttitudePController attitudeController(caseDefinition.attitudeController);
    const double controlPeriodS =
        caseDefinition.integrationStepS *
        static_cast<double>(caseDefinition.controlEveryNSteps);

    // G 当前内环与姿态工况均使用固定的悬停总推力，单位 N。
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

      // 每 40 步取余为零的判断来自本人回答（H）；字段接线与开关为 G。
      const bool attitudeUpdated =
          caseDefinition.enableAttitudeControl &&
          step % caseDefinition.attitudeEveryNSteps == 0U;
      if (attitudeUpdated)
      {
        // G 参考切换沿用既有步索引规则，状态按 wxyz 构造当前姿态。
        if (step >= caseDefinition.referenceStartStep)
        {
          heldControl.qNbRef = caseDefinition.qNbRefAfterStep;
        }
        else
        {
          heldControl.qNbRef = Eigen::Quaterniond::Identity();
        }
        const Eigen::Quaterniond qNb{
            state(6), state(7), state(8), state(9)};

        // 两个实参沿用本人在字段和接口提示下的回答（H）。
        heldControl.attitudeCommand = attitudeController.compute(
            heldControl.qNbRef, qNb);

        // 限幅后参考的成员路径沿用本人在接口提示下的回答（H）。
        heldControl.referenceRateRadps =
            heldControl.attitudeCommand.limitedReferenceRateRadps;
        ++heldControl.numAttitudeControlUpdates; // G 更新计数。
      }

      if (controlUpdated)
      {
        // G 按工况选择参考来源；姿态工况读取上方外环保存的角速度参考。
        if (!caseDefinition.enableAttitudeControl)
        {
          // 参考条件沿用已审查的原周一工况。
          if (step >= caseDefinition.referenceStartStep)
          {
            heldControl.referenceRateRadps = caseDefinition.referenceAfterStepRadps;
          }
          else
          {
            heldControl.referenceRateRadps.setZero();
          }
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
          timeS, state, heldControl, controlUpdated, sampleRawQuaternionNormError, attitudeUpdated));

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
        durationS, state, heldControl, false, sampleRawQuaternionNormError, false));
    return samples;
    // ===== 内环及姿态串级仿真结束 =====
  }

  // G 验收使用当前姿态的最短旋转角，q 与 -q 给出相同结果；返回单位 rad。
  double shortestAttitudeErrorRad(const Eigen::Quaterniond &qNbRef, const Eigen::Quaterniond &qNb)
  {
    const Eigen::Quaterniond qNbRefUnit = normalizeQuaternion(qNbRef);
    const Eigen::Quaterniond qNbUnit = normalizeQuaternion(qNb);
    const Eigen::Quaterniond errorQuaternion = normalizeQuaternion(qNbUnit.inverse() * qNbRefUnit);
    return 2.0 * std::atan2(errorQuaternion.vec().norm(), std::abs(errorQuaternion.w()));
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
    const std::size_t expectedAttitudeUpdates = caseDefinition.enableAttitudeControl
                                                  ? (caseDefinition.numIntegrationSteps + caseDefinition.attitudeEveryNSteps - 1U) / caseDefinition.attitudeEveryNSteps
                                                  : 0U;
    const double durationS = static_cast<double>(caseDefinition.numIntegrationSteps) * caseDefinition.integrationStepS;
    Eigen::Vector3d maxTailErrorRadps = Eigen::Vector3d::Zero();
    double maxTailAttitudeErrorRad = 0.0;
    double maxTailRateNormRadps = 0.0;
    double maxQuaternionNormError = 0.0;
    double maxRawQuaternionNormError = 0.0;
    double maxLegacyRequestDifferenceNm = 0.0;
    double maxCommandHoldDifferenceRadps = 0.0;
    double maxRateReferenceHoldDifferenceRadps = 0.0;
    std::size_t observedUpdates = 0U;
    std::size_t observedAttitudeUpdates = 0U;
    std::size_t attitudeLimitedUpdates = 0U;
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
      const bool expectedAttitudeUpdated = caseDefinition.enableAttitudeControl && index < caseDefinition.numIntegrationSteps && index % caseDefinition.attitudeEveryNSteps == 0U;
      if (expectedControlUpdated)
      {
        ++observedUpdates;
      }
      if (expectedAttitudeUpdated)
      {
        ++observedAttitudeUpdates;
      }
      const double expectedTimeS = static_cast<double>(index) * caseDefinition.integrationStepS;
      checksOk = checksOk && std::abs(sample.timeS - expectedTimeS) <= 1e-12 && sample.controlUpdated == expectedControlUpdated && sample.control.numControlUpdates == observedUpdates;
      checksOk = checksOk && sample.attitudeUpdated == expectedAttitudeUpdated && sample.control.numAttitudeControlUpdates == observedAttitudeUpdates;
      const std::size_t referenceIndex = index == caseDefinition.numIntegrationSteps ? index - 1U : index;
      if (caseDefinition.enableAttitudeControl)
      {
        if (!sample.control.qNbRef.coeffs().allFinite() ||
            !sample.control.attitudeCommand.errorQuaternion.coeffs().allFinite() ||
            !sample.control.attitudeCommand.rawReferenceRateRadps.allFinite() ||
            !sample.control.attitudeCommand.limitedReferenceRateRadps.allFinite())
        {
          throw std::runtime_error("attitude reference and diagnostics must be finite");
        }
        Eigen::Quaterniond expectedQNbRef = Eigen::Quaterniond::Identity();
        if (referenceIndex >= caseDefinition.referenceStartStep)
        {
          expectedQNbRef = caseDefinition.qNbRefAfterStep;
        }
        checksOk = checksOk && shortestAttitudeErrorRad(expectedQNbRef, sample.control.qNbRef) <= 1e-12;
        checksOk = checksOk && (sample.control.referenceRateRadps - sample.control.attitudeCommand.limitedReferenceRateRadps).norm() <= 1e-12;
        checksOk = checksOk && (sample.control.referenceRateRadps.cwiseAbs().array() <= caseDefinition.attitudeController.maxAbsReferenceRateRadps.array() + 1e-12).all();
        if (index > 0U && !expectedAttitudeUpdated)
        {
          const double holdDifferenceRadps =
              (sample.control.referenceRateRadps - samples[index - 1U].control.referenceRateRadps).cwiseAbs().maxCoeff();
          maxRateReferenceHoldDifferenceRadps = std::max(maxRateReferenceHoldDifferenceRadps, holdDifferenceRadps);
        }
        if (expectedAttitudeUpdated &&
            (sample.control.attitudeCommand.rawReferenceRateRadps - sample.control.attitudeCommand.limitedReferenceRateRadps).cwiseAbs().maxCoeff() > 1e-10)
        {
          ++attitudeLimitedUpdates;
        }
      }
      else
      {
        Eigen::Vector3d expectedReferenceRadps = Eigen::Vector3d::Zero();
        if (referenceIndex >= caseDefinition.referenceStartStep)
        {
          expectedReferenceRadps = caseDefinition.referenceAfterStepRadps;
        }
        checksOk = checksOk && (sample.control.referenceRateRadps - expectedReferenceRadps).norm() <= 1e-12;
      }
      const Eigen::Vector4d commandRadps = sample.control.allocation.commandRotorSpeedRadps;
      checksOk = checksOk && (commandRadps.array() >= 0.0).all() && (commandRadps.array() <= caseDefinition.model.actuator.maxRotorSpeedRadps).all() && (sample.state.tail<4>().array() >= 0.0).all() && (sample.control.command.limitedMomentNm.cwiseAbs().array() <= caseDefinition.controller.maxAbsMomentNm.array() + 1e-12).all() && (sample.control.integralAfterNm.cwiseAbs().array() <= caseDefinition.controller.maxAbsIntegralMomentNm.array() + 1e-12).all();
      if (index > 0U && !expectedControlUpdated)
      {
        const double holdDifferenceRadps = (commandRadps - samples[index - 1U].control.allocation.commandRotorSpeedRadps).cwiseAbs().maxCoeff();
        maxCommandHoldDifferenceRadps = std::max(maxCommandHoldDifferenceRadps, holdDifferenceRadps);
      }
      maxQuaternionNormError = std::max(maxQuaternionNormError, std::abs(sample.state.segment<4>(6).norm() - 1.0));
      maxRawQuaternionNormError = std::max(maxRawQuaternionNormError, sample.rawQuaternionNormError);
      if (sample.timeS >= durationS - 1.0)
      {
        if (caseDefinition.enableAttitudeControl)
        {
          const Eigen::Quaterniond qNb{
              sample.state(6), sample.state(7), sample.state(8), sample.state(9)};
          maxTailAttitudeErrorRad = std::max(
              maxTailAttitudeErrorRad, shortestAttitudeErrorRad(caseDefinition.qNbRefAfterStep, qNb));
          maxTailRateNormRadps = std::max(maxTailRateNormRadps, sample.state.segment<3>(10).norm());
        }
        else
        {
          const Eigen::Vector3d errorRadps = caseDefinition.referenceAfterStepRadps - sample.state.segment<3>(10);
          maxTailErrorRadps = maxTailErrorRadps.cwiseMax(errorRadps.cwiseAbs());
        }
      }
      if (expectedControlUpdated)
      {
        // G 核对同一时刻的内环确实使用当前保存的外环参考与本拍反馈。
        const Eigen::Vector3d expectedRateErrorRadps = sample.control.referenceRateRadps - sample.state.segment<3>(10);
        checksOk = checksOk && (sample.control.command.rateErrorRadps - expectedRateErrorRadps).norm() <= 1e-12;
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
    checksOk = checksOk && firstActualWrench.momentBodyNm.norm() <= 1e-10 &&
               observedUpdates == expectedUpdates && observedAttitudeUpdates == expectedAttitudeUpdates &&
               maxQuaternionNormError <= 1e-12 && maxRawQuaternionNormError <= 1e-12 &&
               maxCommandHoldDifferenceRadps <= 1e-12;
    if (caseDefinition.enableAttitudeControl)
    {
      checksOk = checksOk && maxTailAttitudeErrorRad <= 1.5 * kDegreesToRadians && maxTailRateNormRadps <= 0.06 && maxRateReferenceHoldDifferenceRadps <= 1e-12;
    }
    else
    {
      Eigen::Vector3d expectedFirstRawMomentNm{0.0432, -0.0252, 0.0240};
      if (caseDefinition.compareWithLegacyRollP)
      {
        expectedFirstRawMomentNm = Eigen::Vector3d{0.04, 0.0, 0.0};
      }
      checksOk = checksOk && (firstStepSample.control.command.rawMomentNm - expectedFirstRawMomentNm).norm() <= 1e-10;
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
    }

    std::cout << std::setprecision(10) << "case=" << caseDefinition.name
              << " integration_steps=" << caseDefinition.numIntegrationSteps
              << " samples=" << samples.size()
              << " control_updates=" << observedUpdates
              << " expected_control_updates=" << expectedUpdates;
    if (caseDefinition.enableAttitudeControl)
    {
      const Eigen::Quaterniond finalQNb{
          samples.back().state(6), samples.back().state(7), samples.back().state(8), samples.back().state(9)};
      std::cout << " attitude_updates=" << observedAttitudeUpdates
                << " expected_attitude_updates=" << expectedAttitudeUpdates
                << " max_tail_attitude_error_deg=" << maxTailAttitudeErrorRad * kRadiansToDegrees
                << " max_tail_rate_norm_radps=" << maxTailRateNormRadps
                << " final_attitude_error_deg=" << shortestAttitudeErrorRad(caseDefinition.qNbRefAfterStep, finalQNb) * kRadiansToDegrees
                << " first_reference_rate_radps=[" << firstStepSample.control.referenceRateRadps.transpose() << ']'
                << " max_rate_reference_hold_difference_radps=" << maxRateReferenceHoldDifferenceRadps
                << " attitude_limited_updates=" << attitudeLimitedUpdates;
    }
    else
    {
      std::cout << " max_tail_error_radps=[" << maxTailErrorRadps.transpose() << ']';
    }

    std::cout << " final_rate_radps=[" << samples.back().state.segment<3>(10).transpose() << ']'
              << " first_raw_moment_nm=[" << firstStepSample.control.command.rawMomentNm.transpose() << ']'
              << " first_actual_moment_nm=[" << firstActualWrench.momentBodyNm.transpose() << ']'
              << " max_quaternion_norm_error=" << maxQuaternionNormError
              << " max_raw_quaternion_norm_error=" << maxRawQuaternionNormError
              << " max_command_hold_difference_radps=" << maxCommandHoldDifferenceRadps
              << " controller_limited_updates=" << controllerLimitedUpdates
              << " allocation_clipped_updates=" << allocationClippedUpdates;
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
                  << "Cases: rate_p_compatibility, body_rate_step, attitude_step\n"
                  << "No arguments: body_rate_step summary. --validate alone: all cases.\n";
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
