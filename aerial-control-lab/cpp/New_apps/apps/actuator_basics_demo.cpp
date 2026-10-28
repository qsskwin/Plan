#include "core/motor_lag.hpp"
#include "core/quadrotor_actuator.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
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

namespace
{
  struct MotorSpeedSample
  {
    double timeS;
    aerial_control::StateVector rotorSpeedRadps;
  };

  std::filesystem::path createMotorResultDirectory()
  {
    // 按本源文件在仓库中的位置定位项目，不依赖插件运行时的工作目录。
    const std::filesystem::path sourceFile = std::filesystem::absolute(__FILE__);
    const std::filesystem::path appsDirectory = sourceFile.parent_path();
    const std::filesystem::path newAppsDirectory = appsDirectory.parent_path();
    const std::filesystem::path cppDirectory = newAppsDirectory.parent_path();
    const std::filesystem::path projectDirectory = cppDirectory.parent_path();
    if (!std::filesystem::is_regular_file(projectDirectory / "CMakeLists.txt"))
    {
      throw std::runtime_error("cannot locate the project directory for motor CSV export");
    }

    const std::filesystem::path resultRoot = projectDirectory / "docs" / "week10" / "actuator";
    std::filesystem::create_directories(resultRoot);
    const auto runId = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count();
    // 仅使用新建成功的目录，已有结果不覆盖。
    for (std::size_t attempt = 0U; attempt < 100U; ++attempt)
    {
      const std::string directoryName = "run-" + std::to_string(runId) + "-" + std::to_string(attempt);
      const std::filesystem::path runDirectory = resultRoot / directoryName;
      if (std::filesystem::create_directory(runDirectory))
      {
        return runDirectory;
      }
    }
    throw std::runtime_error("cannot create a new motor result directory");
  }

  void writeMotorTrajectoryCsvHeader(std::ostream &output)
  {
    output << "time_constant_s,time_s,integration_step_s,thrust_coefficient_n_per_radps_squared,"
              "command_1_radps,command_2_radps,command_3_radps,command_4_radps,"
              "rotor_speed_1_radps,rotor_speed_2_radps,rotor_speed_3_radps,rotor_speed_4_radps,"
              "thrust_1_n,thrust_2_n,thrust_3_n,thrust_4_n\n";
  }

  void writeMotorTrajectoryCsvSamples(
      std::ostream &output,
      const std::vector<MotorSpeedSample> &samples,
      const aerial_control::MotorLagParameters &parameters,
      const Eigen::Vector4d &heldCommandRadps,
      double stepS,
      double thrustCoefficientNPerRadpsSquared)
  {
    for (const MotorSpeedSample &sample : samples)
    {
      output << parameters.timeConstantS << ',' << sample.timeS
             << ',' << stepS << ',' << thrustCoefficientNPerRadpsSquared;
      for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
      {
        output << ',' << heldCommandRadps(rotor);
      }
      for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
      {
        output << ',' << sample.rotorSpeedRadps(rotor);
      }
      // 每个电机的推力由本时刻实际转速计算，命令转速单独保存。
      for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
      {
        const double actualSpeedRadps = sample.rotorSpeedRadps(rotor);
        const double actualThrustN = thrustCoefficientNPerRadpsSquared * actualSpeedRadps * actualSpeedRadps;
        if (!std::isfinite(actualThrustN))
        {
          throw std::runtime_error("exported motor thrust must be finite");
        }
        output << ',' << actualThrustN;
      }
      output << '\n';
    }
  }
  // 以下固定工况组织、输出与 CSV 由 Codex 提供（G），复用已有分配器。
  void writeStaticWrenchCsvFields(std::ostream &output, const aerial_control::RigidBodyInput &wrench)
  {
    output << ',' << wrench.totalThrustN;
    for (Eigen::Index axis = 0; axis < 3; ++axis)
    {
      output << ',' << wrench.momentBodyNm(axis);
    }
  }

  void writeStaticRotorCsvFields(std::ostream &output, const Eigen::Vector4d &values)
  {
    for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
    {
      output << ',' << values(rotor);
    }
  }

  void runStaticAllocationDemo(const std::filesystem::path &runDirectory)
  {
    using namespace aerial_control;
    struct StaticAllocationCase
    {
      const char *name;
      RigidBodyInput requestedWrench;
    };

    // 与电机响应实验独立，不读取实际电机状态，也不推进刚体。
    const QuadrotorActuatorParameters parameters{0.2, 1e-5, 2e-7, 1000.0};
    const std::array<StaticAllocationCase, 5> cases{{
        {"hover", {14.709975, Eigen::Vector3d::Zero()}},
        {"roll", {14.709975, Eigen::Vector3d{0.1, 0.0, 0.0}}},
        {"pitch", {14.709975, Eigen::Vector3d{0.0, 0.1, 0.0}}},
        {"yaw", {14.709975, Eigen::Vector3d{0.0, 0.0, 0.02}}},
        {"infeasible_roll", {4.0, Eigen::Vector3d{1.0, 0.0, 0.0}}}}};

    const std::filesystem::path partialCsvPath = runDirectory / "static_allocation.partial.csv";
    const std::filesystem::path finalCsvPath = runDirectory / "static_allocation.csv";
    std::ofstream allocationCsv(partialCsvPath);
    allocationCsv.exceptions(std::ios::failbit | std::ios::badbit);
    allocationCsv.imbue(std::locale::classic());
    allocationCsv << std::setprecision(std::numeric_limits<double>::max_digits10);
    allocationCsv << "case_name,arm_length_m,thrust_coefficient_n_per_radps_squared,"
                     "torque_coefficient_nm_per_radps_squared,max_rotor_speed_radps,"
                     "requested_thrust_n,requested_moment_x_nm,requested_moment_y_nm,requested_moment_z_nm,"
                     "raw_thrust_1_n,raw_thrust_2_n,raw_thrust_3_n,raw_thrust_4_n,"
                     "limited_thrust_1_n,limited_thrust_2_n,limited_thrust_3_n,limited_thrust_4_n,"
                     "command_1_radps,command_2_radps,command_3_radps,command_4_radps,"
                     "reconstructed_thrust_n,reconstructed_moment_x_nm,reconstructed_moment_y_nm,reconstructed_moment_z_nm,"
                     "thrust_residual_n,moment_residual_x_nm,moment_residual_y_nm,moment_residual_z_nm,is_feasible\n";

    for (const StaticAllocationCase &caseDefinition : cases)
    {
      const StaticAllocationResult result = allocateStaticWrench(caseDefinition.requestedWrench, parameters);

      allocationCsv << caseDefinition.name << ',' << parameters.armLengthM
                    << ',' << parameters.thrustCoefficientNPerRadpsSquared
                    << ',' << parameters.torqueCoefficientNmPerRadpsSquared
                    << ',' << parameters.maxRotorSpeedRadps;
      writeStaticWrenchCsvFields(allocationCsv, result.requestedWrench);
      writeStaticRotorCsvFields(allocationCsv, result.rawRotorThrustN);
      writeStaticRotorCsvFields(allocationCsv, result.limitedRotorThrustN);
      writeStaticRotorCsvFields(allocationCsv, result.commandRotorSpeedRadps);
      writeStaticWrenchCsvFields(allocationCsv, result.reconstructedWrench);
      allocationCsv << ',' << result.thrustResidualN;
      for (Eigen::Index axis = 0; axis < 3; ++axis)
      {
        allocationCsv << ',' << result.momentResidualNm(axis);
      }
      allocationCsv << ',' << (result.isFeasible ? 1 : 0) << '\n';

      // 清楚标注静态请求、命令和重构量；这里没有即时实际电机输出。
      std::cout << std::setprecision(12)
                << "\nstatic_case=" << caseDefinition.name << '\n'
                << " requested_thrust_n=" << result.requestedWrench.totalThrustN
                << " requested_moment_body_nm=" << result.requestedWrench.momentBodyNm.transpose() << '\n'
                << " raw_rotor_thrust_n=" << result.rawRotorThrustN.transpose() << '\n'
                << " limited_rotor_thrust_n=" << result.limitedRotorThrustN.transpose() << '\n'
                << " command_rotor_speed_radps=" << result.commandRotorSpeedRadps.transpose() << '\n'
                << " reconstructed_thrust_n=" << result.reconstructedWrench.totalThrustN
                << " reconstructed_moment_body_nm=" << result.reconstructedWrench.momentBodyNm.transpose() << '\n'
                << " thrust_residual_n=" << result.thrustResidualN
                << " moment_residual_nm=" << result.momentResidualNm.transpose() << '\n'
                << " is_feasible=" << (result.isFeasible ? "true" : "false") << '\n';
    }

    // 完整写入并关闭文件后再生成最终文件名，沿用每次独立新建的结果目录。
    allocationCsv.flush();
    allocationCsv.close();
    std::filesystem::rename(partialCsvPath, finalCsvPath);
    std::cout << "static_allocation_csv=" << finalCsvPath.generic_string() << '\n';
  }
} // 匿名命名空间

int main()
{
  try
  {
    using namespace aerial_control;

    // 教学推力系数，单位为 N/(rad/s)^2，未作实测标定。
    const double thrustCoefficientNPerRadpsSquared = 1e-5;
    const std::filesystem::path runDirectory = createMotorResultDirectory();
    const std::filesystem::path partialCsvPath = runDirectory / "motor_trajectory.partial.csv";
    const std::filesystem::path finalCsvPath = runDirectory / "motor_trajectory.csv";
    std::ofstream trajectoryCsv(partialCsvPath);
    trajectoryCsv.exceptions(std::ios::failbit | std::ios::badbit);
    trajectoryCsv.imbue(std::locale::classic());
    trajectoryCsv << std::setprecision(std::numeric_limits<double>::max_digits10);
    writeMotorTrajectoryCsvHeader(trajectoryCsv);

    const std::array<double, 2> timeConstantsS{0.05, 0.10};
    for (const double timeConstantS : timeConstantsS)
    {
      // 每组均从零转速重新开始，使用相同命令、步长和积分次数。
      const StateVector initialRotorSpeedRadps = StateVector::Zero(4);
      StateVector rotorSpeedRadps = initialRotorSpeedRadps;
      const Eigen::Vector4d heldCommandRadps = Eigen::Vector4d::Constant(600.0);
      const MotorLagParameters parameters{timeConstantS};
      const double stepS = 0.001;
      const std::size_t numIntegrationSteps = 300U;

      // 复用已有回调形式，让 RK4 在每个中间状态处重新计算导数。
      const DerivativeFunction dynamicsCallback =
          [parameters, heldCommandRadps](double evaluationTimeS, const StateVector &evaluationState) -> StateVector
      {
        return motorSpeedDerivative(evaluationTimeS, evaluationState, heldCommandRadps, parameters);
      };

      // 先保存零时刻的初始状态，再保存每次完整推进后的状态副本。
      std::vector<MotorSpeedSample> samples;
      samples.reserve(numIntegrationSteps + 1U);
      samples.push_back({0.0, rotorSpeedRadps});

      // 每一步从索引对应的起始时刻推进，并把新状态用于下一步。
      for (std::size_t step = 0U; step < numIntegrationSteps; ++step)
      {
        const double timeS = static_cast<double>(step) * stepS;
        rotorSpeedRadps = rk4Step(dynamicsCallback, timeS, rotorSpeedRadps, stepS);
        const double nextTimeS = static_cast<double>(step + 1U) * stepS;
        samples.push_back({nextTimeS, rotorSpeedRadps});
      }

      // 按各个实际保存时刻计算恒定命令解析解，比较全部四个转速分量。
      const StateVector initialSpeedDifferenceRadps = initialRotorSpeedRadps - heldCommandRadps;
      double maxSpeedErrorRadps = 0.0;
      double maxErrorTimeS = 0.0;
      for (const MotorSpeedSample &sample : samples)
      {
        const double decay = std::exp(-sample.timeS / parameters.timeConstantS);
        const StateVector expectedRotorSpeedRadps = heldCommandRadps + initialSpeedDifferenceRadps * decay;
        const StateVector speedErrorRadps = sample.rotorSpeedRadps - expectedRotorSpeedRadps;
        const double sampleMaxErrorRadps = speedErrorRadps.cwiseAbs().maxCoeff();
        if (!expectedRotorSpeedRadps.allFinite() || !speedErrorRadps.allFinite())
        {
          throw std::runtime_error("analytical motor speed comparison must be finite");
        }
        if (sampleMaxErrorRadps > maxSpeedErrorRadps)
        {
          maxSpeedErrorRadps = sampleMaxErrorRadps;
          maxErrorTimeS = sample.timeS;
        }
      }

      if (samples.size() != numIntegrationSteps + 1U || maxSpeedErrorRadps > 1e-6)
      {
        throw std::runtime_error("motor trajectory sample count or analytical error check failed");
      }

      // 两组时间常数均落在保存网格上，读取对应的实际样本并检查时间匹配。
      const double timeConstantStep = parameters.timeConstantS / stepS;
      const std::size_t timeConstantIndex = static_cast<std::size_t>(std::llround(timeConstantStep));
      const MotorSpeedSample &timeConstantSample = samples.at(timeConstantIndex);
      if (std::abs(timeConstantSample.timeS - parameters.timeConstantS) > 1e-12)
      {
        throw std::runtime_error("time constant must match a saved motor sample");
      }

      // 本实验四通道配置相同，以一号电机展示实际转速对应的推力。
      const double actualSpeedAtTauRadps = timeConstantSample.rotorSpeedRadps(0);
      const double steadySpeedRadps = heldCommandRadps(0);
      const double actualThrustAtTauN = thrustCoefficientNPerRadpsSquared * actualSpeedAtTauRadps * actualSpeedAtTauRadps;
      const double steadyThrustN = thrustCoefficientNPerRadpsSquared * steadySpeedRadps * steadySpeedRadps;
      const double speedRatioAtTau = actualSpeedAtTauRadps / steadySpeedRadps;
      const double thrustRatioAtTau = actualThrustAtTauN / steadyThrustN;

      writeMotorTrajectoryCsvSamples(
          trajectoryCsv, samples, parameters, heldCommandRadps, stepS, thrustCoefficientNPerRadpsSquared);

      // 输出时间常数，明确区分基准组与对照组。
      const double finalTimeS = static_cast<double>(numIntegrationSteps) * stepS;
      std::cout << std::setprecision(12)
                << "time_constant_s=" << parameters.timeConstantS
                << " time_s=" << finalTimeS
                << " rotor_speed_radps=" << rotorSpeedRadps.transpose() << '\n';
      std::cout << "time_constant_s=" << parameters.timeConstantS
                << " samples=" << samples.size()
                << " max_speed_error_radps=" << maxSpeedErrorRadps
                << " max_error_time_s=" << maxErrorTimeS
                << " validation=PASS\n";
      std::cout << "time_constant_s=" << parameters.timeConstantS
                << " at_tau_time_s=" << timeConstantSample.timeS
                << " rotor=1"
                << " rotor_speed_radps=" << actualSpeedAtTauRadps
                << " actual_thrust_n=" << actualThrustAtTauN
                << " speed_ratio=" << speedRatioAtTau
                << " thrust_ratio=" << thrustRatioAtTau << '\n';
    }

    // 两组检查通过且文件完整关闭后，才将临时 CSV 标为最终结果。
    trajectoryCsv.flush();
    trajectoryCsv.close();
    std::filesystem::rename(partialCsvPath, finalCsvPath);
    std::cout << "trajectory_csv=" << finalCsvPath.generic_string() << '\n';
    runStaticAllocationDemo(runDirectory);
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "[FAIL] actuator_basics_demo: " << error.what() << '\n';
    return 1;
  }
}
