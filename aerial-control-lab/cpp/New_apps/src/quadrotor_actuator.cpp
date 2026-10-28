#include "core/quadrotor_actuator.hpp"

#include <Eigen/LU>

#include <cmath>
#include <stdexcept>

namespace aerial_control
{

  RigidBodyInput rotorSpeedsToWrench(const Eigen::Vector4d &rotorSpeedRadps, const QuadrotorActuatorParameters &parameters)
  {
    // 普通参数检查由 Codex 提供；几何与平方关系的计算核心分步补充。
    if (!std::isfinite(parameters.armLengthM) || parameters.armLengthM <= 0.0 || !std::isfinite(parameters.thrustCoefficientNPerRadpsSquared) || parameters.thrustCoefficientNPerRadpsSquared <= 0.0 || !std::isfinite(parameters.torqueCoefficientNmPerRadpsSquared) || parameters.torqueCoefficientNmPerRadpsSquared <= 0.0 || !std::isfinite(parameters.maxRotorSpeedRadps) || parameters.maxRotorSpeedRadps <= 0.0)
    {
      throw std::invalid_argument("quadrotor actuator parameters must be positive and finite");
    }

    // 本模型使用转速大小；旋向符号由固定构型单独定义。
    if (!rotorSpeedRadps.allFinite() || (rotorSpeedRadps.array() < 0.0).any())
    {
      throw std::invalid_argument("actual rotor speed magnitudes must be non-negative and finite");
    }

    // 第一步：由四个实际转速分别计算单桨推力。
    Eigen::Vector4d rotorThrustN = Eigen::Vector4d::Zero();
    for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
    {
      // 按编号保存该电机实际转速对应的推力。
      rotorThrustN(rotor) = parameters.thrustCoefficientNPerRadpsSquared * std::pow(rotorSpeedRadps(rotor), 2);
    }

    // 有限转速与系数仍可能在平方、乘法中溢出。
    if (!rotorThrustN.allFinite())
    {
      throw std::invalid_argument("computed rotor thrusts must be finite");
    }

    // 第二步（Codex 直接补充，G）：构造固定 X 构型的 B 矩阵。
    // 行顺序为 [T, Mx, My, Mz]，列顺序为 [f1, f2, f3, f4]。
    const double a = parameters.armLengthM / std::sqrt(2.0);
    const double gamma = parameters.torqueCoefficientNmPerRadpsSquared / parameters.thrustCoefficientNPerRadpsSquared;

    Eigen::Matrix4d allocationMatrix;
    allocationMatrix << 1.0, 1.0, 1.0, 1.0, -a, -a, a, a, a, -a, -a, a, gamma, -gamma, gamma, -gamma;

    // 比值运算仍可能溢出，矩阵构造后检查所有系数。
    if (!allocationMatrix.allFinite())
    {
      throw std::invalid_argument("allocation matrix coefficients must be finite");
    }

    // 第三步（Codex 按阅读需要整理，G）：先计算完整的 [T, Mx, My, Mz]。
    const Eigen::Vector4d thrustAndMoment = allocationMatrix * rotorThrustN;
    if (!thrustAndMoment.allFinite())
    {
      throw std::invalid_argument("computed total thrust and body moments must be finite");
    }

    // 第 0 项是总推力，后 3 项依次是机体系滚转、俯仰、偏航力矩。
    RigidBodyInput wrench;
    wrench.totalThrustN = thrustAndMoment(0);
    wrench.momentBodyNm = thrustAndMoment.tail<3>();
    return wrench;
  }

  StaticAllocationResult allocateStaticWrench(const RigidBodyInput &requestedWrench, const QuadrotorActuatorParameters &parameters)
  {
    // 普通参数和有限值检查由 Codex 提供（G）。
    if (!std::isfinite(parameters.armLengthM) || parameters.armLengthM <= 0.0 || !std::isfinite(parameters.thrustCoefficientNPerRadpsSquared) || parameters.thrustCoefficientNPerRadpsSquared <= 0.0 || !std::isfinite(parameters.torqueCoefficientNmPerRadpsSquared) || parameters.torqueCoefficientNmPerRadpsSquared <= 0.0 || !std::isfinite(parameters.maxRotorSpeedRadps) || parameters.maxRotorSpeedRadps <= 0.0)
    {
      throw std::invalid_argument("quadrotor actuator parameters must be positive and finite");
    }

    if (!std::isfinite(requestedWrench.totalThrustN) || !requestedWrench.momentBodyNm.allFinite())
    {
      throw std::invalid_argument("requested thrust and body moments must be finite");
    }

    // 沿用正向映射中已确定的固定 X 构型矩阵（G）。
    const double a = parameters.armLengthM / std::sqrt(2.0);
    const double gamma = parameters.torqueCoefficientNmPerRadpsSquared / parameters.thrustCoefficientNPerRadpsSquared;

    Eigen::Matrix4d allocationMatrix;
    allocationMatrix << 1.0, 1.0, 1.0, 1.0, -a, -a, a, a, a, -a, -a, a, gamma, -gamma, gamma, -gamma;

    if (!allocationMatrix.allFinite())
    {
      throw std::invalid_argument("allocation matrix coefficients must be finite");
    }

    // 本步核心按本人明确要求由 Codex 直接写入（G）。
    // 将请求按 B 矩阵的行顺序排列：[T, Mx, My, Mz]。
    Eigen::Vector4d requestedThrustAndMoment;
    requestedThrustAndMoment << requestedWrench.totalThrustN, requestedWrench.momentBodyNm(0),
     requestedWrench.momentBodyNm(1), requestedWrench.momentBodyNm(2);

    // 求解目标是四个原始单桨推力 f_raw；B 和请求向量 w_req 都已知。
    // 当 B 可逆时，数学上可写成 f_raw = B^(-1)*w_req。
    // 代码采用 LU 分解来解同一个方程，不先构造 B 的逆矩阵。
    // FullPivLU 将 B 在行、列置换后分解为下三角矩阵与上三角矩阵。
    // 这一行只构造并保存矩阵分解；本次请求在下方 solve 时传入。
    // 上述解释由 Codex 按本人要求补充（G）。
    const Eigen::FullPivLU<Eigen::Matrix4d> allocationSolver(allocationMatrix);
    if (!allocationSolver.isInvertible())
    {
      throw std::invalid_argument("allocation matrix must be numerically invertible");
    }

    // solve(w_req) 利用已有分解，依次解两个三角方程，并处理相应置换，得到 f_raw。
    // 求出的仍是 B*f_raw=w_req 的解；四个分量依次对应 1～4 号电机，单位为 N。
    // 原始推力允许为负数或超过上限，暂不裁剪。
    const Eigen::Vector4d rawRotorThrustN = allocationSolver.solve(requestedThrustAndMoment);
    if (!rawRotorThrustN.allFinite())
    {
      throw std::invalid_argument("computed raw rotor thrusts must be finite");
    }

    const double maxRotorThrustN = parameters.thrustCoefficientNPerRadpsSquared * std::pow(parameters.maxRotorSpeedRadps, 2);
    // 上限的正值与有限性检查由 Codex 补充（G）。
    if (!std::isfinite(maxRotorThrustN) || maxRotorThrustN <= 0.0)
    {
      throw std::invalid_argument("maximum rotor thrust must be positive and finite");
    }

    Eigen::Vector4d limitedRotorThrustN = Eigen::Vector4d::Zero();
    for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
    {
      const double rawThrustN = rawRotorThrustN(rotor);

      // 本人已说明限幅条件，代码按明确要求由 Codex 补充（G）。
      if (rawThrustN < 0.0)
      {
        limitedRotorThrustN(rotor) = 0.0;
      }
      else if (rawThrustN > maxRotorThrustN)
      {
        limitedRotorThrustN(rotor) = maxRotorThrustN;
      }
      else
      {
        limitedRotorThrustN(rotor) = rawThrustN;
      }
    }

    // 核心表达式由本人在提示后给出（H）；循环组织和写入由 Codex 完成（G）。
    // 由限幅后推力反解非负命令转速，单位：rad/s，不改写实际电机状态。
    Eigen::Vector4d commandRotorSpeedRadps = Eigen::Vector4d::Zero();
    for (Eigen::Index rotor = 0; rotor < 4; ++rotor)
    {
      const double limitedThrustN = limitedRotorThrustN(rotor);
      commandRotorSpeedRadps(rotor) = std::sqrt(limitedThrustN / parameters.thrustCoefficientNPerRadpsSquared);
    }

    // 有限值检查由 Codex 补充（G），防止除法等计算产生非有限结果。
    if (!commandRotorSpeedRadps.allFinite())
    {
      throw std::invalid_argument("computed command rotor speeds must be finite");
    }

    // 本人在给定矩阵、输入向量和骨架后完成重构乘法（H）。
    const Eigen::Vector4d reconstructedThrustAndMoment = allocationMatrix * limitedRotorThrustN;
    // 重构结果的有限值检查由 Codex 补充（G）。
    if (!reconstructedThrustAndMoment.allFinite())
    {
      throw std::invalid_argument("reconstructed thrust and body moments must be finite");
    }

    // 提取字段沿用正向映射的已有写法，骨架记 G。
    RigidBodyInput reconstructedWrench;
    reconstructedWrench.totalThrustN = reconstructedThrustAndMoment(0);
    reconstructedWrench.momentBodyNm = reconstructedThrustAndMoment.tail<3>();

    // 残差计算按本人明确要求由 Codex 补充（G）。
    // 比较请求与限幅后的静态重构输出，统一采用“请求减去重构”。
    // 这里的残差是总推力和机体系力矩的差，不是四个单桨推力的直接差值。
    const double thrustResidualN =
        requestedWrench.totalThrustN - reconstructedWrench.totalThrustN;
    const Eigen::Vector3d momentResidualNm =
        requestedWrench.momentBodyNm - reconstructedWrench.momentBodyNm;

    // 有限值检查由 Codex 补充（G）；两个有限数相减仍可能溢出。
    if (!std::isfinite(thrustResidualN) || !momentResidualNm.allFinite())
    {
      throw std::invalid_argument("thrust and body moment residuals must be finite");
    }

    // 按各自单位的容差判断请求是否实现，不直接用浮点数是否等于零作判断。
    // 若要确认单桨推力是否被裁剪，可直接核对 rawRotorThrustN 与 limitedRotorThrustN。
    // 本步判断按本人明确要求由 Codex 完成（G），阈值沿用第十周计划。
    const double thrustToleranceN = 1e-10;
    const double momentToleranceNm = 1e-10;
    const bool isFeasible =
        std::abs(thrustResidualN) <= thrustToleranceN &&
        std::abs(momentResidualNm(0)) <= momentToleranceNm &&
        std::abs(momentResidualNm(1)) <= momentToleranceNm &&
        std::abs(momentResidualNm(2)) <= momentToleranceNm;

    // 按既定接口组织完整返回值，字段赋值由 Codex 完成（G）。
    StaticAllocationResult result{};
    result.requestedWrench = requestedWrench;
    result.rawRotorThrustN = rawRotorThrustN;
    result.limitedRotorThrustN = limitedRotorThrustN;
    result.commandRotorSpeedRadps = commandRotorSpeedRadps;
    result.reconstructedWrench = reconstructedWrench;
    result.thrustResidualN = thrustResidualN;
    result.momentResidualNm = momentResidualNm;
    result.isFeasible = isFeasible;
    return result;
  }

} // namespace aerial_control
