#pragma once

#include <Eigen/Core>

#include "core/rigid_body_dynamics.hpp"

namespace aerial_control
{

  // 固定 X 构型：1 前右、2 后右、3 后左、4 前左。
  // 机体系采用 FRD，四个旋翼对机体的反扭矩符号为 [+1, -1, +1, -1]。
  struct QuadrotorActuatorParameters
  {
    double armLengthM;                           // 质心到电机的距离 L，单位：m。
    double thrustCoefficientNPerRadpsSquared;    // 推力系数 k_F，单位：N/(rad/s)^2。
    double torqueCoefficientNmPerRadpsSquared;   // 反扭矩大小系数 k_Q，单位：N*m/(rad/s)^2。
    double maxRotorSpeedRadps;                   // 后续静态分配的命令转速上限，单位：rad/s。
  };

  // 输入按编号排列的四个实际转速大小，单位：rad/s，必须非负且有限。
  // 返回总推力大小（N）和 FRD 机体系力矩（N*m），复用已有 RigidBodyInput。
  // 这是代数映射，不积分状态，也不按命令上限裁剪输入的实际转速。
  // 输入、参数或计算结果不合法时，抛出 std::invalid_argument。
  RigidBodyInput rotorSpeedsToWrench(
      const Eigen::Vector4d &rotorSpeedRadps,
      const QuadrotorActuatorParameters &parameters);

  // 静态分配的返回接口由 Codex 整理（G），保留请求、处理过程和静态结果。
  struct StaticAllocationResult
  {
    RigidBodyInput requestedWrench;           // 原始总推力与机体系力矩请求。
    Eigen::Vector4d rawRotorThrustN;          // 解 B*f=request 后的原始单桨推力，可能越界。
    Eigen::Vector4d limitedRotorThrustN;      // 限幅后的单桨目标推力，单位：N。
    Eigen::Vector4d commandRotorSpeedRadps;   // 对应的命令转速，单位：rad/s。
    RigidBodyInput reconstructedWrench;       // 由限幅后推力静态重构的总推力与力矩。

    // 残差统一定义为“请求减去静态重构输出”，推力和力矩分别保留各自单位。
    double thrustResidualN;
    Eigen::Vector3d momentResidualNm;         // FRD 机体系，单位：N*m。
    bool isFeasible;                         // 静态重构是否在各分量容差内实现请求。
  };

  // 请求总推力与机体系力矩，返回原始/限幅后推力、命令转速及重构诊断。
  // 不读取或推进实际电机状态；静态重构输出不等于电机滞后过程中的即时输出。
  // 推力残差容差为 1e-10 N，各轴力矩残差容差为 1e-10 N*m，逐分量判断 isFeasible。
  // 不可实现请求仍返回限幅结果和残差；非法参数、非有限输入或数值异常抛出 std::invalid_argument。
  StaticAllocationResult allocateStaticWrench(
      const RigidBodyInput &requestedWrench,
      const QuadrotorActuatorParameters &parameters);

} // namespace aerial_control
