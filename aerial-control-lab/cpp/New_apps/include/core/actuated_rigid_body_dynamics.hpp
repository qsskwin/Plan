#pragma once

#include <Eigen/Core>

#include "core/motor_lag.hpp"
#include "core/quadrotor_actuator.hpp"
#include "core/rigid_body_dynamics.hpp"

namespace aerial_control
{

  // 组合接口由 Codex 按第十一周计划整理（G），原有模块定义保持独立。
  struct ActuatedRigidBodyParameters
  {
    RigidBodyParameters rigidBody;
    MotorLagParameters motor;
    QuadrotorActuatorParameters actuator;
  };

  // 状态顺序：位置 N(3)、线速度 N(3)、q_NB(wxyz)、角速度 B(3)、实际电机转速(4)。
  // 命令与实际电机转速单位均为 rad/s；返回十七维状态导数。
  // 使用本次求值状态的实际转速计算刚体输入，不修改或积分传入状态。
  // 控制器、分配器和整步后的四元数归一化均由组合导数之外的代码负责。
  // 状态、时间和命令须有限，实际转速非负，命令须在 [0, maxRotorSpeedRadps] 内。
  // 实际转速允许暂时超过命令上限，不在组合层裁剪；非法输入或数值异常抛出 invalid_argument。
  StateVector actuatedRigidBodyDerivative(
      double timeS,
      const StateVector &state,
      const Eigen::Vector4d &heldCommandRadps,
      const ActuatedRigidBodyParameters &parameters);

} // namespace aerial_control
