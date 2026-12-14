#include "planar_leg.hpp"

#include <cmath>
#include <stdexcept>

namespace legged_control
{

  std::array<double, 2> legForwardKinematics(
      const PlanarLegParameters &parameters,
      double hipAngleRad,
      double kneeAngleRad)
  {
    // 接口及输入检查由 Codex 提供（G）。
    const double thighLengthM = parameters.thighLengthM;
    const double shankLengthM = parameters.shankLengthM;
    if (!std::isfinite(thighLengthM) || thighLengthM <= 0.0 ||
        !std::isfinite(shankLengthM) || shankLengthM <= 0.0)
    {
      throw std::invalid_argument("Leg link lengths must be positive and finite");
    }
    if (!std::isfinite(hipAngleRad) || !std::isfinite(kneeAngleRad))
    {
      throw std::invalid_argument("Joint angles must be finite");
    }

    // 把小腿的相对角转换为相对固定 +x 轴的方向角。
    const double shankAngleFromXAxisRad = hipAngleRad + kneeAngleRad;
    if (!std::isfinite(shankAngleFromXAxisRad))
    {
      throw std::invalid_argument("Shank angle must be finite");
    }

    // 两个坐标分量由本人在公式讲解后填写（H）。
    // 先按各自的方向角投影髋到膝、膝到足两段位移，再按轴相加。
    const double footXM = thighLengthM * std::cos(hipAngleRad) + shankLengthM * std::cos(shankAngleFromXAxisRad);
    const double footZM = thighLengthM * std::sin(hipAngleRad) + shankLengthM * std::sin(shankAngleFromXAxisRad);

    if (!std::isfinite(footXM) || !std::isfinite(footZM))
    {
      throw std::runtime_error("Foot position must be finite");
    }
    return {footXM, footZM};
  }

  PlanarLegJacobian legFootJacobian(
      const PlanarLegParameters &parameters,
      double hipAngleRad,
      double kneeAngleRad)
  {
    // 输入检查由 Codex 提供（G），不改写已经验证的正运动学实现。
    const double thighLengthM = parameters.thighLengthM;
    const double shankLengthM = parameters.shankLengthM;
    if (!std::isfinite(thighLengthM) || thighLengthM <= 0.0 ||
        !std::isfinite(shankLengthM) || shankLengthM <= 0.0)
    {
      throw std::invalid_argument("Jacobian link lengths must be positive and finite");
    }
    if (!std::isfinite(hipAngleRad) || !std::isfinite(kneeAngleRad))
    {
      throw std::invalid_argument("Jacobian joint angles must be finite");
    }
    const double shankAngleFromXAxisRad = hipAngleRad + kneeAngleRad;
    if (!std::isfinite(shankAngleFromXAxisRad))
    {
      throw std::invalid_argument("Jacobian shank angle must be finite");
    }

    PlanarLegJacobian jacobian{};

    // 原 TODO 12：按本人本次明确委托完成（G）。膝相对角固定，对髋角求偏导。
    // [0][0] 是 dx/dtheta1，[1][0] 是 dz/dtheta1；两段连杆都参与。
    jacobian[0][0] = -thighLengthM * std::sin(hipAngleRad) - shankLengthM * std::sin(shankAngleFromXAxisRad);
    jacobian[1][0] = thighLengthM * std::cos(hipAngleRad) + shankLengthM * std::cos(shankAngleFromXAxisRad);

    // 原 TODO 13：按本人本次明确委托完成（G）。髋角固定，对膝相对角求偏导。
    // [0][1] 是 dx/dtheta2，[1][1] 是 dz/dtheta2；只有小腿项参与。
    jacobian[0][1] = -shankLengthM * std::sin(shankAngleFromXAxisRad);
    jacobian[1][1] = shankLengthM * std::cos(shankAngleFromXAxisRad);

    // 有限输入也可能在系数运算中溢出，拒绝非有限雅可比。
    for (const auto &row : jacobian)
    {
      for (double entry : row)
      {
        if (!std::isfinite(entry))
        {
          throw std::runtime_error("Foot Jacobian must be finite");
        }
      }
    }
    return jacobian;
  }

} // namespace legged_control
