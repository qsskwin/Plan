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

} // namespace legged_control
