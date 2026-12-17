#include "planar_leg.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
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

  PlanarLegIkResult legInverseKinematics(
      const PlanarLegParameters &parameters,
      const std::array<double, 2> &targetFootM)
  {
    const auto [thighLengthM, shankLengthM] = parameters;
    if (!std::isfinite(thighLengthM) || thighLengthM <= 0.0 ||
        !std::isfinite(shankLengthM) || shankLengthM <= 0.0)
    {
      throw std::invalid_argument("Leg link lengths must be positive and finite");
    }
    const auto [targetXM, targetZM] = targetFootM;
    if (!std::isfinite(targetXM) || !std::isfinite(targetZM))
    {
      throw std::invalid_argument("Target foot coordinates must be finite");
    }
    if (targetXM == 0.0 && targetZM == 0.0)
    {
      const auto status = thighLengthM == shankLengthM ? PlanarLegIkStatus::Degenerate
                                                      : PlanarLegIkStatus::Unreachable;
      return {status};
    }

    // 按较长杆缩放，保持角度不变，避免在计算距离和余弦定理时直接平方大数或小数。
    const long double scaleM = std::max(thighLengthM, shankLengthM);
    const long double thigh = thighLengthM / scaleM;
    const long double shank = shankLengthM / scaleM;
    const long double distance = std::hypot(targetXM / scaleM, targetZM / scaleM);
    const long double linkDifference = (static_cast<long double>(thighLengthM) - shankLengthM) / scaleM;
    const long double inner = std::abs(linkDifference);
    const long double outer = thigh + shank;

    // 容差仅吸收双精度输入的舍入。用短杆长度限制容差，避免合并两条边界。
    constexpr long double relativeTolerance = 2.0L * std::numeric_limits<double>::epsilon();
    const long double toleranceCap = std::min(thigh, shank) / 4.0L;
    const long double innerTolerance = std::min(inner * relativeTolerance, toleranceCap);
    const long double outerTolerance = std::min(outer * relativeTolerance, toleranceCap);
    if (distance < inner - innerTolerance || distance > outer + outerTolerance)
    {
      return {};
    }

    const long double pi = std::acos(-1.0L);
    const long double targetDirection = std::atan2(static_cast<long double>(targetZM),
                                                   static_cast<long double>(targetXM));
    PlanarLegIkResult result{};
    if (distance >= outer - outerTolerance)
    {
      result.status = PlanarLegIkStatus::Boundary;
      result.anglesRad[0] = {static_cast<double>(targetDirection), 0.0};
      return result;
    }
    if (inner > 0.0L && distance <= inner + innerTolerance)
    {
      // 折叠时，足端沿较长杆的方向。小腿较长时，髋角与目标方向相差 π。
      const long double zeroHipDirection = thigh < shank ? pi : 0.0L;
      result.status = PlanarLegIkStatus::Boundary;
      result.anglesRad[0] = {static_cast<double>(std::remainder(targetDirection - zeroHipDirection, 2.0L * pi)),
                             static_cast<double>(pi)};
      return result;
    }

    // 余弦定理的半角形式。两个平方根分别与 sin(q2/2)、cos(q2/2) 成比例。
    const long double sinHalf = std::sqrt((outer - distance) * (outer + distance));
    const long double cosHalf = std::sqrt((distance - inner) * (distance + inner));
    const long double halfKneeAngle = std::atan2(sinHalf, cosHalf);

    // 用半角写出髋角为零的足端分量。公共比例因子不影响 atan2，折叠附近也避免了大数相减。
    const long double zeroHipX = outer * cosHalf * cosHalf + linkDifference * sinHalf * sinHalf;
    const long double zeroHipZ = 2.0L * shank * sinHalf * cosHalf;
    const long double zeroHipDirection = std::atan2(zeroHipZ, zeroHipX);
    const double kneeAngleRad = static_cast<double>(2.0L * halfKneeAngle);
    result.status = PlanarLegIkStatus::TwoSolutions;
    result.anglesRad[0] = {static_cast<double>(std::remainder(targetDirection - zeroHipDirection, 2.0L * pi)),
                           kneeAngleRad};
    result.anglesRad[1] = {static_cast<double>(std::remainder(targetDirection + zeroHipDirection, 2.0L * pi)),
                           -kneeAngleRad};
    return result;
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
