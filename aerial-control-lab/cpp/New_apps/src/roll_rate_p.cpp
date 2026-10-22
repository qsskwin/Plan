#include "core/roll_rate_p.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace aerial_control
{
  RollRatePController::RollRatePController(RollRatePParameters parameters) : parameters_(parameters)
  {
    if (!std::isfinite(parameters_.gainNmPerRadps) || parameters_.gainNmPerRadps <= 0.0)
    {
      throw std::invalid_argument("RollRatePController: gain must be positive and finite");
    }
    if (!std::isfinite(parameters_.maxAbsMomentNm) || parameters_.maxAbsMomentNm <= 0.0)
    {
      throw std::invalid_argument("RollRatePController: moment limit must be positive and finite");
    }
  }

  RollMomentCommand RollRatePController::compute(double referenceRateRadps, double measuredRateRadps) const
  {
    if (!std::isfinite(referenceRateRadps) || !std::isfinite(measuredRateRadps))
    {
      throw std::invalid_argument("RollRatePController: reference and measured rates must be finite");
    }

    double error = referenceRateRadps - measuredRateRadps;
    if (!std::isfinite(error))
    {
      throw std::invalid_argument("RollRatePController: rate error must be finite");
    }

    double rawMomentNm = error * parameters_.gainNmPerRadps;
    // 有限输入也可能在运算中溢出；拒绝无效原始力矩，避免被限幅掩盖。
    if (!std::isfinite(rawMomentNm))
    {
      throw std::invalid_argument("RollRatePController: raw moment must be finite");
    }

    double appliedMomentNm = std::max(-parameters_.maxAbsMomentNm, std::min(parameters_.maxAbsMomentNm, rawMomentNm));
    return {rawMomentNm, appliedMomentNm};
  }

} // aerial_control 命名空间
