#pragma once

namespace aerial_control
{

  struct RollRatePParameters
  {
    double gainNmPerRadps; // 比例增益，须为正且有限，单位 N·m/(rad/s)。
    double maxAbsMomentNm; // 力矩绝对值上限，须为正且有限，单位 N·m。
  };

  struct RollMomentCommand
  {
    double rawMomentNm;     // 限幅前的力矩，单位 N·m。
    double appliedMomentNm; // 限幅后的力矩请求（N·m）；含执行器时仍须经过分配与电机动态。
  };

  class RollRatePController
  {
  public:
    // 构造控制器，按值保存比例增益与力矩上限。
    explicit RollRatePController(RollRatePParameters parameters);

    // 根据参考与反馈角速度计算力矩；角速度单位为 rad/s，不修改控制器对象。
    RollMomentCommand compute(double referenceRateRadps,
                              double measuredRateRadps) const;

  private:
    RollRatePParameters parameters_; // 当前控制器保存的参数。
  };

} // aerial_control 命名空间
