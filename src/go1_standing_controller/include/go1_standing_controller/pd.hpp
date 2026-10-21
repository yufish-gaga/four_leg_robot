#ifndef GO1_STANDING_CONTROLLER__PD_HPP_
#define GO1_STANDING_CONTROLLER__PD_HPP_
#include <algorithm>
#include <cmath>
namespace go1_standing_controller
{
// 两级限幅先限制电机输出，再限制变化率；无效输入直接零力矩。
inline double limited_effort(double raw, double previous, double limit, double slew, double dt)
{
  if (!std::isfinite(raw) || !std::isfinite(previous) || !std::isfinite(dt) || dt <= 0) {
    return 0.0;
  }
  const auto bounded = std::clamp(raw, -limit, limit);
  return std::clamp(bounded, previous-slew*dt, previous+slew*dt);
}
inline double pd_effort(double target, double position, double velocity,
  double feedforward, double kp, double kd)
{
  return kp*(target-position)-kd*velocity+feedforward;
}
inline bool stale(double now, double stamp, double timeout)
{
  return !std::isfinite(stamp) || now < stamp || now-stamp > timeout;
}
}  // namespace go1_standing_controller
#endif
