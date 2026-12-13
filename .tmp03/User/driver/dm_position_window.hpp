#pragma once
#include <cmath>
#include <limits>
#include <optional>

namespace drv
{
inline bool DmPositionWindowValid(float minimum, float maximum, float period)
{
  return std::isfinite(minimum) && std::isfinite(maximum) && std::isfinite(period) &&
         period > 0.0f && minimum < maximum && maximum - minimum < period;
}

// 首帧按机械行程中心选分支，此后按相邻帧展开；保留越界位置供限位检查。
inline float UnwrapDmPosition(float position, float minimum, float maximum,
                              float period, std::optional<float> previous = std::nullopt)
{
  if (!std::isfinite(position) || !DmPositionWindowValid(minimum, maximum, period))
    return std::numeric_limits<float>::quiet_NaN();
  const float reference = previous.value_or(minimum + 0.5f * (maximum - minimum));
  return reference + std::remainder(position - reference, period);
}
}
