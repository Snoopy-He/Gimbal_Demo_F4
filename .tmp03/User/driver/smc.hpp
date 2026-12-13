// 滑模纯算法，参数由调用者提供。
#pragma once
#include <algorithm>
#include <cmath>
namespace drv
{
struct SlidingModeParameters
{
  float output_gain, surface_gain, position_weight, reach_gain;
  float boundary_layer_dps, position_deadband_deg, raw_limit;
};

// 输入误差为 deg、deg/s；边界层宽度和输出上限需为正数。
inline float SlidingRaw(float position_error_deg, float velocity_error_dps,
                        float& sliding_surface_, const SlidingModeParameters& p)
{
  if (!std::isfinite(position_error_deg) || !std::isfinite(velocity_error_dps) ||
      !std::isfinite(p.output_gain) || !std::isfinite(p.surface_gain) ||
      !std::isfinite(p.position_weight) || !std::isfinite(p.reach_gain) ||
      !std::isfinite(p.boundary_layer_dps) || p.boundary_layer_dps <= 0.0f ||
      !std::isfinite(p.position_deadband_deg) || p.position_deadband_deg < 0.0f ||
      !std::isfinite(p.raw_limit) || p.raw_limit <= 0.0f)
  {
    sliding_surface_ = 0.0f;
    return 0.0f;
  }
  float surface_position_error_deg = 0.0f;
  if (position_error_deg > p.position_deadband_deg)
    surface_position_error_deg = position_error_deg - p.position_deadband_deg;
  else if (position_error_deg < -p.position_deadband_deg)
    surface_position_error_deg = position_error_deg + p.position_deadband_deg;

  sliding_surface_ = p.position_weight * surface_position_error_deg + velocity_error_dps;

  const float saturation =
      std::clamp(sliding_surface_ / p.boundary_layer_dps, -1.0f, 1.0f);
  float raw_output = p.output_gain * (-p.position_weight * velocity_error_dps -
      p.surface_gain * sliding_surface_ - p.reach_gain * saturation);
  raw_output = std::clamp(raw_output, -p.raw_limit, p.raw_limit);
  return raw_output;
}
}
