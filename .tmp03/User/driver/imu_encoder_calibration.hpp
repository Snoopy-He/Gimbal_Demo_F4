#pragma once
#include <algorithm>
#include <cmath>
#include "config/imu_config.hpp"

namespace drv
{
struct EncoderImuRates
{
  float pitch_rad_s = 0.0f;
  float yaw_rad_s = 0.0f;
  bool valid = false;
};

// 将当前安装姿态下的 IMU 角速度转换到 pitch1/yaw2 编码器方向和单位。
inline EncoderImuRates ConvertImuToEncoderRates(const float (&gyro)[3], float pitch_rad)
{
  if (!std::isfinite(pitch_rad)) return {};
  for (float value : gyro)
    if (!std::isfinite(value)) return {};

  const auto& u = kImuCalibration.encoder_pitch_axis;
  const auto& v = kImuCalibration.encoder_yaw_axis_at_ref;
  const float dot = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
  const float cross[3] = {u[1] * v[2] - u[2] * v[1],
                          u[2] * v[0] - u[0] * v[2],
                          u[0] * v[1] - u[1] * v[0]};
  // 软限位外的小幅机械过冲沿用最近标定边界，不能让速度反馈突然失效。
  const float projection_pitch = std::clamp(pitch_rad, kImuCalibration.encoder_pitch_min_rad,
                                             kImuCalibration.encoder_pitch_max_rad);
  const float angle = -kImuCalibration.encoder_pitch_physical_scale *
                      (projection_pitch - kImuCalibration.encoder_pitch_ref_rad);
  const float c = std::cos(angle), s = std::sin(angle);
  float gu = 0.0f, gv = 0.0f, uv = 0.0f;
  for (unsigned i = 0; i < 3; ++i)
  {
    const float yaw_axis = c * v[i] + s * cross[i] + (1.0f - c) * dot * u[i];
    gu += gyro[i] * u[i];
    gv += gyro[i] * yaw_axis;
    uv += u[i] * yaw_axis;
  }
  const float determinant = 1.0f - uv * uv;
  if (determinant < 0.1f) return {};
  const float pitch = (gu - uv * gv) /
                      (determinant * kImuCalibration.encoder_pitch_physical_scale);
  const float yaw = (gv - uv * gu) /
                    (determinant * kImuCalibration.encoder_yaw_physical_scale);
  if (!std::isfinite(pitch) || !std::isfinite(yaw)) return {};
  return {pitch, yaw, true};
}
}
