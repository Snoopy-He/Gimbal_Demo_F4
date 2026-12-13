// IMU 四元数转欧拉角与角度低通。
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace drv
{
// 姿态公共工具：四元数转欧拉角、角度低通和固定安装偏置。
struct EulerAnglesDeg
{
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
  bool valid = false;
};

// ZYX 欧拉角；保持 IMU 坐标，不使用目标角或编码器修正姿态。
inline EulerAnglesDeg QuaternionToEulerDeg(float w, float x, float y, float z)
{
  const float norm2 = w*w + x*x + y*y + z*z;
  if (!std::isfinite(norm2) || norm2 < 1e-12f) return {};
  const float inv_norm = 1.0f / std::sqrt(norm2);
  w *= inv_norm; x *= inv_norm; y *= inv_norm; z *= inv_norm;
  constexpr float to_deg = 57.2957795f;
  return {std::atan2(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y)) * to_deg,
          std::asin(std::clamp(2.0f*(w*y - z*x), -1.0f, 1.0f)) * to_deg,
          std::atan2(2.0f*(w*z + x*y), 1.0f - 2.0f*(y*y + z*z)) * to_deg, true};
}

// 角度一阶低通，沿最短角差更新，避免 yaw/roll 跨 ±180° 时绕远。
class AngleLowPass
{
 public:
  explicit AngleLowPass(float cutoff_hz) : cutoff_hz_(cutoff_hz) {}

  float Update(float angle_deg, float dt)
  {
    if (!std::isfinite(angle_deg))
    {
      Reset();
      return std::numeric_limits<float>::quiet_NaN();
    }
    if (!initialized_ || !std::isfinite(dt) || dt <= 0.0f || cutoff_hz_ <= 0.0f)
    {
      state_ = Wrap(angle_deg);
      initialized_ = true;
      return state_;
    }
    constexpr float two_pi = 6.283185307f;
    const float alpha = dt / (1.0f / (two_pi * cutoff_hz_) + dt);
    state_ = Wrap(state_ + alpha * Wrap(angle_deg - state_));
    return state_;
  }

  void Reset() { initialized_ = false; }

 private:
  static float Wrap(float deg) { return std::remainder(deg, 360.0f); }
  float cutoff_hz_;
  float state_ = 0.0f;
  bool initialized_ = false;
};

} // namespace drv
