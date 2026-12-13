// 视觉姿态换算实现：ZYX 欧拉角、连续 yaw 和欧拉角速度（纯标量实现，降低控制线程栈深与开销）。
#include "driver/vision_pose.hpp"

#include <algorithm>
#include <cmath>

namespace drv
{
bool VisionPose::Update(const float* sample_q, const float* gyro,
                        const float* body_to_imu, vision::State& state)
{
  const float mw0 = body_to_imu[0], mx0 = body_to_imu[1],
              my0 = body_to_imu[2], mz0 = body_to_imu[3];
  const float aw0 = sample_q[0], ax0 = sample_q[1],
              ay0 = sample_q[2], az0 = sample_q[3];
  const float gx = gyro[0], gy = gyro[1], gz = gyro[2];
  const float a_norm2 = aw0 * aw0 + ax0 * ax0 + ay0 * ay0 + az0 * az0;
  const float m_norm2 = mw0 * mw0 + mx0 * mx0 + my0 * my0 + mz0 * mz0;
  if (!std::isfinite(a_norm2) || a_norm2 < 1e-8f ||
      !std::isfinite(m_norm2) || m_norm2 < 1e-8f ||
      !std::isfinite(gx) || !std::isfinite(gy) || !std::isfinite(gz))
    return false;

  const float inv_a = 1.0f / std::sqrt(a_norm2);
  const float aw = aw0 * inv_a, ax = ax0 * inv_a, ay = ay0 * inv_a, az = az0 * inv_a;
  const float inv_m = 1.0f / std::sqrt(m_norm2);
  const float mw = mw0 * inv_m, mx = mx0 * inv_m, my = my0 * inv_m, mz = mz0 * inv_m;

  // attitude 已是重力对齐的 IMU→世界系旋转，只右乘枪管→IMU 安装旋转以保持世界 +Z 严格竖直向上。
  float qw = aw * mw - ax * mx - ay * my - az * mz;
  float qx = aw * mx + ax * mw + ay * mz - az * my;
  float qy = aw * my - ax * mz + ay * mw + az * mx;
  float qz = aw * mz + ax * my - ay * mx + az * mw;
  const float q_norm2 = qw * qw + qx * qx + qy * qy + qz * qz;
  if (!std::isfinite(q_norm2) || q_norm2 < 1e-8f) return false;
  const float inv_q = 1.0f / std::sqrt(q_norm2);
  qw *= inv_q; qx *= inv_q; qy *= inv_q; qz *= inv_q;

  const float roll = std::atan2(2.0f * (qw * qx + qy * qz),
                                1.0f - 2.0f * (qx * qx + qy * qy));
  const float pitch = std::asin(std::clamp(2.0f * (qw * qy - qx * qz), -1.0f, 1.0f));
  const float yaw = std::atan2(2.0f * (qw * qz + qx * qy),
                               1.0f - 2.0f * (qy * qy + qz * qz));
  const float cos_pitch = std::cos(pitch);
  if (std::abs(cos_pitch) < 0.1f) return false;

  // rate_body = mount.conjugate() * rate_imu，采用单位四元数标量旋转公式 v' = v + s*t + u x t。
  const float ux = -mx, uy = -my, uz = -mz;
  const float tx = 2.0f * (uy * gz - uz * gy);
  const float ty = 2.0f * (uz * gx - ux * gz);
  const float tz = 2.0f * (ux * gy - uy * gx);
  const float rate_y = gy + mw * ty + (uz * tx - ux * tz);
  const float rate_z = gz + mw * tz + (ux * ty - uy * tx);

  const float continuous = seeded_
      ? continuous_yaw_ + std::remainder(yaw - last_yaw_, 6.28318530718f)
      : yaw;
  const float sin_roll = std::sin(roll);
  const float cos_roll = std::cos(roll);
  state.q = {qw, qx, qy, qz};
  state.yaw = continuous;
  state.pitch = pitch;
  state.yaw_vel = (sin_roll * rate_y + cos_roll * rate_z) / cos_pitch;
  state.pitch_vel = cos_roll * rate_y - sin_roll * rate_z;

  continuous_yaw_ = continuous;
  last_yaw_ = yaw;
  seeded_ = true;
  return true;
}
}  // namespace drv
