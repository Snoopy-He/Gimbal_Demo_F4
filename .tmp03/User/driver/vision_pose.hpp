// 视觉姿态换算：将 IMU 四元数和角速度转换为协议坐标。
#pragma once

#include "driver/vision_protocol.hpp"

namespace drv
{
class VisionPose
{
 public:
  bool Update(const float* sample_q, const float* gyro, const float* body_to_imu,
              vision::State& state);

 private:
  float last_yaw_ = 0.0f;
  float continuous_yaw_ = 0.0f;
  bool seeded_ = false;
};
}  // namespace drv
