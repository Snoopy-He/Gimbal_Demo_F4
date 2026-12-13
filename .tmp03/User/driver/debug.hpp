// 姿态观测和日志静默接口。
#pragma once
#include <cstdint>
#include "libxr.hpp"
namespace drv
{
void MuteRuntimeOutput(LibXR::WritePort& port);
void UpdateImuObservation(float w, float x, float y, float z);
}
extern "C"
{
// 姿态角为传感器姿态，角速度为传感器坐标系滤波值；均未绑定机械轴。
struct ImuObservation
{
  float roll, pitch, yaw; // 滤波姿态角，deg。
  float gyro_x, gyro_y, gyro_z; // 滤波角速度，rad/s。
  float pitch1_speed, pitch2_speed, yaw_speed; // 配置轴向对应的 IMU 速度，rad/s。
  uint32_t timestamp_ms, gyro_timestamp_ms, attitude_valid, gyro_valid;
  uint32_t pitch1_speed_valid, pitch2_speed_valid, yaw_speed_valid;
};
extern volatile ImuObservation imu;
}
