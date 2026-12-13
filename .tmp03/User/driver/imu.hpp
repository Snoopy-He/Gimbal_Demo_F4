// IMU 数据接口、角速度有效期与轴向选择；具体采样和姿态更新在 imu.cpp。
#pragma once
#include <cmath>
#include <cstdint>
#include "libxr.hpp"
#include "config/imu_config.hpp"
#include "driver/low_pass.hpp"
namespace drv
{
// 调试器观测：0 采样中、1 已完成、2 超时失败、3 已关闭。
struct ImuZeroDebug
{
  uint32_t status, samples;
  float bias_x_rad_s, bias_y_rad_s, bias_z_rad_s;
  float gyro_x, gyro_y, gyro_z; // 扣零偏前的标定用角速度，rad/s。
  float accel_x, accel_y, accel_z; // 加速度，单位 g。
  float q_w, q_x, q_y, q_z; // 姿态四元数，wxyz。
  float pitch1_position, pitch2_position, yaw1_position, yaw2_position; // 编码器角度，rad。
  float yaw2_raw_position; // 展开前的模块反馈角度，rad。
  float pitch1_speed, pitch2_speed, yaw1_speed, yaw2_speed; // 电机反馈速度，rad/s。
  uint32_t gyro_timestamp_ms, accel_timestamp_ms, attitude_timestamp_ms;
  uint32_t pitch1_timestamp_ms, pitch2_timestamp_ms, yaw1_timestamp_ms, yaw2_timestamp_ms;
  uint32_t gyro_valid, accel_valid, attitude_valid;
  uint32_t pitch1_valid, pitch2_valid, yaw1_valid, yaw2_valid;
  uint32_t all_axes_calibrated, control_ready; // 启用轴全部确认及 IMU 数据就绪状态。
};
// 带时效的角速度数据与轴向选择；不通过欧拉角差分测速。
struct AngularVelocity
{
  float rad_s = 0.0f;
  uint32_t sampled_ms = 0u;
  bool valid = false;
  uint64_t sampled_us = 0u;

  bool Fresh(uint32_t now_ms, uint32_t timeout_ms) const
  {
    return valid && std::isfinite(rad_s) && timeout_ms > 0u &&
        uint32_t(now_ms - sampled_ms) < timeout_ms;
  }
};

// 陀螺仪 Topic 已是 rad/s；先校正安装旋转，再选择枪管坐标轴和方向。
inline AngularVelocity SelectGimbalGyroAxis(const float (&gyro)[3], unsigned axis,
                                      float sign, uint32_t sampled_ms, bool valid,
                                      uint64_t sampled_us = 0u)
{
  if (axis >= 3u || (sign != 1.0f && sign != -1.0f)) return {};
  for (float value : gyro)
    if (!std::isfinite(value)) return {};
  float rate = 0.0f;
  for (unsigned i = 0; i < 3u; ++i)
    rate += kImuCalibration.imu_to_gimbal[axis][i] * gyro[i];
  return {sign * rate, sampled_ms, valid, sampled_us};
}

// 最新四元数、原始/滤波角速度、枪管系连续世界 yaw 与采样时刻，由控制线程更新。
struct ImuSample
{
  float q[4] = {1, 0, 0, 0};    // 传感器系四元数（wxyz），保持原始传感器姿态供标定与视觉换算。
  float gyro[3] = {};           // 校准完成后为扣零偏、未低通的角速度，rad/s。
  float control_gyro[3] = {};   // 速度闭环专用高带宽低通角速度，rad/s。
  float filtered_gyro[3] = {};  // 调试观测用低通角速度，rad/s。
  uint32_t sampled_ms = 0;
  bool valid = false;
  uint32_t zero_cal_status = 0u; // 0 采样中、1 已完成、2 超时失败、3 已关闭；供控制层直接读取。
  // 枪管世界系连续 yaw 角（已应用安装旋转并连续展开，rad），供云台 yaw 位置外环直接闭环。
  float gimbal_yaw_rad = 0.0f;
  uint32_t gimbal_yaw_sampled_ms = 0u;
  bool gimbal_yaw_valid = false;
  // 陀螺仪与姿态解算独立：保留 Topic 携带的采样时刻，控制侧检查超时。
  uint32_t gyro_sampled_ms = 0u;
  uint64_t gyro_sampled_us = 0u;
  bool gyro_valid = false;
  float raw_gyro[3] = {};
  uint32_t raw_gyro_sampled_ms = 0u;
  bool raw_gyro_valid = false;
  float accel[3] = {};
  uint32_t accel_sampled_ms = 0u;
  bool accel_valid = false;
};

void ImuInit(); // 创建 BMI088 Topic 订阅与采样队列，并初始化缓存的安装四元数。
void ImuTick(LibXR::MillisecondTimestamp now); // 消费样本、滤波并更新六轴姿态。
// 与 ImuTick 同属控制线程；不供其他线程直接访问。
ImuSample ReadImuSample();
// 返回由 kImuCalibration.imu_to_gimbal 自动派生并缓存的枪管->IMU 单位四元数（wxyz）。
const std::array<float, 4>& BodyToImuWxyz();
}
extern "C" { extern volatile drv::ImuZeroDebug imu_debug; }
