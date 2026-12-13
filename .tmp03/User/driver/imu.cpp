// BMI088 数据处理：订阅采样、角速度低通、加速度校正与六轴四元数姿态解算。
#include "driver/imu.hpp"
#include "driver/debug.hpp"
#include "driver/low_pass.hpp"
#include "driver/imu_zero_calibration.hpp"

#include <algorithm>
#include <cmath>

#include "Eigen/Core"
#include "Eigen/Geometry"
#include "spsc_queue.hpp"

extern "C" { volatile drv::ImuZeroDebug imu_debug{}; }

namespace drv
{
namespace
{
using Vector3 = Eigen::Matrix<float, 3, 1>;

struct TimedGyro
{
  Vector3 value;
  uint32_t sampled_ms;
  LibXR::MicrosecondTimestamp sampled_us;
};
LibXR::SPSCQueue<TimedGyro>* g_gyro_queue = nullptr;
LibXR::SPSCQueue<Vector3>* g_accel_queue = nullptr;
LibXR::Topic::Callback* g_gyro_callback = nullptr;
LibXR::Topic::QueuedSubscriber* g_accel_subscriber = nullptr;

Vector3 g_gyro = Vector3::Zero();
Vector3 g_accel = Vector3::Zero();
Vector3 g_filtered_accel = Vector3::Zero();
float g_accel_dyn_env = 0.0f;
float g_online_bias[3] = {};
float g_still_time_s = 0.0f;
Eigen::Quaternionf g_orientation = Eigen::Quaternionf::Identity();
Eigen::Quaternionf g_body_to_imu = Eigen::Quaternionf::Identity();
std::array<float, 4> g_body_to_imu_wxyz{1.0f, 0.0f, 0.0f, 0.0f};
bool g_mount_initialized = false;
float g_gimbal_last_yaw = 0.0f;
float g_gimbal_continuous_yaw = 0.0f;
bool g_gimbal_yaw_seeded = false;
LibXR::MillisecondTimestamp g_last_observation{};
LibXR::MillisecondTimestamp g_last_accel{};
bool g_have_accel = false;
bool g_initialized = false;
ImuSample g_sample;
ImuZeroCalibration g_zero_calibration;
FirstOrderLowPass<float> g_gyro_observation_filter[3] = {
    FirstOrderLowPass<float>(kGyroLpfHz),
    FirstOrderLowPass<float>(kGyroLpfHz),
    FirstOrderLowPass<float>(kGyroLpfHz)};
FirstOrderLowPass<float> g_gyro_control_filter[3] = {
    FirstOrderLowPass<float>(kControlGyroLpfHz),
    FirstOrderLowPass<float>(kControlGyroLpfHz),
    FirstOrderLowPass<float>(kControlGyroLpfHz)};
LibXR::MicrosecondTimestamp g_last_observation_sample{};
bool g_have_observation_sample = false;

void EnsureMountQuaternion()
{
  if (g_mount_initialized) return;
  Eigen::Matrix3f r_imu_to_gimbal;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      r_imu_to_gimbal(r, c) = kImuCalibration.imu_to_gimbal[r][c];
  Eigen::Quaternionf q(r_imu_to_gimbal.transpose());
  q.normalize();
  if (q.w() < 0.0f) q.coeffs() = -q.coeffs();
  g_body_to_imu = q;
  g_body_to_imu_wxyz = {q.w(), q.x(), q.y(), q.z()};
  g_mount_initialized = true;
}

float SmoothWeight(float value, float full_threshold, float min_threshold, float min_weight)
{
  if (value <= full_threshold) return 1.0f;
  if (value >= min_threshold) return min_weight;
  const float t = (value - full_threshold) / (min_threshold - full_threshold);
  return 1.0f - t * (1.0f - min_weight);
}

bool IsFinite(const Vector3& sample)
{
  return std::isfinite(sample.x()) && std::isfinite(sample.y()) &&
         std::isfinite(sample.z());
}

void OnGyro(bool, LibXR::SPSCQueue<TimedGyro>* queue,
            LibXR::MicrosecondTimestamp timestamp, Vector3 sample)
{
  const TimedGyro timed{sample, static_cast<uint32_t>(static_cast<uint64_t>(timestamp) / 1000u), timestamp};
  (void)queue->Push(timed);
}

void SeedOrientation(const Vector3& accel)
{
  const float roll = std::atan2(accel.y(), accel.z());
  const float pitch = std::atan2(
      -accel.x(), std::sqrt(accel.y() * accel.y() + accel.z() * accel.z()));
  const float cr = std::cos(0.5f * roll);
  const float sr = std::sin(0.5f * roll);
  const float cp = std::cos(0.5f * pitch);
  const float sp = std::sin(0.5f * pitch);
  g_orientation = Eigen::Quaternionf(cr * cp, sr * cp, cr * sp, -sr * sp);
  g_orientation.normalize();
}

void UpdateOrientationStep(float dt, bool accel_fresh)
{
  Vector3 rate = g_gyro;
  if (accel_fresh)
  {
    // 显式扣除向心杆臂加速度项（不求导扣切向项，避免高频噪声放大）。
    const auto& arm = kImuCalibration.lever_arm_m;
    const Vector3 lever_arm(arm[0], arm[1], arm[2]);
    const Vector3 a_comp = g_accel -
        g_gyro.cross(g_gyro.cross(lever_arm)) * (1.0f / kStandardGravityMps2);
    const float alpha_a = dt / (kAccelFilterTauS + dt);
    g_filtered_accel += alpha_a * (a_comp - g_filtered_accel);
    const float dyn_dev = (a_comp - g_filtered_accel).norm();
    const float alpha_dyn = dt / (kAccelDynEnvelopeTauS + dt);
    g_accel_dyn_env += alpha_dyn * (dyn_dev - g_accel_dyn_env);

    const float slow_norm = g_filtered_accel.norm();
    const float w_a = SmoothWeight(std::abs(slow_norm - 1.0f),
        kGravityAccelDevFullG, kGravityAccelDevZeroG, 0.0f);
    const float w_w = SmoothWeight(g_gyro.norm(),
        kGravityGyroFullRadS, kGravityGyroMinRadS, kGravityGyroMinWeight);
    const float w_dyn = SmoothWeight(g_accel_dyn_env,
        kGravityDynFullG, kGravityDynMinG, kGravityDynMinWeight);
    const float k_eff = kGravityGain * w_a * w_w * w_dyn;
    if (k_eff > 0.0f && slow_norm > 0.1f)
    {
      const Vector3 measured = g_filtered_accel / slow_norm;
      const float w = g_orientation.w();
      const float x = g_orientation.x();
      const float y = g_orientation.y();
      const float z = g_orientation.z();
      const Vector3 estimated(2.0f * (x * z - w * y),
                              2.0f * (w * x + y * z),
                              w * w - x * x - y * y + z * z);
      rate += k_eff * measured.cross(estimated);
    }
  }

  // 逐帧旋转矢量指数映射积分，减小高速旋转时的数值误差与圆锥误差。
  const Vector3 dtheta = rate * dt;
  const float angle = dtheta.norm();
  Eigen::Quaternionf dq;
  if (angle > 1e-6f)
  {
    const float half = 0.5f * angle;
    const float scale = std::sin(half) / angle;
    dq = Eigen::Quaternionf(std::cos(half),
                            dtheta.x() * scale, dtheta.y() * scale, dtheta.z() * scale);
  }
  else
  {
    dq = Eigen::Quaternionf(1.0f, 0.5f * dtheta.x(), 0.5f * dtheta.y(), 0.5f * dtheta.z());
  }
  g_orientation = (g_orientation * dq).normalized();
}


}  // 匿名命名空间结束。

const std::array<float, 4>& BodyToImuWxyz()
{
  EnsureMountQuaternion();
  return g_body_to_imu_wxyz;
}

void ImuInit()
{
  REQUIRE(g_gyro_queue == nullptr && g_accel_queue == nullptr);
  EnsureMountQuaternion();
  g_gyro_queue = new LibXR::SPSCQueue<TimedGyro>(kImuQueueDepth);
  g_accel_queue = new LibXR::SPSCQueue<Vector3>(kImuQueueDepth);
  g_gyro_callback = new LibXR::Topic::Callback(
      LibXR::Topic::Callback::Create(&OnGyro, g_gyro_queue));
  LibXR::Topic::CreateTopic<Vector3>("bmi088_gyro").RegisterCallback(*g_gyro_callback);
  g_accel_subscriber = new LibXR::Topic::QueuedSubscriber(
      LibXR::Topic::CreateTopic<Vector3>("bmi088_accl"), *g_accel_queue);
}

void ImuTick(LibXR::MillisecondTimestamp now)
{
  if (g_gyro_queue == nullptr || g_accel_queue == nullptr) return;
  EnsureMountQuaternion();

  Vector3 sample;
  bool new_gyro = false;
  while (g_accel_queue->Pop(sample) == LibXR::ErrorCode::OK)
  {
    if (!IsFinite(sample)) continue;
    g_accel = sample;
    g_last_accel = now;
    g_have_accel = true;
    for (unsigned i = 0; i < 3; ++i) g_sample.accel[i] = sample[i];
    g_sample.accel_sampled_ms = static_cast<uint32_t>(now);
    g_sample.accel_valid = true;
  }
  const bool accel_fresh = g_have_accel && (now - g_last_accel).ToMillisecond() < 100u;
  TimedGyro gyro_sample;
  while (g_gyro_queue->Pop(gyro_sample) == LibXR::ErrorCode::OK)
  {
    const bool finite = IsFinite(gyro_sample.value);
    if (!finite)
    {
      g_sample.raw_gyro_valid = false;
      const float invalid_gyro[3] = {gyro_sample.value.x(), gyro_sample.value.y(), gyro_sample.value.z()};
      if (kImuZeroCalibrationEnabled)
      {
        g_zero_calibration.Update(static_cast<uint64_t>(gyro_sample.sampled_us), invalid_gyro, 0.0f, false);
        g_sample.zero_cal_status = static_cast<uint32_t>(g_zero_calibration.GetState());
        imu_debug.status = g_sample.zero_cal_status;
        imu_debug.samples = g_zero_calibration.Count();
      }
      g_sample.gyro_valid = false; g_sample.valid = false;
      g_sample.gimbal_yaw_valid = false;
      g_have_observation_sample = false;
      g_still_time_s = 0.0f;
      for (auto& filter : g_gyro_observation_filter) filter.Reset();
      for (auto& filter : g_gyro_control_filter) filter.Reset();
      continue;
    }
    const float raw[3] = {gyro_sample.value.x(), gyro_sample.value.y(), gyro_sample.value.z()};
    for (unsigned i = 0; i < 3; ++i) g_sample.raw_gyro[i] = raw[i];
    g_sample.raw_gyro_sampled_ms = gyro_sample.sampled_ms;
    g_sample.raw_gyro_valid = true;
    if (kImuZeroCalibrationEnabled)
    {
      g_zero_calibration.Update(static_cast<uint64_t>(gyro_sample.sampled_us), raw,
          g_accel.norm(), accel_fresh);
      g_sample.zero_cal_status = static_cast<uint32_t>(g_zero_calibration.GetState());
      imu_debug.status = g_sample.zero_cal_status;
      imu_debug.samples = g_zero_calibration.Count();
      imu_debug.bias_x_rad_s = g_zero_calibration.Bias(0) + g_online_bias[0];
      imu_debug.bias_y_rad_s = g_zero_calibration.Bias(1) + g_online_bias[1];
      imu_debug.bias_z_rad_s = g_zero_calibration.Bias(2) + g_online_bias[2];
      if (g_zero_calibration.GetState() != ImuZeroCalibration::State::Ready)
      {
        g_sample.gyro_valid = false; g_sample.valid = false;
        g_sample.gimbal_yaw_valid = false;
        for (unsigned i = 0; i < 3; ++i) g_sample.gyro[i] = raw[i];
        continue;
      }
    }
    else
    {
      g_sample.zero_cal_status = 3u;
      imu_debug.status = 3u;
    }
    g_sample.gyro_valid = true;
    const float gyro_dt = g_have_observation_sample
        ? (gyro_sample.sampled_us - g_last_observation_sample).ToSecondf() : 0.0f;
    const bool dt_valid = g_have_observation_sample && gyro_dt > 0.0f && gyro_dt < 0.02f;
    if (!dt_valid)
    {
      for (auto& filter : g_gyro_observation_filter) filter.Reset();
      for (auto& filter : g_gyro_control_filter) filter.Reset();
      g_still_time_s = 0.0f;
    }
    g_last_observation_sample = gyro_sample.sampled_us;
    g_have_observation_sample = true;
    g_gyro = gyro_sample.value;
    if (kImuZeroCalibrationEnabled)
      for (unsigned i = 0; i < 3; ++i)
        g_gyro[i] -= (g_zero_calibration.Bias(i) + g_online_bias[i]);

    // 严格静止时极慢微调残余零偏，兜底冷机校准后升温到 44℃ 恒温平台的温漂。
    if (kImuZeroCalibrationEnabled && kImuOnlineBiasEnabled && dt_valid && accel_fresh)
    {
      const bool still = g_gyro.norm() <= kImuOnlineBiasGyroMaxRadS &&
                         std::abs(g_accel.norm() - 1.0f) <= kImuOnlineBiasAccelDevMaxG;
      if (still)
      {
        g_still_time_s = std::min(g_still_time_s + gyro_dt, kImuOnlineBiasStillTimeS + 1.0f);
        if (g_still_time_s >= kImuOnlineBiasStillTimeS)
        {
          const float alpha_bias = gyro_dt / (kImuOnlineBiasTauS + gyro_dt);
          for (unsigned i = 0; i < 3; ++i)
            g_online_bias[i] = std::clamp(g_online_bias[i] + alpha_bias * g_gyro[i],
                                          -kImuOnlineBiasMaxTrimRadS,
                                          kImuOnlineBiasMaxTrimRadS);
          imu_debug.bias_x_rad_s = g_zero_calibration.Bias(0) + g_online_bias[0];
          imu_debug.bias_y_rad_s = g_zero_calibration.Bias(1) + g_online_bias[1];
          imu_debug.bias_z_rad_s = g_zero_calibration.Bias(2) + g_online_bias[2];
        }
      }
      else
      {
        g_still_time_s = 0.0f;
      }
    }

    g_sample.gyro_sampled_ms = gyro_sample.sampled_ms;
    g_sample.gyro_sampled_us = static_cast<uint64_t>(gyro_sample.sampled_us);
    for (unsigned i = 0; i < 3; ++i)
    {
      g_sample.gyro[i] = g_gyro[i];
      g_sample.control_gyro[i] = g_gyro_control_filter[i].Update(g_gyro[i], dt_valid ? gyro_dt : 0.0f);
      g_sample.filtered_gyro[i] = g_gyro_observation_filter[i].Update(g_gyro[i], dt_valid ? gyro_dt : 0.0f);
    }

    if (g_have_accel)
    {
      if (!g_initialized)
      {
        if (g_accel.norm() > 0.7f && g_accel.norm() < 1.3f)
        {
          g_filtered_accel = g_accel;
          g_accel_dyn_env = 0.0f;
          SeedOrientation(g_filtered_accel);
          g_gimbal_yaw_seeded = false;
          g_initialized = true;
        }
      }
      else if (dt_valid)
      {
        UpdateOrientationStep(gyro_dt, accel_fresh);
      }
    }
    new_gyro = true;
  }
  if (!new_gyro || !g_initialized) return;

  g_sample.q[0] = g_orientation.w();
  g_sample.q[1] = g_orientation.x();
  g_sample.q[2] = g_orientation.y();
  g_sample.q[3] = g_orientation.z();

  // 枪管世界系姿态：右乘缓存的枪管->IMU 安装四元数，导出连续世界 yaw 供云台外环使用。
  const Eigen::Quaternionf q_gimbal = (g_orientation * g_body_to_imu).normalized();
  const float gw = q_gimbal.w(), gx = q_gimbal.x(), gy = q_gimbal.y(), gz = q_gimbal.z();
  const float gimbal_yaw = std::atan2(2.0f * (gw * gz + gx * gy),
                                      1.0f - 2.0f * (gy * gy + gz * gz));
  if (std::isfinite(gimbal_yaw))
  {
    if (!g_gimbal_yaw_seeded)
    {
      g_gimbal_continuous_yaw = gimbal_yaw;
      g_gimbal_yaw_seeded = true;
    }
    else
    {
      g_gimbal_continuous_yaw += std::remainder(gimbal_yaw - g_gimbal_last_yaw, 6.28318530718f);
    }
    g_gimbal_last_yaw = gimbal_yaw;
  }

  g_sample.sampled_ms = static_cast<uint32_t>(now);
  g_sample.valid = accel_fresh;
  g_sample.gimbal_yaw_rad = g_gimbal_continuous_yaw;
  g_sample.gimbal_yaw_sampled_ms = static_cast<uint32_t>(now);
  g_sample.gimbal_yaw_valid = accel_fresh && g_gimbal_yaw_seeded && std::isfinite(g_gimbal_continuous_yaw);
  if ((now - g_last_observation).ToMillisecond() < kDebugPeriodMs) return;
  g_last_observation = now;
  if (!accel_fresh) return;
  UpdateImuObservation(gw, gx, gy, gz);
}

ImuSample ReadImuSample() { return g_sample; }
}  // drv 命名空间结束。
