#pragma once
#include <cstddef>
#include <cstdint>
#include <cmath>
#include "pid.hpp"
namespace drv
{
// 四个电机观测组共用的阻断码；0 表示本周期未受阻。
enum class AxisBlockReason : uint32_t
{
  None = 0, Disabled = 1, RcOffline = 2, RcDisarmed = 3, ControlStopped = 4,
  ImuZeroPending = 5, ImuUnavailable = 6, AxisUncalibrated = 7, InvalidConfig = 8,
  NoMotorFeedback = 9, MotorFeedbackExpired = 10, DriveNotEnabled = 11,
  OverTemperature = 12, InvalidFeedback = 13, PositionLimit = 14,
  Enabling = 15, EnableTimeout = 16, ControlError = 17, PositionReacquired = 18
};

inline constexpr float kDeg2Rad = 0.017453292f;  // 度转弧度倍率。
inline constexpr float kRad2Deg = 57.295780f;    // 弧度转度倍率。

// 单套串级 PID 参数；每个轴分别配置遥控和自瞄两套。
struct CascadePidConfig
{
  float position_kp;             // 位置外环 P，rad -> rad/s。
  float position_ki;             // 位置外环 I。
  float position_kd;             // 位置外环 D。
  float position_integral_limit; // 位置环积分状态限幅，rad·s。
  float max_speed_dps;           // 位置环输出速度限幅，deg/s。
  float speed_kp;                // 速度内环 P，rad/s -> Nm。
  float speed_ki;                // 速度内环 I。
  float speed_kd;                // 速度内环 D。
  float speed_integral_limit;    // 速度环积分状态限幅，rad。
};

inline bool CascadePidConfigValid(const CascadePidConfig& c)
{
  return std::isfinite(c.position_kp) && c.position_kp >= 0.0f &&
      std::isfinite(c.position_ki) && c.position_ki >= 0.0f &&
      std::isfinite(c.position_kd) && c.position_kd >= 0.0f &&
      std::isfinite(c.position_integral_limit) && c.position_integral_limit >= 0.0f &&
      std::isfinite(c.max_speed_dps) && c.max_speed_dps > 0.0f &&
      std::isfinite(c.speed_kp) && c.speed_kp > 0.0f &&
      std::isfinite(c.speed_ki) && c.speed_ki >= 0.0f &&
      std::isfinite(c.speed_kd) && c.speed_kd >= 0.0f &&
      std::isfinite(c.speed_integral_limit) && c.speed_integral_limit >= 0.0f;
}

inline LibXR::PID<float>::Param PositionPidParam(const CascadePidConfig& c)
{
  LibXR::PID<float>::Param out{};
  out.p = c.position_kp; out.i = c.position_ki; out.d = c.position_kd;
  out.i_limit = c.position_integral_limit; out.out_limit = c.max_speed_dps * kDeg2Rad;
  return out;
}

inline LibXR::PID<float>::Param SpeedPidParam(const CascadePidConfig& c, float torque_limit_nm)
{
  LibXR::PID<float>::Param out{};
  out.p = c.speed_kp; out.i = c.speed_ki; out.d = c.speed_kd;
  out.i_limit = c.speed_integral_limit; out.out_limit = torque_limit_nm;
  return out;
}
}
