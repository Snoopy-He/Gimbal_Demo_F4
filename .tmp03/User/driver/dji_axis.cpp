#include "driver/dji_axis.hpp"
#include <algorithm>
#include <cmath>

namespace drv
{
namespace { constexpr float kDegToRad = 0.01745329252f; }
float DjiAxis::RawCurrentToTorque(DJIMotor::MotorType type, float actual_total_ratio,
                                 float raw_current)
{
  const auto& spec = DJIMotor::GetModelSpec(type);
  const float raw_to_nm = spec.current_scale * spec.torque_constant *
                          (actual_total_ratio / spec.stock_ratio);
  return raw_current * raw_to_nm;
}
void DjiAxis::Init(const dji_axis_config::MotorConfig& c, DJIMotor::MotorType type,
                   const CompensationConfig& compensation)
{
  config_ = &c;
  motor_type_ = type;
  compensation_.emplace(compensation);
  vision_control_ = false;
  pid_configured_ = false;
  ApplyPidConfig();
  queue_ = new LibXR::SPSCQueue<DJIMotor::SolvedFeedback>(8);
  subscriber_ = new LibXR::Topic::QueuedSubscriber(
      LibXR::Topic::CreateTopic<DJIMotor::SolvedFeedback>(c.feedback_topic), *queue_);
  command_ = LibXR::Topic::CreateTopic<float>(c.command_topic);
}
void DjiAxis::ApplyPidConfig()
{
  if (!config_) return;
  const auto& pid = ActivePidConfig();
  position_pid_ = LibXR::PID<float>(PositionPidParam(pid));
  speed_pid_ = LibXR::PID<float>(SpeedPidParam(pid, config_->torque_limit_nm));
  speed_pid_.SetFeedForward(0.0f);
  velocity_derivative_.Reset();
  pid_configured_ = true;
}
void DjiAxis::SetVisionControl(bool enabled)
{
  if (!config_ || (pid_configured_ && vision_control_ == enabled)) return;
  vision_control_ = enabled;
  const float current_pos = ControlPosition();
  const bool have_pos = config_->use_imu_position ? imu_position_valid_ : seen_;
  if (have_pos && std::isfinite(current_pos)) target_rad_ = current_pos;
  ApplyPidConfig();
}
void DjiAxis::UpdateFeedback(uint32_t now_ms)
{
  DJIMotor::SolvedFeedback next{};
  while (queue_ && queue_->Pop(next) == LibXR::ErrorCode::OK)
  { feedback_ = next; last_feedback_ms_ = now_ms; seen_ = true; }
}
bool DjiAxis::FeedbackFresh(uint32_t now_ms) const
{ return config_ && seen_ && uint32_t(now_ms - last_feedback_ms_) < config_->feedback_timeout_ms; }
bool DjiAxis::ControlPositionFresh(uint32_t now_ms) const
{
  if (!config_) return false;
  if (!config_->use_imu_position) return seen_ && std::isfinite(feedback_.position_rad);
  return imu_position_valid_ && std::isfinite(imu_position_rad_) &&
         uint32_t(now_ms - imu_position_ms_) < config_->feedback_timeout_ms;
}
bool DjiAxis::Ready(uint32_t now_ms) const
{ return ReadinessReason(now_ms) == AxisBlockReason::None; }

AxisBlockReason DjiAxis::ReadinessReason(uint32_t now_ms) const
{
  if (!config_ || !config_->control_enabled) return AxisBlockReason::Disabled;
  const auto& c = *config_;
  if (!c.imu_limit) return AxisBlockReason::AxisUncalibrated;
  const auto& spec = DJIMotor::GetModelSpec(motor_type_);
  const float model_limit = RawCurrentToTorque(motor_type_, c.actual_ratio, spec.max_command);
  const bool config_valid = compensation_ && compensation_->Valid(c.torque_limit_nm) &&
      std::isfinite(c.actual_ratio) && c.actual_ratio > 0.0f &&
      c.motor_id >= 1u && c.motor_id <= spec.maximum_id && c.rc_channel >= 0 && c.rc_channel < 4 &&
      (c.direction == 1.0f || c.direction == -1.0f) &&
      std::isfinite(c.remote_speed_dps) && c.remote_speed_dps > 0.0f &&
      CascadePidConfigValid(c.remote_pid) && CascadePidConfigValid(c.vision_pid) &&
      std::isfinite(c.stick_deadband) && c.stick_deadband >= 0.0f && c.stick_deadband < 1.0f &&
      std::isfinite(c.torque_limit_nm) && c.torque_limit_nm > 0.0f &&
      std::isfinite(c.maximum_torque_nm) && c.torque_limit_nm <= model_limit + 1e-5f &&
      c.torque_limit_nm <= c.maximum_torque_nm &&
      std::isfinite(c.torque_step_nm) && c.torque_step_nm > 0.0f &&
      (!c.use_imu_position || !c.limit_enabled) &&
      (!c.limit_enabled || (std::isfinite(c.minimum_deg) && std::isfinite(c.maximum_deg) &&
       c.minimum_deg < c.maximum_deg)) && c.imu_axis >= 0 && c.imu_axis < 3 &&
      (c.imu_sign == 1.0f || c.imu_sign == -1.0f);
  if (!config_valid) return AxisBlockReason::InvalidConfig;
  if (!seen_) return AxisBlockReason::NoMotorFeedback;
  if (!FeedbackFresh(now_ms)) return AxisBlockReason::MotorFeedbackExpired;
  if (feedback_.temperature_valid && feedback_.temperature_c > c.max_temperature_c)
    return AxisBlockReason::OverTemperature;
  if (!imu_velocity_.Fresh(now_ms, c.imu_timeout_ms)) return AxisBlockReason::ImuUnavailable;
  if (c.use_imu_position && !ControlPositionFresh(now_ms)) return AxisBlockReason::ImuUnavailable;
  if (!std::isfinite(feedback_.position_rad) || !std::isfinite(feedback_.velocity_rad_per_sec))
    return AxisBlockReason::InvalidFeedback;
  if (c.limit_enabled && (feedback_.position_rad < c.minimum_deg * kDegToRad ||
                          feedback_.position_rad > c.maximum_deg * kDegToRad))
    return AxisBlockReason::PositionLimit;
  return AxisBlockReason::None;
}
void DjiAxis::Stop()
{
  active_ = false; target_speed_ = 0; output_nm_ = 0;
  if (compensation_) compensation_->Reset();
  compensation_nm_ = 0; speed_pid_.SetFeedForward(0.0f);
  velocity_derivative_.Reset();
  position_pid_.Reset(); speed_pid_.Reset();
  if (config_ && config_->control_enabled) { float zero = 0; command_.Publish(zero); }
}
void DjiAxis::Tick(bool enable, float stick, float dt, uint32_t now_ms,
                   std::optional<float> position_target_rad,
                   float velocity_feedforward_rad_s,
                   float acceleration_feedforward_nm,
                   bool vision_control)
{
  if (!config_ || !config_->control_enabled) return;
  if (!enable) { Stop(); fault_reason_ = AxisBlockReason::None; return; }
  SetVisionControl(vision_control);
  if (Fault()) { Stop(); return; }
  fault_reason_ = ReadinessReason(now_ms);
  if (Fault()) { Stop(); return; }
  if (!std::isfinite(stick) || !std::isfinite(dt) || dt <= 0 || dt > .02f ||
      (position_target_rad && !std::isfinite(*position_target_rad)) ||
      !std::isfinite(velocity_feedforward_rad_s) ||
      !std::isfinite(acceleration_feedforward_nm))
  { Stop(); fault_reason_ = AxisBlockReason::ControlError; return; }
  const auto& c = *config_;
  const float control_position_rad = ControlPosition();
  if (!active_) { target_rad_ = control_position_rad; active_ = true; }
  stick = std::clamp(stick, -1.0f, 1.0f);
  if (std::abs(stick) < c.stick_deadband) stick = 0;
  const float previous_target = target_rad_;
  target_rad_ = position_target_rad.value_or(
      target_rad_ + stick * c.direction * c.remote_speed_dps * kDegToRad * dt);
  if (c.limit_enabled) target_rad_ = std::clamp(target_rad_, c.minimum_deg * kDegToRad,
                                               c.maximum_deg * kDegToRad);
  const float velocity = imu_velocity_.rad_s;
  const auto& pid = ActivePidConfig();
  target_speed_ = position_pid_.Calculate(target_rad_, control_position_rad, velocity, dt) +
                  velocity_feedforward_rad_s;
  const float speed_limit = pid.max_speed_dps * kDegToRad;
  target_speed_ = std::clamp(target_speed_, -speed_limit, speed_limit);
  const uint64_t sample_us = imu_velocity_.sampled_us != 0u
      ? imu_velocity_.sampled_us : uint64_t(imu_velocity_.sampled_ms) * 1000u;
  const float velocity_derivative = velocity_derivative_.Update(
      velocity, sample_us, uint64_t(c.imu_timeout_ms) * 1000u);
  compensation_nm_ = compensation_->Update(control_position_rad, velocity,
                                            (target_rad_ - previous_target) / dt, dt);
  speed_pid_.SetFeedForward(compensation_nm_ + acceleration_feedforward_nm);
  const float previous_integral = speed_pid_.GetIntegralError();
  const float desired = speed_pid_.Calculate(target_speed_, velocity, velocity_derivative, dt);
  if (!std::isfinite(desired)) { Stop(); fault_reason_ = AxisBlockReason::ControlError; return; }
  float output = std::clamp(desired, output_nm_ - c.torque_step_nm, output_nm_ + c.torque_step_nm);
  if (c.limit_enabled && feedback_.position_rad >= c.maximum_deg * kDegToRad) output = std::min(output, 0.0f);
  if (c.limit_enabled && feedback_.position_rad <= c.minimum_deg * kDegToRad) output = std::max(output, 0.0f);
  output = std::clamp(output, -c.torque_limit_nm, c.torque_limit_nm);
  const float integral_change = speed_pid_.GetIntegralError() - previous_integral;
  if ((desired - output) * integral_change > 0.0f) speed_pid_.SetIntegralError(previous_integral);
  output_nm_ = output;
  command_.Publish(output_nm_);
}
}
