#include "driver/dm_axis.hpp"
#include "driver/dm_position_window.hpp"
#include <algorithm>
#include <cmath>

namespace drv
{
namespace { constexpr float kDegToRad = 0.01745329252f; }
void DmAxis::Init(const dm_pitch_config::MotorConfig& config, DMMotor::MotorType type,
                  const CompensationConfig& compensation)
{
  config_ = &config;
  compensation_.emplace(compensation);
  stock_ratio_ = DMMotor::GetModelSpec(type).stock_ratio;
  vision_control_ = false;
  pid_configured_ = false;
  ApplyPidConfig();
  queue_ = new LibXR::SPSCQueue<DMMotor::SolvedFeedback>(8);
  subscriber_ = new LibXR::Topic::QueuedSubscriber(
      LibXR::Topic::CreateTopic<DMMotor::SolvedFeedback>(config.feedback_topic), *queue_);
  command_ = LibXR::Topic::CreateTopic<DMMotor::ControlCommand>(config.command_topic);
}
void DmAxis::ApplyPidConfig()
{
  if (!config_) return;
  const auto& pid = ActivePidConfig();
  position_pid_ = LibXR::PID<float>(PositionPidParam(pid));
  speed_pid_ = LibXR::PID<float>(SpeedPidParam(pid, config_->torque_limit_nm));
  speed_pid_.SetFeedForward(0.0f);
  speed_derivative_.Reset();
  pid_configured_ = true;
}
void DmAxis::SetVisionControl(bool enabled)
{
  if (!config_ || (pid_configured_ && vision_control_ == enabled)) return;
  vision_control_ = enabled;
  const float current_pos = ControlPosition();
  const bool have_pos = config_->use_imu_position ? imu_position_valid_ : seen_;
  if (have_pos && std::isfinite(current_pos)) target_rad_ = current_pos;
  ApplyPidConfig();
}
bool DmAxis::ModeConfigValid() const
{
  if (!config_ || !config_->control_enabled) return false;
  const auto& c = *config_;
  // 模式命令只依赖通信配置；不同于位置/速度闭环的标定条件。
  return c.imu_timeout_ms > 0u && c.feedback_timeout_ms > 0u &&
      c.mode_retry_ms > dm_pitch_config::kCommandTimeoutMs &&
      c.mode_retry_ms < runtime_config::kMotorEnableTimeoutMs &&
      std::isfinite(c.stick_deadband) && c.stick_deadband >= 0.0f && c.stick_deadband < 1.0f &&
      c.motor_id >= 1u && c.motor_id <= 15u && c.feedback_id <= 0x7ffu &&
      c.feedback_id != 0x200u && c.feedback_id != 0x201u &&
      c.feedback_id != 0x202u && c.feedback_id != 0x204u &&
      std::isfinite(stock_ratio_) && stock_ratio_ > 0.0f &&
      std::isfinite(c.actual_ratio) && c.actual_ratio > 0.0f &&
      std::isfinite(c.init_pos_deg) && std::isfinite(c.p_max) && c.p_max > 0.0f &&
      std::isfinite(c.v_max) && c.v_max > 0.0f && std::isfinite(c.t_max) && c.t_max > 0.0f;
}
bool DmAxis::ConfigValid() const
{
  if (!ModeConfigValid()) return false;
  const auto& c = *config_;
  if (!c.imu_limit) return false;
  if (!std::isfinite(stock_ratio_) || stock_ratio_ <= 0.0f) return false;
  const float extra_ratio = c.actual_ratio / stock_ratio_;
  const float position_period = 2.0f * c.p_max / extra_ratio;
  const bool position_range_valid = !c.limit_enabled
      ? (!c.unwrap_position || (std::isfinite(position_period) && position_period > 0.0f))
      : (c.unwrap_position
            ? DmPositionWindowValid(c.minimum_deg * kDegToRad,
                                    c.maximum_deg * kDegToRad, position_period)
            : std::abs((c.minimum_deg - c.init_pos_deg) * kDegToRad * extra_ratio) <= c.p_max &&
              std::abs((c.maximum_deg - c.init_pos_deg) * kDegToRad * extra_ratio) <= c.p_max);
  // CAN1 同时连接原发射机构；避免与其命令帧及已配置的电机反馈帧冲突。
  const bool feedback_id_free = c.feedback_id != 0x200u && c.feedback_id != 0x201u &&
      c.feedback_id != 0x202u && c.feedback_id != 0x204u;
  const bool resistance_valid = compensation_ && compensation_->Valid(c.torque_limit_nm);
  return c.motor_id >= 1u && c.motor_id <= 15u && c.feedback_id <= 0x7ffu && feedback_id_free &&
      resistance_valid &&
      c.rc_channel >= 0 && c.rc_channel < 4 &&
      (c.direction == 1.0f || c.direction == -1.0f) &&
      (!c.limit_enabled || (std::isfinite(c.minimum_deg) && std::isfinite(c.maximum_deg) &&
                            c.minimum_deg < c.maximum_deg)) &&
      std::isfinite(c.remote_speed_dps) &&
      c.remote_speed_dps > 0.0f &&
      c.imu_axis >= 0 && c.imu_axis < 3 &&
      (c.imu_sign == 1.0f || c.imu_sign == -1.0f) &&
      CascadePidConfigValid(c.remote_pid) && CascadePidConfigValid(c.vision_pid) &&
      std::isfinite(c.torque_limit_nm) && c.torque_limit_nm > 0.0f &&
      c.torque_limit_nm <= c.t_max * extra_ratio &&
      std::isfinite(c.torque_step_nm) && c.torque_step_nm > 0.0f &&
      std::isfinite(c.actual_ratio) && c.actual_ratio > 0.0f &&
      std::isfinite(c.init_pos_deg) &&
      std::isfinite(c.p_max) && c.p_max > 0.0f && std::isfinite(c.v_max) &&
      c.v_max > 0.0f && std::isfinite(c.t_max) && c.t_max > 0.0f &&
      position_range_valid &&
      (!c.use_imu_position || !c.limit_enabled) &&
      c.remote_speed_dps * kDegToRad * extra_ratio <= c.v_max;
}
void DmAxis::UpdateFeedback(uint32_t now_ms)
{
  position_reacquired_ = false;
  DMMotor::SolvedFeedback next{};
  while (queue_ && queue_->Pop(next) == LibXR::ErrorCode::OK)
  {
    raw_position_rad_ = next.position_rad;
    const auto& c = *config_;
    if (c.unwrap_position)
    {
      if (!FeedbackFresh(now_ms)) previous_position_rad_.reset();
      // 丢失连续性后重新选择分支，本轮不允许沿用旧力矩闭环。
      position_reacquired_ |= seen_ && !previous_position_rad_.has_value();
      const float period = 2.0f * c.p_max * stock_ratio_ / c.actual_ratio;
      if (c.limit_enabled)
      {
        next.position_rad = UnwrapDmPosition(raw_position_rad_, c.minimum_deg * kDegToRad,
            c.maximum_deg * kDegToRad, period, previous_position_rad_);
      }
      else if (previous_position_rad_ && std::isfinite(raw_position_rad_) &&
               std::isfinite(period) && period > 0.0f)
      {
        next.position_rad = *previous_position_rad_ +
            std::remainder(raw_position_rad_ - *previous_position_rad_, period);
      }
      else
      {
        next.position_rad = raw_position_rad_;
      }
      if (std::isfinite(next.position_rad)) previous_position_rad_ = next.position_rad;
      else previous_position_rad_.reset();
    }
    feedback_ = next; last_feedback_ms_ = now_ms; seen_ = true;
  }
}
bool DmAxis::FeedbackFresh(uint32_t now_ms) const
{ return config_ && seen_ && uint32_t(now_ms - last_feedback_ms_) < config_->feedback_timeout_ms; }
AngularVelocity DmAxis::ControlVelocity() const
{
  return imu_velocity_;
}
bool DmAxis::ControlVelocityFresh(uint32_t now_ms) const
{
  if (!config_) return false;
  return ControlVelocity().Fresh(now_ms, config_->imu_timeout_ms);
}
bool DmAxis::ControlPositionFresh(uint32_t now_ms) const
{
  if (!config_) return false;
  if (!config_->use_imu_position) return seen_ && std::isfinite(feedback_.position_rad);
  return imu_position_valid_ && std::isfinite(imu_position_rad_) &&
         uint32_t(now_ms - imu_position_ms_) < config_->feedback_timeout_ms;
}
bool DmAxis::Ready(uint32_t now_ms) const
{
  return ReadinessReason(now_ms) == AxisBlockReason::None;
}
bool DmAxis::SoftLimitExceeded() const
{
  return config_ && config_->limit_enabled && std::isfinite(feedback_.position_rad) &&
      (feedback_.position_rad < config_->minimum_deg * kDegToRad ||
       feedback_.position_rad > config_->maximum_deg * kDegToRad);
}
AxisBlockReason DmAxis::ReadinessReason(uint32_t now_ms) const
{
  if (!config_ || !config_->control_enabled) return AxisBlockReason::Disabled;
  if (!config_->imu_limit) return AxisBlockReason::AxisUncalibrated;
  if (!ConfigValid()) return AxisBlockReason::InvalidConfig;
  const auto drive = DriveBlockReason(now_ms);
  if (drive != AxisBlockReason::None) return drive;
  if (!ControlVelocityFresh(now_ms)) return AxisBlockReason::ImuUnavailable;
  if (config_->use_imu_position && !ControlPositionFresh(now_ms))
    return AxisBlockReason::ImuUnavailable;
  if (!std::isfinite(feedback_.position_rad) || !std::isfinite(feedback_.velocity_rad_per_sec))
    return AxisBlockReason::InvalidFeedback;
  if (!config_->use_imu_position && position_reacquired_)
    return AxisBlockReason::PositionReacquired;
  return AxisBlockReason::None;
}
AxisBlockReason DmAxis::DriveBlockReason(uint32_t now_ms) const
{
  if (!ModeConfigValid()) return AxisBlockReason::InvalidConfig;
  if (!seen_) return AxisBlockReason::NoMotorFeedback;
  if (!FeedbackFresh(now_ms)) return AxisBlockReason::MotorFeedbackExpired;
  if ((feedback_.mos_temperature_valid && feedback_.mos_temperature_c > config_->max_temperature_c) ||
      (feedback_.rotor_temperature_valid && feedback_.rotor_temperature_c > config_->max_temperature_c))
    return AxisBlockReason::OverTemperature;
  if (!feedback_.status_valid || feedback_.status != DMMotor::Status::ENABLED)
    return AxisBlockReason::DriveNotEnabled;
  return AxisBlockReason::None;
}
bool DmAxis::MotorEnabled(uint32_t now_ms) const
{ return DriveBlockReason(now_ms) == AxisBlockReason::None; }
void DmAxis::SendZeroTorque()
{
  if (!ModeConfigValid()) return;
  DMMotor::ControlCommand cmd{};
  cmd.kind = DMMotor::CommandKind::CONTROL;
  cmd.position_rad = 0.0f; cmd.velocity_rad_per_sec = 0.0f;
  cmd.kp = 0.0f; cmd.kd = 0.0f; cmd.torque_nm = 0.0f;
  command_.Publish(cmd);
}
void DmAxis::RequestEnable(uint32_t now_ms)
{
  if (!ModeConfigValid() || (mode_sent_ && last_mode_enable_ &&
      uint32_t(now_ms - last_mode_ms_) < config_->mode_retry_ms)) return;
  DMMotor::ControlCommand cmd{};
  cmd.kind = DMMotor::CommandKind::ENABLE;
  command_.Publish(cmd); last_mode_ms_ = now_ms; mode_sent_ = true; last_mode_enable_ = true;
}
void DmAxis::Disable(uint32_t now_ms)
{
  resistance_nm_ = 0.0f;
  if (compensation_) compensation_->Reset();
  position_pid_.Reset(); speed_pid_.Reset(); speed_pid_.SetFeedForward(0.0f);
  speed_target_rad_s_ = 0.0f; output_nm_ = 0.0f;
  velocity_feedforward_rad_s_ = 0.0f; acceleration_feedforward_nm_ = 0.0f;
  speed_derivative_.Reset();
  if (!ModeConfigValid() || (mode_sent_ && !last_mode_enable_ &&
      uint32_t(now_ms - last_mode_ms_) < config_->mode_retry_ms)) return;
  DMMotor::ControlCommand cmd{};
  cmd.kind = DMMotor::CommandKind::DISABLE;
  command_.Publish(cmd); last_mode_ms_ = now_ms; mode_sent_ = true; last_mode_enable_ = false;
}
void DmAxis::HoldCurrent()
{
  if (!config_) return;
  const float current_pos = ControlPosition();
  const bool have_pos = config_->use_imu_position ? imu_position_valid_ : seen_;
  if (!have_pos || !std::isfinite(current_pos)) return;
  target_rad_ = config_->limit_enabled
      ? std::clamp(current_pos, config_->minimum_deg * kDegToRad,
                   config_->maximum_deg * kDegToRad)
      : current_pos;
  resistance_nm_ = 0.0f;
  if (compensation_) compensation_->Reset();
  position_pid_.Reset(); speed_pid_.Reset(); speed_pid_.SetFeedForward(0.0f);
  speed_target_rad_s_ = 0.0f; output_nm_ = 0.0f;
  velocity_feedforward_rad_s_ = 0.0f; acceleration_feedforward_nm_ = 0.0f;
  speed_derivative_.Reset();
}
bool DmAxis::Move(float stick, float dt, uint32_t now_ms,
                  std::optional<float> position_target_rad,
                  float velocity_feedforward_rad_s,
                  float acceleration_feedforward_nm)
{
  if (!Ready(now_ms) || !std::isfinite(stick) || !std::isfinite(dt) || dt <= 0.0f || dt > .02f) return false;
  if ((position_target_rad && !std::isfinite(*position_target_rad)) ||
      !std::isfinite(velocity_feedforward_rad_s) ||
      !std::isfinite(acceleration_feedforward_nm)) return false;
  const auto& c = *config_;
  stick = std::clamp(stick, -1.0f, 1.0f);
  if (std::abs(stick) < c.stick_deadband) stick = 0.0f;
  const float previous_target = target_rad_;
  const float next_target = position_target_rad.value_or(
      target_rad_ + stick * c.direction * c.remote_speed_dps * kDegToRad * dt);
  target_rad_ = c.limit_enabled
      ? std::clamp(next_target, c.minimum_deg * kDegToRad, c.maximum_deg * kDegToRad)
      : next_target;
  // 位置环计算目标速度，速度环根据速度误差输出力矩。
  const float control_position_rad = ControlPosition();
  const auto control_velocity = ControlVelocity();
  resistance_nm_ = compensation_->Update(control_position_rad, control_velocity.rad_s,
                                         (target_rad_ - previous_target) / dt, dt);
  velocity_feedforward_rad_s_ = velocity_feedforward_rad_s;
  acceleration_feedforward_nm_ = acceleration_feedforward_nm;
  const float position_speed_rad_s = position_pid_.Calculate(
      target_rad_, control_position_rad, control_velocity.rad_s, dt);
  const float speed_limit_rad_s = ActivePidConfig().max_speed_dps * kDegToRad;
  speed_target_rad_s_ = std::clamp(position_speed_rad_s + velocity_feedforward_rad_s_,
                                   -speed_limit_rad_s, speed_limit_rad_s);
  // 速度微分使用微秒级采样间隔并独立低通，避免 1 ms 量化抖动与高频放大。
  const uint64_t sample_us = control_velocity.sampled_us != 0u
      ? control_velocity.sampled_us : uint64_t(control_velocity.sampled_ms) * 1000u;
  const float speed_derivative = speed_derivative_.Update(
      control_velocity.rad_s, sample_us, uint64_t(config_->imu_timeout_ms) * 1000u);
  // 让 PID 的抗积分饱和将阻力补偿和视觉加速度前馈一并纳入总输出限幅。
  speed_pid_.SetFeedForward(resistance_nm_ + acceleration_feedforward_nm_);
  const float previous_integral = speed_pid_.GetIntegralError();
  const float wanted_nm = speed_pid_.Calculate(speed_target_rad_s_, control_velocity.rad_s,
                                               speed_derivative, dt);
  if (!std::isfinite(wanted_nm)) return false;
  float limited_nm = std::clamp(wanted_nm, output_nm_ - c.torque_step_nm, output_nm_ + c.torque_step_nm);
  // 到达编码器软限位后禁止继续向外施力。
  if (c.limit_enabled)
  {
    if (feedback_.position_rad >= c.maximum_deg * kDegToRad) limited_nm = std::min(limited_nm, 0.0f);
    if (feedback_.position_rad <= c.minimum_deg * kDegToRad) limited_nm = std::max(limited_nm, 0.0f);
  }
  limited_nm = std::clamp(limited_nm, -c.torque_limit_nm, c.torque_limit_nm);
  // 变化率或方向限幅阻止输出时，不让积分朝饱和方向继续累积。
  const float integral_change = speed_pid_.GetIntegralError() - previous_integral;
  if ((wanted_nm - limited_nm) * integral_change > 0.0f) speed_pid_.SetIntegralError(previous_integral);
  output_nm_ = limited_nm;
  DMMotor::ControlCommand cmd{};
  cmd.kind = DMMotor::CommandKind::CONTROL;
  cmd.position_rad = 0.0f; cmd.velocity_rad_per_sec = 0.0f;
  cmd.kp = 0.0f; cmd.kd = 0.0f; cmd.torque_nm = output_nm_;
  command_.Publish(cmd);
  return true;
}
}
