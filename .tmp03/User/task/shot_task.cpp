// 发射任务：控制两台摩擦轮和一台拨弹电机，处理手动/视觉请求、就绪与堵转状态。
#include "task/shot_task.hpp"

#include <algorithm>
#include <cmath>

#include "driver/dji_axis.hpp"
#include "driver/health.hpp"
#include "config/adrc_config.hpp"
#include "config/shot_config.hpp"
#include "config/friction_config.hpp"
#include "config/vision_config.hpp"
#include "driver/vision.hpp"

// 转速 rpm，拨弹位置 rad、力矩 Nm；仅观测，不参与控制。
struct ShootObservation
{
  float left_speed, right_speed, friction_target_speed, friction_kp, friction_kd;
  float target_position, position, speed, torque, error;
  uint32_t timestamp_ms, online_mask, spinning, ready, state, stalled;
  uint32_t jam_locked, consecutive_jams, shots, fire_mode, trigger;
  // ADRC 观测：friction_mode=1 表示本周期走 ADRC；z1/z2 为观测转速与总扰动。
  uint32_t friction_mode, adrc_selected;
  int32_t adrc_switch_raw;
  float friction_sync_speed, friction_raw_left, friction_raw_right;
  float adrc_z1_left, adrc_z2_left, adrc_z1_right, adrc_z2_right;
};
extern "C" { volatile ShootObservation shoot{}; }

namespace task
{
namespace
{
using namespace shot_config;
using namespace friction_config;
Shot g_shot;
std::atomic<bool>* motion_gate = nullptr;
}  // 匿名命名空间结束。

// 绑定电机反馈队列与 Nm 命令 Topic，不重复实现 CAN 电机协议。
void Shot::InitMotor(Motor& motor, const char* feedback_topic,
                     const char* command_topic)
{
  motor.queue = new LibXR::SPSCQueue<DJIMotor::SolvedFeedback>(kFeedbackQueueDepth);
  motor.subscriber = new LibXR::Topic::QueuedSubscriber(
      LibXR::Topic::CreateTopic<DJIMotor::SolvedFeedback>(feedback_topic), *motor.queue);
  motor.command = LibXR::Topic::CreateTopic<float>(command_topic);
}

// 初始化遥控订阅及三台发射电机，具体 ID 和 CAN 归属由 XRobot 配置。
void Shot::Init()
{
  rc_.Init();
  InitMotor(left_, "/fric_l/fb", "/fric_l/cmd");
  InitMotor(right_, "/fric_r/fb", "/fric_r/cmd");
  InitMotor(feeder_, "/rammc/fb", "/rammc/cmd");
  // ADRC 参数只在这里灌一次；参数非法时保持原 PD，不允许切换。
  const drv::AdrcParams adrc_params{
      .controller_bandwidth = adrc_config::kSpeedBandwidth,
      .observer_bandwidth = adrc_config::kObserverBandwidth,
      .input_gain = adrc_config::kInputGain,
      .output_limit = adrc_config::kOutputLimitRaw,
      .target_rate = adrc_config::kTargetRateRpmPerSec,
      .reference_feed_forward = adrc_config::kReferenceFeedForward};
  const bool left_ok = left_.adrc.SetParams(adrc_params);
  const bool right_ok = right_.adrc.SetParams(adrc_params);
  adrc_available_ = left_ok && right_ok;
}

// 消费最新反馈，并按接收时间更新电机在线状态。
void Shot::UpdateMotor(Motor& motor, LibXR::MillisecondTimestamp now)
{
  DJIMotor::SolvedFeedback latest{};
  bool got = false;
  while (motor.queue->Pop(latest) == LibXR::ErrorCode::OK)
  {
    got = true;
    // 摩擦轮保留原始转速给 ADRC；低通值仍用于就绪判断，与参考工程的更新时机一致。
    if (&motor == &left_ || &motor == &right_)
    {
      const float rpm = latest.velocity_rad_per_sec * kRadToRpm;
      motor.raw_rpm = rpm;
      motor.filtered_rpm += kFeedbackFilterAlpha * (rpm - motor.filtered_rpm);
    }
  }
  if (got)
  {
    motor.feedback = latest;
    motor.last_rx = now;
    motor.seen = true;
  }
  motor.online = motor.seen &&
                 ((now - motor.last_rx).ToMillisecond() < kMotorOfflineMs);
  if (!motor.online && (&motor == &left_ || &motor == &right_))
  {
    motor.filtered_rpm = motor.previous_rpm = motor.filtered_delta_rpm = 0.0f;
    motor.raw_rpm = 0.0f;
  }
}

// 摩擦轮速度环：ADRC 档用专门的转速 ADRC，其他档沿用参考工程对反馈微分的 PD。
float Shot::FrictionRaw(Motor& motor, float target_rpm, float speed_rpm, float dt)
{
  if (adrc_active_) return motor.adrc.Update(target_rpm, speed_rpm, dt);

  motor.filtered_delta_rpm += kDerivativeFilterAlpha *
      ((speed_rpm - motor.previous_rpm) - motor.filtered_delta_rpm);
  motor.previous_rpm = speed_rpm;
  const float pid = std::clamp(kSpeedKp * (target_rpm - speed_rpm) -
      kSpeedKd * motor.filtered_delta_rpm, -kPidOutputLimit, kPidOutputLimit);
  const float raw_limit = static_cast<float>(
      DJIMotor::GetModelSpec(DJIMotor::MotorType::M3508).max_command);
  return std::clamp(pid * kPidOutputToRawCurrent, -raw_limit, raw_limit);
}

// 原始电流计数换算为输出轴力矩并发布，同时记录本拍输出供 ADRC 切换时播种。
void Shot::PublishFriction(Motor& motor, float raw_current)
{
  motor.last_raw = raw_current;
  Publish(motor, drv::DjiAxis::RawCurrentToTorque(DJIMotor::MotorType::M3508,
                                                  kFricTotalRatio, raw_current));
}

// 向 DJIMotor 发布输出轴力矩，单位 Nm。
void Shot::Publish(Motor& motor, float torque_nm)
{
  (void)motor.command.Publish(torque_nm);
}

// 取消推进/反退，以当前角度重置拨弹目标和积分，避免停机后积累旧误差。
void Shot::ResetFeed(float position_deg)
{
  feed_state_ = FeedState::IDLE;
  target_deg_ = position_deg;
  last_target_deg_ = position_deg;
  error_integral_ = 0.0f;
  feed_ticks_ = 0;
  pause_ticks_ = 0;
  stall_ticks_ = 0;
  reverse_ticks_ = 0;
  stalled_.store(false, std::memory_order_relaxed);
}

// 拨弹闭环：保留旧 EISMC 计算及抗饱和，原始电流计数最终换算为 Nm。
float Shot::FeedControl(float dt, float position_deg, float speed_rpm)
{
  // 参数集中在 shot_config.hpp，任务内不再维护另一套常数。
  const float position_error = position_deg - target_deg_;
  const float target_speed_rpm =
      (target_deg_ - last_target_deg_) / std::max(dt, 0.001f) / 6.0f;
  last_target_deg_ = target_deg_;
  const float speed_error = speed_rpm - target_speed_rpm;

  const auto calculate = [&](float integral) {
    const float surface = kFeedPositionWeight * position_error + speed_error + kFeedIntegralWeight * integral;
    const float scaled = surface / kFeedEpsilon;
    const float sat = (std::abs(scaled) <= kFeedSatThreshold)
                          ? scaled
                          : ((scaled > 0.0f) ? 1.0f : -1.0f);
    return kFeedJ * (-kFeedPositionWeight * speed_error - kFeedIntegralWeight * position_error -
                    kFeedK * surface - kFeedEpsilon * sat);
  };

  const float next_integral =
      std::clamp(error_integral_ + position_error * dt, -kFeedIntegralLimit, kFeedIntegralLimit);
  const float proposed = calculate(next_integral);
  /* 饱和时不继续向同一方向积累位置误差。 */
  if (std::abs(proposed) < kFeedRawLimit)
    error_integral_ = next_integral;
  return drv::DjiAxis::RawCurrentToTorque(DJIMotor::MotorType::M2006, kFeedTotalRatio,
                             std::clamp(calculate(error_integral_), -kFeedRawLimit,
                                        kFeedRawLimit));
}

// 每周期：更新反馈 -> 检查放行 -> 稳定摩擦轮 -> 仲裁拨弹 -> 推进或故障处理。
void Shot::Update(float dt, bool motion_go)
{
  const auto now = LibXR::Timebase::GetMilliseconds();
  rc_.Update();
  UpdateMotor(left_, now);
  UpdateMotor(right_, now);
  UpdateMotor(feeder_, now);
  motor_online_mask_.store((left_.online ? 1u : 0u) |
                               (right_.online ? 2u : 0u) |
                               (feeder_.online ? 4u : 0u),
                           std::memory_order_relaxed);

  const float left_rpm = left_.filtered_rpm;
  const float right_rpm = right_.filtered_rpm;
  const float position_deg = feeder_.feedback.position_rad * kRadToDeg;
  const float feed_rpm = feeder_.feedback.velocity_rad_per_sec * kRadToRpm;
  left_rpm_.store(left_rpm, std::memory_order_relaxed);
  right_rpm_.store(right_rpm, std::memory_order_relaxed);
  feed_error_deg_.store(target_deg_ - position_deg, std::memory_order_relaxed);

  // 读取云台线程发布的视觉许可，分别检查云台快照心跳与视觉帧真实收包超时。
  const auto visual = drv::ReadVisionFire();
  const uint32_t now_ms = static_cast<uint32_t>(now);
  const auto within_timeout = [now_ms](uint32_t ts_ms, uint32_t timeout_ms) {
    const int32_t age_ms = static_cast<int32_t>(now_ms - ts_ms);
    return age_ms >= -50 && age_ms < static_cast<int32_t>(timeout_ms);
  };
  const bool fresh = within_timeout(visual.sampled_ms, vision_config::kCommandTimeoutMs);
  const bool command_fresh = fresh && visual.command_fresh &&
      within_timeout(visual.command_received_ms, vision_config::kFireCommandTimeoutMs);
  vision_session_.SetMode(visual.work_mode);
  if (drv::TakeVisionCountReset() && visual.work_mode == 0 && visual.stopped)
    vision_session_.ResetCount();
  if (visual.generation != vision_generation_)
  {
    if (vision_feed_) ResetFeed(position_deg);
    vision_feed_ = false;
    vision_fault_ = false;
    vision_session_.Cancel();
    vision_generation_ = visual.generation;
  }
  const bool vision_target = fresh && visual.target_valid && !visual.stopped;
  const bool enabled = motion_go && !drv::ControlStopped() && !visual.stopped &&
                       (rc_.Online() || vision_target);
  const bool fric_temperature_ok =
      (!left_.feedback.temperature_valid || left_.feedback.temperature_c <= kMaximumTemperatureC) &&
      (!right_.feedback.temperature_valid || right_.feedback.temperature_c <= kMaximumTemperatureC);
  // 天地飞 CH7 控制摩擦轮，DT7 和视觉保留原有开关逻辑。
  const int et_mode = rc_.Online() ? drv::Et08aSwitchPosition(
      rc_.Snapshot().et_raw[drv::kEt08aFireModeChannel - 1]) : 0;
  const bool et_fire_mode = et_mode == drv::kSwMid || et_mode == drv::kSwUp;
  // 故障锁只在遥控在线且明确拨到停火档时解除，掉线或断使能不自动清除。
  const bool stop_selected = rc_.Online() && (drv::kUseEt08a ? et_mode == drv::kSwDown :
      (rc_.Sw(1) == drv::kSwMid || rc_.Sw(1) == drv::kSwDown));
  if (stop_selected)
  {
    jam_locked_ = false;
    consecutive_jams_ = 0;
  }
  const bool spin_request = drv::kUseEt08a ? et_fire_mode :
      ((rc_.Online() && rc_.Sw(1) == drv::kSwUp) || vision_target);
  const bool spin = enabled && spin_request &&
                    left_.online && right_.online && fric_temperature_ok;
  spinning_.store(spin, std::memory_order_relaxed);

  // 摩擦轮速度环：CH5 选择专门的 ADRC 驱动，其他档位沿用原 PD；
  // 目标按 dt 斜坡，停火时保留零速主动减速。
  const bool friction_running = enabled && left_.online && right_.online && fric_temperature_ok;
  const bool adrc_requested = friction_running && adrc_available_ &&
                              drv::AdrcSelected(rc_.Online(), rc_.Snapshot());
  if (adrc_requested != adrc_active_)
  {
    adrc_active_ = adrc_requested;
    if (adrc_active_)
    {
      // 用当前转速和上一拍输出播种观测器，切换瞬间不改变力矩。
      left_.adrc.Reset(left_.raw_rpm, left_.last_raw);
      right_.adrc.Reset(right_.raw_rpm, right_.last_raw);
    }
    else
    {
      // 切回 PD 时把微分滤波状态对齐到当前转速，避免微分冲击。
      left_.previous_rpm = left_.raw_rpm; left_.filtered_delta_rpm = 0.0f;
      right_.previous_rpm = right_.raw_rpm; right_.filtered_delta_rpm = 0.0f;
    }
  }
  float left_raw = 0.0f;
  float right_raw = 0.0f;
  if (friction_running)
  {
    friction_target_rpm_ = spin ? std::min(kFricTargetRpm,
        friction_target_rpm_ + kFricRampRpmPerSec * dt) : 0.0f;
    left_raw = FrictionRaw(left_, kLeftDirection * friction_target_rpm_,
                           adrc_active_ ? left_.raw_rpm : left_rpm, dt);
    right_raw = FrictionRaw(right_, kRightDirection * friction_target_rpm_,
                            adrc_active_ ? right_.raw_rpm : right_rpm, dt);
  }
  else
  {
    friction_target_rpm_ = 0.0f;
    left_.previous_rpm = left_.filtered_delta_rpm = 0.0f;
    right_.previous_rpm = right_.filtered_delta_rpm = 0.0f;
    left_.adrc.Reset(0.0f, 0.0f);
    right_.adrc.Reset(0.0f, 0.0f);
  }
  PublishFriction(left_, left_raw);
  PublishFriction(right_, right_raw);

  // 连续达到就绪转速且拨弹电机在线，才允许一次拨弹动作。
  const bool in_range = spin &&
      left_rpm * kLeftDirection >= kFricReadyMinRpm && left_rpm * kLeftDirection <= kFricReadyMaxRpm &&
      right_rpm * kRightDirection >= kFricReadyMinRpm && right_rpm * kRightDirection <= kFricReadyMaxRpm;
  ready_ticks_ = in_range ? std::min<uint16_t>(ready_ticks_ + 1, kReadyTicks) : 0;
  const bool ready = ready_ticks_ >= kReadyTicks && feeder_.online;
  ready_.store(ready, std::memory_order_relaxed);
  const int wheel = rc_.Online() ? rc_.Snapshot().raw[drv::kRcWheel] : 0;
  const bool vision_timeout =
      uint32_t(now_ms - vision_feed_started_ms_) >= vision_config::kVisionFeedTimeoutMs;
  if (vision_feed_ && (!vision_target || vision_timeout))
  {
    if (vision_target && vision_timeout)
      vision_fault_ = true;
    ResetFeed(position_deg);
    vision_session_.Cancel();
    vision_feed_ = false;
  }

  if (!enabled || !feeder_.online || !spin)
  {
    et_fire_mode_ = 0;
    et_trigger_released_ = false;
    et_trigger_previous_ = false;
    et_trigger_pressed_ = false;
    vision_session_.Cancel(); vision_feed_ = false;
    ResetFeed(position_deg);
    stalled_.store(jam_locked_, std::memory_order_relaxed);
    feed_seeded_ = feeder_.online;
    feed_error_deg_.store(0.0f, std::memory_order_relaxed);
    Publish(feeder_, 0.0f);
    return;
  }
  if (jam_locked_)
  {
    vision_session_.Cancel(); vision_feed_ = false;
    ResetFeed(position_deg);
    stalled_.store(true, std::memory_order_relaxed);
    feed_error_deg_.store(0.0f, std::memory_order_relaxed);
    Publish(feeder_, 0.0f);
    return;
  }
  if (!feed_seeded_)
  {
    ResetFeed(position_deg);
    feed_seeded_ = true;
  }
  // 掉速时不启动新动作；正在推进或反退的动作继续，停火/掉线仍立即中断。
  if (!ready && feed_state_ == FeedState::IDLE)
  {
    et_fire_mode_ = 0;
    et_trigger_released_ = false;
    et_trigger_previous_ = false;
    et_trigger_pressed_ = false;
    vision_session_.Cancel(); vision_feed_ = false;
    ResetFeed(position_deg);
    feed_error_deg_.store(0.0f, std::memory_order_relaxed);
    Publish(feeder_, 0.0f);
    return;
  }

  // 发射门控：手动模式需摩擦轮+云台启用轴就绪+遥控发射；自瞄模式再叠加视觉开火命令。
  bool manual_trigger = wheel < -kTriggerRawThreshold;
  if constexpr (drv::kUseEt08a)
  {
    const int raw = rc_.Snapshot().et_raw[drv::kEt08aFireChannel - 1];
    const bool valid = rc_.Online() && raw >= 0 && raw <= 2047;
    const int centered = raw - 1024;
    if (et_fire_mode_ != et_mode || !valid)
    {
      et_fire_mode_ = et_mode;
      et_trigger_released_ = false;
      et_trigger_previous_ = false;
      et_trigger_pressed_ = false;
    }
    // 触发和释放使用不同阈值，避免摇杆在边界附近抖动造成重复触发。
    if (valid && centered <= drv::kEt08aFirePressRaw) et_trigger_pressed_ = true;
    else if (!valid || centered >= drv::kEt08aFireReleaseRaw)
    {
      et_trigger_pressed_ = false;
      et_trigger_previous_ = false;
    }
    if (valid && centered >= drv::kEt08aFireReleaseRaw) et_trigger_released_ = true;
    manual_trigger = valid && et_trigger_released_ && et_trigger_pressed_ &&
                     (et_mode == drv::kSwUp || !et_trigger_previous_);
  }
  const bool axes_ready = fresh && visual.axes_ready;
  const bool auto_aim_mode = fresh && (visual.work_mode != 0);
  bool vision_trigger = false;
  if (ready && feed_state_ == FeedState::IDLE && axes_ready && manual_trigger &&
      !vision_fault_ && vision_target && command_fresh && visual.permitted &&
      visual.command.mode == 1)
  {
    if (visual.work_mode == 1 && visual.command.fire == 1) vision_trigger = true;
    else if (vision_session_.Begin(visual.command)) vision_trigger = true;
  }
  const bool fire_trigger = axes_ready && manual_trigger &&
                            (!auto_aim_mode || vision_trigger);
  if (ready && feed_state_ == FeedState::IDLE && fire_trigger)
  {
    if constexpr (drv::kUseEt08a)
      if (et_mode != drv::kSwUp) et_trigger_previous_ = true;
    vision_feed_ = auto_aim_mode && vision_trigger;
    vision_feed_started_ms_ = now_ms;
    target_deg_ = position_deg + kFeedDirection * kSingleAngleDeg;
    feed_state_ = FeedState::ADVANCE;
    feed_ticks_ = 0;
    pause_ticks_ = 0;
  }

  // 推进到位后确认发射；手动堵转反退，视觉堵转则终止当前请求。
  if (feed_state_ == FeedState::ADVANCE)
  {
    if (feed_ticks_ < kShotIntervalTicks) ++feed_ticks_;
    const float stall_torque_nm = drv::DjiAxis::RawCurrentToTorque(
        DJIMotor::MotorType::M2006, kFeedTotalRatio, kFeedStallRaw);
    if (std::abs(feeder_.feedback.torque_nm) > stall_torque_nm &&
        std::abs(feed_rpm) < kFeedStallSpeedRpm &&
        (target_deg_ - position_deg) * kFeedDirection > kFeedArrivalToleranceDeg)
      ++stall_ticks_;
    else
      stall_ticks_ = 0;

    if (stall_ticks_ >= kStallTicks)
    {
      if (vision_feed_)
      {
        vision_fault_ = true;
        vision_session_.Cancel(); vision_feed_ = false;
        ResetFeed(position_deg);
        stalled_.store(true, std::memory_order_relaxed);
        Publish(feeder_, 0.0f);
        return;
      }
      if (++consecutive_jams_ >= kMaxConsecutiveJams)
      {
        jam_locked_ = true;
        ResetFeed(position_deg);
        stalled_.store(true, std::memory_order_relaxed);
        Publish(feeder_, 0.0f);
        return;
      }
      target_deg_ = position_deg - kFeedDirection * kReverseAngleDeg;
      error_integral_ = 0.0f;
      feed_state_ = FeedState::REVERSE;
      reverse_ticks_ = 0;
      stalled_.store(true, std::memory_order_relaxed);
    }
    else if (feed_ticks_ >= kShotIntervalTicks &&
             (position_deg - target_deg_) * kFeedDirection >= -kFeedArrivalToleranceDeg)
    {
      if (++pause_ticks_ >= kPauseTicks)
      {
        shots_.fetch_add(1u, std::memory_order_relaxed);
        consecutive_jams_ = 0;
        if (vision_feed_) vision_session_.Complete();
        vision_feed_ = false;
        feed_state_ = FeedState::IDLE;
        target_deg_ = position_deg;
        error_integral_ = 0.0f;
      }
    }
    else pause_ticks_ = 0; // 必须连续保持在到位范围内。
  }
  else if (feed_state_ == FeedState::REVERSE)
  {
    if ((position_deg - target_deg_) * kFeedDirection <= kFeedArrivalToleranceDeg)
      ResetFeed(position_deg);
    else if (++reverse_ticks_ >= kReverseTimeoutTicks)
    {
      jam_locked_ = true;
      ResetFeed(position_deg);
      stalled_.store(true, std::memory_order_relaxed);
      Publish(feeder_, 0.0f);
      return;
    }
  }

  feed_error_deg_.store(target_deg_ - position_deg, std::memory_order_relaxed);
  Publish(feeder_, FeedControl(dt, position_deg, feed_rpm));
}

void Shot::UpdateObservation(uint32_t now_ms)
{
  constexpr float kDegToRad = 0.01745329252f;
  shoot.left_speed = left_rpm_.load(std::memory_order_relaxed);
  shoot.right_speed = right_rpm_.load(std::memory_order_relaxed);
  shoot.friction_target_speed = friction_target_rpm_;
  shoot.friction_kp = kSpeedKp; shoot.friction_kd = kSpeedKd;
  shoot.target_position = target_deg_ * kDegToRad;
  shoot.position = feeder_.feedback.position_rad;
  shoot.speed = feeder_.feedback.velocity_rad_per_sec;
  shoot.torque = feeder_.feedback.torque_nm;
  shoot.error = feed_error_deg_.load(std::memory_order_relaxed) * kDegToRad;
  shoot.timestamp_ms = now_ms;
  shoot.online_mask = motor_online_mask_.load(std::memory_order_relaxed);
  shoot.spinning = spinning_.load(std::memory_order_relaxed);
  shoot.ready = ready_.load(std::memory_order_relaxed) && !jam_locked_;
  shoot.state = static_cast<uint32_t>(feed_state_);
  shoot.stalled = stalled_.load(std::memory_order_relaxed);
  shoot.jam_locked = jam_locked_; shoot.consecutive_jams = consecutive_jams_;
  shoot.shots = shots_.load(std::memory_order_relaxed);
  shoot.fire_mode = drv::kUseEt08a && rc_.Online()
      ? drv::Et08aSwitchPosition(rc_.Snapshot().et_raw[drv::kEt08aFireModeChannel - 1]) : 0u;
  shoot.trigger = drv::kUseEt08a && et_trigger_pressed_;
  // ADRC 档位与观测器状态；切换瞬间用这些字段核对是否按预期切回 PD。
  shoot.friction_mode = adrc_active_ ? 1u : 0u;
  shoot.adrc_selected = drv::AdrcSelected(rc_.Online(), rc_.Snapshot()) ? 1u : 0u;
  shoot.adrc_switch_raw = drv::kUseEt08a
      ? rc_.Snapshot().et_raw[drv::kEt08aAdrcChannel - 1] : 0;
  shoot.friction_sync_speed = left_.filtered_rpm * kLeftDirection -
                              right_.filtered_rpm * kRightDirection;
  shoot.friction_raw_left = left_.last_raw;
  shoot.friction_raw_right = right_.last_raw;
  shoot.adrc_z1_left = left_.adrc.EstimatedValue();
  shoot.adrc_z2_left = left_.adrc.EstimatedDisturbance();
  shoot.adrc_z1_right = right_.adrc.EstimatedValue();
  shoot.adrc_z2_right = right_.adrc.EstimatedDisturbance();
}

// 发射线程入口：周期执行状态机，并把完成计数回报给视觉状态上行。
void ShotTask(const TaskDef& self)
{
  Loop loop(self.idx, self.period_ms);
  loop.Run([](float dt) {
    g_shot.Update(dt, motion_gate->load(std::memory_order_acquire));
    g_shot.UpdateObservation(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));
    drv::ReportVisionShots(g_shot.VisionAcknowledged(), g_shot.Shots());
  });
}
Shot& GetShot() { return g_shot; }
void BindShotGate(std::atomic<bool>& gate) { motion_gate = &gate; }
}  // task 命名空间结束。
