// 视觉业务适配：姿态坐标转换、状态上报、遥控优先仲裁与发射许可发布。
#include "driver/vision.hpp"

#include "config/vision_config.hpp"
#include "driver/health.hpp"
#include "driver/low_pass.hpp"
#include "driver/usb_cdc.hpp"
#include "driver/vision_link.hpp"
#include "driver/vision_pose.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>

// 自瞄观测组：角度 rad、角速度 rad/s、角加速度 rad/s²、力矩 Nm。
struct AutoAimObservation
{
  float target_yaw, yaw, yaw_error;
  float target_yaw_speed, yaw_speed, yaw_speed_error, target_yaw_acceleration;
  float target_pitch, pitch, pitch_error;
  float target_pitch_speed, pitch_speed, pitch_speed_error, target_pitch_acceleration;
  float motor_target_yaw_deg, motor_target_pitch_deg;
  float yaw_velocity_feedforward, pitch_velocity_feedforward;
  float yaw_acceleration_feedforward, pitch_acceleration_feedforward;
  float yaw_velocity_gain, pitch_velocity_gain;
  float yaw_acceleration_gain, pitch_acceleration_gain;
  uint32_t timestamp_ms, command_age_ms, usb_rx_age_ms, usb_rx_max_age_ms, sequence;
  uint32_t usb_rx_bytes, protocol_rx_packets, usb_tx_packets;
  uint32_t usb_state, usb_generation, usb_bind_count, usb_unbind_count;
  uint32_t usb_recovery_count, usb_tx_complete_age_ms, usb_tx_full, usb_tx_busy;
  uint32_t connected, command_fresh, pose_valid, take_control;
  uint32_t work_mode, command_mode, fire, yaw_ready, pitch_ready, axes_ready;
};
extern "C" {
volatile AutoAimObservation auto_aim{};
}

namespace drv
{
namespace
{
using namespace vision_config;
std::atomic<uint8_t> enemy_color{kEnemyColor}, ack{0};
std::atomic<uint32_t> total_shots{0}, selection{0};
uint8_t WorkMode() { return uint8_t(selection.load(std::memory_order_acquire)); }
void ChangeSelection(int mode = -1)
{
  uint32_t old = selection.load(std::memory_order_relaxed);
  uint32_t next;
  do
  {
    next = ((old + 256u) & 0xffffff00u) | (mode < 0 ? old & 255u : uint32_t(mode));
  } while (!selection.compare_exchange_weak(old, next, std::memory_order_release,
                                            std::memory_order_relaxed));
}
std::atomic<bool> reset_count{false};
LibXR::Mutex& FireMutex()
{
  static LibXR::Mutex mutex;
  return mutex;
}
VisionFire fire_state;
VisionPose pose;
FirstOrderLowPass<float> vision_gyro_filter[3] = {
    FirstOrderLowPass<float>(kVisionGyroLpfHz),
    FirstOrderLowPass<float>(kVisionGyroLpfHz),
    FirstOrderLowPass<float>(kVisionGyroLpfHz)};
float vision_filtered_gyro[3]{};
float vision_filtered_q[4]{1.0f, 0.0f, 0.0f, 0.0f};
uint32_t last_state_ms = 0, minimum_sequence = 0, minimum_active_sequence = 0;
uint32_t control_generation = 0;
uint32_t last_usb_rx_bytes = 0, last_usb_rx_ms = 0;
uint32_t maximum_usb_rx_age_ms = 0;
uint32_t last_vision_gyro_ms = 0, last_vision_q_ms = 0, last_target_filter_ms = 0;
bool usb_rx_seen = false;
bool vision_gyro_seen = false, vision_q_seen = false;
bool target_filter_initialized = false;
float filtered_target_yaw = 0.0f, filtered_target_pitch = 0.0f;
bool previous_stop = true;
bool have_visual_target = false;
vision::Command visual_target{};
void ResetTargetAngleFilter()
{
  target_filter_initialized = false;
}
void FilterTargetAngles(uint32_t now_ms, float target_yaw, float target_pitch,
                        float& out_yaw, float& out_pitch)
{
  if (kVisionTargetLpfHz <= 0.0f || !std::isfinite(target_yaw) || !std::isfinite(target_pitch))
  {
    ResetTargetAngleFilter();
    out_yaw = target_yaw;
    out_pitch = target_pitch;
    return;
  }
  const uint32_t elapsed_ms = now_ms - last_target_filter_ms;
  if (!target_filter_initialized || elapsed_ms >= 50u)
  {
    filtered_target_yaw = target_yaw;
    filtered_target_pitch = target_pitch;
    last_target_filter_ms = now_ms;
    target_filter_initialized = true;
  }
  else if (elapsed_ms > 0u)
  {
    constexpr float kTwoPi = 6.28318530718f;
    const float dt = static_cast<float>(elapsed_ms) * 0.001f;
    const float tau = 1.0f / (kTwoPi * kVisionTargetLpfHz);
    const float alpha = dt / (tau + dt);
    // yaw 按最短角差更新，兼容连续坐标与 ±π 回绕，避免跨边界反转 360°。
    const float yaw_delta = std::remainder(target_yaw - filtered_target_yaw, kTwoPi);
    filtered_target_yaw += yaw_delta * alpha;
    filtered_target_pitch += (target_pitch - filtered_target_pitch) * alpha;
    last_target_filter_ms = now_ms;
  }
  out_yaw = filtered_target_yaw;
  out_pitch = filtered_target_pitch;
}
bool FilterVisionQuaternion(const ImuSample& sample)
{
  float q_in[4];
  float norm2 = 0.0f;
  for (unsigned i = 0; i < 4; ++i)
  {
    q_in[i] = sample.q[i];
    if (!std::isfinite(q_in[i])) return false;
    norm2 += q_in[i] * q_in[i];
  }
  if (!std::isfinite(norm2) || norm2 < 1e-8f) return false;
  const float inv_norm = 1.0f / std::sqrt(norm2);
  for (unsigned i = 0; i < 4; ++i) q_in[i] *= inv_norm;

  if (kVisionQuatLpfHz <= 0.0f)
  {
    for (unsigned i = 0; i < 4; ++i) vision_filtered_q[i] = q_in[i];
    last_vision_q_ms = sample.sampled_ms;
    vision_q_seen = true;
    return true;
  }
  if (!vision_q_seen || sample.sampled_ms != last_vision_q_ms)
  {
    const uint32_t elapsed_ms = sample.sampled_ms - last_vision_q_ms;
    if (!vision_q_seen || elapsed_ms == 0u || elapsed_ms >= 20u)
    {
      for (unsigned i = 0; i < 4; ++i) vision_filtered_q[i] = q_in[i];
    }
    else
    {
      // 半球符号对齐，避免 q 与 -q 翻转导致插值绕大圆。
      float dot = 0.0f;
      for (unsigned i = 0; i < 4; ++i) dot += vision_filtered_q[i] * q_in[i];
      if (dot < 0.0f)
        for (unsigned i = 0; i < 4; ++i) q_in[i] = -q_in[i];

      constexpr float kTwoPi = 6.283185307f;
      const float dt = static_cast<float>(elapsed_ms) * 0.001f;
      const float tau = 1.0f / (kTwoPi * kVisionQuatLpfHz);
      const float alpha = dt / (tau + dt);
      float filtered_norm2 = 0.0f;
      for (unsigned i = 0; i < 4; ++i)
      {
        vision_filtered_q[i] += (q_in[i] - vision_filtered_q[i]) * alpha;
        filtered_norm2 += vision_filtered_q[i] * vision_filtered_q[i];
      }
      if (!std::isfinite(filtered_norm2) || filtered_norm2 < 1e-8f)
      {
        for (unsigned i = 0; i < 4; ++i) vision_filtered_q[i] = q_in[i];
      }
      else
      {
        const float filtered_inv_norm = 1.0f / std::sqrt(filtered_norm2);
        for (unsigned i = 0; i < 4; ++i) vision_filtered_q[i] *= filtered_inv_norm;
      }
    }
    last_vision_q_ms = sample.sampled_ms;
    vision_q_seen = true;
  }
  return true;
}
bool Pose(const ImuSample& sample, vision::State& state)
{
  if (!sample.gyro_valid) return false;
  if (!vision_gyro_seen || sample.gyro_sampled_ms != last_vision_gyro_ms)
  {
    const uint32_t elapsed_ms = sample.gyro_sampled_ms-last_vision_gyro_ms;
    if (!vision_gyro_seen || elapsed_ms == 0u || elapsed_ms >= 20u)
      for (auto& filter : vision_gyro_filter) filter.Reset();
    const float dt = vision_gyro_seen ? static_cast<float>(elapsed_ms)*0.001f : 0.0f;
    for (unsigned i=0; i<3; ++i)
      vision_filtered_gyro[i] = vision_gyro_filter[i].Update(sample.gyro[i], dt);
    last_vision_gyro_ms = sample.gyro_sampled_ms;
    vision_gyro_seen = true;
  }
  if (!FilterVisionQuaternion(sample)) return false;
  return pose.Update(vision_filtered_q, vision_filtered_gyro, BodyToImuWxyz().data(), state);
}

}
void InitVisionState(LibXR::HardwareContainer& hardware)
{
  (void)FireMutex();
  static VisionLink link(hardware, "vision_uart", kCommandTimeoutEnabled,
                         kCommandTimeoutMs, kStatePeriodMs,
                         kUsbTxCompletionTimeoutMs, kUsbReconnectDelayMs,
                         kUsbRecoveryBackoffMs, kUsbLinkActivityTimeoutMs,
                         kUsbAutoRecoveryEnabled);
  (void)link;
}
VisionFire ReadVisionFire()
{ LibXR::Mutex::LockGuard lock(FireMutex()); return fire_state; }
void ReportVisionShots(uint8_t acknowledged, uint32_t total)
{ ack.store(acknowledged); total_shots.store(total); }
bool TakeVisionCountReset() { return reset_count.exchange(false); }
VisionOutput UpdateVision(const VisionInput& input, const ImuSample& imu)
{
  auto* link = VisionLink::Instance();
  const auto snapshot = link ? link->ReadSnapshot() : VisionLink::Snapshot{};
  const auto remote = SelectRemoteVision(input.rc_online, input.right_switch,
                                         input.left_switch, kRequestedMode);
  const bool control_stop = ControlStopped() || input.rc_stop || remote.stopped;
  const uint8_t effective_mode = control_stop ? 0 : remote.mode;
  const uint8_t previous_mode = WorkMode();
  // 每次从空闲重新进入视觉模式，都开始一轮新的收发会话。
  if (link && previous_mode == 0 && effective_mode != 0)
    link->RequestSessionReset();
  if (previous_mode != effective_mode || previous_stop != control_stop)
    ChangeSelection(effective_mode);
  previous_stop = control_stop;
  const uint32_t selected = selection.load(std::memory_order_acquire);
  const uint8_t selected_mode = uint8_t(selected);
  const uint32_t selected_generation = selected >> 8;
  if (selected_generation != control_generation)
  {
    control_generation = selected_generation;
    minimum_sequence = snapshot.received.sequence;
    minimum_active_sequence = snapshot.active_received.sequence;
    have_visual_target = false;
    visual_target = {};
    ResetTargetAngleFilter();
  }
  vision::State state;
  const bool pose_ready = imu.valid && uint32_t(input.now_ms-imu.sampled_ms) < kImuTimeoutMs && Pose(imu, state);
  state.mode = selected_mode; state.enemy_color = enemy_color.load();
  state.bullet_speed = kBulletSpeedMps;
  state.bullet_count = static_cast<uint16_t>(total_shots.load());
  state.already_shoot_count = ack.load();
  if (link && pose_ready && uint32_t(input.now_ms-last_state_ms) >= kStatePeriodMs)
  { last_state_ms = input.now_ms; link->SetState(state, imu.sampled_ms); }
  const auto& rx = snapshot.received;
  const auto& c = rx.command;
  const auto& active = snapshot.active_received;
  const bool fresh = snapshot.connected && rx.seen &&
                     (!kCommandTimeoutEnabled ||
                      rx.Fresh(input.now_ms, kCommandTimeoutMs)) &&
                     int32_t(rx.sequence-minimum_sequence) > 0;
  const bool active_fresh = snapshot.connected && active.seen &&
                            (!kCommandTimeoutEnabled ||
                             active.Fresh(input.now_ms, kCommandTimeoutMs)) &&
                            int32_t(active.sequence-minimum_active_sequence) > 0;
  const auto within_limits = [](const vision::Command& cmd) {
    return std::abs(cmd.pitch) <= kMaxPitchRad &&
           std::abs(cmd.yaw_vel) <= kMaxRateRadS &&
           std::abs(cmd.pitch_vel) <= kMaxRateRadS &&
           std::abs(cmd.yaw_acc) <= kMaxAccRadS2 &&
           std::abs(cmd.pitch_acc) <= kMaxAccRadS2;
  };
  const bool active_valid = active_fresh && active.command.mode == 1u &&
                            within_limits(active.command);
  const bool latest_valid = fresh && c.mode == 1u && within_limits(c);
  if (selected_mode == 0 || control_stop)
  {
    have_visual_target = false;
    visual_target = {};
    ResetTargetAngleFilter();
  }
  else if (active_valid)
  {
    // 视觉下发的 mode 会 0/1 混杂，且 mode==0 时角度字段为 (0,0)：
    // 仅在收到有效（mode==1 且在物理限幅内）视觉帧时立即执行瞬时阶跃/跟踪目标；
    // mode==0 或超限错误帧一律不读取，保持上次有效目标。
    if (!have_visual_target) ResetTargetAngleFilter();
    visual_target = active.command;
    have_visual_target = true;
  }
  vision::Command control_command = visual_target;
  if (!have_visual_target)
  {
    // 刚进入自瞄且尚未收到当前会话的 mode==1 新包时保持当前姿态。
    ResetTargetAngleFilter();
    control_command.yaw = state.yaw;
    control_command.pitch = state.pitch;
  }
  else
  {
    // 对视觉下发目标角度按 1 kHz 节拍做一阶低通；开火门控仍使用未滤波原始目标 c。
    FilterTargetAngles(input.now_ms, control_command.yaw, control_command.pitch,
                       control_command.yaw, control_command.pitch);
  }
  if (!latest_valid)
  {
    // 最新帧为 mode==0、超限错误帧或暂无新数据时保持最后有效角度，并清除轨迹前馈。
    control_command.yaw_vel = 0.0f;
    control_command.yaw_acc = 0.0f;
    control_command.pitch_vel = 0.0f;
    control_command.pitch_acc = 0.0f;
  }
  VisionOutput out;
  out.stop = control_stop;
  // yaw 走最短角差，既兼容连续坐标，又防止跨圈或上位机回绕时反转整圈。
  const float position_error[] = {
      std::remainder(control_command.yaw-state.yaw, 6.28318530718f),
      control_command.pitch-state.pitch};
  const float velocity_error[] = {
      control_command.yaw_vel-state.yaw_vel,
      control_command.pitch_vel-state.pitch_vel};
  // 本地切入视觉模式即交出控制权；摇杆和视觉 mode 不再撤销接管。
  out.take_control = !out.stop && (input.yaw_ready || input.pitch_ready) &&
                     selected_mode != 0 && pose_ready;
  if (out.take_control)
  {
    const float acc[] = {control_command.yaw_acc, control_command.pitch_acc};
    for (unsigned i=0; i<2; ++i)
    {
      const float sign = i == 0 ? input.yaw_motor_sign : input.pitch_motor_sign;
      const float physical_angle_per_encoder_angle =
          (i == 0 && input.yaw_use_imu_position) ? 1.0f : kPhysicalAnglePerEncoderAngle[i];
      out.target_active[i] = std::abs(position_error[i]) >= kTargetDeadbandDeg[i]*kDegToRad;
      out.target_deg[i] = input.position_deg[i] +
          sign*position_error[i]*kRadToDeg/physical_angle_per_encoder_angle;
      // yaw 使用 IMU 世界系位置环时直接输出世界系物理参考；编码器外环轴（如 pitch1）仍换算到编码器坐标。
      out.velocity_rad_s[i] = out.target_active[i]
          ? sign*(i == 0 ? control_command.yaw_vel : control_command.pitch_vel)/
                physical_angle_per_encoder_angle
          : 0.0f;
      out.acceleration_rad_s2[i] = out.target_active[i]
          ? sign*acc[i]/physical_angle_per_encoder_angle : 0.0f;
      out.velocity_feedforward_rad_s[i] =
          kVelocityFeedforwardGain[i] * out.velocity_rad_s[i];
      out.acceleration_feedforward_nm[i] =
          kAccelerationFeedforwardNmPerRadS2[i] * out.acceleration_rad_s2[i];
    }
  }
  auto_aim.target_yaw = control_command.yaw; auto_aim.yaw = state.yaw;
  auto_aim.yaw_error = position_error[0];
  auto_aim.target_yaw_speed = control_command.yaw_vel; auto_aim.yaw_speed = state.yaw_vel;
  auto_aim.yaw_speed_error = velocity_error[0];
  auto_aim.target_yaw_acceleration = control_command.yaw_acc;
  auto_aim.target_pitch = control_command.pitch; auto_aim.pitch = state.pitch;
  auto_aim.pitch_error = position_error[1];
  auto_aim.target_pitch_speed = control_command.pitch_vel; auto_aim.pitch_speed = state.pitch_vel;
  auto_aim.pitch_speed_error = velocity_error[1];
  auto_aim.target_pitch_acceleration = control_command.pitch_acc;
  auto_aim.motor_target_yaw_deg = out.target_deg[0];
  auto_aim.motor_target_pitch_deg = out.target_deg[1];
  auto_aim.yaw_velocity_feedforward = out.velocity_feedforward_rad_s[0];
  auto_aim.pitch_velocity_feedforward = out.velocity_feedforward_rad_s[1];
  auto_aim.yaw_acceleration_feedforward = out.acceleration_feedforward_nm[0];
  auto_aim.pitch_acceleration_feedforward = out.acceleration_feedforward_nm[1];
  auto_aim.yaw_velocity_gain = kVelocityFeedforwardGain[0];
  auto_aim.pitch_velocity_gain = kVelocityFeedforwardGain[1];
  auto_aim.yaw_acceleration_gain = kAccelerationFeedforwardNmPerRadS2[0];
  auto_aim.pitch_acceleration_gain = kAccelerationFeedforwardNmPerRadS2[1];
  auto_aim.timestamp_ms = input.now_ms;
  auto_aim.command_age_ms = rx.seen ? uint32_t(input.now_ms-rx.received_ms) : 0xffffffffu;
  const uint32_t usb_rx_bytes = UsbCdcReceivedBytes();
  if (!snapshot.connected)
  {
    last_usb_rx_bytes = usb_rx_bytes;
    usb_rx_seen = false;
  }
  else if (usb_rx_bytes != last_usb_rx_bytes)
  {
    last_usb_rx_bytes = usb_rx_bytes;
    last_usb_rx_ms = input.now_ms;
    usb_rx_seen = true;
  }
  const uint32_t usb_rx_age_ms = usb_rx_seen ? uint32_t(input.now_ms-last_usb_rx_ms)
                                             : 0xffffffffu;
  auto_aim.usb_rx_age_ms = usb_rx_age_ms;
  if (snapshot.connected && usb_rx_seen)
    maximum_usb_rx_age_ms = std::max(maximum_usb_rx_age_ms, usb_rx_age_ms);
  auto_aim.usb_rx_max_age_ms = maximum_usb_rx_age_ms;
  auto_aim.sequence = rx.sequence;
  auto_aim.usb_rx_bytes = usb_rx_bytes;
  auto_aim.protocol_rx_packets = rx.sequence;
  auto_aim.usb_tx_packets = UsbCdcTransmittedPackets();
  auto_aim.usb_state = static_cast<uint32_t>(UsbCdcGetState());
  auto_aim.usb_generation = UsbCdcGeneration();
  auto_aim.usb_bind_count = UsbCdcBindCount();
  auto_aim.usb_unbind_count = UsbCdcUnbindCount();
  auto_aim.usb_recovery_count = UsbCdcRecoveryCount();
  const uint32_t last_tx_complete_ms = UsbCdcLastTxCompleteMs();
  auto_aim.usb_tx_complete_age_ms = last_tx_complete_ms != 0U
      ? uint32_t(input.now_ms-last_tx_complete_ms) : 0xffffffffu;
  auto_aim.usb_tx_full = snapshot.tx_full;
  auto_aim.usb_tx_busy = snapshot.tx_busy;
  auto_aim.connected = snapshot.connected; auto_aim.command_fresh = fresh;
  auto_aim.pose_valid = pose_ready; auto_aim.take_control = out.take_control;
  auto_aim.work_mode = selected_mode; auto_aim.command_mode = c.mode;
  auto_aim.fire = c.fire; auto_aim.yaw_ready = input.yaw_ready;
  auto_aim.pitch_ready = input.pitch_ready; auto_aim.axes_ready = input.axes_ready;
  // 开火许可强制检查视觉真实收包超时，不受 kCommandTimeoutEnabled 关闭影响。
  const bool fire_command_fresh = snapshot.connected && rx.seen &&
                                  rx.Fresh(input.now_ms, kFireCommandTimeoutMs) &&
                                  int32_t(rx.sequence - minimum_sequence) > 0;
  const bool fire_command_valid = fire_command_fresh && c.mode == 1u && within_limits(c);
  VisionFire f;
  f.command = fire_command_valid ? c : vision::Command{};
  f.sampled_ms = input.now_ms;
  f.command_received_ms = rx.seen ? rx.received_ms : 0u;
  f.generation = selected_generation;
  f.work_mode = selected_mode; f.axes_ready = input.axes_ready; f.stopped = out.stop;
  f.target_valid = input.axes_ready && out.take_control;
  f.command_fresh = fire_command_valid;
  const float predicted_yaw = state.yaw + state.yaw_vel * kFireLeadTimeS;
  const float predicted_pitch = state.pitch + state.pitch_vel * kFireLeadTimeS;
  const float fire_yaw_error = std::remainder(c.yaw - predicted_yaw, 6.28318530718f);
  const float fire_pitch_error = c.pitch - predicted_pitch;
  f.permitted = f.target_valid && fire_command_valid &&
                std::abs(fire_yaw_error) < kAimToleranceYawRad &&
                std::abs(fire_pitch_error) < kAimTolerancePitchRad;
  { LibXR::Mutex::LockGuard lock(FireMutex()); fire_state = f; }
  return out;
}
std::optional<float> LimitVisionTarget(bool take_control, bool axis_ready, bool target_active,
                                       float target_deg, float current_target_rad,
                                       float max_speed_dps, float max_acceleration_dps2,
                                       float dt, float& limited_velocity_rad_s,
                                       std::optional<float> minimum_deg,
                                       std::optional<float> maximum_deg)
{
  if (!take_control || !axis_ready || !std::isfinite(target_deg) ||
      !std::isfinite(current_target_rad) || !std::isfinite(max_speed_dps) ||
      !std::isfinite(max_acceleration_dps2) || !std::isfinite(limited_velocity_rad_s) ||
      max_speed_dps <= 0.0f || max_acceleration_dps2 <= 0.0f ||
      !std::isfinite(dt) || dt <= 0.0f || dt > 0.02f)
  {
    limited_velocity_rad_s = 0.0f;
    return std::nullopt;
  }
  const bool has_soft_limit = minimum_deg.has_value() && maximum_deg.has_value();
  float min_rad = 0.0f, max_rad = 0.0f;
  if (has_soft_limit)
  {
    if (!std::isfinite(*minimum_deg) || !std::isfinite(*maximum_deg) ||
        *minimum_deg >= *maximum_deg)
    {
      limited_velocity_rad_s = 0.0f;
      return std::nullopt;
    }
    // 先把目标限幅在软限位内，使轨迹在到达边界前平滑减速到 0，避免速度状态向外饱和产生退出迟滞。
    target_deg = std::clamp(target_deg, *minimum_deg, *maximum_deg);
    min_rad = *minimum_deg * kDegToRad;
    max_rad = *maximum_deg * kDegToRad;
  }
  const float maximum_speed = max_speed_dps*kDegToRad;
  const float maximum_acceleration = max_acceleration_dps2*kDegToRad;
  const float delta = target_deg * kDegToRad - current_target_rad;
  if (!std::isfinite(delta))
  {
    limited_velocity_rad_s = 0.0f;
    return std::nullopt;
  }

  // 按剩余距离计算可停车速度，再限制每周期速度变化，形成速度与加速度双限幅。
  float desired_velocity = 0.0f;
  if (target_active)
  {
    const float stopping_speed = std::sqrt(2.0f*maximum_acceleration*std::abs(delta));
    desired_velocity = std::copysign(std::min(maximum_speed, stopping_speed), delta);
  }
  const float maximum_velocity_step = maximum_acceleration*dt;
  limited_velocity_rad_s += std::clamp(desired_velocity-limited_velocity_rad_s,
                                       -maximum_velocity_step, maximum_velocity_step);
  limited_velocity_rad_s = std::clamp(limited_velocity_rad_s,
                                      -maximum_speed, maximum_speed);
  if (!target_active && limited_velocity_rad_s == 0.0f)
  {
    // 视觉已接管但目标处于死区时保持现有目标，禁止摇杆重新参与位置累加。
    return current_target_rad;
  }

  float target_step = limited_velocity_rad_s*dt;
  const float maximum_target_step = kMaxTargetStepDeg*kDegToRad;
  target_step = std::clamp(target_step, -maximum_target_step, maximum_target_step);
  float next_target_rad = current_target_rad + target_step;
  if (target_active && delta*target_step >= 0.0f && std::abs(target_step) >= std::abs(delta))
  {
    limited_velocity_rad_s = 0.0f;
    next_target_rad = target_deg*kDegToRad;
  }
  if (has_soft_limit)
  {
    if (next_target_rad <= min_rad)
    {
      next_target_rad = min_rad;
      if (limited_velocity_rad_s < 0.0f) limited_velocity_rad_s = 0.0f;
    }
    else if (next_target_rad >= max_rad)
    {
      next_target_rad = max_rad;
      if (limited_velocity_rad_s > 0.0f) limited_velocity_rad_s = 0.0f;
    }
  }
  return next_target_rad;
}
}
