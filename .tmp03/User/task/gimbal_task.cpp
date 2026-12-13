// 云台任务：读取遥控与 IMU、管理俯仰及 yaw 电机、更新视觉通信和发射门控。
#include "task/gimbal_task.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <optional>
#include "BMI088Heater.hpp"
#include "driver/debug.hpp"
#include "driver/dm_axis.hpp"
#include "driver/dji_axis.hpp"
#include "driver/health.hpp"
#include "driver/imu.hpp"
#include "driver/imu_encoder_calibration.hpp"
#include "driver/vision.hpp"
#include "config/pitch_1_config.hpp"
#include "config/pitch_2_config.hpp"
#include "config/yaw_1_config.hpp"
#include "config/yaw_2_config.hpp"
#include "config/runtime_config.hpp"
#include "config/shot_config.hpp"
#include "config/friction_config.hpp"
#include "config/vision_config.hpp"
#include "task/shot_task.hpp"
// 遥控沿用原有效帧检查；XRobot 文件由生成器维护。
#define RemoteControl drv::CheckedRemoteControl
#include "xrobot_main.hpp"
#undef RemoteControl

namespace task
{
namespace
{
using namespace runtime_config;
using drv::AxisBlockReason;
enum class MotorState : uint32_t { STOPPED, ENABLING, ACTIVE, FAULT, ENABLED_IDLE };
struct DmControl
{
  MotorState state = MotorState::STOPPED;
  AxisBlockReason fault_reason = AxisBlockReason::None;
  uint32_t enable_started_ms = 0;
};
void ControlTask(const TaskDef& self);
void ModuleTask(const TaskDef& self);
constexpr TaskDef kTasks[] = {
    {0, "control", kControlPeriodMs, kControlStackBytes, kControlPriority, ControlTask},
    {1, "module", 0u, kModuleStackBytes, kModulePriority, ModuleTask},
    {2, "shot", shot_config::kPeriodMs, shot_config::kStackBytes, shot_config::kPriority, ShotTask},
};
LibXR::Thread g_threads[sizeof(kTasks) / sizeof(kTasks[0])];
LibXR::HardwareContainer* g_hardware = nullptr;
drv::Rc g_remote;
constexpr size_t kPitchAxisCount = 2;
constexpr size_t kYaw2Index = kPitchAxisCount;
drv::DmAxis g_axis[kPitchAxisCount + 1];
drv::DjiAxis g_yaw;
constexpr size_t kAxisCount = sizeof(g_axis) / sizeof(g_axis[0]);
constexpr const dm_pitch_config::MotorConfig* kAxisConfig[] = {
    &pitch_1_config::kAxis, &pitch_2_config::kAxis, &yaw_2_config::kAxis};
constexpr const drv::CompensationConfig* kAxisCompensation[] = {
    &pitch_1_config::kCompensation, &pitch_2_config::kCompensation,
    &yaw_2_config::kCompensation};
static_assert(sizeof(kAxisConfig) / sizeof(kAxisConfig[0]) == kAxisCount);
static_assert(sizeof(kAxisCompensation) / sizeof(kAxisCompensation[0]) == kAxisCount);
static_assert(!yaw_config::kAxis.control_enabled || !yaw_2_config::kAxis.control_enabled,
              "yaw1 and yaw2 cannot both have control_enabled set to true");
static_assert([] {
  for (size_t i = 0; i < kAxisCount; ++i)
    for (size_t j = 0; j < i; ++j)
      if (kAxisConfig[i]->motor_id == kAxisConfig[j]->motor_id ||
          kAxisConfig[i]->feedback_id == kAxisConfig[j]->feedback_id ||
          kAxisConfig[i]->motor_id == kAxisConfig[j]->feedback_id ||
          kAxisConfig[i]->feedback_id == kAxisConfig[j]->motor_id) return false;
  return true;
}(), "Duplicate Damiao CAN1 ID");
static_assert(shot_config::kFeederMotorId != friction_config::kLeftMotorId &&
              shot_config::kFeederMotorId != friction_config::kRightMotorId);
std::atomic<uint32_t> g_ctrl_alive_ms{0};
std::atomic<bool> g_feedback_seen[kAxisCount]{};
std::atomic<bool> g_motion_go{false};
DmControl pitch_control[kPitchAxisCount], yaw2_control;
float g_vision_target_velocity_rad_s[2]{}; // yaw、pitch 视觉参考轨迹的限幅后速度。
float g_last_valid_pitch1_rad = drv::kImuCalibration.encoder_pitch_ref_rad; // pitch1 掉线时供 yaw2 投影降级使用。
void TaskTrampoline(const TaskDef* self) { self->entry(*self); }
}
}

// 电机角度 rad、速度 rad/s、力矩 Nm；PID 是当前固件配置快照。
struct MotorObservation
{
  float target_position, position, target_speed, speed, control_speed;
  float torque, output_torque, resistance;
  float position_kp, position_ki, position_kd, speed_kp, speed_ki, speed_kd;
  float speed_limit, torque_limit, torque_step;
  uint32_t timestamp_ms, feedback_timestamp_ms, feedback_valid, enabled;
  uint32_t state, motor_status, ready, speed_source, imu_limit, limit_active, blocked_reason;
  uint32_t pid_profile; // 0 遥控，1 自瞄。
};
// 天地飞通道为 W.BUS 原始值；DT7 为去中点后的原始通道。
struct Et08aObservation
{
  int32_t ch1, ch2, ch3, ch4, ch5, ch6, ch7, ch8;
  uint32_t timestamp_ms, online, age_ms, frames, arm_switch;
};
struct Dt7Observation
{
  int32_t ch0, ch1, ch2, ch3, wheel, switch0, switch1;
  int32_t mouse_x, mouse_y, mouse_z;
  uint32_t mouse_left, mouse_right, key, timestamp_ms, online, age_ms, frames;
};
extern "C" {
volatile MotorObservation pitch1{}, pitch2{}, yaw1{}, yaw2{};
volatile Et08aObservation et08a{};
volatile Dt7Observation dt7{};
// 指向模块已有的温控观测快照，避免控制线程读取另一个线程写入的 volatile 字段。
volatile BMI088HeatDebug* volatile imu_temp = &g_bmi088_heat_debug;
}

namespace task
{
namespace
{
template <typename Config>
void UpdateMotorConfig(volatile MotorObservation& out, const Config& c,
                       const drv::CascadePidConfig& pid, bool vision_control)
{
  out.position_kp = pid.position_kp; out.position_ki = pid.position_ki;
  out.position_kd = pid.position_kd;
  out.speed_kp = pid.speed_kp; out.speed_ki = pid.speed_ki; out.speed_kd = pid.speed_kd;
  out.speed_limit = pid.max_speed_dps * 0.01745329252f;
  out.torque_limit = c.torque_limit_nm; out.torque_step = c.torque_step_nm;
  out.enabled = c.control_enabled; out.speed_source = 1u; // 控制速度统一来自 IMU。
  out.imu_limit = c.imu_limit;
  out.pid_profile = vision_control ? 1u : 0u;
}
void ModuleTask(const TaskDef&) { XRobotMain(*g_hardware); }

AxisBlockReason MotionBlockReason(uint32_t imu_status)
{
  if (drv::ControlStopped()) return AxisBlockReason::ControlStopped;
  if (!g_remote.Online()) return AxisBlockReason::RcOffline;
  if (g_remote.Sw(0) != drv::kSwUp) return AxisBlockReason::RcDisarmed;
  if (imu_status != 1u) return AxisBlockReason::ImuZeroPending;
  return AxisBlockReason::None;
}

AxisBlockReason ObservedBlockReason(AxisBlockReason motion, AxisBlockReason readiness,
                                   AxisBlockReason fault)
{
  if (readiness == AxisBlockReason::Disabled) return readiness;
  if (fault != AxisBlockReason::None) return fault;
  return motion == AxisBlockReason::None ? readiness : motion;
}

// 复用使能流程；每台电机独立保存状态和故障。
void RunDmAxis(size_t index, DmControl& control, bool enable,
               float dt, uint32_t now_ms, std::optional<float> target_rad = std::nullopt,
               float velocity_feedforward_rad_s = 0.0f,
               float acceleration_feedforward_nm = 0.0f,
               bool vision_control = false)
{
  auto& axis = g_axis[index];
  const auto& config = *kAxisConfig[index];
  axis.SetVisionControl(vision_control);
  auto& state = control.state;
  const auto fail = [&](AxisBlockReason reason) {
    control.fault_reason = reason;
    state = MotorState::FAULT;
  };
  if (!enable || !config.control_enabled)
  {
    axis.Disable(now_ms);
    state = MotorState::STOPPED;
    control.fault_reason = AxisBlockReason::None;
  }
  else if (state == MotorState::STOPPED && axis.ModeConfigValid())
  {
    axis.RequestEnable(now_ms);
    state = MotorState::ENABLING;
    control.enable_started_ms = now_ms;
  }
  else if (state == MotorState::ENABLING)
  {
    if (!axis.ModeConfigValid()) fail(AxisBlockReason::InvalidConfig);
    else if (uint32_t(now_ms - control.enable_started_ms) >= kMotorEnableTimeoutMs)
      fail(AxisBlockReason::EnableTimeout);
    else if (axis.MotorEnabled(now_ms)) state = MotorState::ENABLED_IDLE;
    else axis.RequestEnable(now_ms);
  }
  else if (state == MotorState::ENABLED_IDLE)
  {
    const auto drive = axis.DriveBlockReason(now_ms);
    if (drive != AxisBlockReason::None) fail(drive);
    else if (axis.Ready(now_ms))
    {
      axis.HoldCurrent();
      state = MotorState::ACTIVE;
    }
    else axis.SendZeroTorque();
  }
  else if (state == MotorState::ACTIVE)
  {
    const auto reason = axis.ReadinessReason(now_ms);
    if (reason == AxisBlockReason::PositionReacquired ||
        reason == AxisBlockReason::ImuUnavailable)
    {
      // 传感器短暂恢复或断样时清空旧目标和积分，但不向驱动器发送失能命令。
      axis.SendZeroTorque();
      axis.HoldCurrent();
      state = MotorState::ENABLED_IDLE;
    }
    else if (reason != AxisBlockReason::None) fail(reason);
    else if (!axis.Move(g_remote.Ch(config.rc_channel), dt, now_ms, target_rad,
                        velocity_feedforward_rad_s, acceleration_feedforward_nm))
      fail(AxisBlockReason::ControlError);
  }
  if (state == MotorState::FAULT) axis.Disable(now_ms);
}

void ControlTask(const TaskDef& self)
{
  Loop loop(self.idx, self.period_ms);
  loop.Run([](float dt) {
    const auto now = LibXR::Timebase::GetMilliseconds();
    const uint32_t now_ms = static_cast<uint32_t>(now);
    g_remote.Update();
    const auto& remote = g_remote.Snapshot();
    if constexpr (drv::kUseEt08a)
    {
      dt7.online = 0; // 保留未选用接收机的观测符号，在线状态固定为 0。
      et08a.ch1 = remote.et_raw[0]; et08a.ch2 = remote.et_raw[1];
      et08a.ch3 = remote.et_raw[2]; et08a.ch4 = remote.et_raw[3];
      et08a.ch5 = remote.et_raw[4]; et08a.ch6 = remote.et_raw[5];
      et08a.ch7 = remote.et_raw[6]; et08a.ch8 = remote.et_raw[7];
      et08a.timestamp_ms = now_ms; et08a.online = remote.online;
      et08a.age_ms = remote.age_ms; et08a.frames = remote.frames;
      et08a.arm_switch = remote.sw[0];
    }
    else
    {
      et08a.online = 0;
      dt7.ch0 = remote.raw[0]; dt7.ch1 = remote.raw[1];
      dt7.ch2 = remote.raw[2]; dt7.ch3 = remote.raw[3]; dt7.wheel = remote.raw[4];
      dt7.switch0 = remote.sw[0]; dt7.switch1 = remote.sw[1];
      dt7.mouse_x = remote.mouse_x; dt7.mouse_y = remote.mouse_y; dt7.mouse_z = remote.mouse_z;
      dt7.mouse_left = remote.press_l; dt7.mouse_right = remote.press_r; dt7.key = remote.key;
      dt7.timestamp_ms = now_ms; dt7.online = remote.online;
      dt7.age_ms = remote.age_ms; dt7.frames = remote.frames;
    }
    drv::ImuTick(now);
    const auto imu = drv::ReadImuSample();
    for (auto& axis : g_axis) axis.UpdateFeedback(now_ms);
    g_yaw.UpdateFeedback(now_ms);
    g_yaw.SetImuVelocity(drv::SelectGimbalGyroAxis(
        imu.control_gyro, static_cast<unsigned>(yaw_config::kAxis.imu_axis),
        yaw_config::kAxis.imu_sign, imu.gyro_sampled_ms, imu.gyro_valid,
        imu.gyro_sampled_us));
    g_yaw.SetImuPosition(yaw_config::kVisionSign * imu.gimbal_yaw_rad,
                         imu.gimbal_yaw_sampled_ms, imu.gimbal_yaw_valid);
    const bool pitch1_feedback_fresh = g_axis[0].FeedbackFresh(now_ms) &&
        std::isfinite(g_axis[0].Position());
    if (pitch1_feedback_fresh) g_last_valid_pitch1_rad = g_axis[0].Position();
    const auto encoder_rates = drv::ConvertImuToEncoderRates(
        imu.control_gyro, g_last_valid_pitch1_rad);
    const bool pitch1_imu_valid = imu.gyro_valid && encoder_rates.valid &&
        pitch1_feedback_fresh;
    const bool yaw2_imu_valid = imu.gyro_valid && encoder_rates.valid;
    const drv::AngularVelocity pitch1_imu{
        encoder_rates.pitch_rad_s, imu.gyro_sampled_ms, pitch1_imu_valid,
        imu.gyro_sampled_us};
    const drv::AngularVelocity yaw2_imu{
        encoder_rates.yaw_rad_s, imu.gyro_sampled_ms, yaw2_imu_valid,
        imu.gyro_sampled_us};
    const auto pitch2_imu = drv::SelectGimbalGyroAxis(
        imu.control_gyro, static_cast<unsigned>(kAxisConfig[1]->imu_axis),
        kAxisConfig[1]->imu_sign, imu.gyro_sampled_ms, imu.gyro_valid,
        imu.gyro_sampled_us);
    g_axis[0].SetImuVelocity(pitch1_imu);
    g_axis[1].SetImuVelocity(pitch2_imu);
    g_axis[kYaw2Index].SetImuVelocity(yaw2_imu);
    g_axis[kYaw2Index].SetImuPosition(yaw_2_config::kVisionSign * imu.gimbal_yaw_rad,
                                      imu.gimbal_yaw_sampled_ms, imu.gimbal_yaw_valid);

    // 日常调参使用滤波姿态和角速度；轴向未标定时对应有效标志为 0。
    const bool imu_gyro_fresh = imu.gyro_valid && uint32_t(now_ms - imu.gyro_sampled_ms) < 20u;
    const bool imu_attitude_fresh = imu.valid && uint32_t(now_ms - imu.sampled_ms) < 100u;
    ::imu.gyro_x = imu.filtered_gyro[0]; ::imu.gyro_y = imu.filtered_gyro[1];
    ::imu.gyro_z = imu.filtered_gyro[2]; ::imu.timestamp_ms = now_ms;
    ::imu.gyro_timestamp_ms = imu.gyro_sampled_ms;
    ::imu.gyro_valid = imu_gyro_fresh;
    ::imu.attitude_valid = imu_attitude_fresh;
    const auto yaw1_imu = g_yaw.ImuVelocity();
    constexpr auto& yaw2_config = yaw_2_config::kAxis;
    const auto& yaw_motor = g_axis[kYaw2Index];
    constexpr bool use_yaw2 = yaw2_config.control_enabled;
    ::imu.pitch1_speed = pitch1_imu.rad_s; ::imu.pitch2_speed = pitch2_imu.rad_s;
    ::imu.yaw_speed = use_yaw2 ? yaw2_imu.rad_s : yaw1_imu.rad_s;
    ::imu.pitch1_speed_valid = kAxisConfig[0]->imu_limit &&
        pitch1_imu.Fresh(now_ms, kAxisConfig[0]->imu_timeout_ms);
    ::imu.pitch2_speed_valid = kAxisConfig[1]->imu_limit &&
        pitch2_imu.Fresh(now_ms, kAxisConfig[1]->imu_timeout_ms);
    ::imu.yaw_speed_valid = use_yaw2
        ? yaw2_config.imu_limit && yaw2_imu.Fresh(now_ms, yaw2_config.imu_timeout_ms)
        : yaw_config::kAxis.imu_limit &&
            yaw1_imu.Fresh(now_ms, yaw_config::kAxis.imu_timeout_ms);

    // 标定所需的传感器、姿态及各编码器采样时间；标定本身不在运行时自动执行。
    imu_debug.gyro_x = imu.raw_gyro[0]; imu_debug.gyro_y = imu.raw_gyro[1]; imu_debug.gyro_z = imu.raw_gyro[2];
    imu_debug.accel_x = imu.accel[0]; imu_debug.accel_y = imu.accel[1]; imu_debug.accel_z = imu.accel[2];
    imu_debug.q_w = imu.q[0]; imu_debug.q_x = imu.q[1]; imu_debug.q_y = imu.q[2]; imu_debug.q_z = imu.q[3];
    imu_debug.gyro_timestamp_ms = imu.raw_gyro_sampled_ms;
    imu_debug.accel_timestamp_ms = imu.accel_sampled_ms;
    imu_debug.attitude_timestamp_ms = imu.sampled_ms;
    imu_debug.gyro_valid = imu.raw_gyro_valid && uint32_t(now_ms - imu.raw_gyro_sampled_ms) < 20u;
    imu_debug.accel_valid = imu.accel_valid && uint32_t(now_ms - imu.accel_sampled_ms) < 100u;
    imu_debug.attitude_valid = imu_attitude_fresh;
    imu_debug.pitch1_position = g_axis[0].Position(); imu_debug.pitch2_position = g_axis[1].Position();
    imu_debug.yaw1_position = g_yaw.Position(); imu_debug.yaw2_position = yaw_motor.Position();
    imu_debug.yaw2_raw_position = yaw_motor.RawPosition();
    imu_debug.pitch1_speed = g_axis[0].Velocity(); imu_debug.pitch2_speed = g_axis[1].Velocity();
    imu_debug.yaw1_speed = g_yaw.Velocity(); imu_debug.yaw2_speed = yaw_motor.Velocity();
    imu_debug.pitch1_timestamp_ms = g_axis[0].FeedbackTimestampMs();
    imu_debug.pitch2_timestamp_ms = g_axis[1].FeedbackTimestampMs();
    imu_debug.yaw1_timestamp_ms = g_yaw.FeedbackTimestampMs();
    imu_debug.yaw2_timestamp_ms = yaw_motor.FeedbackTimestampMs();
    imu_debug.pitch1_valid = g_axis[0].FeedbackFresh(now_ms);
    imu_debug.pitch2_valid = g_axis[1].FeedbackFresh(now_ms);
    imu_debug.yaw1_valid = g_yaw.FeedbackFresh(now_ms);
    imu_debug.yaw2_valid = yaw_motor.FeedbackFresh(now_ms) && std::isfinite(yaw_motor.Position());

    // 汇总状态仅供观测；各轴分别检查自己的标定和限位。
    const bool any_axis = yaw_config::kAxis.control_enabled ||
        pitch_1_config::kAxis.control_enabled || pitch_2_config::kAxis.control_enabled ||
        yaw2_config.control_enabled;
    bool all_axes_calibrated = any_axis;
    if (yaw_config::kAxis.control_enabled)
      all_axes_calibrated &= yaw_config::kAxis.imu_limit;
    for (size_t i = 0; i < kAxisCount; ++i)
      if (kAxisConfig[i]->control_enabled)
        all_axes_calibrated &= kAxisConfig[i]->imu_limit;
    imu_debug.all_axes_calibrated = all_axes_calibrated;
    imu_debug.control_ready = imu_gyro_fresh && imu.zero_cal_status == 1u;

    // 使温控观测指针在链接优化后仍可由调试器查找。
    (void)imu_temp;

    const auto motion_block = MotionBlockReason(imu.zero_cal_status);
    const bool rc_enable = motion_block == AxisBlockReason::None;
    drv::VisionInput input;
    input.now_ms = now_ms;
    input.rc_online = g_remote.Online();
    input.right_switch = g_remote.Sw(0);
    input.left_switch = drv::kUseEt08a
        ? drv::Et08aSwitchPosition(remote.et_raw[drv::kEt08aVisionChannel - 1])
        : g_remote.Sw(1);
    input.rc_stop = !rc_enable;
    input.rc_action = false;
    if (yaw_config::kAxis.control_enabled)
      input.rc_action |= std::abs(g_remote.Ch(yaw_config::kAxis.rc_channel)) >=
                         yaw_config::kAxis.stick_deadband;
    for (size_t i = 0; i < kAxisCount; ++i)
      if (kAxisConfig[i]->control_enabled)
        input.rc_action |= std::abs(g_remote.Ch(kAxisConfig[i]->rc_channel)) >=
                           kAxisConfig[i]->stick_deadband;
    // yaw2 与 pitch1 各自判断跟随就绪；发射轴就绪按所有实际启用的云台轴实时汇总。
    input.yaw_ready = use_yaw2
        ? yaw2_control.state == MotorState::ACTIVE && yaw_motor.Ready(now_ms)
        : yaw_config::kAxis.control_enabled && g_yaw.Active() && g_yaw.Ready(now_ms);
    input.pitch_ready = pitch_1_config::kAxis.control_enabled &&
        pitch_control[0].state == MotorState::ACTIVE && g_axis[0].Ready(now_ms);
    bool axes_ready = any_axis;
    if (yaw_config::kAxis.control_enabled)
      axes_ready &= g_yaw.Active() && g_yaw.Ready(now_ms);
    for (size_t i = 0; i < kAxisCount; ++i)
    {
      if (!kAxisConfig[i]->control_enabled) continue;
      const auto& control = i == kYaw2Index ? yaw2_control : pitch_control[i];
      axes_ready &= control.state == MotorState::ACTIVE && g_axis[i].Ready(now_ms);
    }
    input.axes_ready = axes_ready;
    input.yaw_use_imu_position = use_yaw2
        ? yaw2_config.use_imu_position : yaw_config::kAxis.use_imu_position;
    input.yaw_motor_sign = use_yaw2 ? yaw_2_config::kVisionSign : yaw_config::kVisionSign;
    input.pitch_motor_sign = pitch_1_config::kVisionSign;
    input.position_deg[0] = (use_yaw2 ? yaw_motor.ControlPosition() : g_yaw.ControlPosition()) *
                            vision_config::kRadToDeg;
    input.velocity_rad_s[0] = use_yaw2 ? yaw_motor.ControlVelocity().rad_s : yaw1_imu.rad_s;
    input.position_deg[1] = g_axis[0].Position() * vision_config::kRadToDeg;
    input.velocity_rad_s[1] = g_axis[0].ControlVelocity().rad_s;
    const auto visual = drv::UpdateVision(input, imu);
    // IMU 短暂断样时云台保持驱动使能并等待恢复，但发射许可立即撤销。
    g_motion_go.store(rc_enable && imu_gyro_fresh && !visual.stop,
                      std::memory_order_release);

    const float yaw_target_scale = input.yaw_use_imu_position
        ? 1.0f : vision_config::kPhysicalAnglePerEncoderAngle[0];
    const auto yaw_visual_target = drv::LimitVisionTarget(
        visual.take_control, input.yaw_ready, visual.target_active[0],
        visual.target_deg[0], use_yaw2 ? yaw_motor.Target() : g_yaw.Target(),
        vision_config::kMaximumSpeedDps[0] / yaw_target_scale,
        vision_config::kMaximumAccelerationDps2[0] / yaw_target_scale,
        dt, g_vision_target_velocity_rad_s[0]);
    const auto pitch_visual_target = drv::LimitVisionTarget(
        visual.take_control, input.pitch_ready, visual.target_active[1],
        visual.target_deg[1], g_axis[0].Target(),
        vision_config::kMaximumSpeedDps[1]/vision_config::kPhysicalAnglePerEncoderAngle[1],
        vision_config::kMaximumAccelerationDps2[1]/vision_config::kPhysicalAnglePerEncoderAngle[1],
        dt, g_vision_target_velocity_rad_s[1],
        pitch_1_config::kAxis.limit_enabled
            ? std::optional<float>{pitch_1_config::kAxis.minimum_deg} : std::nullopt,
        pitch_1_config::kAxis.limit_enabled
            ? std::optional<float>{pitch_1_config::kAxis.maximum_deg} : std::nullopt);
    for (size_t i = 0; i < kPitchAxisCount; ++i)
      RunDmAxis(i, pitch_control[i],
                rc_enable && kAxisConfig[i]->imu_limit, dt, now_ms,
                i == 0 ? pitch_visual_target : std::nullopt,
                i == 0 ? visual.velocity_feedforward_rad_s[1] : 0.0f,
                i == 0 ? visual.acceleration_feedforward_nm[1] : 0.0f,
                i == 0 && visual.take_control);
    RunDmAxis(kYaw2Index, yaw2_control,
              rc_enable && yaw_motor.ConfigValid(), dt, now_ms, yaw_visual_target,
              visual.velocity_feedforward_rad_s[0],
              visual.acceleration_feedforward_nm[0],
              use_yaw2 && visual.take_control);
    g_yaw.Tick(rc_enable && yaw_config::kAxis.imu_limit,
               g_remote.Ch(yaw_config::kAxis.rc_channel), dt, now_ms,
               use_yaw2 ? std::nullopt : yaw_visual_target,
               use_yaw2 ? 0.0f : visual.velocity_feedforward_rad_s[0],
               use_yaw2 ? 0.0f : visual.acceleration_feedforward_nm[0],
               !use_yaw2 && visual.take_control);

    yaw1.target_position = g_yaw.Target(); yaw1.position = g_yaw.ControlPosition();
    yaw1.target_speed = g_yaw.TargetVelocity(); yaw1.speed = g_yaw.Velocity();
    yaw1.control_speed = yaw1_imu.rad_s;
    yaw1.torque = g_yaw.Torque(); yaw1.output_torque = g_yaw.Output(); yaw1.timestamp_ms = now_ms;
    yaw1.resistance = g_yaw.CompensationTorque();
    yaw1.feedback_timestamp_ms = g_yaw.FeedbackTimestampMs();
    yaw1.feedback_valid = g_yaw.FeedbackFresh(now_ms);
    yaw1.state = g_yaw.Fault() ? 3u : (g_yaw.Active() ? 2u : 0u);
    yaw1.motor_status = 0xffffffffu; // GM6020 不提供达妙的驱动状态码。
    const auto yaw1_readiness = g_yaw.ReadinessReason(now_ms);
    yaw1.ready = yaw1_readiness == AxisBlockReason::None;
    yaw1.blocked_reason = static_cast<uint32_t>(
        ObservedBlockReason(motion_block, yaw1_readiness, g_yaw.FaultReason()));
    UpdateMotorConfig(yaw1, yaw_config::kAxis, g_yaw.ActivePidConfig(),
                      g_yaw.VisionControl());

    for (size_t i = 0; i < kAxisCount; ++i)
    {
      volatile MotorObservation& debug = i == kYaw2Index ? yaw2 : (i == 0 ? pitch1 : pitch2);
      debug.target_position = g_axis[i].Target(); debug.position = g_axis[i].ControlPosition();
      debug.target_speed = g_axis[i].SpeedTarget(); debug.speed = g_axis[i].Velocity();
      debug.control_speed = g_axis[i].ControlVelocity().rad_s;
      debug.torque = g_axis[i].Torque(); debug.output_torque = g_axis[i].CommandTorque();
      debug.resistance = g_axis[i].ResistanceTorque(); debug.timestamp_ms = now_ms;
      debug.feedback_timestamp_ms = g_axis[i].FeedbackTimestampMs();
      debug.feedback_valid = g_axis[i].FeedbackFresh(now_ms);
      debug.motor_status = g_axis[i].Status();
      debug.limit_active = g_axis[i].SoftLimitExceeded();
      const auto& control = i == kYaw2Index ? yaw2_control : pitch_control[i];
      debug.state = static_cast<uint32_t>(control.state);
      const auto readiness = g_axis[i].ReadinessReason(now_ms);
      debug.ready = readiness == AxisBlockReason::None;
      auto reason = ObservedBlockReason(motion_block, readiness, control.fault_reason);
      if (reason == AxisBlockReason::None && control.state == MotorState::ENABLING)
        reason = AxisBlockReason::Enabling;
      debug.blocked_reason = static_cast<uint32_t>(reason);
      UpdateMotorConfig(debug, *kAxisConfig[i], g_axis[i].ActivePidConfig(),
                        g_axis[i].VisionControl());
      g_feedback_seen[i].store(!kAxisConfig[i]->control_enabled || g_axis[i].HasFeedback(),
                               std::memory_order_relaxed);
    }
    g_ctrl_alive_ms.store(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()),
                          std::memory_order_release);
  });
}
}
void StartGimbal(LibXR::HardwareContainer& hw)
{
  auto* watchdog = hw.FindOrExit<LibXR::Watchdog>({"iwdg"});
  drv::InitWatchdog(*watchdog);
  auto* remote_uart = hw.FindOrExit<LibXR::UART>({"sbus_uart"});
  REQUIRE(remote_uart->SetConfig({100000u, LibXR::UART::Parity::EVEN, 8u,
                                 drv::kUseEt08a ? 2u : 1u}) == LibXR::ErrorCode::OK);
  g_hardware = &hw;
  g_remote.Init();
  g_axis[0].Init(*kAxisConfig[0], DMMotor::MotorType::DM_J4310_2EC, *kAxisCompensation[0]);
  g_axis[1].Init(*kAxisConfig[1], DMMotor::MotorType::DM_J4340_2EC, *kAxisCompensation[1]);
  g_axis[kYaw2Index].Init(yaw_2_config::kAxis, DMMotor::MotorType::DM_J4310_2EC,
                          *kAxisCompensation[kYaw2Index]);
  g_yaw.Init(yaw_config::kAxis, DJIMotor::MotorType::GM6020, yaw_config::kCompensation);
  BindShotGate(g_motion_go);
  GetShot().Init();
  drv::ImuInit();
  drv::InitVisionState(hw);
  for (size_t i = 0; i < sizeof(kTasks) / sizeof(kTasks[0]); ++i)
    g_threads[i].Create(&kTasks[i], TaskTrampoline, kTasks[i].name, kTasks[i].stack_bytes, kTasks[i].prio);
  drv::StartHealth(g_ctrl_alive_ms, g_remote, g_feedback_seen, kAxisCount);
}
}
