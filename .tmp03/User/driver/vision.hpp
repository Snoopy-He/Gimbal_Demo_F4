// 视觉业务门面：负责模式仲裁、控制目标和发射许可的线程间快照。
#pragma once

#include <optional>
#include "driver/imu.hpp"
#include "driver/vision_protocol.hpp"
#include "libxr.hpp"
namespace drv
{
// 拨杆选择：右上总使能、左上视觉模式；人工动作优先规则仍由视觉仲裁执行。
struct RemoteVisionSelection
{
  bool stopped = true;
  uint8_t mode = 0;
};

// 总使能和视觉拨杆已归一为三档；上档为 1。
constexpr RemoteVisionSelection SelectRemoteVision(bool online, int right_switch,
                                                   int left_switch,
                                                   uint8_t requested_mode = 1)
{
  const bool stopped = !online || right_switch != 1;
  return {stopped, static_cast<uint8_t>(!stopped && left_switch == 1 &&
                                       requested_mode <= 3 ? requested_mode : 0)};
}

// 控制线程与视觉/发射之间交换的业务快照。
struct VisionInput
{
  uint32_t now_ms = 0;
  bool rc_online = false, rc_stop = false, rc_action = false;
  int right_switch = 0, left_switch = 0;
  bool yaw_ready = false, pitch_ready = false, axes_ready = false; // 跟随按轴判断，发射按全部启用轴判断。
  bool yaw_use_imu_position = false; // yaw 位置外环为 IMU 世界系连续角时置 true，视觉目标不再折算编码器比例。
  float yaw_motor_sign = 1.0f, pitch_motor_sign = 1.0f;
  float position_deg[2] = {}, velocity_rad_s[2] = {};
};
struct VisionOutput
{
  bool take_control = false, stop = false;
  bool target_active[2] = {}; // yaw、pitch 是否超出视觉位置误差死区。
  float target_deg[2] = {}, velocity_rad_s[2] = {}, acceleration_rad_s2[2] = {};
  float velocity_feedforward_rad_s[2] = {}, acceleration_feedforward_nm[2] = {};
};
struct VisionFire
{
  vision::Command command{};
  uint32_t sampled_ms = 0, command_received_ms = 0, generation = 0;
  uint8_t work_mode = 0;
  bool axes_ready = false, target_valid = false, command_fresh = false;
  bool permitted = false, stopped = false;
};
// 在启动任务中、控制和发射线程创建前调用，避免静态构造影响硬件时基。
void InitVisionState(LibXR::HardwareContainer& hardware);
VisionOutput UpdateVision(const VisionInput& input, const ImuSample& imu);
std::optional<float> LimitVisionTarget(bool take_control, bool axis_ready, bool target_active,
                                       float target_deg, float current_target_rad,
                                       float max_speed_dps, float max_acceleration_dps2,
                                       float dt, float& limited_velocity_rad_s,
                                       std::optional<float> minimum_deg = std::nullopt,
                                       std::optional<float> maximum_deg = std::nullopt);
VisionFire ReadVisionFire();
void ReportVisionShots(uint8_t acknowledged, uint32_t total);
bool TakeVisionCountReset(); // 仅由 shot 线程消费。
}
