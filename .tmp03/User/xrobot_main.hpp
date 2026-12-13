#include "app_framework.hpp"
#include "libxr.hpp"

// Module headers
#include "RTTLogger.hpp"
#include "DMMotor.hpp"
#include "DJIMotor.hpp"
#include "CanManager.hpp"
#include "RemoteControl.hpp"
#include "BMI088.hpp"
#include "xrobot_constexpr.hpp"

[[maybe_unused]] static void XRobotMain(LibXR::HardwareContainer &hw) {
  using namespace LibXR;
  ApplicationManager appmgr;

  // Auto-generated module instantiations
  static RTTLogger rtt_logger(hw, appmgr);
  static DMMotor dm4310(
      hw,
      appmgr,
      pitch_1_config::kAxis.motor_id,
      pitch_1_config::kAxis.feedback_id,
      DMMotor::MotorType::DM_J4310_2EC,
      DMMotor::ControlMode::MIT,
      pitch_1_config::kAxis.actual_ratio,
      pitch_1_config::kAxis.init_pos_deg,
      pitch_1_config::kAxis.p_max,
      pitch_1_config::kAxis.v_max,
      pitch_1_config::kAxis.t_max,
      pitch_1_config::kAxis.feedback_topic,
      pitch_1_config::kAxis.command_topic,
      dm_pitch_config::kCommandTimeoutMs
  );
  static DMMotor dm4340(
      hw,
      appmgr,
      pitch_2_config::kAxis.motor_id,
      pitch_2_config::kAxis.feedback_id,
      DMMotor::MotorType::DM_J4340_2EC,
      DMMotor::ControlMode::MIT,
      pitch_2_config::kAxis.actual_ratio,
      pitch_2_config::kAxis.init_pos_deg,
      pitch_2_config::kAxis.p_max,
      pitch_2_config::kAxis.v_max,
      pitch_2_config::kAxis.t_max,
      pitch_2_config::kAxis.feedback_topic,
      pitch_2_config::kAxis.command_topic,
      dm_pitch_config::kCommandTimeoutMs
  );
  static DMMotor yaw2_dm4310(
      hw,
      appmgr,
      yaw_2_config::kAxis.motor_id,
      yaw_2_config::kAxis.feedback_id,
      DMMotor::MotorType::DM_J4310_2EC,
      DMMotor::ControlMode::MIT,
      yaw_2_config::kAxis.actual_ratio,
      yaw_2_config::kAxis.init_pos_deg,
      yaw_2_config::kAxis.p_max,
      yaw_2_config::kAxis.v_max,
      yaw_2_config::kAxis.t_max,
      yaw_2_config::kAxis.feedback_topic,
      yaw_2_config::kAxis.command_topic,
      dm_pitch_config::kCommandTimeoutMs
  );
  static DJIMotor yaw_gm6020(
      hw,
      appmgr,
      yaw_config::kAxis.motor_id,
      DJIMotor::MotorType::GM6020,
      yaw_config::kAxis.actual_ratio,
      yaw_config::kAxis.init_pos_deg,
      yaw_config::kAxis.feedback_topic,
      yaw_config::kAxis.command_topic,
      runtime_config::kMotorCommandTimeoutMs
  );
  static DJIMotor fric_l(
      hw,
      appmgr,
      friction_config::kLeftMotorId,
      DJIMotor::MotorType::M3508,
      1.0,
      0.0,
      "/fric_l/fb",
      "/fric_l/cmd",
      100
  );
  static DJIMotor fric_r(
      hw,
      appmgr,
      friction_config::kRightMotorId,
      DJIMotor::MotorType::M3508,
      1.0,
      0.0,
      "/fric_r/fb",
      "/fric_r/cmd",
      100
  );
  static DJIMotor rammc(
      hw,
      appmgr,
      shot_config::kFeederMotorId,
      DJIMotor::MotorType::M2006,
      36.0,
      0.0,
      "/rammc/fb",
      "/rammc/cmd",
      100
  );
  static CanManager can_manager(
      hw,
      appmgr,
      {{"can1", CanManager::FrameKind::CLASSIC, {&dm4310, &dm4340, &yaw2_dm4310, &yaw_gm6020, &fric_l, &fric_r, &rammc}}},
      1,
      2048,
      LibXR::Thread::Priority::HIGH,
      true
  );
  static RemoteControl<Module::Remote::DT7::Remote> RC_DT7(
      hw,
      appmgr,
      "sbus_uart",
      "/remote",
      2048,
      LibXR::Thread::Priority::MEDIUM
  );
  static BMI088 bmi088(
      hw,
      appmgr,
      BMI088::GyroFreq::GYRO_1000HZ_BW116HZ,
      BMI088::AcclFreq::ACCL_1600HZ,
      BMI088::GyroRange::DEG_2000DPS,
      BMI088::AcclRange::ACCL_12G,
      {1.0, 0.0, 0.0, 0.0},
      {1.0, 0.15, 0.0, 0.0, 0.0, 0.35, false},
      "bmi088_gyro",
      "bmi088_accl",
      45.0,
      2048
  );

  while (true) {
    appmgr.MonitorAll();
    Thread::Sleep(5);
  }
}