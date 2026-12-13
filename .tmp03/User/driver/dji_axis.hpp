// DJI 电机轴双环控制及电流计数换算；CAN 报文由 DJIMotor 模块负责。
#pragma once
#include "DJIMotor.hpp"
#include <optional>
#include "config/axis_config.hpp"
#include "driver/compensation.hpp"
#include "driver/imu.hpp"
#include "libxr.hpp"
#include "pid.hpp"

namespace dji_axis_config
{
struct MotorConfig
{
  bool imu_limit;                  // 该轴 IMU、限位方案及电机参数已确认。
  bool control_enabled;            // 是否启用轴控制。
  uint16_t motor_id;               // 电机 ID。
  float actual_ratio;              // 电机自带与外部传动的总减速比。
  float init_pos_deg;              // 编码器逻辑偏置，deg。
  const char* feedback_topic;      // 电机反馈主题。
  const char* command_topic;       // 电机力矩命令主题。
  int rc_channel;                  // 遥控摇杆通道。
  float direction;                 // 摇杆方向，+1 或 -1。
  float remote_speed_dps;           // 满杆目标角度变化率，deg/s。
  bool limit_enabled;              // 是否启用编码器角度限位。
  float minimum_deg, maximum_deg;  // 软限位上下限，deg。
  uint32_t feedback_timeout_ms;    // 电机反馈超时，ms。
  uint8_t max_temperature_c;       // 有效温度反馈上限，℃。
  float stick_deadband;            // 遥控死区。
  drv::CascadePidConfig remote_pid; // 遥控模式串级 PID。
  drv::CascadePidConfig vision_pid; // 自瞄模式串级 PID。
  float torque_limit_nm;           // 运行力矩限幅，Nm。
  float maximum_torque_nm;         // 电机模型力矩上限，Nm。
  float torque_step_nm;            // 每控制周期力矩变化限幅，Nm。
  int imu_axis;                    // 安装矩阵转换后的角速度轴，0/1/2。
  uint32_t imu_timeout_ms;         // IMU 速度超时，ms。
  float imu_sign;                  // IMU 角速度方向。
  float velocity_feedforward_gain; // 参考速度前馈倍率。
  bool use_imu_position = false;   // 位置外环改用 IMU 世界系连续角（需关闭编码器软限位）。
};
}

namespace drv
{
class DjiAxis
{
 public:
  void Init(const dji_axis_config::MotorConfig& config, DJIMotor::MotorType type,
            const CompensationConfig& compensation);
  // 将旧控制器的电流计数换算为电机输出轴力矩，Nm。
  static float RawCurrentToTorque(DJIMotor::MotorType type, float actual_total_ratio,
                                  float raw_current);
  void UpdateFeedback(uint32_t now_ms);
  void SetImuVelocity(const AngularVelocity& velocity) { imu_velocity_ = velocity; }
  void SetImuPosition(float position_rad, uint32_t sampled_ms, bool valid)
  {
    imu_position_rad_ = position_rad;
    imu_position_ms_ = sampled_ms;
    imu_position_valid_ = valid;
  }
  void SetVisionControl(bool enabled);
  void Tick(bool enable, float stick, float dt, uint32_t now_ms,
            std::optional<float> position_target_rad = std::nullopt,
            float velocity_feedforward_rad_s = 0.0f,
            float acceleration_feedforward_nm = 0.0f,
            bool vision_control = false);
  bool FeedbackFresh(uint32_t now_ms) const;
  uint32_t FeedbackTimestampMs() const { return last_feedback_ms_; }
  bool Ready(uint32_t now_ms) const;
  AxisBlockReason ReadinessReason(uint32_t now_ms) const;
  bool Active() const { return active_; }
  bool Fault() const { return fault_reason_ != AxisBlockReason::None; }
  AxisBlockReason FaultReason() const { return fault_reason_; }
  float Position() const { return feedback_.position_rad; }
  float ControlPosition() const
  {
    return (config_ && config_->use_imu_position) ? imu_position_rad_ : feedback_.position_rad;
  }
  bool ControlPositionFresh(uint32_t now_ms) const;
  float Velocity() const { return feedback_.velocity_rad_per_sec; }
  float Torque() const { return feedback_.torque_nm; }
  float Target() const { return target_rad_; }
  float TargetVelocity() const { return target_speed_; }
  AngularVelocity ImuVelocity() const { return imu_velocity_; }
  float Output() const { return output_nm_; }
  float CompensationTorque() const { return compensation_nm_; }
  const CascadePidConfig& ActivePidConfig() const
  { return vision_control_ ? config_->vision_pid : config_->remote_pid; }
  bool VisionControl() const { return vision_control_; }

 private:
  void Stop();
  void ApplyPidConfig();
  const dji_axis_config::MotorConfig* config_ = nullptr;
  DJIMotor::MotorType motor_type_ = DJIMotor::MotorType::GM6020;
  LibXR::SPSCQueue<DJIMotor::SolvedFeedback>* queue_ = nullptr;
  LibXR::Topic::QueuedSubscriber* subscriber_ = nullptr;
  LibXR::Topic command_{};
  DJIMotor::SolvedFeedback feedback_{};
  AngularVelocity imu_velocity_{};
  float imu_position_rad_ = 0.0f;
  uint32_t imu_position_ms_ = 0u;
  bool imu_position_valid_ = false;
  LibXR::PID<float> position_pid_{LibXR::PID<float>::Param{}};
  LibXR::PID<float> speed_pid_{LibXR::PID<float>::Param{}};
  std::optional<TorqueCompensation> compensation_;
  uint32_t last_feedback_ms_ = 0;
  bool seen_ = false, active_ = false;
  bool vision_control_ = false, pid_configured_ = false;
  AxisBlockReason fault_reason_ = AxisBlockReason::None;
  FilteredDerivative velocity_derivative_{kSpeedDerivativeLpfHz};
  float target_rad_ = 0, target_speed_ = 0, output_nm_ = 0, compensation_nm_ = 0;
};
}
