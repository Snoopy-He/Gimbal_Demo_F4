// 达妙轴的 MIT 命令、反馈和双环控制。
#pragma once
#include "DMMotor.hpp"
#include <cstdint>
#include <optional>
#include "config/axis_config.hpp"
#include "config/runtime_config.hpp"
#include "driver/imu.hpp"
#include "driver/compensation.hpp"
#include "libxr.hpp"
#include "pid.hpp"

// 电机控制配置类型；具体参数在各轴配置文件。
namespace dm_pitch_config
{
inline constexpr uint32_t kCommandTimeoutMs = runtime_config::kMotorCommandTimeoutMs;
struct MotorConfig
{
  bool imu_limit; // 该轴 IMU 方向、机械限位和电机接线已确认。
  uint32_t imu_timeout_ms; // IMU 角速度有效时间，ms。
  uint32_t feedback_timeout_ms; // 电机反馈有效时间，ms。
  uint32_t mode_retry_ms; // 使能或失能命令重试间隔，ms。
  uint8_t max_temperature_c; // 电机或驱动器过温阈值，℃。
  float stick_deadband; // 遥控摇杆死区。
  bool control_enabled; // 是否纳入云台控制；关闭时不等待该电机反馈。
  uint16_t motor_id; // 电机端 CAN ID，需和驱动器配置一致。
  uint16_t feedback_id; // 电机端主控反馈 ID，需和驱动器配置一致。
  float actual_ratio; // 电机自带减速比 × 外部减速比；无外部减速时仍须包含自带减速比。
  float init_pos_deg; // 驱动解码用的位置偏置，deg；不是机械零点标定。
  float p_max; // 电机驱动器 PMAX，rad；必须与电机端一致。
  float v_max; // 电机驱动器 VMAX，rad/s；必须与电机端一致。
  float t_max; // 电机驱动器 TMAX，Nm；必须与电机端一致。
  const char* feedback_topic; // 该电机反馈 Topic。
  const char* command_topic; // 该电机命令 Topic。
  int rc_channel; // 控制摇杆通道；-1 表示尚未分配。
  float direction; // 遥控正方向到电机坐标的符号，须实车核对。
  float minimum_deg; // 机械软限位下限，相对电机反馈坐标，deg。
  float maximum_deg; // 机械软限位上限，相对电机反馈坐标，deg。
  float remote_speed_dps; // 满杆目标位置变化率，deg/s。
  int imu_axis; // 安装矩阵转换后的角速度轴：0=X、1=Y、2=Z，-1 表示未标定。
  float imu_sign; // IMU 角速度到此轴编码器正方向的符号，±1。
  drv::CascadePidConfig remote_pid; // 遥控模式串级 PID。
  drv::CascadePidConfig vision_pid; // 自瞄模式串级 PID。
  float torque_limit_nm; // PID 与补偿合计力矩限幅，Nm。
  float torque_step_nm; // 每控制周期力矩变化限幅，Nm。
  bool unwrap_position = false; // 位置字段跨 PMAX 时按连续编码器坐标处理。
  bool limit_enabled = true; // 是否启用编码器软限位；连续 yaw 可关闭。
  bool use_imu_position = false; // 位置外环改用 IMU 世界系连续角（需关闭编码器软限位）。
};
}

namespace drv
{
class DmAxis
{
 public:
  void Init(const dm_pitch_config::MotorConfig& config, DMMotor::MotorType type,
            const CompensationConfig& compensation);
  void UpdateFeedback(uint32_t now_ms);
  void RequestEnable(uint32_t now_ms);
  void Disable(uint32_t now_ms);
  void SendZeroTorque();
  void HoldCurrent();
  void SetImuVelocity(const AngularVelocity& velocity) { imu_velocity_ = velocity; }
  void SetImuPosition(float position_rad, uint32_t sampled_ms, bool valid)
  {
    imu_position_rad_ = position_rad;
    imu_position_ms_ = sampled_ms;
    imu_position_valid_ = valid;
  }
  void SetVisionControl(bool enabled);
  bool Move(float stick, float dt, uint32_t now_ms,
            std::optional<float> position_target_rad = std::nullopt,
            float velocity_feedforward_rad_s = 0.0f,
            float acceleration_feedforward_nm = 0.0f);
  bool ConfigValid() const;
  bool ModeConfigValid() const;
  bool MotorEnabled(uint32_t now_ms) const;
  bool FeedbackFresh(uint32_t now_ms) const;
  uint32_t FeedbackTimestampMs() const { return last_feedback_ms_; }
  bool Ready(uint32_t now_ms) const;
  bool SoftLimitExceeded() const;
  AxisBlockReason ReadinessReason(uint32_t now_ms) const;
  AxisBlockReason DriveBlockReason(uint32_t now_ms) const;
  float Position() const { return feedback_.position_rad; }
  float ControlPosition() const
  {
    return (config_ && config_->use_imu_position) ? imu_position_rad_ : feedback_.position_rad;
  }
  bool ControlPositionFresh(uint32_t now_ms) const;
  float RawPosition() const { return raw_position_rad_; }
  float Velocity() const { return feedback_.velocity_rad_per_sec; }
  float Torque() const { return feedback_.torque_nm; }
  float Target() const { return target_rad_; }
  float ResistanceTorque() const { return resistance_nm_; }
  float SpeedTarget() const { return speed_target_rad_s_; }
  float CommandTorque() const { return output_nm_; }
  float VelocityFeedforward() const { return velocity_feedforward_rad_s_; }
  float AccelerationFeedforward() const { return acceleration_feedforward_nm_; }
  const CascadePidConfig& ActivePidConfig() const
  { return vision_control_ ? config_->vision_pid : config_->remote_pid; }
  bool VisionControl() const { return vision_control_; }
  bool ImuFresh(uint32_t now_ms) const { return config_ && imu_velocity_.Fresh(now_ms, config_->imu_timeout_ms); }
  AngularVelocity ControlVelocity() const;
  bool ControlVelocityFresh(uint32_t now_ms) const;
  uint8_t Status() const { return static_cast<uint8_t>(feedback_.status); }
  bool HasFeedback() const { return seen_; }
 private:
  void ApplyPidConfig();
  const dm_pitch_config::MotorConfig* config_ = nullptr;
  std::optional<TorqueCompensation> compensation_;
  LibXR::Topic command_{};
  LibXR::SPSCQueue<DMMotor::SolvedFeedback>* queue_ = nullptr;
  LibXR::Topic::QueuedSubscriber* subscriber_ = nullptr;
  DMMotor::SolvedFeedback feedback_{};
  AngularVelocity imu_velocity_{};
  float imu_position_rad_ = 0.0f;
  uint32_t imu_position_ms_ = 0u;
  bool imu_position_valid_ = false;
  LibXR::PID<float> position_pid_{LibXR::PID<float>::Param{}};
  LibXR::PID<float> speed_pid_{LibXR::PID<float>::Param{}};
  uint32_t last_feedback_ms_ = 0, last_mode_ms_ = 0;
  std::optional<float> previous_position_rad_;
  float raw_position_rad_ = 0.0f;
  bool position_reacquired_ = false;
  float target_rad_ = 0.0f;
  float resistance_nm_ = 0.0f;
  float speed_target_rad_s_ = 0.0f, output_nm_ = 0.0f;
  float velocity_feedforward_rad_s_ = 0.0f, acceleration_feedforward_nm_ = 0.0f;
  FilteredDerivative speed_derivative_{kSpeedDerivativeLpfHz};
  float stock_ratio_ = 0.0f;
  bool seen_ = false, mode_sent_ = false, last_mode_enable_ = false;
  bool vision_control_ = false, pid_configured_ = false;
};
}
