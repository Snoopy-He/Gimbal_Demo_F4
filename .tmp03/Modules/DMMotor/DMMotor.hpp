#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 达妙关节电机驱动，支持 MIT、一拖四电流控制和位置速度控制（基于新 CanManager）
constructor_args:
  - motor_id: 1
  - feedback_id: 0x11
  - motor_type: DMMotor::MotorType::DM_J4310_2EC
  - control_mode: DMMotor::ControlMode::MIT
  - actual_total_ratio: 10.0
  - init_pos_degree: 0.0
  - p_max: 12.5
  - v_max: 30.0
  - t_max: 12.5
  - feedback_topic_name: "/dm/feedback"
  - command_topic_name: "/dm/command"
  - command_timeout_ms: 100
  - torque_per_amp: 0.276
template_args: []
required_hardware: []
depends:
  - scu-hotpot/CanManager
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>

#include "CanBusDevice.hpp"
#include "app_framework.hpp"
#include "libxr_def.hpp"
#include "stdio.hpp"
#include "timebase.hpp"
#include "topic.hpp"

/**
 * @brief 达妙关节电机驱动 / DM joint motor driver
 *
 * 以 `Module::CanManager::CanBusDevice` 的身份挂在总线上：发送声明（TxSpec）在构造时
 * 定型，之后只往命令槽里写数据，组帧与周期发送由 CanManager 完成。
 *
 * 支持三种控制模式，每种模式的发送标识、槽位与字节序都不同：
 * - `MIT`：0x000 + CAN ID，整帧 8 字节，位域打包（与字节序无关）
 * - `ONE_TO_FOUR`：0x200/0x1FF 上的 2 字节电流槽位，大端（与 DJI 电调同一套标识）
 * - `POSITION_VELOCITY`：0x100 + CAN ID 上的 8 字节，小端
 *
 * `MIT` 与 `POSITION_VELOCITY` 是同一套原生协议的两条命令通道，反馈帧格式相同：标识为
 * 电机侧配置的主机 ID，首字节 `D[0] = CAN ID | 错误码 << 4`。`ONE_TO_FOUR` 是一拖四板卡
 * 对 DJI 电调协议的模仿，与原生协议无关。
 *
 * 单位约定：所有公开接口都以**输出轴**为准（rad、rad/s、Nm）。协议里的量在电机自带
 * 减速箱的输出端，两者之间用 `additional_ratio = actual_total_ratio / stock_ratio`
 * 换算。位置额外带一个 `init_pos_degree` 偏置，命令与反馈共用同一个坐标系。
 * 例外是 MIT 的 `kp`/`kd`：阻抗律在电机内部按电机侧单位执行，这两个增益原样透传。
 */
class DMMotor : public LibXR::Application, public Module::CanManager::CanBusDevice
{
 public:
  enum class ControlMode : uint8_t
  {
    MIT,
    ONE_TO_FOUR,
    POSITION_VELOCITY,
  };

  enum class MotorType : uint8_t
  {
    DM_J4310_2EC,
    DM_J4340_2EC,
    DM_J8009_2EC,
    DM_J10010L_2EC,
  };

  /// 电机上报的状态码 / Status code reported by the motor
  ///
  /// 取值来自达妙手册的错误码表。收到表外的值时统一归为 `UNKNOWN`，不再把任意字节
  /// 强转成枚举——那样得到的是一个不在枚举定义域内的值。
  enum class Status : uint8_t
  {
    DISABLED = 0x0,                    ///< 失能
    ENABLED = 0x1,                     ///< 使能
    OUTPUT_CALIBRATION_ANOMALY = 0x3,  ///< 输出轴校准异常
    SENSOR_OUTPUT_ANOMALY = 0x4,       ///< 传感器输出异常
    OVERVOLTAGE = 0x8,                 ///< 超压
    UNDERVOLTAGE = 0x9,                ///< 欠压
    OVERCURRENT = 0xA,                 ///< 过电流
    MOS_OVERTEMPERATURE = 0xB,         ///< MOS 过温
    COIL_OVERTEMPERATURE = 0xC,        ///< 线圈过温
    COMMUNICATION_LOST = 0xD,          ///< 通讯丢失
    OVERLOAD = 0xE,                    ///< 过载
    UNKNOWN = 0xFF,                    ///< 手册未定义的状态码
  };

  /// 命令种类 / Command kind
  ///
  /// 使能、失能、清错是一次性的模式帧，和周期性的控制命令走的是完全不同的报文，
  /// 因此在消息里显式区分，而不是靠几个 bool 的组合去猜。
  enum class CommandKind : uint8_t
  {
    CONTROL,
    ENABLE,
    DISABLE,
    CLEAR_ERROR,
  };

  /// 命令 topic 的负载 / Payload of the command topic
  ///
  /// `CONTROL` 之外的种类只看 `kind`，其余字段被忽略。
  struct ControlCommand
  {
    CommandKind kind = CommandKind::CONTROL;
    float position_rad = 0.0f;
    float velocity_rad_per_sec = 0.0f;
    float kp = 0.0f;         ///< 仅 MIT 模式使用，电机侧增益
    float kd = 0.0f;         ///< 仅 MIT 模式使用，电机侧增益
    float torque_nm = 0.0f;  ///< MIT 为前馈力矩，位置速度模式为力矩上限
  };

  /// 反馈 topic 的负载 / Payload of the feedback topic
  struct SolvedFeedback
  {
    float position_rad;
    float velocity_rad_per_sec;
    float torque_nm;
    uint8_t mos_temperature_c;
    uint8_t rotor_temperature_c;
    Status status;
    ControlMode control_mode;
    bool enabled;
    /// `status`/`enabled` 是否有效 / Whether `status`/`enabled` carry information
    ///
    /// 三种模式的反馈帧都带状态字段，所以目前恒为 true；保留这一位是为了让读侧不必
    /// 假设每种协议都有状态可读。
    bool status_valid;
    bool mos_temperature_valid;
    bool rotor_temperature_valid;
  };

  /// 型号参数 / Per-model parameters
  struct ModelSpec
  {
    MotorType type;
    float stock_ratio;     ///< 电机自带减速比
    float torque_per_amp;  ///< 自带减速箱输出端的扭矩常数（Nm/A）
  };

  DMMotor(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app, uint16_t motor_id,
          uint16_t feedback_id, MotorType motor_type, ControlMode control_mode,
          float actual_total_ratio, float init_pos_degree, float p_max, float v_max,
          float t_max, const char* feedback_topic_name, const char* command_topic_name,
          uint32_t command_timeout_ms, float torque_per_amp = -1.f);

  // ---- 控制接口 / Control interface ----

  LibXR::ErrorCode SetMITCommand(float position_rad, float velocity_rad_per_sec, float kp,
                                 float kd, float torque_nm);
  LibXR::ErrorCode SetTorque(float torque_nm);
  LibXR::ErrorCode SetCurrent(float current_amp);
  LibXR::ErrorCode SetRawCurrent(int16_t command);
  LibXR::ErrorCode SetPositionVelocity(float position_rad, float velocity_rad_per_sec,
                                       float max_torque_nm);
  LibXR::ErrorCode Stop();
  LibXR::ErrorCode Enable();
  LibXR::ErrorCode Disable();
  LibXR::ErrorCode ClearError();

  // ---- CanBusDevice 接口 / CanBusDevice interface ----

  std::optional<Module::CanManager::FilterConfig> GetRxFilter() const override;
  void OnRxFrame(uint32_t id, LibXR::CAN::Type type, const std::byte* data,
                 std::size_t len) override;

  // ---- Application 接口 / Application interface ----

  void OnMonitor() override;

  // ---- 诊断 / Diagnostics ----

  uint16_t GetMotorId() const { return motor_id_; }
  uint16_t GetFeedbackId() const { return feedback_id_; }
  ControlMode GetControlMode() const { return control_mode_; }
  uint32_t GetInvalidCommandCount() const
  {
    return invalid_command_count_.load(std::memory_order_relaxed);
  }
  uint32_t GetInvalidFrameCount() const
  {
    return invalid_frame_count_.load(std::memory_order_relaxed);
  }
  bool IsFeedbackReceived() const
  {
    return feedback_received_.load(std::memory_order_acquire);
  }
  /// 是否已请求使能 / Whether enabling has been requested
  bool IsEnableRequested() const
  {
    return desired_enabled_.load(std::memory_order_acquire);
  }
  /// 模式帧是否还占着命令槽 / Whether a mode frame still holds the command slot
  bool IsModeFramePending() const;

  static const ModelSpec& GetModelSpec(MotorType type);
  static Status DecodeStatus(uint8_t raw);

 private:
  /// 待确认的模式请求 / Pending mode request
  enum class ModeRequest : uint8_t
  {
    NONE,
    ENABLE,
    DISABLE,
    CLEAR_ERROR,
  };

  static constexpr uint32_t FEEDBACK_TIMEOUT_MS = 500;
  static constexpr std::size_t FEEDBACK_LENGTH = 8;
  /// 三种模式的控制帧都是 8 字节定长，与帧里实际挂了几台电机无关
  /// All three modes use fixed 8-byte control frames, regardless of members present
  static constexpr std::size_t COMMAND_FRAME_LENGTH = 8;
  static constexpr int64_t ONE_TO_FOUR_COUNTS_PER_REVOLUTION = 8192;
  static constexpr uint16_t ONE_TO_FOUR_SEND_ID_LOW = 0x3FE;
  static constexpr uint16_t ONE_TO_FOUR_SEND_ID_HIGH = 0x4FE;
  static constexpr uint16_t ONE_TO_FOUR_FEEDBACK_BASE = 0x300;
  /// 原生协议的发送标识基址：MIT 是 0x000 + CAN ID，位置速度是 0x100 + CAN ID
  /// Native-protocol transmit ID bases: 0x000 + CAN ID for MIT, 0x100 + CAN ID for
  /// position-velocity
  static constexpr uint16_t MIT_SEND_ID_BASE = 0x000;
  static constexpr uint16_t POSITION_VELOCITY_ID_BASE = 0x100;
  /// CAN ID 只有 4 位（反馈帧首字节低半字节），所以上限是 0x0F
  /// The CAN ID is 4 bits wide (low nibble of the feedback header), hence the 0x0F bound
  static constexpr uint16_t MIT_MAX_MOTOR_ID = 0x0F;
  static constexpr uint16_t POSITION_VELOCITY_MAX_MOTOR_ID = 0x6FF;
  /// 一拖四电流命令的分辨率 / Resolution of the 1-to-4 current command
  static constexpr float ONE_TO_FOUR_RAW_PER_AMP = 16384.f / 20.5f;
  static constexpr float MIT_KP_MAX = 500.0f;
  static constexpr float MIT_KD_MAX = 5.0f;

  static Module::CanManager::TxSpec MakeTxSpec(uint16_t motor_id, uint16_t feedback_id,
                                               ControlMode control_mode,
                                               uint32_t command_timeout_ms);
  static LibXR::Topic CreateFeedbackTopic(const char* name);
  static LibXR::Topic CreateCommandTopic(const char* name);
  static uint32_t CurrentMilliseconds();
  static void OnCommandMessage(bool in_isr, DMMotor* self, const ControlCommand& command);

  static uint16_t FloatToUint(float value, float min, float max, uint8_t bits);
  static float UintToFloat(uint32_t raw, float min, float max, uint8_t bits);

  // 输出轴 <-> 电机侧的单位换算 / Output axis <-> motor side conversions
  float OutputToMotorPosition(float output_rad) const;
  float MotorToOutputPosition(float motor_rad) const;
  float OutputToMotorVelocity(float output_rad_per_sec) const;
  float MotorToOutputVelocity(float motor_rad_per_sec) const;
  float OutputToMotorTorque(float output_nm) const;
  float MotorToOutputTorque(float motor_nm) const;

  LibXR::ErrorCode WriteModeFrame(ModeRequest request);
  void ResolveModeRequest(Status status);
  void PublishFeedback(const SolvedFeedback& feedback);

  /// MIT 与位置速度共用同一套原生反馈帧 / MIT and position-velocity share one frame
  void DecodeNativeFeedback(const std::byte* data);
  void DecodeOneToFourFeedback(const std::byte* data);

  ModelSpec model_spec_;
  uint16_t motor_id_;
  uint16_t feedback_id_;
  ControlMode control_mode_;
  float additional_ratio_;
  float initial_position_rad_;
  float current_to_torque_;
  float p_max_;
  float v_max_;
  float t_max_;

  // MIT 命令缓存：SetTorque 只改力矩，其余沿用上一次的值
  std::atomic<float> mit_position_;
  std::atomic<float> mit_velocity_;
  std::atomic<float> mit_kp_;
  std::atomic<float> mit_kd_;

  // 模式帧闩锁
  std::atomic<ModeRequest> pending_mode_request_;
  std::atomic<uint32_t> mode_request_ms_;
  std::atomic<bool> desired_enabled_;

  // 一拖四位置展开
  uint16_t last_one_to_four_position_;
  int64_t one_to_four_circle_count_;
  bool is_first_one_to_four_feedback_;

  // 位置速度模式缓存：Stop() 需要沿用上一次的力矩上限才能真的把位置守住
  std::atomic<float> last_torque_limit_nm_;

  LibXR::Topic feedback_topic_;
  LibXR::Topic command_topic_;
  LibXR::Topic::Callback command_callback_;

  std::atomic<float> last_position_rad_;
  std::atomic<uint8_t> last_status_raw_;
  std::atomic<bool> last_enabled_;
  std::atomic<uint32_t> last_feedback_ms_;
  std::atomic<bool> feedback_received_;
  std::atomic<uint32_t> invalid_command_count_;
  std::atomic<uint32_t> invalid_frame_count_;
  uint32_t created_ms_;
  bool feedback_timeout_reported_;
  bool enable_mismatch_reported_;
  Status reported_status_;
  uint32_t reported_invalid_command_count_;
  uint32_t reported_invalid_frame_count_;
};
