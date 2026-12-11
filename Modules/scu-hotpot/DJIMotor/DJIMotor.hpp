#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: DJI GM6020、M3508/C620 与 M2006/C610 电机 CAN 控制和反馈发布模块
depends:
  - scu-hotpot/CanManager@xrobot-v1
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
#include "libxr_def.hpp"
#include "stdio.hpp"
#include "timebase.hpp"
#include "topic.hpp"

/**
 * @brief DJI RoboMaster 电机控制与反馈发布 / DJI RoboMaster motor control and feedback
 *        publishing
 *
 * 以 `Module::CanManager::CanBusDevice` 的身份挂在总线上：发送声明（TxSpec）在构造时
 * 一次算定并交给基类，此后只往命令槽写 2 字节电流；接收由 CanManager 按过滤器路由到
 * `OnRxFrame`。
 *
 * 减速比约定 / Gear-ratio convention:
 * - `actual_total_ratio` 是"转子转数 / 输出轴转数"的总减速比，已包含电机自带减速箱
 *   （`ModelSpec::stock_ratio`）。
 * - 位置与速度来自转子编码器，因此除以 `actual_total_ratio` 得到输出轴量。
 * - `ModelSpec::torque_constant` 是自带减速箱输出端的力矩常数，所以电流换算成输出轴
 *   力矩时只需再乘 `actual_total_ratio / stock_ratio`。
 */
class DJIMotor : public Module::CanManager::CanBusDevice
{
 public:
  enum class MotorType : uint8_t
  {
    GM6020,
    M3508,
    M2006,
  };

  /// 电机型号规格 / Per-model constants
  struct ModelSpec
  {
    MotorType type;
    float stock_ratio;         ///< 电机自带减速比 / Built-in reduction ratio
    float torque_constant;     ///< 自带减速箱输出端力矩常数 (Nm/A)
    float current_scale;       ///< 原始命令到电流的比例 (A/LSB)
    int16_t max_command;       ///< 原始命令绝对值上限 / Absolute raw command limit
    uint16_t receive_id_base;  ///< 反馈标识基址，实际标识 = base + id
    uint16_t first_send_id;    ///< id 1..4 使用的发送标识
    uint16_t second_send_id;   ///< id 5.. 使用的发送标识
    uint16_t maximum_id;       ///< 允许的最大 id
    bool has_temperature;      ///< 反馈是否含温度 / Feedback carries temperature
  };

  /// 解算后的反馈，发布到 `topic_name` / Solved feedback published to `topic_name`
  struct SolvedFeedback
  {
    float position_rad;           ///< 输出轴位置 / Output-shaft position
    float velocity_rad_per_sec;   ///< 输出轴角速度 / Output-shaft angular velocity
    float torque_nm;              ///< 输出轴力矩 / Output-shaft torque
    uint8_t temperature_c;        ///< 电机温度 / Motor temperature
    bool temperature_valid;       ///< 该型号是否上报温度 / Whether this model reports it
  };

  DJIMotor(uint16_t id = 1,
           MotorType type = MotorType::GM6020, float actual_total_ratio = 1.0f,
           float init_pos_degree = 0.0f, const char* topic_name = "/yaw",
           const char* torque_topic_name = "/yaw/torque_cmd",
           uint32_t command_timeout_ms = 100);

  // ---- 用户接口 / User API ----

  /// 写原始命令值；越界不发送，返回 OUT_OF_RANGE
  /// Write the raw command; out-of-range values are rejected with OUT_OF_RANGE
  LibXR::ErrorCode SetRawCommand(int16_t command);

  /// 写输出轴力矩；超出量程按量程饱和，不视为错误
  /// Write output-shaft torque; requests beyond range saturate and are not errors
  LibXR::ErrorCode SetTorque(float torque_nm);

  // ---- CanBusDevice 接口 / CanBusDevice interface ----
  std::optional<Module::CanManager::FilterConfig> GetRxFilter() const override;
  void OnRxFrame(uint32_t id, LibXR::CAN::Type type, const std::byte* data,
                 std::size_t len) override;

  // ---- 周期监控 / Periodic monitoring ----
  void OnMonitor();

  // ---- 诊断读取 / Diagnostic accessors ----
  uint16_t GetMotorId() const { return motor_id_; }
  uint16_t GetFeedbackId() const { return recv_id_; }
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

  static const ModelSpec& GetModelSpec(MotorType type);

 private:
  static constexpr uint32_t FEEDBACK_TIMEOUT_MS = 500;
  static constexpr int64_t COUNTS_PER_REVOLUTION = 8192;
  static constexpr std::size_t FEEDBACK_LENGTH = 8;
  /// 控制帧是 8 字节定长，与实际挂了几台电机无关
  /// The control frame is a fixed 8 bytes regardless of how many motors are attached
  static constexpr std::size_t COMMAND_FRAME_LENGTH = 8;

  /// 构造期一次算定发送声明 / Compute the transmit declaration once at construction
  ///
  /// 基类 `CanBusDevice` 的发送声明在构造时固定，必须先于成员初始化算出，所以这里是
  /// 只依赖构造参数的静态函数。
  static Module::CanManager::TxSpec MakeTxSpec(uint16_t id, MotorType type,
                                              uint32_t command_timeout_ms);

  static LibXR::Topic CreateFeedbackTopic(const char* topic_name)
  {
    REQUIRE(topic_name != nullptr);
    return LibXR::Topic::CreateTopic<SolvedFeedback>(topic_name);
  }

  static LibXR::Topic CreateTorqueCommandTopic(const char* topic_name)
  {
    REQUIRE(topic_name != nullptr);
    return LibXR::Topic::CreateTopic<float>(topic_name);
  }

  static uint32_t CurrentMilliseconds()
  {
    return static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
  }

  /// 力矩命令订阅回调 / Torque command subscription callback
  static void OnTorqueCommand(bool in_isr, DJIMotor* self, float torque_nm);

  ModelSpec model_spec_;
  uint16_t motor_id_;
  uint16_t recv_id_;
  float actual_total_ratio_;
  float current_to_torque_;
  float torque_to_raw_;
  float initial_position_rad_;

  // 反馈状态（只在 OnRxFrame 单一上下文里读写）
  uint16_t last_position_;
  int64_t position_circle_count_;
  bool is_first_feedback_;

  // Topic
  LibXR::Topic feedback_topic_;
  LibXR::Topic torque_command_topic_;
  LibXR::Topic::Callback torque_command_callback_;

  // 诊断
  std::atomic<uint32_t> last_feedback_ms_;
  std::atomic<bool> feedback_received_;
  std::atomic<uint32_t> invalid_command_count_;
  std::atomic<uint32_t> invalid_frame_count_;
  uint32_t created_ms_;
  bool feedback_timeout_reported_;
  uint32_t reported_invalid_command_count_;
  uint32_t reported_invalid_frame_count_;
};
