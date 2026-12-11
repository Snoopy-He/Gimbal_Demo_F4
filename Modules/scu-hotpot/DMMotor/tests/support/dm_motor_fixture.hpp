#pragma once

#include <gtest/gtest.h>

#include <cstdint>

#include "DMMotor.hpp"
#include "support/motor_test_support.hpp"
#include "support/test_clock.hpp"

/// 达妙电机宿主测试的公共夹具 / Shared fixture for DM motor host tests
namespace TestSupport
{

/// 每个用例开头把时钟复位，超时判定才有确定的起点
/// Reset the clock at the start of every test so timeout checks are deterministic
class DMMotorTest : public ::testing::Test
{
 protected:
  void SetUp() override { TestClock::Set(1000u); }
};

/// 构造一台电机，topic 名自动取唯一值 / Build one motor with auto-unique topic names
class MotorBuilder
{
 public:
  struct Options
  {
    uint16_t motor_id = 1;
    uint16_t feedback_id = 0x11;
    DMMotor::MotorType type = DMMotor::MotorType::DM_J4310_2EC;
    DMMotor::ControlMode mode = DMMotor::ControlMode::MIT;
    float actual_total_ratio = 10.0f;
    float init_pos_degree = 0.0f;
    float p_max = 12.5f;
    float v_max = 30.0f;
    float t_max = 10.0f;
    uint32_t timeout_ms = 100u;
  };

  /// MIT 模式：反馈标识独立配置 / MIT mode: the feedback id is configured separately
  static Options Mit(uint16_t motor_id = 1, uint16_t feedback_id = 0x11)
  {
    Options options;
    options.mode = DMMotor::ControlMode::MIT;
    options.motor_id = motor_id;
    options.feedback_id = feedback_id;
    return options;
  }

  /// 一拖四模式：反馈标识固定为 0x300 + 电机 ID
  static Options OneToFour(uint16_t motor_id = 1)
  {
    Options options;
    options.mode = DMMotor::ControlMode::ONE_TO_FOUR;
    options.motor_id = motor_id;
    options.feedback_id = static_cast<uint16_t>(0x300 + motor_id);
    return options;
  }

  /// 位置速度模式：发送 0x100 + 电机 ID，反馈标识与 MIT 一样独立配置
  /// Position-velocity: transmit on 0x100 + id, feedback id configured separately
  static Options PositionVelocity(uint16_t motor_id = 1, uint16_t feedback_id = 0x11)
  {
    Options options;
    options.mode = DMMotor::ControlMode::POSITION_VELOCITY;
    options.motor_id = motor_id;
    options.feedback_id = feedback_id;
    return options;
  }

  explicit MotorBuilder(const Options& options)
      : feedback_name_(UniqueTopicName("/dm/fb")),
        command_name_(UniqueTopicName("/dm/cmd")),
        spy_(feedback_name_),
        motor_(options.motor_id, options.feedback_id, options.type,
               options.mode, options.actual_total_ratio, options.init_pos_degree,
               options.p_max, options.v_max, options.t_max, feedback_name_,
               command_name_, options.timeout_ms)
  {
  }

  DMMotor& Motor() { return motor_; }
  TopicSpy<DMMotor::SolvedFeedback>& Spy() { return spy_; }
  const char* FeedbackName() const { return feedback_name_; }
  const char* CommandName() const { return command_name_; }

  /// 读取命令槽里已发布的字节 / Read the bytes published into the command slot
  std::vector<unsigned> Slot() const { return ReadSlot(motor_); }

  /// 按本电机的反馈标识灌入一帧 / Inject one frame on this motor's feedback id
  void Inject(const std::byte* data, std::size_t len)
  {
    motor_.OnRxFrame(motor_.GetFeedbackId(), LibXR::CAN::Type::STANDARD, data, len);
  }

  template <std::size_t N>
  void Inject(const std::array<std::byte, N>& frame)
  {
    Inject(frame.data(), frame.size());
  }

 private:
  const char* feedback_name_;
  const char* command_name_;
  TopicSpy<DMMotor::SolvedFeedback> spy_;  ///< 必须先于 motor_ 构造
  DMMotor motor_;
};

/// 把 `bits` 位原始值还原成物理量 / Expand a raw `bits`-wide value back to a physical value
///
/// 与被测代码分开写一遍，用来核对解码结果。
inline float Decompress(uint32_t raw, float min, float max, uint8_t bits)
{
  const auto max_raw = static_cast<float>((1u << bits) - 1u);
  return min + (static_cast<float>(raw) / max_raw) * (max - min);
}

/// 反过来求一个能编出指定原始值的物理量 / Pick a value that encodes to the given raw
///
/// 编码最后一步是截断，所以取半个 LSB 的余量，避免落在边界上被截到下一档。
inline float Compressed(uint32_t raw, float min, float max, uint8_t bits)
{
  const auto max_raw = static_cast<float>((1u << bits) - 1u);
  return min + ((static_cast<float>(raw) + 0.5f) / max_raw) * (max - min);
}

}  // namespace TestSupport
