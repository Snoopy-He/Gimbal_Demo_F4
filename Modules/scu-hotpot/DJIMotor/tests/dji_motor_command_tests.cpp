// 命令编码、量程与力矩话题 / Command encoding, range limits and the torque topic

#include <gtest/gtest.h>

#include <cmath>

#include "DJIMotor.hpp"
#include "support/motor_test_support.hpp"
#include "support/test_clock.hpp"

namespace
{

using TestSupport::ReadSlot;
using TestSupport::UniqueTopicName;

/// 构造一台电机，topic 名自动取唯一值 / Build one motor with auto-unique topic names
class MotorBuilder
{
 public:
  MotorBuilder(uint16_t id, DJIMotor::MotorType type, float ratio = 1.0f)
      : feedback_name_(UniqueTopicName("/dji/fb")),
        command_name_(UniqueTopicName("/dji/cmd")),
        motor_(id, type, ratio, 0.0f, feedback_name_, command_name_, 100u)
  {
  }

  DJIMotor& Motor() { return motor_; }
  const char* CommandName() const { return command_name_; }

 private:
  const char* feedback_name_;
  const char* command_name_;
  DJIMotor motor_;
};

/// 该型号在给定减速比下的"输出轴力矩 -> 原始命令"系数
/// 按实现里的同一串浮点运算复算，避免最后取整差一位
float TorqueToRaw(const DJIMotor::ModelSpec& spec, float ratio)
{
  const float current_to_torque =
      spec.current_scale * spec.torque_constant * (ratio / spec.stock_ratio);
  return 1.0f / current_to_torque;
}

TEST(DJIMotorCommand, RawCommandIsWrittenBigEndian)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  ASSERT_EQ(motor.Motor().SetRawCommand(0x0102), LibXR::ErrorCode::OK);
  EXPECT_EQ(ReadSlot(motor.Motor()), std::vector<unsigned>({0x01u, 0x02u}));
}

TEST(DJIMotorCommand, NegativeRawCommandIsTwosComplement)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  ASSERT_EQ(motor.Motor().SetRawCommand(-2), LibXR::ErrorCode::OK);
  EXPECT_EQ(ReadSlot(motor.Motor()), std::vector<unsigned>({0xFFu, 0xFEu}));
}

TEST(DJIMotorCommand, RawCommandAcceptsTheFullDeclaredRange)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  EXPECT_EQ(motor.Motor().SetRawCommand(16384), LibXR::ErrorCode::OK);
  EXPECT_EQ(ReadSlot(motor.Motor()), std::vector<unsigned>({0x40u, 0x00u}));
  EXPECT_EQ(motor.Motor().SetRawCommand(-16384), LibXR::ErrorCode::OK);
  EXPECT_EQ(ReadSlot(motor.Motor()), std::vector<unsigned>({0xC0u, 0x00u}));
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 0u);
}

TEST(DJIMotorCommand, RawCommandBeyondRangeIsRejectedAndCounted)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  EXPECT_EQ(motor.Motor().SetRawCommand(16385), LibXR::ErrorCode::OUT_OF_RANGE);
  EXPECT_EQ(motor.Motor().SetRawCommand(-16385), LibXR::ErrorCode::OUT_OF_RANGE);
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 2u);
  // 被拒绝的命令绝不落进槽里，CanManager 因此仍看不到有效命令
  EXPECT_TRUE(ReadSlot(motor.Motor()).empty());
}

TEST(DJIMotorCommand, M2006HasATighterRawRange)
{
  MotorBuilder motor(1, DJIMotor::MotorType::M2006);

  EXPECT_EQ(motor.Motor().SetRawCommand(10000), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Motor().SetRawCommand(10001), LibXR::ErrorCode::OUT_OF_RANGE);
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 1u);
}

TEST(DJIMotorCommand, TorqueConvertsThroughTheModelConstants)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  const float torque = 0.1f;
  const auto expected = static_cast<int16_t>(torque * TorqueToRaw(DJIMotor::GetModelSpec(DJIMotor::MotorType::GM6020), 1.0f));
  ASSERT_EQ(motor.Motor().SetTorque(torque), LibXR::ErrorCode::OK);

  const auto bytes = ReadSlot(motor.Motor());
  ASSERT_EQ(bytes.size(), 2u);
  const auto raw = static_cast<int16_t>((bytes[0] << 8) | bytes[1]);
  EXPECT_EQ(raw, expected);
}

TEST(DJIMotorCommand, ExternalReductionHalvesTheRawCurrent)
{
  // 减速比翻倍后，同样的输出轴力矩只需要一半的电机电流
  MotorBuilder direct(1, DJIMotor::MotorType::GM6020, 1.0f);
  MotorBuilder geared(2, DJIMotor::MotorType::GM6020, 2.0f);

  ASSERT_EQ(direct.Motor().SetTorque(0.2f), LibXR::ErrorCode::OK);
  ASSERT_EQ(geared.Motor().SetTorque(0.2f), LibXR::ErrorCode::OK);

  const auto direct_bytes = ReadSlot(direct.Motor());
  const auto geared_bytes = ReadSlot(geared.Motor());
  ASSERT_EQ(direct_bytes.size(), 2u);
  ASSERT_EQ(geared_bytes.size(), 2u);
  const auto direct_raw = static_cast<int16_t>((direct_bytes[0] << 8) | direct_bytes[1]);
  const auto geared_raw = static_cast<int16_t>((geared_bytes[0] << 8) | geared_bytes[1]);
  EXPECT_NEAR(static_cast<float>(geared_raw), static_cast<float>(direct_raw) / 2.0f, 1.0f);
}

TEST(DJIMotorCommand, TorqueBeyondRangeSaturatesInsteadOfFailing)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  // 要不到的力矩给到量程即可，不该整帧不发，也不该记成无效命令
  EXPECT_EQ(motor.Motor().SetTorque(1000.0f), LibXR::ErrorCode::OK);
  EXPECT_EQ(ReadSlot(motor.Motor()), std::vector<unsigned>({0x40u, 0x00u}));
  EXPECT_EQ(motor.Motor().SetTorque(-1000.0f), LibXR::ErrorCode::OK);
  EXPECT_EQ(ReadSlot(motor.Motor()), std::vector<unsigned>({0xC0u, 0x00u}));
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 0u);
}

TEST(DJIMotorCommand, NonFiniteTorqueIsRejectedAndLeavesTheSlotAlone)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  ASSERT_EQ(motor.Motor().SetRawCommand(0x0102), LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Motor().SetTorque(std::nanf("")), LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().SetTorque(INFINITY), LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 2u);
  EXPECT_EQ(ReadSlot(motor.Motor()), std::vector<unsigned>({0x01u, 0x02u}));
}

TEST(DJIMotorCommand, TorqueTopicDrivesTheCommandSlot)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  const float torque = 0.05f;
  TestSupport::PublishTo<float>(motor.CommandName(), torque);

  const auto expected = static_cast<int16_t>(torque * TorqueToRaw(DJIMotor::GetModelSpec(DJIMotor::MotorType::GM6020), 1.0f));
  const auto bytes = ReadSlot(motor.Motor());
  ASSERT_EQ(bytes.size(), 2u);
  EXPECT_EQ(static_cast<int16_t>((bytes[0] << 8) | bytes[1]), expected);
}

TEST(DJIMotorCommand, MonitorReportsMissingFeedbackOnceAndThenRecovery)
{
  TestClock::Set(1000u);
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  // 刚构造完还在宽限期内，不该报警
  motor.Motor().OnMonitor();
  EXPECT_FALSE(motor.Motor().IsFeedbackReceived());

  TestClock::Advance(1000u);
  motor.Motor().OnMonitor();  // 超过 500ms 仍无反馈：报一次
  motor.Motor().OnMonitor();  // 不重复报

  const auto frame = TestSupport::Frame(0, 0, 0, 0, 0, 0, 30, 0);
  motor.Motor().OnRxFrame(0x205u, LibXR::CAN::Type::STANDARD, frame.data(), frame.size());
  EXPECT_TRUE(motor.Motor().IsFeedbackReceived());

  motor.Motor().OnMonitor();  // 恢复
  TestClock::Advance(1000u);
  motor.Motor().OnMonitor();  // 再次超时
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
}

}  // namespace
