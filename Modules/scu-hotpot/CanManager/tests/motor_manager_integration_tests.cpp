// 电机模块经过 CanManager 的端到端主机测试 / End-to-end host tests through CanManager

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <numbers>

#include "CanManager.hpp"
#include "DJIMotor.hpp"
#include "DMMotor.hpp"
#include "support/fake_hardware.hpp"
#include "support/motor_test_support.hpp"
#include "support/test_clock.hpp"

namespace
{

using Module::CanManager::FrameKind;
using TestSupport::FakeHardware;
using TestSupport::Frame;
using TestSupport::PublishTo;
using TestSupport::ReadSlot;
using TestSupport::TopicSpy;
using TestSupport::UniqueTopicName;

constexpr uint32_t PERIOD_MS = 10u;

CanManager MakeManager(std::initializer_list<CanManager::CANBus> buses)
{
  return CanManager(buses, PERIOD_MS, 1024u, LibXR::Thread::Priority::LOW, false);
}

TEST(MotorManagerIntegration, DjiCommandAndFeedbackTraverseManager)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  const char* feedback_name = UniqueTopicName("/integration/dji/feedback");
  const char* command_name = UniqueTopicName("/integration/dji/command");
  TopicSpy<DJIMotor::SolvedFeedback> feedback_spy(feedback_name);
  DJIMotor motor(1u, DJIMotor::MotorType::GM6020, 1.0f, 0.0f, feedback_name,
                 command_name, 100u);
  auto manager =
      MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&motor}, "can1")});
  manager.RegisterCallbacks();

  float torque_nm = 0.1f;
  PublishTo<float>(command_name, torque_nm);
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  const auto& command_frame = hw.Can1().Last();
  EXPECT_EQ(command_frame.id, 0x1FEu);
  EXPECT_EQ(command_frame.type, LibXR::CAN::Type::STANDARD);
  EXPECT_EQ(command_frame.len, 8u);
  const auto& spec = DJIMotor::GetModelSpec(DJIMotor::MotorType::GM6020);
  const auto current_to_torque = spec.current_scale * spec.torque_constant;
  const auto raw = static_cast<int16_t>(torque_nm / current_to_torque);
  const auto raw_bits = static_cast<uint16_t>(raw);
  EXPECT_EQ(command_frame.ByteAt(0), static_cast<unsigned>(raw_bits >> 8));
  EXPECT_EQ(command_frame.ByteAt(1), static_cast<unsigned>(raw_bits & 0xFFu));
  for (std::size_t index = 2u; index < 8u; ++index)
  {
    EXPECT_EQ(command_frame.ByteAt(index), 0u) << "index=" << index;
  }

  const auto response = Frame(0x12, 0x34, 0x00, 0x64, 0x00, 0x0A, 42, 0);
  hw.Can1().InjectClassic(motor.GetFeedbackId(), LibXR::CAN::Type::STANDARD,
                          response.data(), response.size());

  ASSERT_EQ(feedback_spy.Count(), 1u);
  const auto& solved = feedback_spy.Last();
  EXPECT_FLOAT_EQ(solved.position_rad, 0x1234u * (2.0f * std::numbers::pi_v<float> / 8192.0f));
  EXPECT_NEAR(solved.velocity_rad_per_sec, 100.0f * 2.0f * std::numbers::pi_v<float> / 60.0f,
              1e-5f);
  EXPECT_NEAR(solved.torque_nm, 10.0f * current_to_torque, 1e-6f);
  EXPECT_EQ(solved.temperature_c, 42u);
  EXPECT_TRUE(solved.temperature_valid);
  EXPECT_TRUE(motor.IsFeedbackReceived());
}

TEST(MotorManagerIntegration, DmMitCommandAndFeedbackTraverseManager)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  const char* feedback_name = UniqueTopicName("/integration/dm/mit/feedback");
  const char* command_name = UniqueTopicName("/integration/dm/mit/command");
  TopicSpy<DMMotor::SolvedFeedback> feedback_spy(feedback_name);
  DMMotor motor(3u, 0x13u, DMMotor::MotorType::DM_J4310_2EC,
                DMMotor::ControlMode::MIT, 1.0f, 0.0f, 12.5f, 30.0f, 10.0f,
                feedback_name, command_name, 100u);
  auto manager =
      MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&motor}, "can1")});
  manager.RegisterCallbacks();

  DMMotor::ControlCommand command{};
  command.kind = DMMotor::CommandKind::CONTROL;
  command.position_rad = 1.0f;
  command.velocity_rad_per_sec = 2.0f;
  command.kp = 30.0f;
  command.kd = 1.0f;
  command.torque_nm = 0.5f;
  PublishTo<DMMotor::ControlCommand>(command_name, command);
  const auto expected_slot = ReadSlot(motor);

  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  const auto& command_frame = hw.Can1().Last();
  EXPECT_EQ(command_frame.id, 3u);
  EXPECT_EQ(command_frame.type, LibXR::CAN::Type::STANDARD);
  EXPECT_EQ(command_frame.len, 8u);
  for (std::size_t index = 0u; index < expected_slot.size(); ++index)
  {
    EXPECT_EQ(command_frame.ByteAt(index), expected_slot[index]) << "index=" << index;
  }

  const auto response = Frame(0x13, 0x12, 0x34, 0x56, 0x78, 0x9A, 30, 40);
  hw.Can1().InjectClassic(motor.GetFeedbackId(), LibXR::CAN::Type::STANDARD,
                          response.data(), response.size());

  ASSERT_EQ(feedback_spy.Count(), 1u);
  const auto& solved = feedback_spy.Last();
  EXPECT_EQ(solved.control_mode, DMMotor::ControlMode::MIT);
  EXPECT_EQ(solved.status, DMMotor::Status::ENABLED);
  EXPECT_TRUE(solved.enabled);
  EXPECT_EQ(solved.mos_temperature_c, 30u);
  EXPECT_EQ(solved.rotor_temperature_c, 40u);
  EXPECT_TRUE(motor.IsFeedbackReceived());
}

TEST(MotorManagerIntegration, DmOneToFourCommandsMergeAndFeedbackRoutes)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  const char* feedback_name_1 = UniqueTopicName("/integration/dm/one_to_four/feedback1");
  const char* command_name_1 = UniqueTopicName("/integration/dm/one_to_four/command1");
  const char* feedback_name_2 = UniqueTopicName("/integration/dm/one_to_four/feedback2");
  const char* command_name_2 = UniqueTopicName("/integration/dm/one_to_four/command2");
  TopicSpy<DMMotor::SolvedFeedback> feedback_spy_1(feedback_name_1);
  TopicSpy<DMMotor::SolvedFeedback> feedback_spy_2(feedback_name_2);
  DMMotor motor_1(1u, 0x301u, DMMotor::MotorType::DM_J4310_2EC,
                  DMMotor::ControlMode::ONE_TO_FOUR, 10.0f, 0.0f, 12.5f, 30.0f,
                  10.0f, feedback_name_1, command_name_1, 100u);
  DMMotor motor_2(2u, 0x302u, DMMotor::MotorType::DM_J4310_2EC,
                  DMMotor::ControlMode::ONE_TO_FOUR, 10.0f, 0.0f, 12.5f, 30.0f,
                  10.0f, feedback_name_2, command_name_2, 100u);
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&motor_1, &motor_2}, "can1")});
  manager.RegisterCallbacks();

  DMMotor::ControlCommand command_1{};
  command_1.kind = DMMotor::CommandKind::CONTROL;
  command_1.torque_nm = 0.276f;
  PublishTo<DMMotor::ControlCommand>(command_name_1, command_1);

  DMMotor::ControlCommand command_2{};
  command_2.kind = DMMotor::CommandKind::CONTROL;
  command_2.torque_nm = 0.552f;
  PublishTo<DMMotor::ControlCommand>(command_name_2, command_2);

  const auto expected_1 = ReadSlot(motor_1);
  const auto expected_2 = ReadSlot(motor_2);
  ASSERT_EQ(expected_1.size(), 2u);
  ASSERT_EQ(expected_2.size(), 2u);

  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  const auto& command_frame = hw.Can1().Last();
  EXPECT_EQ(command_frame.id, 0x3FEu);
  EXPECT_EQ(command_frame.type, LibXR::CAN::Type::STANDARD);
  EXPECT_EQ(command_frame.len, 8u);
  EXPECT_EQ(command_frame.ByteAt(0), expected_1[0]);
  EXPECT_EQ(command_frame.ByteAt(1), expected_1[1]);
  EXPECT_EQ(command_frame.ByteAt(2), expected_2[0]);
  EXPECT_EQ(command_frame.ByteAt(3), expected_2[1]);
  for (std::size_t index = 4u; index < 8u; ++index)
  {
    EXPECT_EQ(command_frame.ByteAt(index), 0u) << "index=" << index;
  }

  const auto response_1 = Frame(0x03, 0xE8, 0x00, 0x3C, 0x00, 0x64, 35, 0);
  const auto response_2 = Frame(0x07, 0xD0, 0xFF, 0xC4, 0xFF, 0x9C, 36, 0);
  hw.Can1().InjectClassic(motor_1.GetFeedbackId(), LibXR::CAN::Type::STANDARD,
                          response_1.data(), response_1.size());
  hw.Can1().InjectClassic(motor_2.GetFeedbackId(), LibXR::CAN::Type::STANDARD,
                          response_2.data(), response_2.size());

  ASSERT_EQ(feedback_spy_1.Count(), 1u);
  ASSERT_EQ(feedback_spy_2.Count(), 1u);
  EXPECT_EQ(feedback_spy_1.Last().control_mode, DMMotor::ControlMode::ONE_TO_FOUR);
  EXPECT_EQ(feedback_spy_2.Last().control_mode, DMMotor::ControlMode::ONE_TO_FOUR);
  EXPECT_TRUE(feedback_spy_1.Last().enabled);
  EXPECT_TRUE(feedback_spy_2.Last().enabled);
  EXPECT_EQ(feedback_spy_1.Last().mos_temperature_c, 35u);
  EXPECT_EQ(feedback_spy_2.Last().mos_temperature_c, 36u);
  EXPECT_FALSE(feedback_spy_1.Last().rotor_temperature_valid);
  EXPECT_FALSE(feedback_spy_2.Last().rotor_temperature_valid);
}

TEST(MotorManagerIntegration, DmPositionVelocityCommandAndNativeFeedbackTraverseManager)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  const char* feedback_name = UniqueTopicName("/integration/dm/pv/feedback");
  const char* command_name = UniqueTopicName("/integration/dm/pv/command");
  TopicSpy<DMMotor::SolvedFeedback> feedback_spy(feedback_name);
  DMMotor motor(4u, 0x14u, DMMotor::MotorType::DM_J4310_2EC,
                DMMotor::ControlMode::POSITION_VELOCITY, 1.0f, 0.0f, 12.5f, 30.0f,
                10.0f, feedback_name, command_name, 100u);
  auto manager =
      MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&motor}, "can1")});
  manager.RegisterCallbacks();

  DMMotor::ControlCommand command{};
  command.kind = DMMotor::CommandKind::CONTROL;
  command.position_rad = 90.0f * std::numbers::pi_v<float> / 180.0f;
  command.velocity_rad_per_sec = 30.0f * std::numbers::pi_v<float> / 180.0f;
  command.torque_nm = 5.0f;
  PublishTo<DMMotor::ControlCommand>(command_name, command);
  const auto expected_slot = ReadSlot(motor);
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  const auto& command_frame = hw.Can1().Last();
  EXPECT_EQ(command_frame.id, 0x104u);
  EXPECT_EQ(command_frame.type, LibXR::CAN::Type::STANDARD);
  EXPECT_EQ(command_frame.len, 8u);
  for (std::size_t index = 0u; index < expected_slot.size(); ++index)
  {
    EXPECT_EQ(command_frame.ByteAt(index), expected_slot[index]) << "index=" << index;
  }

  // 当前模块契约将位置速度反馈视为原生 MIT 帧：ID/状态在首字节。
  const auto response = Frame(0x14, 0x80, 0x00, 0x80, 0x00, 0x00, 30, 40);
  hw.Can1().InjectClassic(motor.GetFeedbackId(), LibXR::CAN::Type::STANDARD,
                          response.data(), response.size());

  ASSERT_EQ(feedback_spy.Count(), 1u);
  EXPECT_EQ(feedback_spy.Last().control_mode, DMMotor::ControlMode::POSITION_VELOCITY);
  EXPECT_TRUE(feedback_spy.Last().status_valid);
  EXPECT_EQ(feedback_spy.Last().status, DMMotor::Status::ENABLED);
  EXPECT_TRUE(feedback_spy.Last().enabled);
  EXPECT_TRUE(motor.IsFeedbackReceived());
}

}  // namespace
