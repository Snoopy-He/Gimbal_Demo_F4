// 发送声明、接收过滤器与型号参数 / Transmit declaration, receive filter and model specs

#include <gtest/gtest.h>

#include <cstdlib>
#include "libxr_assert.hpp"

#include "support/dm_motor_fixture.hpp"

namespace
{

using TestSupport::DMMotorTest;
using TestSupport::MotorBuilder;

using DMMotorConstruction = DMMotorTest;

TEST_F(DMMotorConstruction, MitFrameIdIsTheMotorId)
{
  MotorBuilder motor(MotorBuilder::Mit(3, 0x11));

  // MIT 模式一台电机独占一帧，整帧 8 字节
  EXPECT_EQ(motor.Motor().GetTxFrameId(), 3u);
  EXPECT_EQ(motor.Motor().GetTxOffset(), 0u);
  EXPECT_EQ(motor.Motor().GetTxLength(), 8u);
  EXPECT_EQ(motor.Motor().GetTxFrameType(), LibXR::CAN::Type::STANDARD);
  EXPECT_EQ(motor.Motor().GetTxEndian(), wire::Endian::Big);
  EXPECT_EQ(motor.Motor().GetTxTimeoutMs(), 100u);
  EXPECT_EQ(motor.Motor().GetMotorId(), 3u);
  EXPECT_EQ(motor.Motor().GetFeedbackId(), 0x11u);
  EXPECT_EQ(motor.Motor().GetControlMode(), DMMotor::ControlMode::MIT);
}

TEST_F(DMMotorConstruction, OneToFourLowIdsShareTheFirstFrame)
{
  MotorBuilder first(MotorBuilder::OneToFour(1));
  MotorBuilder fourth(MotorBuilder::OneToFour(4));

  EXPECT_EQ(first.Motor().GetTxFrameId(), 0x3FEu);
  EXPECT_EQ(first.Motor().GetTxOffset(), 0u);
  EXPECT_EQ(first.Motor().GetTxLength(), 2u);
  EXPECT_EQ(first.Motor().GetTxEndian(), wire::Endian::Little);

  EXPECT_EQ(fourth.Motor().GetTxFrameId(), 0x3FEu);
  EXPECT_EQ(fourth.Motor().GetTxOffset(), 6u);
}

TEST_F(DMMotorConstruction, OneToFourHighIdsMoveToTheSecondFrame)
{
  MotorBuilder fifth(MotorBuilder::OneToFour(5));
  MotorBuilder eighth(MotorBuilder::OneToFour(8));

  EXPECT_EQ(fifth.Motor().GetTxFrameId(), 0x4FEu);
  EXPECT_EQ(fifth.Motor().GetTxOffset(), 0u);
  EXPECT_EQ(eighth.Motor().GetTxFrameId(), 0x4FEu);
  EXPECT_EQ(eighth.Motor().GetTxOffset(), 6u);
}

TEST_F(DMMotorConstruction, PositionVelocityFrameIdIsTheMotorIdPlusBase)
{
  MotorBuilder motor(MotorBuilder::PositionVelocity(3, 0x11));

  // 与 MIT 同属原生协议：发送 0x100 + CAN ID，反馈走独立配置的主机 ID
  EXPECT_EQ(motor.Motor().GetTxFrameId(), 0x103u);
  EXPECT_EQ(motor.Motor().GetTxOffset(), 0u);
  EXPECT_EQ(motor.Motor().GetTxLength(), 8u);
  // 这一帧的三个字段都是小端
  EXPECT_EQ(motor.Motor().GetTxEndian(), wire::Endian::Little);
  EXPECT_EQ(motor.Motor().GetFeedbackId(), 0x11u);
}

TEST_F(DMMotorConstruction, MitAndPositionVelocityUseDifferentSendIdsForTheSameCanId)
{
  // 同一个 CAN ID 在两条命令通道上的标识差 0x100，反馈标识则都是自由配置的主机 ID
  MotorBuilder mit(MotorBuilder::Mit(5, 0x21));
  MotorBuilder position_velocity(MotorBuilder::PositionVelocity(5, 0x21));

  EXPECT_EQ(mit.Motor().GetTxFrameId(), 0x005u);
  EXPECT_EQ(position_velocity.Motor().GetTxFrameId(), 0x105u);
  EXPECT_EQ(mit.Motor().GetFeedbackId(), position_velocity.Motor().GetFeedbackId());
}

TEST_F(DMMotorConstruction, EveryModeDeclaresTheFixedEightByteFrame)
{
  // 三种模式的控制帧都是 8 字节定长。一拖四每台只占 2 字节，不声明的话挂一台电机
  // 的帧会以 DLC=2 发出去，板卡不认。
  MotorBuilder mit(MotorBuilder::Mit());
  MotorBuilder one_to_four(MotorBuilder::OneToFour(1));
  MotorBuilder position_velocity(MotorBuilder::PositionVelocity(1));

  EXPECT_EQ(mit.Motor().GetTxMinFrameLength(), 8u);
  EXPECT_EQ(one_to_four.Motor().GetTxMinFrameLength(), 8u);
  EXPECT_EQ(position_velocity.Motor().GetTxMinFrameLength(), 8u);
}

TEST_F(DMMotorConstruction, FeedbackFilterMatchesExactlyOneId)
{
  MotorBuilder mit(MotorBuilder::Mit(1, 0x11));
  MotorBuilder one_to_four(MotorBuilder::OneToFour(2));

  const auto mit_filter = mit.Motor().GetRxFilter();
  ASSERT_TRUE(mit_filter.has_value());
  EXPECT_EQ(mit_filter->mode, LibXR::CAN::FilterMode::ID_RANGE);
  EXPECT_EQ(mit_filter->start_id_mask, 0x11u);
  EXPECT_EQ(mit_filter->end_id_mask, 0x11u);
  EXPECT_EQ(mit_filter->type, LibXR::CAN::Type::STANDARD);

  const auto one_to_four_filter = one_to_four.Motor().GetRxFilter();
  ASSERT_TRUE(one_to_four_filter.has_value());
  EXPECT_EQ(one_to_four_filter->start_id_mask, 0x302u);
  EXPECT_EQ(one_to_four_filter->end_id_mask, 0x302u);
}

TEST_F(DMMotorConstruction, CommandSlotStartsEmpty)
{
  MotorBuilder motor(MotorBuilder::Mit());

  // 从未写入的槽不该被 CanManager 当成有效命令
  EXPECT_TRUE(motor.Slot().empty());
  EXPECT_FALSE(motor.Motor().IsFeedbackReceived());
  EXPECT_FALSE(motor.Motor().IsModeFramePending());
  EXPECT_FALSE(motor.Motor().IsEnableRequested());
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 0u);
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
}

TEST_F(DMMotorConstruction, TimeoutIsForwardedToTheTxSpec)
{
  MotorBuilder::Options options = MotorBuilder::Mit();
  options.timeout_ms = 250u;
  MotorBuilder motor(options);

  EXPECT_EQ(motor.Motor().GetTxTimeoutMs(), 250u);
}

TEST_F(DMMotorConstruction, ModelSpecsCarryDistinctTorqueConstants)
{
  const auto& j4310 = DMMotor::GetModelSpec(DMMotor::MotorType::DM_J4310_2EC);
  const auto& j10010l = DMMotor::GetModelSpec(DMMotor::MotorType::DM_J10010L_2EC);
  const auto& j4340 = DMMotor::GetModelSpec(DMMotor::MotorType::DM_J4340_2EC);
  const auto& j8009 = DMMotor::GetModelSpec(DMMotor::MotorType::DM_J8009_2EC);

  EXPECT_EQ(j4310.type, DMMotor::MotorType::DM_J4310_2EC);
  EXPECT_EQ(j10010l.type, DMMotor::MotorType::DM_J10010L_2EC);
  EXPECT_EQ(j4340.type, DMMotor::MotorType::DM_J4340_2EC);
  EXPECT_EQ(j8009.type, DMMotor::MotorType::DM_J8009_2EC);

  EXPECT_FLOAT_EQ(j4310.torque_per_amp, 0.714286f);
  EXPECT_FLOAT_EQ(j10010l.torque_per_amp, 0.0f);
  EXPECT_FLOAT_EQ(j4340.torque_per_amp, 3.0f);
  EXPECT_FLOAT_EQ(j8009.torque_per_amp, 1.0f);

  // Preserve the model table in the source baseline.
  EXPECT_FLOAT_EQ(j4310.stock_ratio, 10.0f);
  EXPECT_FLOAT_EQ(j8009.stock_ratio, 9.0f);
}

TEST_F(DMMotorConstruction, J10010LRejectsOneToFourMode)
{
  EXPECT_EXIT(
      {
        LibXR::Assert::RegisterFatalErrorCallback(LibXR::Assert::FatalCallback::Create(
            [](bool, void*, const char*, uint32_t) { std::_Exit(42); },
            static_cast<void*>(nullptr)));
        auto options = MotorBuilder::OneToFour(1);
        options.type = DMMotor::MotorType::DM_J10010L_2EC;
        MotorBuilder motor(options);
      },
      ::testing::ExitedWithCode(42), "");
}

TEST_F(DMMotorConstruction, J10010LNativeModesDoNotNeedTorquePerAmp)
{
  auto mit_options = MotorBuilder::Mit(1);
  mit_options.type = DMMotor::MotorType::DM_J10010L_2EC;
  MotorBuilder mit(mit_options);
  EXPECT_EQ(mit.Motor().SetMITCommand(0, 0, 0, 0, 1), LibXR::ErrorCode::OK);
  auto pv_options = MotorBuilder::PositionVelocity(2);
  pv_options.type = DMMotor::MotorType::DM_J10010L_2EC;
  MotorBuilder pv(pv_options);
  EXPECT_EQ(pv.Motor().SetPositionVelocity(0, 0), LibXR::ErrorCode::OK);
  EXPECT_FLOAT_EQ(DMMotor::GetModelSpec(DMMotor::MotorType::DM_J10010L_2EC).torque_per_amp, 0);
}

TEST_F(DMMotorConstruction, DecodeStatusKnowsTheManualCodes)
{
  EXPECT_EQ(DMMotor::DecodeStatus(0x0), DMMotor::Status::DISABLED);
  EXPECT_EQ(DMMotor::DecodeStatus(0x1), DMMotor::Status::ENABLED);
  EXPECT_EQ(DMMotor::DecodeStatus(0x3), DMMotor::Status::OUTPUT_CALIBRATION_ANOMALY);
  EXPECT_EQ(DMMotor::DecodeStatus(0x4), DMMotor::Status::SENSOR_OUTPUT_ANOMALY);
  EXPECT_EQ(DMMotor::DecodeStatus(0x8), DMMotor::Status::OVERVOLTAGE);
  EXPECT_EQ(DMMotor::DecodeStatus(0x9), DMMotor::Status::UNDERVOLTAGE);
  EXPECT_EQ(DMMotor::DecodeStatus(0xA), DMMotor::Status::OVERCURRENT);
  EXPECT_EQ(DMMotor::DecodeStatus(0xB), DMMotor::Status::MOS_OVERTEMPERATURE);
  EXPECT_EQ(DMMotor::DecodeStatus(0xC), DMMotor::Status::COIL_OVERTEMPERATURE);
  EXPECT_EQ(DMMotor::DecodeStatus(0xD), DMMotor::Status::COMMUNICATION_LOST);
  EXPECT_EQ(DMMotor::DecodeStatus(0xE), DMMotor::Status::OVERLOAD);
}

TEST_F(DMMotorConstruction, DecodeStatusMapsUndefinedCodesToUnknown)
{
  // Baseline defines 0x3 and 0x4; the remaining gaps stay UNKNOWN.
  for (uint8_t raw : {0x2, 0x5, 0x6, 0x7})
  {
    EXPECT_EQ(DMMotor::DecodeStatus(raw), DMMotor::Status::UNKNOWN) << "raw=" << int(raw);
  }
  EXPECT_EQ(DMMotor::DecodeStatus(0xF), DMMotor::Status::UNKNOWN);
  EXPECT_EQ(DMMotor::DecodeStatus(0xFF), DMMotor::Status::UNKNOWN);
}

}  // namespace
