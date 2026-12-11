// 使能/失能/清错这类一次性模式帧，以及命令 topic 的分发
// One-shot mode frames (enable/disable/clear error) and command topic dispatch

#include <gtest/gtest.h>

#include <vector>

#include "support/dm_motor_fixture.hpp"

namespace
{

using TestSupport::DMMotorTest;
using TestSupport::Frame;
using TestSupport::MotorBuilder;
using TestSupport::PublishTo;

using Bytes = std::vector<unsigned>;
using DMMotorMode = DMMotorTest;

/// 模式帧至少占住命令槽这么久 / How long a mode frame holds the command slot
///
/// 实现里取的是命令超时（`GetTxTimeoutMs()`），这里与夹具的默认 `timeout_ms` 一致。
constexpr uint32_t HOLD_MS = 100u;

/// 组一帧 MIT 反馈，状态码放在首字节高 4 位 / One MIT feedback frame with the given status
std::array<std::byte, 8> MitFeedback(uint8_t motor_id, uint8_t status_code)
{
  const auto header = static_cast<unsigned>((status_code << 4) | (motor_id & 0x0F));
  return Frame(header, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 30);
}

const Bytes ENABLE_FRAME{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
const Bytes DISABLE_FRAME{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
const Bytes CLEAR_ERROR_FRAME{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};

// ---- 模式帧字节 / Mode frame bytes ----

TEST_F(DMMotorMode, EnableWritesTheEnableFrame)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), ENABLE_FRAME);
  EXPECT_TRUE(motor.Motor().IsEnableRequested());
  EXPECT_TRUE(motor.Motor().IsModeFramePending());
}

TEST_F(DMMotorMode, DisableWritesTheDisableFrame)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);
  ASSERT_EQ(motor.Motor().Disable(), LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), DISABLE_FRAME);
  EXPECT_FALSE(motor.Motor().IsEnableRequested());
}

TEST_F(DMMotorMode, ClearErrorWritesTheClearFrameWithoutTouchingTheEnableWish)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);
  TestClock::Advance(HOLD_MS + 1u);  // 先让使能帧让出命令槽
  ASSERT_EQ(motor.Motor().ClearError(), LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), CLEAR_ERROR_FRAME);
  // 清错不改变"想不想使能"这件事
  EXPECT_TRUE(motor.Motor().IsEnableRequested());
}

TEST_F(DMMotorMode, ModeFramesUseNativeProtocolsOnly)
{
  MotorBuilder one_to_four(MotorBuilder::OneToFour(1));
  auto& current = one_to_four.Motor();
  EXPECT_EQ(current.Enable(), LibXR::ErrorCode::NOT_SUPPORT);
  EXPECT_EQ(current.Disable(), LibXR::ErrorCode::NOT_SUPPORT);
  EXPECT_EQ(current.ClearError(), LibXR::ErrorCode::NOT_SUPPORT);
  EXPECT_EQ(current.GetInvalidCommandCount(), 3u);
  EXPECT_FALSE(current.IsModeFramePending());
  EXPECT_TRUE(one_to_four.Slot().empty());

  MotorBuilder position_velocity(MotorBuilder::PositionVelocity(1));
  auto& native = position_velocity.Motor();
  EXPECT_EQ(native.Enable(), LibXR::ErrorCode::OK);
  EXPECT_EQ(position_velocity.Slot(), ENABLE_FRAME);
  EXPECT_TRUE(native.IsModeFramePending());
  EXPECT_EQ(native.Disable(), LibXR::ErrorCode::OK);
  EXPECT_EQ(position_velocity.Slot(), DISABLE_FRAME);
  EXPECT_EQ(native.ClearError(), LibXR::ErrorCode::BUSY);
  TestClock::Advance(HOLD_MS + 1u);
  EXPECT_EQ(native.ClearError(), LibXR::ErrorCode::OK);
  EXPECT_EQ(position_velocity.Slot(), CLEAR_ERROR_FRAME);
  EXPECT_EQ(native.GetInvalidCommandCount(), 0u);
}

// ---- 闩锁与让位 / The latch and yielding the slot ----

TEST_F(DMMotorMode, ControlCommandsWaitWhileTheModeFrameIsPending)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);

  // 命令槽是周期性的，控制命令一写就会顶掉还没发出去的模式帧
  EXPECT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::BUSY);
  EXPECT_EQ(motor.Motor().SetTorque(1.0f), LibXR::ErrorCode::BUSY);
  EXPECT_EQ(motor.Slot(), ENABLE_FRAME);
  // 让位不是调用方的错，不计入无效命令
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 0u);
}

TEST_F(DMMotorMode, AnotherModeFrameIsRejectedWhileOneIsPending)
{
  // 命令槽只有一格，再写一帧模式报文会把还没发出去的那帧整帧覆盖掉。这里要求它
  // 被拒而不是静默丢失，否则"清错紧跟使能"之类的调用序列会丢掉前一帧。
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().ClearError(), LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::BUSY);
  EXPECT_EQ(motor.Slot(), CLEAR_ERROR_FRAME);
  // 被拒的使能不算数，"想不想使能"这件事也不该被改掉
  EXPECT_FALSE(motor.Motor().IsEnableRequested());
  // 让位不是调用方的错，不计入无效命令
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 0u);

  // 前一帧让位之后重试即可
  TestClock::Advance(HOLD_MS + 1u);
  EXPECT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), ENABLE_FRAME);
  EXPECT_TRUE(motor.Motor().IsEnableRequested());
}

TEST_F(DMMotorMode, DisableIsNeverBlockedByAPendingModeFrame)
{
  // 停机不能被任何东西挡住，而"覆盖掉一帧待发的使能、改成失能"正是想要的结果
  MotorBuilder motor(MotorBuilder::Mit(1));

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);
  ASSERT_TRUE(motor.Motor().IsModeFramePending());

  ASSERT_EQ(motor.Motor().Disable(), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), DISABLE_FRAME);
  EXPECT_FALSE(motor.Motor().IsEnableRequested());

  // 闩锁也换成了失能：等的是"已失能"而不是"已使能"
  motor.Inject(MitFeedback(1, 0x1));
  EXPECT_TRUE(motor.Motor().IsModeFramePending());
  motor.Inject(MitFeedback(1, 0x0));
  EXPECT_FALSE(motor.Motor().IsModeFramePending());
}

TEST_F(DMMotorMode, StopIsNeverBlockedByAPendingModeFrame)
{
  // MIT 模式下 Stop() 就是失能，同样不该被待发的模式帧挡住
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);

  ASSERT_EQ(motor.Motor().Stop(), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), DISABLE_FRAME);
  EXPECT_FALSE(motor.Motor().IsEnableRequested());
}

TEST_F(DMMotorMode, TheHoldWindowFollowsTheCommandTimeout)
{
  // 保持窗口取命令超时：过了这个点槽里的模式帧已经算过期，CanManager 本来就不会
  // 再发它，继续占着槽只是白挡控制命令
  MotorBuilder::Options options = MotorBuilder::Mit();
  options.timeout_ms = 40u;
  MotorBuilder motor(options);

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);

  TestClock::Advance(40u);
  EXPECT_TRUE(motor.Motor().IsModeFramePending());

  TestClock::Advance(1u);
  EXPECT_FALSE(motor.Motor().IsModeFramePending());
}

TEST_F(DMMotorMode, TheModeFrameReleasesTheSlotAfterTheHoldWindow)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);

  // 边界上仍然占着槽
  TestClock::Advance(HOLD_MS);
  EXPECT_TRUE(motor.Motor().IsModeFramePending());
  EXPECT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::BUSY);

  // 再过一毫秒放行：等不到反馈也不能永远不让控制命令下发
  TestClock::Advance(1u);
  EXPECT_FALSE(motor.Motor().IsModeFramePending());
  EXPECT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x00, 0x07, 0xFF}));
}

TEST_F(DMMotorMode, FeedbackConfirmationReleasesTheSlotEarly)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);
  ASSERT_TRUE(motor.Motor().IsModeFramePending());

  // 电机报"已使能"，闩锁立刻打开，不用等满保持窗口
  motor.Inject(MitFeedback(1, 0x1));

  EXPECT_FALSE(motor.Motor().IsModeFramePending());
  EXPECT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::OK);
}

TEST_F(DMMotorMode, TheEnableLatchIgnoresAnUnrelatedStatus)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);

  // 仍然是失能，说明这一帧还没生效
  motor.Inject(MitFeedback(1, 0x0));
  EXPECT_TRUE(motor.Motor().IsModeFramePending());

  motor.Inject(MitFeedback(1, 0x1));
  EXPECT_FALSE(motor.Motor().IsModeFramePending());
}

TEST_F(DMMotorMode, TheDisableLatchWaitsForADisabledStatus)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  ASSERT_EQ(motor.Motor().Disable(), LibXR::ErrorCode::OK);

  motor.Inject(MitFeedback(1, 0x1));
  EXPECT_TRUE(motor.Motor().IsModeFramePending());

  motor.Inject(MitFeedback(1, 0x0));
  EXPECT_FALSE(motor.Motor().IsModeFramePending());
}

TEST_F(DMMotorMode, TheClearErrorLatchAcceptsEitherHealthyStatus)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  ASSERT_EQ(motor.Motor().ClearError(), LibXR::ErrorCode::OK);

  // 还在报超压，错误没清掉
  motor.Inject(MitFeedback(1, 0x8));
  EXPECT_TRUE(motor.Motor().IsModeFramePending());

  // 回到失能即视为清错成功
  motor.Inject(MitFeedback(1, 0x0));
  EXPECT_FALSE(motor.Motor().IsModeFramePending());
}

// ---- 命令 topic / Command topic ----

TEST_F(DMMotorMode, CommandTopicCarriesTheModeKinds)
{
  MotorBuilder motor(MotorBuilder::Mit());

  DMMotor::ControlCommand command{};
  command.kind = DMMotor::CommandKind::ENABLE;
  PublishTo(motor.CommandName(), command);
  EXPECT_EQ(motor.Slot(), ENABLE_FRAME);
  EXPECT_TRUE(motor.Motor().IsEnableRequested());

  TestClock::Advance(HOLD_MS + 1u);
  command.kind = DMMotor::CommandKind::CLEAR_ERROR;
  PublishTo(motor.CommandName(), command);
  EXPECT_EQ(motor.Slot(), CLEAR_ERROR_FRAME);

  TestClock::Advance(HOLD_MS + 1u);
  command.kind = DMMotor::CommandKind::DISABLE;
  PublishTo(motor.CommandName(), command);
  EXPECT_EQ(motor.Slot(), DISABLE_FRAME);
  EXPECT_FALSE(motor.Motor().IsEnableRequested());
}

TEST_F(DMMotorMode, CommandTopicDrivesTheMitControlPath)
{
  MotorBuilder published(MotorBuilder::Mit(1));
  MotorBuilder called(MotorBuilder::Mit(2));

  DMMotor::ControlCommand command{};
  command.kind = DMMotor::CommandKind::CONTROL;
  command.position_rad = 1.0f;
  command.velocity_rad_per_sec = 2.0f;
  command.kp = 30.0f;
  command.kd = 1.0f;
  command.torque_nm = 0.5f;
  PublishTo(published.CommandName(), command);

  ASSERT_EQ(called.Motor().SetMITCommand(1.0f, 2.0f, 30.0f, 1.0f, 0.5f),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(published.Slot(), called.Slot());
  EXPECT_FALSE(published.Slot().empty());
}

TEST_F(DMMotorMode, CommandTopicDrivesTheOneToFourTorquePath)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  DMMotor::ControlCommand command{};
  command.torque_nm = 0.714286f;  // Stock J4310 ratio 10: 1 A.
  PublishTo(motor.CommandName(), command);

  EXPECT_EQ(motor.Slot(), Bytes({0x1F, 0x03}));
}

TEST_F(DMMotorMode, CommandTopicDrivesThePositionVelocityPath)
{
  MotorBuilder motor(MotorBuilder::PositionVelocity(3));

  DMMotor::ControlCommand command{};
  command.position_rad = 1.0f;
  command.velocity_rad_per_sec = 2.0f;
  command.torque_nm = 5.0f;  // Ignored in position-velocity mode.
  PublishTo(motor.CommandName(), command);

  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x40}));
}

}  // namespace
