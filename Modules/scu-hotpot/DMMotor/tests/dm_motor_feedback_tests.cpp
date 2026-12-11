// 三种模式的反馈解码与诊断上报 / Feedback decoding of the three modes and diagnostics

#include <gtest/gtest.h>

#include <numbers>

#include "support/dm_motor_fixture.hpp"

namespace
{

using TestSupport::Decompress;
using TestSupport::DMMotorTest;
using TestSupport::Frame;
using TestSupport::MotorBuilder;

using DMMotorFeedback = DMMotorTest;

constexpr float P_MAX = 12.5f;
constexpr float V_MAX = 30.0f;
constexpr float T_MAX = 10.0f;
constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0f;
constexpr float COUNT_TO_RAD = 2.0f * std::numbers::pi_v<float> / 8192.0f;

// ---- MIT 反馈 / MIT feedback ----

TEST_F(DMMotorFeedback, MitFrameIsDecodedAndPublished)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  // 首字节 = 状态<<4 | 电机 ID；位置 0x8000、速度 0x800、力矩 0xFFF
  motor.Inject(Frame(0x11, 0x80, 0x00, 0x80, 0x0F, 0xFF, 30, 40));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  const auto& feedback = motor.Spy().Last();
  EXPECT_NEAR(feedback.position_rad, Decompress(0x8000, -P_MAX, P_MAX, 16), 1e-4f);
  EXPECT_NEAR(feedback.velocity_rad_per_sec, Decompress(0x800, -V_MAX, V_MAX, 12), 1e-3f);
  EXPECT_NEAR(feedback.torque_nm, T_MAX, 1e-4f);
  EXPECT_EQ(int(feedback.mos_temperature_c), 30);
  EXPECT_EQ(int(feedback.rotor_temperature_c), 40);
  EXPECT_EQ(feedback.status, DMMotor::Status::ENABLED);
  EXPECT_EQ(feedback.control_mode, DMMotor::ControlMode::MIT);
  EXPECT_TRUE(feedback.enabled);
  EXPECT_TRUE(feedback.status_valid);
  EXPECT_TRUE(feedback.mos_temperature_valid);
  EXPECT_TRUE(feedback.rotor_temperature_valid);
  EXPECT_TRUE(motor.Motor().IsFeedbackReceived());
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
}

TEST_F(DMMotorFeedback, MitFieldsAreReadFromTheirOwnBits)
{
  // 12 34 56 78 9A -> 位置 0x1234、速度 0x567、力矩 0x89A，温度 0xBC/0xDE
  MotorBuilder motor(MotorBuilder::Mit(1));

  motor.Inject(Frame(0x11, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  const auto& feedback = motor.Spy().Last();
  EXPECT_NEAR(feedback.position_rad, Decompress(0x1234, -P_MAX, P_MAX, 16), 1e-4f);
  EXPECT_NEAR(feedback.velocity_rad_per_sec, Decompress(0x567, -V_MAX, V_MAX, 12), 1e-3f);
  EXPECT_NEAR(feedback.torque_nm, Decompress(0x89A, -T_MAX, T_MAX, 12), 1e-3f);
  EXPECT_EQ(int(feedback.mos_temperature_c), 0xBC);
  EXPECT_EQ(int(feedback.rotor_temperature_c), 0xDE);
}

TEST_F(DMMotorFeedback, MitPositionIsRelativeToTheDeclaredInitialAngle)
{
  MotorBuilder::Options options = MotorBuilder::Mit(1);
  options.init_pos_degree = 90.0f;
  MotorBuilder motor(options);

  motor.Inject(Frame(0x11, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_NEAR(motor.Spy().Last().position_rad,
              Decompress(0x8000, -P_MAX, P_MAX, 16) + 90.0f * DEG_TO_RAD, 1e-4f);
}

TEST_F(DMMotorFeedback, MitFeedbackHonoursTheGearRatio)
{
  MotorBuilder::Options geared = MotorBuilder::Mit(1);
  geared.actual_total_ratio = 20.0f;
  MotorBuilder direct(MotorBuilder::Mit(1));
  MotorBuilder motor(geared);

  const auto frame = Frame(0x11, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE);
  direct.Inject(frame);
  motor.Inject(frame);

  ASSERT_EQ(direct.Spy().Count(), 1u);
  ASSERT_EQ(motor.Spy().Count(), 1u);
  // 输出轴走的角度和转速是电机侧的一半，力矩是两倍
  EXPECT_NEAR(motor.Spy().Last().position_rad, direct.Spy().Last().position_rad / 2.0f,
              1e-4f);
  EXPECT_NEAR(motor.Spy().Last().velocity_rad_per_sec,
              direct.Spy().Last().velocity_rad_per_sec / 2.0f, 1e-4f);
  EXPECT_NEAR(motor.Spy().Last().torque_nm, direct.Spy().Last().torque_nm * 2.0f, 1e-4f);
}

TEST_F(DMMotorFeedback, MitStatusOutsideTheTableBecomesUnknown)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  // 状态码 0x2 手册未定义
  motor.Inject(Frame(0x21, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_EQ(motor.Spy().Last().status, DMMotor::Status::UNKNOWN);
  EXPECT_FALSE(motor.Spy().Last().enabled);
}

TEST_F(DMMotorFeedback, MitFrameOfAnotherMotorOnTheSameIdIsIgnored)
{
  // 多台电机可以共用同一个主机反馈标识，低 4 位才是电机 ID
  MotorBuilder motor(MotorBuilder::Mit(1));

  motor.Inject(Frame(0x12, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));

  EXPECT_EQ(motor.Spy().Count(), 0u);
  EXPECT_FALSE(motor.Motor().IsFeedbackReceived());
  // 这不是坏帧，只是别人的帧
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
}

TEST_F(DMMotorFeedback, FrameOnAnotherCanIdIsIgnoredWithoutCounting)
{
  MotorBuilder motor(MotorBuilder::Mit(1, 0x11));

  const auto frame = Frame(0x11, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25);
  motor.Motor().OnRxFrame(0x12u, LibXR::CAN::Type::STANDARD, frame.data(), frame.size());

  EXPECT_EQ(motor.Spy().Count(), 0u);
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
}

TEST_F(DMMotorFeedback, ShortFrameIsCountedAndDropped)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  const auto seven = Frame(0x11, 0x80, 0x00, 0x80, 0x00, 0x00, 25);
  motor.Inject(seven.data(), seven.size());
  motor.Inject(seven.data(), 0u);

  EXPECT_EQ(motor.Spy().Count(), 0u);
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 2u);

  // 坏帧不影响后续正常帧
  motor.Inject(Frame(0x11, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));
  EXPECT_EQ(motor.Spy().Count(), 1u);
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 2u);
}

TEST_F(DMMotorFeedback, LongerFrameKeepsOnlyTheFirstEightBytes)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  motor.Inject(Frame(0x11, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xAA, 0xBB));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_EQ(int(motor.Spy().Last().rotor_temperature_c), 0xDE);
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
}

// ---- 一拖四反馈 / 1-to-4 feedback ----

TEST_F(DMMotorFeedback, OneToFourPublishesOutputAxisRadiansPerSecond)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  // Position 1000, velocity 6000 raw = 60 RPM, current 100 raw counts, temperature 35, no error.
  motor.Inject(Frame(0x03, 0xE8, 0x17, 0x70, 0x00, 0x64, 35, 0x00));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  const auto& feedback = motor.Spy().Last();
  // Absolute position and output-shaft velocity use rad and rad/s.
  EXPECT_NEAR(feedback.position_rad, 1000.0f * COUNT_TO_RAD, 1e-6f);
  EXPECT_NEAR(feedback.velocity_rad_per_sec, 2.0f * std::numbers::pi_v<float>, 1e-4f);
  EXPECT_NEAR(feedback.torque_nm, 100.0f * (20.5f / 16384.0f) * 0.714286f, 1e-4f);
  EXPECT_EQ(int(feedback.mos_temperature_c), 35);
  EXPECT_EQ(feedback.status, DMMotor::Status::ENABLED);
  EXPECT_EQ(feedback.control_mode, DMMotor::ControlMode::ONE_TO_FOUR);
  EXPECT_TRUE(feedback.enabled);
  EXPECT_TRUE(feedback.status_valid);
  EXPECT_TRUE(feedback.mos_temperature_valid);
  EXPECT_FALSE(feedback.rotor_temperature_valid);
}

TEST_F(DMMotorFeedback, OneToFourNegativeVelocityIsSignExtended)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  // Signed -6000 raw = -60 RPM and -100 raw current counts.
  motor.Inject(Frame(0x00, 0x00, 0xE8, 0x90, 0xFF, 0x9C, 20, 0x00));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_NEAR(motor.Spy().Last().velocity_rad_per_sec, -2.0f * std::numbers::pi_v<float>, 1e-4f);
  EXPECT_NEAR(motor.Spy().Last().torque_nm, -100.0f * (20.5f / 16384.0f) * 0.714286f, 1e-4f);
}

TEST_F(DMMotorFeedback, OneToFourVelocityIncludesExternalReduction)
{
  auto options = MotorBuilder::OneToFour(1);
  options.actual_total_ratio = 20.0f;  // J4310 stock ratio 10, additional ratio 2.
  MotorBuilder motor(options);
  motor.Inject(Frame(0, 0, 0xE8, 0x90, 0, 0, 20, 0));
  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_NEAR(motor.Spy().Last().velocity_rad_per_sec, -std::numbers::pi_v<float>, 1e-4f);
}

TEST_F(DMMotorFeedback, OneToFourForwardWrapAccumulatesARevolution)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  motor.Inject(Frame(0x1F, 0xA4, 0x00, 0x00, 0x00, 0x00, 20, 0x00));  // 8100
  motor.Inject(Frame(0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 20, 0x00));  // 100

  ASSERT_EQ(motor.Spy().Count(), 2u);
  // Forward wrap: the unwrapped absolute position is 8192 + 100.
  EXPECT_NEAR(motor.Spy().Last().position_rad, 8292.0f * COUNT_TO_RAD, 1e-5f);
}

TEST_F(DMMotorFeedback, OneToFourBackwardWrapSubtractsARevolution)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  motor.Inject(Frame(0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 20, 0x00));  // 100
  motor.Inject(Frame(0x1F, 0xA4, 0x00, 0x00, 0x00, 0x00, 20, 0x00));  // 8100

  ASSERT_EQ(motor.Spy().Count(), 2u);
  EXPECT_NEAR(motor.Spy().Last().position_rad, -92.0f * COUNT_TO_RAD, 1e-5f);
}

TEST_F(DMMotorFeedback, OneToFourKeepsAccumulatingAcrossManyRevolutions)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  const unsigned steps[][2] = {{0x00, 0x00},  // 0，原点
                               {0x0F, 0xA0},  // 4000
                               {0x1F, 0x40},  // 8000
                               {0x00, 0x64},  // 100  -> 第 1 圈
                               {0x0F, 0xA0},  // 4000
                               {0x1F, 0x40},  // 8000
                               {0x00, 0xC8}};  // 200 -> 第 2 圈
  for (const auto& step : steps)
  {
    motor.Inject(Frame(step[0], step[1], 0x00, 0x00, 0x00, 0x00, 20, 0x00));
  }

  ASSERT_EQ(motor.Spy().Count(), 7u);
  // 2 * 8192 + 200 线
  EXPECT_NEAR(motor.Spy().Last().position_rad,
              static_cast<float>(2 * 8192 + 200) * COUNT_TO_RAD, 1e-4f);
}

TEST_F(DMMotorFeedback, OneToFourErrorCodeIsDecodedAsStatus)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  motor.Inject(Frame(0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 20, 0x08));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_EQ(motor.Spy().Last().status, DMMotor::Status::OVERVOLTAGE);
  EXPECT_FALSE(motor.Spy().Last().enabled);
}

// ---- 位置速度反馈 / Position-velocity feedback ----

TEST_F(DMMotorFeedback, PositionVelocityFeedbackUsesTheNativeFrame)
{
  // 位置速度与 MIT 是同一套原生协议，反馈帧格式相同：D[0] = CAN ID | 错误码 << 4
  MotorBuilder motor(MotorBuilder::PositionVelocity(3, 0x11));

  motor.Inject(Frame(0x13, 0x80, 0x00, 0x80, 0x0F, 0xFF, 30, 40));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  const auto& feedback = motor.Spy().Last();
  EXPECT_NEAR(feedback.position_rad, Decompress(0x8000, -P_MAX, P_MAX, 16), 1e-4f);
  EXPECT_NEAR(feedback.velocity_rad_per_sec, Decompress(0x800, -V_MAX, V_MAX, 12), 1e-3f);
  EXPECT_NEAR(feedback.torque_nm, T_MAX, 1e-4f);
  EXPECT_EQ(int(feedback.mos_temperature_c), 30);
  EXPECT_EQ(int(feedback.rotor_temperature_c), 40);
  EXPECT_EQ(feedback.status, DMMotor::Status::ENABLED);
  EXPECT_EQ(feedback.control_mode, DMMotor::ControlMode::POSITION_VELOCITY);
  EXPECT_TRUE(feedback.enabled);
  EXPECT_TRUE(feedback.status_valid);
  EXPECT_TRUE(feedback.mos_temperature_valid);
  EXPECT_TRUE(feedback.rotor_temperature_valid);
}

TEST_F(DMMotorFeedback, PositionVelocityAndMitDecodeTheSameFrameIdentically)
{
  // 两条命令通道的差别只在发送方向，同一帧反馈必须解出同一组物理量
  MotorBuilder mit(MotorBuilder::Mit(3, 0x11));
  MotorBuilder position_velocity(MotorBuilder::PositionVelocity(3, 0x11));

  const auto frame = Frame(0x13, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE);
  mit.Inject(frame);
  position_velocity.Inject(frame);

  ASSERT_EQ(mit.Spy().Count(), 1u);
  ASSERT_EQ(position_velocity.Spy().Count(), 1u);
  EXPECT_FLOAT_EQ(position_velocity.Spy().Last().position_rad,
                  mit.Spy().Last().position_rad);
  EXPECT_FLOAT_EQ(position_velocity.Spy().Last().velocity_rad_per_sec,
                  mit.Spy().Last().velocity_rad_per_sec);
  EXPECT_FLOAT_EQ(position_velocity.Spy().Last().torque_nm, mit.Spy().Last().torque_nm);
  EXPECT_EQ(position_velocity.Spy().Last().status, mit.Spy().Last().status);
}

TEST_F(DMMotorFeedback, PositionVelocityFrameOfAnotherMotorOnTheSameIdIsIgnored)
{
  // 主机 ID 可以共用，首字节低 4 位不是本机 CAN ID 的帧静默放过，不计坏帧
  MotorBuilder motor(MotorBuilder::PositionVelocity(3, 0x11));

  motor.Inject(Frame(0x14, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));

  EXPECT_EQ(motor.Spy().Count(), 0u);
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
  EXPECT_FALSE(motor.Motor().IsFeedbackReceived());
}

TEST_F(DMMotorFeedback, PositionVelocityFeedbackHonoursTheGearRatio)
{
  MotorBuilder::Options geared = MotorBuilder::PositionVelocity(3, 0x11);
  geared.actual_total_ratio = 20.0f;
  geared.init_pos_degree = 10.0f;
  MotorBuilder motor(geared);

  motor.Inject(Frame(0x13, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  // 输出轴走的角度是电机侧的一半，再叠加声明的初始角；力矩是两倍
  EXPECT_NEAR(motor.Spy().Last().position_rad,
              Decompress(0x1234, -P_MAX, P_MAX, 16) / 2.0f + 10.0f * DEG_TO_RAD, 1e-4f);
  EXPECT_NEAR(motor.Spy().Last().velocity_rad_per_sec,
              Decompress(0x567, -V_MAX, V_MAX, 12) / 2.0f, 1e-3f);
  EXPECT_NEAR(motor.Spy().Last().torque_nm,
              Decompress(0x89A, -T_MAX, T_MAX, 12) * 2.0f, 1e-3f);
}

// ---- 诊断上报 / Diagnostics ----

TEST_F(DMMotorFeedback, MonitorReportsMissingFeedbackThenRecovery)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  // 刚上电还在容忍窗口内
  motor.Motor().OnMonitor();

  // 超过 500ms 仍未收到任何反馈
  TestClock::Advance(600u);
  motor.Motor().OnMonitor();
  EXPECT_FALSE(motor.Motor().IsFeedbackReceived());

  motor.Inject(Frame(0x11, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));
  motor.Motor().OnMonitor();
  EXPECT_TRUE(motor.Motor().IsFeedbackReceived());

  // 反馈中断后恢复
  TestClock::Advance(600u);
  motor.Motor().OnMonitor();
  motor.Inject(Frame(0x11, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));
  motor.Motor().OnMonitor();

  EXPECT_EQ(motor.Spy().Count(), 2u);
}

TEST_F(DMMotorFeedback, MonitorReportsRejectedCommandsAndBadFrames)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  EXPECT_EQ(motor.Motor().SetRawCurrent(1), LibXR::ErrorCode::NOT_SUPPORT);
  const auto seven = Frame(0x11, 0x80, 0x00, 0x80, 0x00, 0x00, 25);
  motor.Inject(seven.data(), seven.size());

  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 1u);
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 1u);

  // 上报只发生在计数变化时，重复调用不该出问题
  motor.Motor().OnMonitor();
  motor.Motor().OnMonitor();
}

TEST_F(DMMotorFeedback, MonitorNoticesTheEnableStateDisagreeing)
{
  MotorBuilder motor(MotorBuilder::Mit(1));

  ASSERT_EQ(motor.Motor().Enable(), LibXR::ErrorCode::OK);
  ASSERT_TRUE(motor.Motor().IsEnableRequested());

  // 电机仍报失能：想要的和实际的不一致
  motor.Inject(Frame(0x01, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));
  motor.Motor().OnMonitor();
  motor.Motor().OnMonitor();

  // 使能生效后恢复一致
  motor.Inject(Frame(0x11, 0x80, 0x00, 0x80, 0x00, 0x00, 25, 25));
  motor.Motor().OnMonitor();

  EXPECT_EQ(motor.Spy().Count(), 2u);
  EXPECT_TRUE(motor.Spy().Last().enabled);
}

TEST_F(DMMotorFeedback, MonitorWorksInEveryMode)
{
  MotorBuilder one_to_four(MotorBuilder::OneToFour(1));
  MotorBuilder position_velocity(MotorBuilder::PositionVelocity(1));

  one_to_four.Inject(Frame(0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 20, 0x00));
  // 位置速度走原生帧，首字节低 4 位得是本机 CAN ID
  position_velocity.Inject(Frame(0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00));

  one_to_four.Motor().OnMonitor();
  position_velocity.Motor().OnMonitor();

  EXPECT_EQ(one_to_four.Spy().Count(), 1u);
  EXPECT_EQ(position_velocity.Spy().Count(), 1u);
}

}  // namespace
