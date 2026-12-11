// 反馈解码、圈数展开与坏帧统计 / Feedback decoding, revolution unwrapping and bad frames

#include <gtest/gtest.h>

#include <numbers>

#include "DJIMotor.hpp"
#include "support/motor_test_support.hpp"
#include "support/test_clock.hpp"

namespace
{

using TestSupport::Frame;
using TestSupport::TopicSpy;
using TestSupport::UniqueTopicName;

constexpr float COUNT_TO_RAD = 2.0f * std::numbers::pi_v<float> / 8192.0f;
constexpr float RPM_TO_RAD_PER_SEC = 2.0f * std::numbers::pi_v<float> / 60.0f;

/// 一台电机加一个挂在它反馈话题上的探针 / One motor plus a spy on its feedback topic
class MotorUnderTest
{
 public:
  MotorUnderTest(uint16_t id, DJIMotor::MotorType type, float ratio = 1.0f,
                 float init_pos_degree = 0.0f)
      : feedback_name_(UniqueTopicName("/dji/fb")),
        spy_(feedback_name_),
        motor_(id, type, ratio, init_pos_degree, feedback_name_,
               UniqueTopicName("/dji/cmd"), 100u)
  {
  }

  DJIMotor& Motor() { return motor_; }
  TopicSpy<DJIMotor::SolvedFeedback>& Spy() { return spy_; }

  /// 按电机自己的反馈标识注入一帧 / Inject one frame on the motor's own feedback ID
  void Inject(const std::byte* data, std::size_t len)
  {
    motor_.OnRxFrame(motor_.GetFeedbackId(), LibXR::CAN::Type::STANDARD, data, len);
  }

  template <std::size_t N>
  void Inject(const std::array<std::byte, N>& frame)
  {
    Inject(frame.data(), frame.size());
  }

  /// 组一帧标准反馈 / Assemble one standard feedback frame
  static std::array<std::byte, 8> Feedback(uint16_t position, int16_t rpm, int16_t current,
                                           uint8_t temperature)
  {
    const auto raw_rpm = static_cast<uint16_t>(rpm);
    const auto raw_current = static_cast<uint16_t>(current);
    return Frame(position >> 8, position & 0xFF, raw_rpm >> 8, raw_rpm & 0xFF,
                 raw_current >> 8, raw_current & 0xFF, temperature, 0);
  }

 private:
  const char* feedback_name_;
  TopicSpy<DJIMotor::SolvedFeedback> spy_;
  DJIMotor motor_;
};

TEST(DJIMotorFeedback, FirstFrameIsDecodedAndPublished)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  ASSERT_TRUE(motor.Spy().Empty());
  motor.Inject(MotorUnderTest::Feedback(2048u, 1000, 500, 42u));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  const auto& feedback = motor.Spy().Last();
  // Preserve the baseline absolute encoder position plus configured offset.
  EXPECT_FLOAT_EQ(feedback.position_rad, 2048.0f * COUNT_TO_RAD);
  EXPECT_FLOAT_EQ(feedback.velocity_rad_per_sec, 1000.0f * RPM_TO_RAD_PER_SEC);
  EXPECT_FLOAT_EQ(feedback.torque_nm,
                  500.0f * (3.0f / 16384.0f) * 0.741f);
  EXPECT_EQ(feedback.temperature_c, 42u);
  EXPECT_TRUE(feedback.temperature_valid);
  EXPECT_TRUE(motor.Motor().IsFeedbackReceived());
}

TEST(DJIMotorFeedback, PositionIsRelativeToTheDeclaredInitialAngle)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020, 1.0f, 90.0f);

  motor.Inject(MotorUnderTest::Feedback(100u, 0, 0, 30u));
  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_FLOAT_EQ(motor.Spy().Last().position_rad, std::numbers::pi_v<float> / 2.0f + 100.0f * COUNT_TO_RAD);

  motor.Inject(MotorUnderTest::Feedback(1124u, 0, 0, 30u));  // +1024 counts
  ASSERT_EQ(motor.Spy().Count(), 2u);
  EXPECT_FLOAT_EQ(motor.Spy().Last().position_rad,
                  std::numbers::pi_v<float> / 2.0f + 1124.0f * COUNT_TO_RAD);
}

TEST(DJIMotorFeedback, NegativeValuesAreSignExtended)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  motor.Inject(MotorUnderTest::Feedback(0u, -1500, -800, 55u));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_FLOAT_EQ(motor.Spy().Last().velocity_rad_per_sec, -1500.0f * RPM_TO_RAD_PER_SEC);
  EXPECT_FLOAT_EQ(motor.Spy().Last().torque_nm, -800.0f * (3.0f / 16384.0f) * 0.741f);
}

TEST(DJIMotorFeedback, ForwardWrapAccumulatesARevolution)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  motor.Inject(MotorUnderTest::Feedback(8100u, 0, 0, 30u));   // 原点
  motor.Inject(MotorUnderTest::Feedback(100u, 0, 0, 30u));    // 正向跨过 0

  ASSERT_EQ(motor.Spy().Count(), 2u);
  // 8100 -> 100 是前进 8192-8100+100 = 192 counts，不是倒退 8000
  EXPECT_FLOAT_EQ(motor.Spy().Last().position_rad, 8292.0f * COUNT_TO_RAD);
}

TEST(DJIMotorFeedback, BackwardWrapSubtractsARevolution)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  motor.Inject(MotorUnderTest::Feedback(100u, 0, 0, 30u));
  motor.Inject(MotorUnderTest::Feedback(8100u, 0, 0, 30u));

  ASSERT_EQ(motor.Spy().Count(), 2u);
  EXPECT_FLOAT_EQ(motor.Spy().Last().position_rad, -92.0f * COUNT_TO_RAD);
}

TEST(DJIMotorFeedback, MultipleRevolutionsKeepAccumulating)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  motor.Inject(MotorUnderTest::Feedback(0u, 0, 0, 30u));
  for (unsigned revolution = 0; revolution < 3u; ++revolution)
  {
    motor.Inject(MotorUnderTest::Feedback(3000u, 0, 0, 30u));
    motor.Inject(MotorUnderTest::Feedback(6000u, 0, 0, 30u));
    motor.Inject(MotorUnderTest::Feedback(0u, 0, 0, 30u));
  }

  EXPECT_FLOAT_EQ(motor.Spy().Last().position_rad,
                  3.0f * 8192.0f * COUNT_TO_RAD);
}

TEST(DJIMotorFeedback, ExternalReductionScalesPositionAndVelocity)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020, 4.0f);

  motor.Inject(MotorUnderTest::Feedback(0u, 4000, 0, 30u));
  motor.Inject(MotorUnderTest::Feedback(4096u, 4000, 0, 30u));

  ASSERT_EQ(motor.Spy().Count(), 2u);
  // 输出轴走过的角度与转速都要除以总减速比
  EXPECT_FLOAT_EQ(motor.Spy().Last().position_rad, 4096.0f * COUNT_TO_RAD / 4.0f);
  EXPECT_FLOAT_EQ(motor.Spy().Last().velocity_rad_per_sec,
                  4000.0f * RPM_TO_RAD_PER_SEC / 4.0f);
}

TEST(DJIMotorFeedback, M2006ReportsNoValidTemperature)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::M2006);

  motor.Inject(MotorUnderTest::Feedback(0u, 0, 0, 77u));

  ASSERT_EQ(motor.Spy().Count(), 1u);
  // M2006 反馈帧里第 7 字节没有意义，标记为无效而不是谎报一个温度
  EXPECT_FALSE(motor.Spy().Last().temperature_valid);
}

TEST(DJIMotorFeedback, FrameOnAnotherIdIsIgnoredWithoutCounting)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  const auto frame = MotorUnderTest::Feedback(1000u, 0, 0, 30u);
  motor.Motor().OnRxFrame(motor.Motor().GetFeedbackId() + 1u, LibXR::CAN::Type::STANDARD,
                          frame.data(), frame.size());

  EXPECT_TRUE(motor.Spy().Empty());
  EXPECT_FALSE(motor.Motor().IsFeedbackReceived());
  // 不是发给自己的帧不算坏帧
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
}

TEST(DJIMotorFeedback, ShortFrameIsCountedAndDropped)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  const auto frame = MotorUnderTest::Feedback(1000u, 0, 0, 30u);
  motor.Inject(frame.data(), 7u);
  motor.Inject(frame.data(), 0u);

  EXPECT_TRUE(motor.Spy().Empty());
  EXPECT_FALSE(motor.Motor().IsFeedbackReceived());
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 2u);

  // 坏帧不该污染后续解码
  motor.Inject(frame);
  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 2u);
}

TEST(DJIMotorFeedback, LongerFrameIsAcceptedAndOnlyTheFirstEightBytesUsed)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  const auto frame = Frame(0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 60, 0, 0xAA, 0xBB);
  motor.Inject(frame);

  ASSERT_EQ(motor.Spy().Count(), 1u);
  EXPECT_EQ(motor.Spy().Last().temperature_c, 60u);
}

TEST(DJIMotorFeedback, FeedbackTimestampFollowsTheClock)
{
  TestClock::Set(1000u);
  MotorUnderTest motor(1, DJIMotor::MotorType::GM6020);

  const auto frame = MotorUnderTest::Feedback(0u, 0, 0, 30u);
  motor.Inject(frame);
  motor.Motor().OnMonitor();  // 新鲜，不报警

  TestClock::Advance(600u);
  motor.Motor().OnMonitor();  // 超时报一次

  motor.Inject(frame);
  motor.Motor().OnMonitor();  // 恢复
  EXPECT_TRUE(motor.Motor().IsFeedbackReceived());
  EXPECT_EQ(motor.Motor().GetInvalidFrameCount(), 0u);
}

}  // namespace
