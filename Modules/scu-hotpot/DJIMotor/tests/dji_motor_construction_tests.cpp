// 发送声明与接收过滤器 / Transmit declaration and receive filter

#include <gtest/gtest.h>

#include "DJIMotor.hpp"
#include "support/motor_test_support.hpp"

namespace
{

using TestSupport::UniqueTopicName;

/// 构造一台电机，topic 名自动取唯一值 / Build one motor with auto-unique topic names
class MotorBuilder
{
 public:
  MotorBuilder(uint16_t id, DJIMotor::MotorType type, float ratio = 1.0f,
               float init_pos_degree = 0.0f, uint32_t timeout_ms = 100u)
      : feedback_name_(UniqueTopicName("/dji/fb")),
        command_name_(UniqueTopicName("/dji/cmd")),
        motor_(id, type, ratio, init_pos_degree, feedback_name_,
               command_name_, timeout_ms)
  {
  }

  DJIMotor& Motor() { return motor_; }
  const char* FeedbackName() const { return feedback_name_; }
  const char* CommandName() const { return command_name_; }

 private:
  const char* feedback_name_;
  const char* command_name_;
  DJIMotor motor_;
};

TEST(DJIMotorConstruction, Gm6020LowIdsShareTheFirstFrame)
{
  MotorBuilder first(1, DJIMotor::MotorType::GM6020);
  MotorBuilder fourth(4, DJIMotor::MotorType::GM6020);

  EXPECT_EQ(first.Motor().GetTxFrameId(), 0x1FEu);
  EXPECT_EQ(first.Motor().GetTxOffset(), 0u);
  EXPECT_EQ(first.Motor().GetTxLength(), 2u);
  EXPECT_EQ(first.Motor().GetTxFrameType(), LibXR::CAN::Type::STANDARD);
  EXPECT_EQ(first.Motor().GetTxEndian(), wire::Endian::Big);
  EXPECT_EQ(first.Motor().GetTxTimeoutMs(), 100u);

  EXPECT_EQ(fourth.Motor().GetTxFrameId(), 0x1FEu);
  EXPECT_EQ(fourth.Motor().GetTxOffset(), 6u);
}

TEST(DJIMotorConstruction, EveryModelDeclaresTheFixedEightByteFrame)
{
  // 电调只认 8 字节的控制帧。每台电机只占 2 字节，不声明的话挂两台电机的帧会以
  // DLC=4 发出去。
  for (DJIMotor::MotorType type : {DJIMotor::MotorType::GM6020,
                                   DJIMotor::MotorType::M3508,
                                   DJIMotor::MotorType::M2006})
  {
    MotorBuilder motor(1, type);
    EXPECT_EQ(motor.Motor().GetTxMinFrameLength(), 8u);
  }
}

TEST(DJIMotorConstruction, Gm6020HighIdsMoveToTheSecondFrame)
{
  MotorBuilder fifth(5, DJIMotor::MotorType::GM6020);
  MotorBuilder seventh(7, DJIMotor::MotorType::GM6020);

  EXPECT_EQ(fifth.Motor().GetTxFrameId(), 0x2FEu);
  EXPECT_EQ(fifth.Motor().GetTxOffset(), 0u);
  EXPECT_EQ(seventh.Motor().GetTxFrameId(), 0x2FEu);
  EXPECT_EQ(seventh.Motor().GetTxOffset(), 4u);
}

TEST(DJIMotorConstruction, M3508UsesItsOwnFramePair)
{
  MotorBuilder first(1, DJIMotor::MotorType::M3508);
  MotorBuilder eighth(8, DJIMotor::MotorType::M3508);

  EXPECT_EQ(first.Motor().GetTxFrameId(), 0x200u);
  EXPECT_EQ(first.Motor().GetTxOffset(), 0u);
  EXPECT_EQ(eighth.Motor().GetTxFrameId(), 0x1FFu);
  EXPECT_EQ(eighth.Motor().GetTxOffset(), 6u);
}

TEST(DJIMotorConstruction, M2006SharesTheM3508Frames)
{
  MotorBuilder third(3, DJIMotor::MotorType::M2006);

  EXPECT_EQ(third.Motor().GetTxFrameId(), 0x200u);
  EXPECT_EQ(third.Motor().GetTxOffset(), 4u);
}

TEST(DJIMotorConstruction, FeedbackFilterMatchesExactlyOneId)
{
  MotorBuilder gm(1, DJIMotor::MotorType::GM6020);
  MotorBuilder m3508(3, DJIMotor::MotorType::M3508);

  const auto gm_filter = gm.Motor().GetRxFilter();
  ASSERT_TRUE(gm_filter.has_value());
  EXPECT_EQ(gm_filter->mode, LibXR::CAN::FilterMode::ID_RANGE);
  EXPECT_EQ(gm_filter->start_id_mask, 0x205u);
  EXPECT_EQ(gm_filter->end_id_mask, 0x205u);
  EXPECT_EQ(gm_filter->type, LibXR::CAN::Type::STANDARD);
  EXPECT_EQ(gm.Motor().GetFeedbackId(), 0x205u);

  const auto m3508_filter = m3508.Motor().GetRxFilter();
  ASSERT_TRUE(m3508_filter.has_value());
  EXPECT_EQ(m3508_filter->start_id_mask, 0x203u);
}

TEST(DJIMotorConstruction, CommandSlotStartsEmpty)
{
  MotorBuilder motor(1, DJIMotor::MotorType::GM6020);

  // 从未写入的槽不该被 CanManager 当成有效命令
  EXPECT_TRUE(TestSupport::ReadSlot(motor.Motor()).empty());
}

TEST(DJIMotorConstruction, ExternalReductionScalesTorqueConstant)
{
  // GM6020 自带减速比为 1，外加 2:1 后同样的原始电流应换出两倍输出力矩
  MotorBuilder direct(1, DJIMotor::MotorType::GM6020, 1.0f);
  MotorBuilder geared(2, DJIMotor::MotorType::GM6020, 2.0f);

  TestSupport::TopicSpy<DJIMotor::SolvedFeedback> direct_spy(direct.FeedbackName());
  TestSupport::TopicSpy<DJIMotor::SolvedFeedback> geared_spy(geared.FeedbackName());

  const auto frame = TestSupport::Frame(0x00, 0x00, 0x00, 0x00, 0x03, 0xE8, 40, 0x00);
  direct.Motor().OnRxFrame(0x205u, LibXR::CAN::Type::STANDARD, frame.data(), frame.size());
  geared.Motor().OnRxFrame(0x206u, LibXR::CAN::Type::STANDARD, frame.data(), frame.size());

  ASSERT_EQ(direct_spy.Count(), 1u);
  ASSERT_EQ(geared_spy.Count(), 1u);
  EXPECT_NEAR(geared_spy.Last().torque_nm, direct_spy.Last().torque_nm * 2.0f, 1e-4f);
}

}  // namespace
