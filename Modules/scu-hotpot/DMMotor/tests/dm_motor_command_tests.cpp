// 三种模式的命令编码、单位换算与停止行为
// Command encoding, unit conversion and stop behaviour of the three modes

#include <gtest/gtest.h>

#include <limits>
#include <numbers>
#include <vector>

#include "support/dm_motor_fixture.hpp"

namespace
{

using TestSupport::Compressed;
using TestSupport::DMMotorTest;
using TestSupport::MotorBuilder;

using Bytes = std::vector<unsigned>;
using DMMotorCommand = DMMotorTest;

static_assert(std::is_invocable_v<decltype(&DMMotor::SetPositionVelocity), DMMotor&, float, float>);
static_assert(!std::is_invocable_v<decltype(&DMMotor::SetPositionVelocity), DMMotor&, float, float, float>);

constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0f;

// ---- MIT 位域打包 / MIT bit packing ----

TEST_F(DMMotorCommand, MitZeroCommandSitsAtTheMiddleOfEveryRange)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::OK);

  // 位置 0 落在 [-12.5, 12.5] 的正中：0.5 * 65535 截断成 0x7FFF
  // 速度与力矩同理落在 0x7FF，Kp/Kd 的量程从 0 起算，所以是 0
  EXPECT_EQ(motor.Slot(), Bytes({0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x00, 0x07, 0xFF}));
}

TEST_F(DMMotorCommand, MitUpperLimitsFillEveryBit)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().SetMITCommand(12.5f, 30.0f, 500.0f, 5.0f, 10.0f),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), Bytes({0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}));
}

TEST_F(DMMotorCommand, MitLowerLimitsClearEveryBit)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().SetMITCommand(-12.5f, -30.0f, 0.0f, 0.0f, -10.0f),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}));
}

TEST_F(DMMotorCommand, MitFieldsLandOnTheirOwnBits)
{
  // 位置 0x1234、速度 0x567、Kp 0x89A、Kd 0xBCD、力矩 0xEF0 打包后应当是
  // 12 34 56 78 9A BC DE F0：每个半字节都不同，任何移位错误都会露出来
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().SetMITCommand(Compressed(0x1234, -12.5f, 12.5f, 16),
                                        Compressed(0x567, -30.0f, 30.0f, 12),
                                        Compressed(0x89A, 0.0f, 500.0f, 12),
                                        Compressed(0xBCD, 0.0f, 5.0f, 12),
                                        Compressed(0xEF0, -10.0f, 10.0f, 12)),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), Bytes({0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0}));
}

TEST_F(DMMotorCommand, MitCommandsBeyondRangeSaturate)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().SetMITCommand(1000.0f, 1000.0f, 5000.0f, 50.0f, 1000.0f),
            LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}));

  ASSERT_EQ(motor.Motor().SetMITCommand(-1000.0f, -1000.0f, -5000.0f, -50.0f, -1000.0f),
            LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}));

  // 饱和是有意为之的，不算调用方的错
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 0u);
}

TEST_F(DMMotorCommand, MitRejectsNonFiniteArgumentsAndLeavesTheSlotAlone)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::OK);
  const Bytes untouched = motor.Slot();

  const float nan_value = std::numeric_limits<float>::quiet_NaN();
  const float inf_value = std::numeric_limits<float>::infinity();
  EXPECT_EQ(motor.Motor().SetMITCommand(nan_value, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().SetMITCommand(0.0f, inf_value, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, nan_value, 0.0f, 0.0f),
            LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, nan_value, 0.0f),
            LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, inf_value),
            LibXR::ErrorCode::ARG_ERR);

  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 5u);
  EXPECT_EQ(motor.Slot(), untouched);
}

TEST_F(DMMotorCommand, MitSetTorqueKeepsTheRestOfTheCommand)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().SetMITCommand(Compressed(0x1234, -12.5f, 12.5f, 16),
                                        Compressed(0x567, -30.0f, 30.0f, 12),
                                        Compressed(0x89A, 0.0f, 500.0f, 12),
                                        Compressed(0xBCD, 0.0f, 5.0f, 12), 0.0f),
            LibXR::ErrorCode::OK);

  // 只换前馈力矩，位置、速度与增益沿用上一次的值
  ASSERT_EQ(motor.Motor().SetTorque(10.0f), LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), Bytes({0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDF, 0xFF}));
}

// ---- 单位换算 / Unit conversion ----

TEST_F(DMMotorCommand, ExternalReductionScalesTheOutputAxisCommand)
{
  // 外加 2:1 减速后，输出轴走一半的角度就对应电机侧同样的量
  MotorBuilder::Options direct = MotorBuilder::Mit(1);
  MotorBuilder::Options geared = MotorBuilder::Mit(2);
  geared.actual_total_ratio = 20.0f;
  MotorBuilder one(direct);
  MotorBuilder two(geared);

  ASSERT_EQ(one.Motor().SetMITCommand(1.0f, 2.0f, 30.0f, 1.0f, 1.0f),
            LibXR::ErrorCode::OK);
  // 位置、速度取一半，力矩取两倍，Kp/Kd 是电机侧增益不换算
  ASSERT_EQ(two.Motor().SetMITCommand(0.5f, 1.0f, 30.0f, 1.0f, 2.0f),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(one.Slot(), two.Slot());
}

TEST_F(DMMotorCommand, InitialAngleShiftsTheCommandCoordinate)
{
  // 声明初始角 90° 后，命令 90° 就是电机的机械零点
  MotorBuilder::Options shifted = MotorBuilder::Mit(2);
  shifted.init_pos_degree = 90.0f;
  MotorBuilder plain(MotorBuilder::Mit(1));
  MotorBuilder motor(shifted);

  ASSERT_EQ(plain.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::OK);
  ASSERT_EQ(motor.Motor().SetMITCommand(90.0f * DEG_TO_RAD, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(plain.Slot(), motor.Slot());
}

TEST_F(DMMotorCommand, ModeMismatchIsRejectedAndCounted)
{
  MotorBuilder mit(MotorBuilder::Mit());
  MotorBuilder one_to_four(MotorBuilder::OneToFour(1));

  EXPECT_EQ(mit.Motor().SetRawCurrent(10), LibXR::ErrorCode::NOT_SUPPORT);
  EXPECT_EQ(mit.Motor().SetCurrent(1.0f), LibXR::ErrorCode::NOT_SUPPORT);
  EXPECT_EQ(mit.Motor().SetPositionVelocity(0.0f, 0.0f),
            LibXR::ErrorCode::NOT_SUPPORT);
  EXPECT_EQ(mit.Motor().GetInvalidCommandCount(), 3u);
  EXPECT_TRUE(mit.Slot().empty());

  EXPECT_EQ(one_to_four.Motor().SetMITCommand(0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
            LibXR::ErrorCode::NOT_SUPPORT);
  EXPECT_EQ(one_to_four.Motor().SetPositionVelocity(0.0f, 0.0f),
            LibXR::ErrorCode::NOT_SUPPORT);
  EXPECT_EQ(one_to_four.Motor().GetInvalidCommandCount(), 2u);
  EXPECT_TRUE(one_to_four.Slot().empty());
}

// ---- 一拖四电流命令 / 1-to-4 current command ----

TEST_F(DMMotorCommand, RawCurrentIsWrittenLittleEndian)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  ASSERT_EQ(motor.Motor().SetRawCurrent(0x0102), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x02, 0x01}));
}

TEST_F(DMMotorCommand, NegativeRawCurrentIsTwosComplement)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  ASSERT_EQ(motor.Motor().SetRawCurrent(-2), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0xFE, 0xFF}));
}

TEST_F(DMMotorCommand, CurrentUsesBaselineRangeOf20Point5Amps)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  ASSERT_EQ(motor.Motor().SetCurrent(1.28125f), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0x04}));  // 1024

  ASSERT_EQ(motor.Motor().SetCurrent(-1.28125f), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0xFC}));  // -1024
}

TEST_F(DMMotorCommand, CurrentSaturatesAtTheRawRange)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  ASSERT_EQ(motor.Motor().SetCurrent(1000.0f), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0x40}));

  ASSERT_EQ(motor.Motor().SetCurrent(-1000.0f), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0xC0}));

  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 0u);
}

TEST_F(DMMotorCommand, NonFiniteCurrentIsRejectedAndCounted)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  EXPECT_EQ(motor.Motor().SetCurrent(std::numeric_limits<float>::quiet_NaN()),
            LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().SetTorque(std::numeric_limits<float>::infinity()),
            LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 2u);
  EXPECT_TRUE(motor.Slot().empty());
}

TEST_F(DMMotorCommand, TorqueGoesThroughTheModelTorqueConstant)
{
  // Baseline J4310: 0.714286 Nm/A, stock ratio 10; 1 A encodes as 799.
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  ASSERT_EQ(motor.Motor().SetTorque(0.714286f), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x1F, 0x03}));
}

TEST_F(DMMotorCommand, ExternalReductionScalesTheTorqueCommand)
{
  // 外加 2:1 后同样的电流能输出两倍力矩，所以要两倍的力矩才对应同一条命令
  MotorBuilder::Options geared = MotorBuilder::OneToFour(2);
  geared.actual_total_ratio = 20.0f;
  MotorBuilder motor(geared);

  ASSERT_EQ(motor.Motor().SetTorque(1.428572f), LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), Bytes({0x1F, 0x03}));
}

// ---- 位置速度命令 / Position-velocity command ----

TEST_F(DMMotorCommand, PositionVelocityIsWrittenLittleEndian)
{
  MotorBuilder motor(MotorBuilder::PositionVelocity(3));

  // Two binary32 values: position 1 rad and velocity 2 rad/s; torque is not on wire.
  ASSERT_EQ(motor.Motor().SetPositionVelocity(1.0f, 2.0f),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x40}));
}

TEST_F(DMMotorCommand, NegativePositionIsEncodedAsBinary32)
{
  MotorBuilder motor(MotorBuilder::PositionVelocity(3));

  // -1 rad is IEEE754 binary32 0xBF800000, little endian.
  ASSERT_EQ(motor.Motor().SetPositionVelocity(-1.0f, 0.0f),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0x00, 0x80, 0xBF, 0x00, 0x00, 0x00, 0x00}));
}

TEST_F(DMMotorCommand, PositionVelocityHonoursTheGearRatio)
{
  MotorBuilder::Options geared = MotorBuilder::PositionVelocity(4);
  geared.actual_total_ratio = 20.0f;
  MotorBuilder direct(MotorBuilder::PositionVelocity(3));
  MotorBuilder motor(geared);

  ASSERT_EQ(direct.Motor().SetPositionVelocity(90.0f * DEG_TO_RAD, 30.0f * DEG_TO_RAD),
            LibXR::ErrorCode::OK);
  ASSERT_EQ(motor.Motor().SetPositionVelocity(45.0f * DEG_TO_RAD, 15.0f * DEG_TO_RAD),
            LibXR::ErrorCode::OK);

  EXPECT_EQ(direct.Slot(), motor.Slot());
}

TEST_F(DMMotorCommand, InvalidPositionVelocityIsRejected)
{
  MotorBuilder motor(MotorBuilder::PositionVelocity(3));

  // Speed is a non-negative magnitude; non-finite positions are rejected.
  EXPECT_EQ(motor.Motor().SetPositionVelocity(0.0f, -1.0f),
            LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().SetPositionVelocity(std::numeric_limits<float>::quiet_NaN(),
                                              0.0f),
            LibXR::ErrorCode::ARG_ERR);
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 2u);
  EXPECT_TRUE(motor.Slot().empty());
}

TEST_F(DMMotorCommand, PositionVelocityRejectsOutOfRangeWithoutReplacingCommand)
{
  MotorBuilder motor(MotorBuilder::PositionVelocity(3));
  ASSERT_EQ(motor.Motor().SetPositionVelocity(1, 2), LibXR::ErrorCode::OK);
  const auto original = motor.Slot();
  EXPECT_EQ(motor.Motor().SetPositionVelocity(13, 2), LibXR::ErrorCode::OUT_OF_RANGE);
  EXPECT_EQ(motor.Motor().SetPositionVelocity(1, 31), LibXR::ErrorCode::OUT_OF_RANGE);
  EXPECT_EQ(motor.Slot(), original);
}

// ---- 停止 / Stopping ----

TEST_F(DMMotorCommand, MitStopSendsTheDisableFrame)
{
  MotorBuilder motor(MotorBuilder::Mit());

  ASSERT_EQ(motor.Motor().SetMITCommand(0.0f, 0.0f, 100.0f, 1.0f, 0.0f),
            LibXR::ErrorCode::OK);
  ASSERT_EQ(motor.Motor().Stop(), LibXR::ErrorCode::OK);

  // 一个周期性命令槽无法保证"先零力矩再失能"的先后，失能本身就是最彻底的停止
  EXPECT_EQ(motor.Slot(), Bytes({0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD}));
  EXPECT_FALSE(motor.Motor().IsEnableRequested());
}

TEST_F(DMMotorCommand, OneToFourStopSendsZeroCurrent)
{
  MotorBuilder motor(MotorBuilder::OneToFour(1));

  ASSERT_EQ(motor.Motor().SetRawCurrent(1000), LibXR::ErrorCode::OK);
  ASSERT_EQ(motor.Motor().Stop(), LibXR::ErrorCode::OK);

  EXPECT_EQ(motor.Slot(), Bytes({0x00, 0x00}));
}

TEST_F(DMMotorCommand, PositionVelocityStopRefusesWithoutFeedback)
{
  MotorBuilder motor(MotorBuilder::PositionVelocity(3));

  // 不知道电机在哪里就下发 0 会让它以上限速度冲向零点
  EXPECT_EQ(motor.Motor().Stop(), LibXR::ErrorCode::STATE_ERR);
  EXPECT_EQ(motor.Motor().GetInvalidCommandCount(), 1u);
  EXPECT_TRUE(motor.Slot().empty());
}

TEST_F(DMMotorCommand, PositionVelocityStopHoldsTheMeasuredPosition)
{
  MotorBuilder::Options options = MotorBuilder::PositionVelocity(3);
  options.actual_total_ratio = 20.0f;
  options.init_pos_degree = 10.0f;
  MotorBuilder motor(options);

  // Start with a command before testing a measured-position stop.
  ASSERT_EQ(motor.Motor().SetPositionVelocity(0.0f, 0.0f), LibXR::ErrorCode::OK);

  // 反馈走原生帧（D[0] = CAN ID | 错误码 << 4），位置是 16 位压缩值
  motor.Inject(TestSupport::Frame(0x13, 0x88, 0x0B, 0x00, 0x00, 0x00, 25, 25));
  ASSERT_TRUE(motor.Motor().IsFeedbackReceived());
  ASSERT_EQ(motor.Spy().Count(), 1u);
  const float measured = motor.Spy().Last().position_rad;

  ASSERT_EQ(motor.Motor().Stop(), LibXR::ErrorCode::OK);

  // 原地停住：与"显式下发刚测到的位置、零速"逐字节一致
  MotorBuilder reference(options);
  ASSERT_EQ(reference.Motor().SetPositionVelocity(measured, 0.0f),
            LibXR::ErrorCode::OK);
  EXPECT_EQ(motor.Slot(), reference.Slot());

  // 速度字段确实是 0，不是沿用上一次的值
  const auto stopped = motor.Slot();
  ASSERT_EQ(stopped.size(), 8u);
  EXPECT_EQ(stopped[4], 0x00);
  EXPECT_EQ(stopped[5], 0x00);
}

}  // namespace
