// 组帧、超时门控与 FD 长度取整 / Frame assembly, timeout gating and FD length rounding

#include <gtest/gtest.h>

#include <algorithm>

#include "CanManager.hpp"
#include "support/fake_hardware.hpp"
#include "support/test_clock.hpp"
#include "support/test_device.hpp"

namespace
{

using Module::CanManager::FrameKind;
using TestSupport::FakeHardware;
using TestSupport::MakeTxSpec;
using TestSupport::RawCommand;
using TestSupport::TestDevice;

constexpr uint32_t PERIOD_MS = 10u;

CanManager MakeManager(std::initializer_list<CanManager::CANBus> buses)
{
  return CanManager(buses, PERIOD_MS, 1024u, LibXR::Thread::Priority::LOW,
                    false);
}

RawCommand<2> Cmd2(unsigned a, unsigned b)
{
  return RawCommand<2>{{static_cast<std::byte>(a), static_cast<std::byte>(b)}};
}

// ---- 按偏移合并 / Merging by offset ----

TEST(CanManagerFraming, MembersMergeAtTheirOwnOffsets)
{
  // 没有成员声明最小帧长，帧长就由"最高被占用的字节"推出
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x200u, 0u, 2u, 100u));
  TestDevice device2(MakeTxSpec(0x200u, 2u, 2u, 100u));
  TestDevice device3(MakeTxSpec(0x200u, 4u, 2u, 100u));
  auto manager = MakeManager(
      {CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2, &device3}, "can1")});

  device1.WriteCommandToSlot(Cmd2(0xAA, 0xBB));
  device2.WriteCommandToSlot(Cmd2(0xCC, 0xDD));
  device3.WriteCommandToSlot(Cmd2(0xEE, 0xFF));
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  const auto& frame = hw.Can1().Last();
  EXPECT_EQ(frame.id, 0x200u);
  EXPECT_EQ(frame.type, LibXR::CAN::Type::STANDARD);
  EXPECT_EQ(frame.len, 6u);
  EXPECT_EQ(frame.ByteAt(0), 0xAAu);
  EXPECT_EQ(frame.ByteAt(1), 0xBBu);
  EXPECT_EQ(frame.ByteAt(2), 0xCCu);
  EXPECT_EQ(frame.ByteAt(3), 0xDDu);
  EXPECT_EQ(frame.ByteAt(4), 0xEEu);
  EXPECT_EQ(frame.ByteAt(5), 0xFFu);
}

TEST(CanManagerFraming, UnclaimedBytesAreZeroAcrossCycles)
{
  // 只占用 [0,1] 与 [4,5]；[2,3] 必须恒为 0，且多个周期后依然为 0
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x200u, 0u, 2u, 100u));
  TestDevice device2(MakeTxSpec(0x200u, 4u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});

  for (unsigned cycle = 0; cycle < 5u; ++cycle)
  {
    device1.WriteCommandToSlot(Cmd2(0xF0 + cycle, 0xF1 + cycle));
    device2.WriteCommandToSlot(Cmd2(0xE0 + cycle, 0xE1 + cycle));
    manager.SendOnce();
    TestClock::Advance(PERIOD_MS);
  }

  ASSERT_EQ(hw.Can1().sent.size(), 5u);
  for (const auto& frame : hw.Can1().sent)
  {
    EXPECT_EQ(frame.len, 6u);
    EXPECT_EQ(frame.ByteAt(2), 0x00u);
    EXPECT_EQ(frame.ByteAt(3), 0x00u);
  }
}

// ---- 最小帧长 / Minimum frame length ----

/// 声明最小帧长的便捷写法 / Shorthand for a spec that declares a minimum frame length
Module::CanManager::TxSpec SpecWithMin(uint32_t id, std::size_t offset,
                                       std::size_t length, std::size_t min_frame_length)
{
  return MakeTxSpec(id, offset, length, 100u, LibXR::CAN::Type::STANDARD,
                    wire::Endian::Big, min_frame_length);
}

TEST(CanManagerFraming, MinFrameLengthPadsTheFrameWithZero)
{
  // 定长帧协议（DJI 电调、达妙一拖四）要求整帧 8 字节，即使只挂了一个 2 字节成员
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(SpecWithMin(0x200u, 0u, 2u, 8u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});

  device.WriteCommandToSlot(Cmd2(0xAA, 0xBB));
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  const auto& frame = hw.Can1().Last();
  EXPECT_EQ(frame.len, 8u);
  EXPECT_EQ(frame.ByteAt(0), 0xAAu);
  EXPECT_EQ(frame.ByteAt(1), 0xBBu);
  for (std::size_t i = 2u; i < 8u; ++i)
  {
    EXPECT_EQ(frame.ByteAt(i), 0x00u) << "i=" << i;
  }
}

TEST(CanManagerFraming, MinFrameLengthTakesTheMaxOverMembers)
{
  // 一个成员声明就够了：帧组取所有成员声明值中的最大者
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice declaring(SpecWithMin(0x200u, 0u, 2u, 8u));
  TestDevice silent(MakeTxSpec(0x200u, 2u, 2u, 100u));
  auto manager =
      MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&declaring, &silent}, "can1")});

  declaring.WriteCommandToSlot(Cmd2(0xAA, 0xBB));
  silent.WriteCommandToSlot(Cmd2(0xCC, 0xDD));
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_EQ(hw.Can1().Last().len, 8u);
  EXPECT_EQ(hw.Can1().Last().ByteAt(3), 0xDDu);
  EXPECT_EQ(hw.Can1().Last().ByteAt(4), 0x00u);
}

TEST(CanManagerFraming, ClaimedBytesBeyondTheMinimumStillDecideTheLength)
{
  // 最小帧长只抬下界，占用超过它时按实际占用发
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(SpecWithMin(0x200u, 0u, 2u, 4u));
  TestDevice device2(MakeTxSpec(0x200u, 4u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});

  device1.WriteCommandToSlot(Cmd2(0xAA, 0xBB));
  device2.WriteCommandToSlot(Cmd2(0xCC, 0xDD));
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_EQ(hw.Can1().Last().len, 6u);
}

TEST(CanManagerFraming, MinFrameLengthIsRoundedUpOnFdBuses)
{
  // FD 总线上最小帧长同样要落到合法档位
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(SpecWithMin(0x200u, 0u, 2u, 10u));  // 10 -> 取整到 12
  auto manager = MakeManager({CanManager::CANBus::FD(hw.CanFd(), {&device}, "canfd")});

  device.WriteCommandToSlot(Cmd2(0xAA, 0xBB));
  manager.SendOnce();

  ASSERT_EQ(hw.CanFd().sent.size(), 1u);
  EXPECT_EQ(hw.CanFd().Last().len, 12u);
  EXPECT_EQ(hw.CanFd().Last().ByteAt(2), 0x00u);
  EXPECT_EQ(hw.CanFd().Last().ByteAt(11), 0x00u);
}

// ---- 超时门控 / Timeout gating ----

TEST(CanManagerFraming, NeverWrittenMemberBlocksWholeFrame)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x200u, 0u, 2u, 100u));
  TestDevice device2(MakeTxSpec(0x200u, 2u, 2u, 100u));
  TestDevice device3(MakeTxSpec(0x200u, 4u, 2u, 100u));
  TestDevice device4(MakeTxSpec(0x200u, 6u, 2u, 100u));
  auto manager = MakeManager(
      {CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2, &device3, &device4}, "can1")});

  device1.WriteCommandToSlot(Cmd2(0xAA, 0xBB));
  device2.WriteCommandToSlot(Cmd2(0xAA, 0xBB));
  device3.WriteCommandToSlot(Cmd2(0xAA, 0xBB));
  // device4 从未写入
  manager.SendOnce();

  EXPECT_EQ(hw.Can1().sent.size(), 0u);
}

TEST(CanManagerFraming, FrameResumesOnTheCycleTheMemberRecovers)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x200u, 0u, 2u, 100u));
  TestDevice device2(MakeTxSpec(0x200u, 2u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});

  device1.WriteCommandToSlot(Cmd2(0x11, 0x22));
  manager.SendOnce();
  ASSERT_EQ(hw.Can1().sent.size(), 0u);

  TestClock::Advance(PERIOD_MS);
  device2.WriteCommandToSlot(Cmd2(0x33, 0x44));
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_EQ(hw.Can1().Last().ByteAt(0), 0x11u);
  EXPECT_EQ(hw.Can1().Last().ByteAt(2), 0x33u);
}

TEST(CanManagerFraming, MemberTimeoutsAreEvaluatedIndependently)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x200u, 0u, 2u, 50u));   // 50ms
  TestDevice device2(MakeTxSpec(0x200u, 2u, 2u, 200u));  // 200ms
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});

  device1.WriteCommandToSlot(Cmd2(0x11, 0x22));
  device2.WriteCommandToSlot(Cmd2(0x33, 0x44));

  // 40ms：两者都新鲜
  TestClock::Advance(40u);
  manager.SendOnce();
  EXPECT_EQ(hw.Can1().sent.size(), 1u);

  // 60ms：device1 过期（>50），device2 仍新鲜（<200），整帧停发
  hw.Can1().Clear();
  TestClock::Advance(20u);
  manager.SendOnce();
  EXPECT_EQ(hw.Can1().sent.size(), 0u);

  // device1 刷新后立刻恢复
  device1.WriteCommandToSlot(Cmd2(0x55, 0x66));
  manager.SendOnce();
  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_EQ(hw.Can1().Last().ByteAt(0), 0x55u);
  EXPECT_EQ(hw.Can1().Last().ByteAt(2), 0x33u);  // device2 的旧数据仍在有效期内
}

TEST(CanManagerFraming, TimeoutBoundaryIsInclusive)
{
  // 年龄恰好等于 timeout_ms 仍算新鲜，超过一毫秒才算过期
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 50u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));

  TestClock::Advance(50u);
  manager.SendOnce();
  EXPECT_EQ(hw.Can1().sent.size(), 1u);

  hw.Can1().Clear();
  TestClock::Advance(1u);
  manager.SendOnce();
  EXPECT_EQ(hw.Can1().sent.size(), 0u);
}

TEST(CanManagerFraming, CommandPublishedMidCycleIsNotJudgedStale)
{
  // 时刻必须在读完快照之后采样。反过来（进周期时统一采一次 now）会让周期执行途中
  // 由中断写入的命令出现 published_at > now，而 MillisecondTimestamp 的减法把这
  // 当成一次回绕，返回一个巨大的年龄，把最新鲜的数据判成超时、整帧丢掉。
  //
  // 这里用两件事确定性地复现那个竞态：时钟在每次读取后自动前进（模拟周期执行期间
  // 真实时间在流动），以及一个"在管理器取到时刻之后才动手"的写入钩子。
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x200u, 0u, 2u, 20u));
  TestDevice device2(MakeTxSpec(0x200u, 2u, 2u, 20u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});

  device1.WriteCommandToSlot(Cmd2(0x11, 0x22));
  device2.WriteCommandToSlot(Cmd2(0x33, 0x44));

  TestClock::SetAutoAdvance(1u);
  TestClock::RunAfterNextRead([&device1, &device2]
                              {
                                device1.WriteCommandToSlot(Cmd2(0x55, 0x66));
                                device2.WriteCommandToSlot(Cmd2(0x77, 0x88));
                              });

  manager.SendOnce();

  // 两个成员都新鲜，整帧照发
  EXPECT_EQ(hw.Can1().sent.size(), 1u);
}

// ---- FD 长度取整 / FD length rounding ----

TEST(CanManagerFraming, FdLengthRoundsUpAndPadsWithZero)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 10u, 100u));  // 10 字节 -> 取整到 12
  auto manager = MakeManager({CanManager::CANBus::FD(hw.CanFd(), {&device}, "canfd")});

  RawCommand<10> cmd;
  cmd.bytes.fill(std::byte{0x5A});
  device.WriteCommandToSlot(cmd);
  manager.SendOnce();

  ASSERT_EQ(hw.CanFd().sent.size(), 1u);
  const auto& frame = hw.CanFd().Last();
  EXPECT_TRUE(frame.is_fd);
  EXPECT_EQ(frame.len, 12u);
  EXPECT_EQ(frame.ByteAt(9), 0x5Au);
  EXPECT_EQ(frame.ByteAt(10), 0x00u);  // 取整补出的字节必须是 0
  EXPECT_EQ(frame.ByteAt(11), 0x00u);
}

TEST(CanManagerFraming, RoundUpToFdLengthHitsLegalStepsOnly)
{
  using Module::CanManager::detail::RoundUpToFdLength;

  // 0-8 原样保留
  static_assert(RoundUpToFdLength(0u) == 0u);
  static_assert(RoundUpToFdLength(8u) == 8u);
  // 9 以上逐档向上取整
  static_assert(RoundUpToFdLength(9u) == 12u);
  static_assert(RoundUpToFdLength(12u) == 12u);
  static_assert(RoundUpToFdLength(13u) == 16u);
  static_assert(RoundUpToFdLength(17u) == 20u);
  static_assert(RoundUpToFdLength(21u) == 24u);
  static_assert(RoundUpToFdLength(25u) == 32u);
  static_assert(RoundUpToFdLength(33u) == 48u);
  static_assert(RoundUpToFdLength(49u) == 64u);
  static_assert(RoundUpToFdLength(64u) == 64u);

  // 每个取整结果都必须是合法档位，且不小于原长度
  constexpr std::size_t LEGAL[] = {0u,  1u,  2u,  3u,  4u,  5u,  6u,  7u,
                                   8u,  12u, 16u, 20u, 24u, 32u, 48u, 64u};
  for (std::size_t length = 0u; length <= 64u; ++length)
  {
    const std::size_t rounded = RoundUpToFdLength(length);
    EXPECT_GE(rounded, length) << "length=" << length;
    EXPECT_NE(std::find(std::begin(LEGAL), std::end(LEGAL), rounded), std::end(LEGAL))
        << "length=" << length << " rounded=" << rounded;
  }
}

/// 端到端验证一个声明长度的实际帧长 / End-to-end check of one declared length
template <std::size_t N>
void ExpectFdFrameLength(std::size_t expected_len)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, N, 100u));
  auto manager = MakeManager({CanManager::CANBus::FD(hw.CanFd(), {&device}, "canfd")});

  RawCommand<N> cmd;
  cmd.bytes.fill(std::byte{0xFF});
  device.WriteCommandToSlot(cmd);
  manager.SendOnce();

  ASSERT_EQ(hw.CanFd().sent.size(), 1u) << "N=" << N;
  EXPECT_EQ(hw.CanFd().Last().len, expected_len) << "N=" << N;
  // 声明长度之外、取整补出的字节必须是 0
  for (std::size_t i = N; i < expected_len; ++i)
  {
    EXPECT_EQ(hw.CanFd().Last().ByteAt(i), 0x00u) << "N=" << N << " i=" << i;
  }
}

TEST(CanManagerFraming, FdFrameLengthMatchesRoundedDeclaration)
{
  ExpectFdFrameLength<8>(8u);
  ExpectFdFrameLength<9>(12u);
  ExpectFdFrameLength<24>(24u);
  ExpectFdFrameLength<33>(48u);
  ExpectFdFrameLength<64>(64u);
}

// ---- 发送失败计数 / Transmit failure accounting ----

TEST(CanManagerFraming, AddMessageFullIncrementsSendErrorCount)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));
  ASSERT_EQ(manager.GetSendErrorCount(), 0u);

  hw.Can1().add_message_result = LibXR::ErrorCode::FULL;
  manager.SendOnce();
  manager.SendOnce();
  EXPECT_EQ(manager.GetSendErrorCount(), 2u);
  EXPECT_EQ(hw.Can1().sent.size(), 0u);

  // 队列恢复后计数不再增长
  hw.Can1().add_message_result = LibXR::ErrorCode::OK;
  manager.SendOnce();
  EXPECT_EQ(manager.GetSendErrorCount(), 2u);
  EXPECT_EQ(hw.Can1().sent.size(), 1u);

  manager.OnMonitor();  // 上报诊断不应崩溃
}

TEST(CanManagerFraming, TimeoutIsNotCountedAsSendError)
{
  // 超时是"本周期没有可发的数据"，不是发送失败，不该污染 send_error_count
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});

  for (int i = 0; i < 10; ++i)
  {
    manager.SendOnce();
    TestClock::Advance(PERIOD_MS);
  }

  EXPECT_EQ(hw.Can1().sent.size(), 0u);
  EXPECT_EQ(manager.GetSendErrorCount(), 0u);
}

}  // namespace
