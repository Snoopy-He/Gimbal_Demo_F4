// 构造期校验与拓扑构建 / Construction-time validation and topology build

#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "CanManager.hpp"
#include "support/fake_hardware.hpp"
#include "support/fatal_exit.hpp"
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
constexpr size_t STACK_DEPTH = 1024u;
constexpr auto PRIORITY = LibXR::Thread::Priority::LOW;

/// 构造一个只有一条总线的 CanManager / Build a CanManager with a single bus
///
/// 参数顺序与真实构造一致，只是把三个恒定参数收起来，让每个测试的差异一眼可见。
CanManager MakeManager(std::initializer_list<CanManager::CANBus> buses,
                       uint32_t period_ms = PERIOD_MS)
{
  return CanManager(buses, period_ms, STACK_DEPTH, PRIORITY, false);
}

// ---- 别名与总线级校验 / Alias and bus-level validation ----

TEST(CanManagerConstruction, BusDeclarationOwnsDevicesAcrossStatements)
{
  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
  const std::initializer_list<CanManager::CANBus> buses = {
      CanManager::CANBus::Classic(hw.Can1(), {&device}, "stored")};
  auto manager = MakeManager(buses);
  device.WriteCommandToSlot(RawCommand<2>{{std::byte{0x12}, std::byte{0x34}}});
  manager.SendOnce();
  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_EQ(hw.Can1().Last().id, 0x200u);
  EXPECT_EQ(hw.Can1().Last().ByteAt(0), 0x12u);
  EXPECT_EQ(hw.Can1().Last().ByteAt(1), 0x34u);
}

TEST(CanManagerConstruction, EmptyBusListTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        auto manager = MakeManager({});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, NullAliasTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, nullptr)});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, NullControllerTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
        auto manager = MakeManager({{"can", FrameKind::CLASSIC, {&device}, nullptr, nullptr}});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, EmptyDeviceListTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, ZeroPeriodTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
        auto manager =
            MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")}, 0u);
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, FdModeRequiresFdcanHardware)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 32u, 20u));
        // can1 是经典 CAN 外设，撑不起 FD 帧
        auto manager = MakeManager({{"can1", FrameKind::FD, {&device}, &hw.Can1(), nullptr}});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

// ---- 发送声明校验 / Transmit spec validation ----

TEST(CanManagerConstruction, ZeroLengthDeviceTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 0u, 20u));
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, OffsetPlusLengthExceedsClassicMaxTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 6u, 4u, 20u));  // 6+4 > 8
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, OffsetPlusLengthExceedsFdMaxTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 60u, 8u, 20u));  // 60+8 > 64
        auto manager = MakeManager({CanManager::CANBus::FD(hw.CanFd(), {&device}, "canfd")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, MinFrameLengthBeyondBusCapacityTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        // 经典总线上撑不出 12 字节的帧
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u, LibXR::CAN::Type::STANDARD,
                                     wire::Endian::Big, 12u));
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, RemoteFrameOnFdBusTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(
            MakeTxSpec(0x200u, 0u, 2u, 20u, LibXR::CAN::Type::REMOTE_STANDARD));
        auto manager = MakeManager({CanManager::CANBus::FD(hw.CanFd(), {&device}, "canfd")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, ErrorFrameTypeAsTxTerminates)
{
  // ERROR 那一档订阅由 CanManager 自己占用，不能作为设备的发送类型
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u, LibXR::CAN::Type::ERROR));
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, StandardIdOutOfRangeTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x800u, 0u, 2u, 20u));  // > 0x7FF
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, RemoteStandardIdOutOfRangeTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(
            MakeTxSpec(0x800u, 0u, 2u, 20u, LibXR::CAN::Type::REMOTE_STANDARD));
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, ExtendedIdOutOfRangeTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(
            MakeTxSpec(0x20000000u, 0u, 2u, 20u, LibXR::CAN::Type::EXTENDED));
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, TimeoutLessThanTwicePeriodTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 19u));  // 19 < 10*2
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, TimeoutExactlyTwicePeriodSucceeds)
{
  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));  // 恰好 10*2，边界允许
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  EXPECT_EQ(manager.GetSendErrorCount(), 0u);
}

TEST(CanManagerConstruction, HugePeriodDoesNotOverflowTimeoutCheck)
{
  // period_ms * 2 在 32 位里会回绕成小数，必须用 64 位比较才能挡住这条配置
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")},
                                   0x80000000u);
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

// ---- 接收过滤器校验 / Receive filter validation ----

TEST(CanManagerConstruction, RemoteFilterOnFdBusTerminates)
{
  // FD 的订阅链只有 STANDARD / EXTENDED 两档，远程帧过滤器会越界
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        Module::CanManager::FilterConfig filter{};
        filter.mode = LibXR::CAN::FilterMode::ID_RANGE;
        filter.type = LibXR::CAN::Type::REMOTE_STANDARD;
        filter.start_id_mask = 0x300u;
        filter.end_id_mask = 0x300u;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u), filter);
        auto manager = MakeManager({CanManager::CANBus::FD(hw.CanFd(), {&device}, "canfd")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, ErrorTypeFilterTerminates)
{
  // ERROR 档由 CanManager 独占，设备不得抢注
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        Module::CanManager::FilterConfig filter{};
        filter.mode = LibXR::CAN::FilterMode::ID_RANGE;
        filter.type = LibXR::CAN::Type::ERROR;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u), filter);
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

// ---- 帧组与去重 / Frame groups and duplicate detection ----

TEST(CanManagerConstruction, OverlappingByteRangeTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device1(MakeTxSpec(0x200u, 0u, 4u, 20u));  // 字节 [0,3]
        TestDevice device2(MakeTxSpec(0x200u, 2u, 4u, 20u));  // 字节 [2,5]，重叠
        auto manager =
            MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, DuplicateDeviceOnSameBusTerminates)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
        auto manager =
            MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device, &device}, "can1")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

TEST(CanManagerConstruction, DuplicateDeviceAcrossBusesTerminates)
{
  // 同一设备挂两条总线会导致接收回调重复注册、发送重复提交
  EXPECT_EXIT(
      {
        FatalExit::Install();
        FakeHardware hw;
        TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
        auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1"),
                                    CanManager::CANBus::Classic(hw.Can2(), {&device}, "can2")});
        (void)manager;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

// ---- 合法拓扑：用一次真实发送证明拓扑确实建起来了 ----
// Valid topologies, proven by an actual transmit cycle

TEST(CanManagerConstruction, SameIdDevicesMergeIntoOneFrame)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x200u, 0u, 2u, 20u));
  TestDevice device2(MakeTxSpec(0x200u, 2u, 2u, 20u));
  auto manager =
      MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});

  device1.WriteCommandToSlot(RawCommand<2>{{std::byte{0x11}, std::byte{0x22}}});
  device2.WriteCommandToSlot(RawCommand<2>{{std::byte{0x33}, std::byte{0x44}}});
  manager.SendOnce();

  // 两个设备合并成一帧，各自的字节落在自己的偏移上
  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  const auto& frame = hw.Can1().Last();
  EXPECT_EQ(frame.id, 0x200u);
  EXPECT_EQ(frame.len, 4u);
  EXPECT_EQ(frame.ByteAt(0), 0x11u);
  EXPECT_EQ(frame.ByteAt(1), 0x22u);
  EXPECT_EQ(frame.ByteAt(2), 0x33u);
  EXPECT_EQ(frame.ByteAt(3), 0x44u);
}

TEST(CanManagerConstruction, DifferentIdDevicesFormSeparateFrames)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x100u, 0u, 2u, 20u));
  TestDevice device2(MakeTxSpec(0x200u, 0u, 2u, 20u));
  auto manager =
      MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});

  device1.WriteCommandToSlot(RawCommand<2>{{std::byte{0x11}, std::byte{0x22}}});
  device2.WriteCommandToSlot(RawCommand<2>{{std::byte{0x33}, std::byte{0x44}}});
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 2u);
  std::vector<uint32_t> ids{hw.Can1().sent[0].id, hw.Can1().sent[1].id};
  std::sort(ids.begin(), ids.end());
  EXPECT_EQ(ids[0], 0x100u);
  EXPECT_EQ(ids[1], 0x200u);
}

TEST(CanManagerConstruction, ClassicKindOnFdPeripheralSendsClassicFrame)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
  // FDCAN 外设上跑经典帧总线：必须走 ClassicPack，而不是 FDPack
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.CanFd(), {&device}, "canfd")});

  device.WriteCommandToSlot(RawCommand<2>{{std::byte{0xAA}, std::byte{0xBB}}});
  manager.SendOnce();

  ASSERT_EQ(hw.CanFd().sent.size(), 1u);
  EXPECT_FALSE(hw.CanFd().Last().is_fd);
  EXPECT_EQ(hw.CanFd().Last().len, 2u);
}

TEST(CanManagerConstruction, TwoBusesWithDifferentKindsAreIndependent)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice classic_device(MakeTxSpec(0x100u, 0u, 8u, 20u));
  TestDevice fd_device(MakeTxSpec(0x200u, 0u, 64u, 20u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&classic_device}, "can1"),
                              CanManager::CANBus::FD(hw.CanFd(), {&fd_device}, "canfd")});

  RawCommand<8> classic_cmd;
  classic_cmd.bytes.fill(std::byte{0x5A});
  RawCommand<64> fd_cmd;
  fd_cmd.bytes.fill(std::byte{0xA5});
  classic_device.WriteCommandToSlot(classic_cmd);
  fd_device.WriteCommandToSlot(fd_cmd);
  manager.SendOnce();

  ASSERT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_FALSE(hw.Can1().Last().is_fd);
  EXPECT_EQ(hw.Can1().Last().len, 8u);

  ASSERT_EQ(hw.CanFd().sent.size(), 1u);
  EXPECT_TRUE(hw.CanFd().Last().is_fd);
  EXPECT_EQ(hw.CanFd().Last().len, 64u);
}

TEST(CanManagerConstruction, TopologySurvivesConstructorReturn)
{
  // 拓扑节点若被误分配在构造函数栈上，构造返回后这一轮发送就会踩到悬垂指针
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x100u, 0u, 4u, 20u));
  TestDevice device2(MakeTxSpec(0x200u, 0u, 4u, 20u));
  TestDevice device3(MakeTxSpec(0x100u, 4u, 2u, 20u));  // 与 device1 同帧

  auto manager = MakeManager(
      {CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2, &device3}, "can1")});

  RawCommand<4> cmd4;
  cmd4.bytes.fill(std::byte{0x01});
  RawCommand<2> cmd2;
  cmd2.bytes.fill(std::byte{0x02});
  device1.WriteCommandToSlot(cmd4);
  device2.WriteCommandToSlot(cmd4);
  device3.WriteCommandToSlot(cmd2);
  manager.SendOnce();

  // 两个帧组都还在：0x100（device1+device3，6 字节）与 0x200（device2，4 字节）
  ASSERT_EQ(hw.Can1().sent.size(), 2u);
  for (const auto& frame : hw.Can1().sent)
  {
    if (frame.id == 0x100u)
    {
      EXPECT_EQ(frame.len, 6u);
    }
    else
    {
      EXPECT_EQ(frame.id, 0x200u);
      EXPECT_EQ(frame.len, 4u);
    }
  }
}

}  // namespace
