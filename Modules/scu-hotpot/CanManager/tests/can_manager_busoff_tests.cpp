// bus-off 门控与恢复 / Bus-off gating and recovery

#include <gtest/gtest.h>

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
constexpr auto BUS_OFF = LibXR::CAN::ErrorID::CAN_ERROR_ID_BUS_OFF;
constexpr auto ERROR_WARNING = LibXR::CAN::ErrorID::CAN_ERROR_ID_ERROR_WARNING;

CanManager MakeManager(std::initializer_list<CanManager::CANBus> buses)
{
  return CanManager(buses, PERIOD_MS, 1024u, LibXR::Thread::Priority::LOW,
                    false);
}

RawCommand<2> Cmd2(unsigned a, unsigned b)
{
  return RawCommand<2>{{static_cast<std::byte>(a), static_cast<std::byte>(b)}};
}

// ---- GetErrorState 驱动的门控与恢复 / Gating and recovery driven by GetErrorState ----

TEST(CanManagerBusOff, ErrorStateBusOffStopsSending)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));
  manager.SendOnce();
  ASSERT_EQ(hw.Can1().sent.size(), 1u);

  hw.Can1().error_state.bus_off = true;
  manager.SendOnce();
  manager.SendOnce();

  EXPECT_EQ(hw.Can1().sent.size(), 1u);  // 没有新帧
  EXPECT_TRUE(manager.IsBusOff("can1"));
  EXPECT_EQ(manager.GetBusOffCount("can1"), 1u);
  // 停发不是发送失败，不该计入 send_error_count
  EXPECT_EQ(manager.GetSendErrorCount(), 0u);
}

TEST(CanManagerBusOff, ClearedErrorStateResumesSending)
{
  // 控制器自动重新入网后，GetErrorState() 立刻报告 bus_off=false，发送随即恢复。
  // 之前的实现只在收到 ERROR 帧时清标记，而"恢复"没有对应的错误标识，一旦进入
  // bus-off 就永久停发。
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));
  hw.Can1().error_state.bus_off = true;
  manager.SendOnce();
  ASSERT_EQ(hw.Can1().sent.size(), 0u);
  ASSERT_TRUE(manager.IsBusOff("can1"));

  hw.Can1().error_state.bus_off = false;
  manager.SendOnce();

  EXPECT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_FALSE(manager.IsBusOff("can1"));
  EXPECT_EQ(manager.GetBusOffCount("can1"), 1u);  // 恢复不改变进入次数
}

TEST(CanManagerBusOff, ErrorStateOverridesAStaleLatch)
{
  // ERROR 帧先把标记打上，但 GetErrorState() 说总线是好的——权威来源说了算
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));
  hw.Can1().InjectError(BUS_OFF);
  ASSERT_TRUE(manager.IsBusOff("can1"));

  manager.SendOnce();

  EXPECT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_FALSE(manager.IsBusOff("can1"));
}

TEST(CanManagerBusOff, BusOffCountOnlyCountsEntryEdges)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));
  EXPECT_EQ(manager.GetBusOffCount("can1"), 0u);

  hw.Can1().error_state.bus_off = true;
  for (int i = 0; i < 5; ++i)
  {
    manager.SendOnce();  // 持续处于 bus-off，只算一次进入
  }
  EXPECT_EQ(manager.GetBusOffCount("can1"), 1u);

  hw.Can1().error_state.bus_off = false;
  manager.SendOnce();
  EXPECT_EQ(manager.GetBusOffCount("can1"), 1u);

  hw.Can1().error_state.bus_off = true;
  manager.SendOnce();
  EXPECT_EQ(manager.GetBusOffCount("can1"), 2u);
}

// ---- 不实现 GetErrorState 时的 ERROR 帧兜底 / ERROR-frame fallback ----

TEST(CanManagerBusOff, ErrorFrameGatesWhenErrorStateUnsupported)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();
  hw.Can1().error_state_supported = false;  // 驱动返回 NOT_SUPPORT

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));
  manager.SendOnce();
  ASSERT_EQ(hw.Can1().sent.size(), 1u);

  hw.Can1().InjectError(BUS_OFF);
  EXPECT_TRUE(manager.IsBusOff("can1"));
  EXPECT_EQ(manager.GetBusOffCount("can1"), 1u);

  manager.SendOnce();
  EXPECT_EQ(hw.Can1().sent.size(), 1u);  // 停发
}

TEST(CanManagerBusOff, AnotherErrorIdClearsTheLatch)
{
  // 驱动的错误分类互斥：报出别的错误码说明控制器已离开 bus-off。这是没有
  // GetErrorState() 时唯一的恢复路径。
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();
  hw.Can1().error_state_supported = false;

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));
  hw.Can1().InjectError(BUS_OFF);
  manager.SendOnce();
  ASSERT_EQ(hw.Can1().sent.size(), 0u);

  hw.Can1().InjectError(ERROR_WARNING);
  EXPECT_FALSE(manager.IsBusOff("can1"));

  manager.SendOnce();
  EXPECT_EQ(hw.Can1().sent.size(), 1u);
  EXPECT_EQ(manager.GetBusOffCount("can1"), 1u);
}

TEST(CanManagerBusOff, FdBusReceivesErrorFramesOnTheClassicChain)
{
  // 驱动把错误帧按 ClassicPack 派发，即使总线跑的是 FD。错误回调必须挂在经典链上，
  // 否则 FD 总线永远看不到错误帧，bus-off 检测在 FD 上完全失效。
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::FD(hw.CanFd(), {&device}, "canfd")});
  manager.RegisterCallbacks();
  hw.CanFd().error_state_supported = false;

  device.WriteCommandToSlot(Cmd2(0x11, 0x22));
  manager.SendOnce();
  ASSERT_EQ(hw.CanFd().sent.size(), 1u);

  hw.CanFd().InjectError(BUS_OFF);
  EXPECT_TRUE(manager.IsBusOff("canfd"));

  manager.SendOnce();
  EXPECT_EQ(hw.CanFd().sent.size(), 1u);

  hw.CanFd().InjectError(ERROR_WARNING);
  manager.SendOnce();
  EXPECT_EQ(hw.CanFd().sent.size(), 2u);
}

TEST(CanManagerBusOff, ErrorFramesAreNotDeliveredToDevices)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  Module::CanManager::FilterConfig filter{};
  filter.mode = LibXR::CAN::FilterMode::ID_MASK;
  filter.type = LibXR::CAN::Type::STANDARD;
  filter.start_id_mask = 0u;  // 掩码为 0
  filter.end_id_mask = 0u;    // (id & 0) == 0：匹配这条链上的一切
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u), filter);
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();

  hw.Can1().InjectError(BUS_OFF);

  EXPECT_EQ(device.rx_records.size(), 0u);
}

// ---- 多总线隔离 / Isolation between buses ----

TEST(CanManagerBusOff, OnlyTheOffendingBusStops)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x200u, 0u, 2u, 100u));
  TestDevice device2(MakeTxSpec(0x300u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1}, "can1"),
                              CanManager::CANBus::Classic(hw.Can2(), {&device2}, "can2")});

  device1.WriteCommandToSlot(Cmd2(0x11, 0x22));
  device2.WriteCommandToSlot(Cmd2(0x33, 0x44));

  hw.Can1().error_state.bus_off = true;
  manager.SendOnce();

  EXPECT_EQ(hw.Can1().sent.size(), 0u);
  ASSERT_EQ(hw.Can2().sent.size(), 1u);
  EXPECT_EQ(hw.Can2().Last().id, 0x300u);

  EXPECT_TRUE(manager.IsBusOff("can1"));
  EXPECT_FALSE(manager.IsBusOff("can2"));
  EXPECT_EQ(manager.GetBusOffCount("can1"), 1u);
  EXPECT_EQ(manager.GetBusOffCount("can2"), 0u);

  manager.OnMonitor();  // 变化上报不应崩溃
}

TEST(CanManagerBusOff, UnknownAliasReportsQuietDefaults)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 100u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});

  EXPECT_EQ(manager.GetBusOffCount("can9"), 0u);
  EXPECT_FALSE(manager.IsBusOff("can9"));
}

}  // namespace
