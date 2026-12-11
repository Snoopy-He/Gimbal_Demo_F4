// 接收注册与路由 / Receive registration and routing

#include <gtest/gtest.h>

#include "CanManager.hpp"
#include "support/fake_hardware.hpp"
#include "support/test_clock.hpp"
#include "support/test_device.hpp"

namespace
{

using Module::CanManager::FilterConfig;
using Module::CanManager::FrameKind;
using TestSupport::FakeHardware;
using TestSupport::MakeTxSpec;
using TestSupport::TestDevice;

CanManager MakeManager(std::initializer_list<CanManager::CANBus> buses)
{
  return CanManager(buses, 10u, 1024u, LibXR::Thread::Priority::LOW, false);
}

/// 一个匹配单个标识的过滤器 / A filter matching exactly one ID
FilterConfig ExactId(uint32_t id, LibXR::CAN::Type type = LibXR::CAN::Type::STANDARD)
{
  FilterConfig filter{};
  filter.mode = LibXR::CAN::FilterMode::ID_RANGE;
  filter.type = type;
  filter.start_id_mask = id;
  filter.end_id_mask = id;
  return filter;
}

const std::byte PAYLOAD[4] = {std::byte{0xAA}, std::byte{0xBB}, std::byte{0xCC},
                              std::byte{0xDD}};

TEST(CanManagerReceive, RegisteredDeviceReceivesMatchingFrame)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x201u, 0u, 4u, 20u), ExactId(0x200u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();

  hw.Can1().InjectClassic(0x200u, LibXR::CAN::Type::STANDARD, PAYLOAD, 4u);

  ASSERT_EQ(device.rx_records.size(), 1u);
  const auto& record = device.rx_records[0];
  EXPECT_EQ(record.id, 0x200u);
  EXPECT_EQ(record.type, LibXR::CAN::Type::STANDARD);
  ASSERT_EQ(record.data.size(), 4u);
  EXPECT_EQ(record.ByteAt(0), 0xAAu);
  EXPECT_EQ(record.ByteAt(3), 0xDDu);
}

TEST(CanManagerReceive, NonMatchingFrameIsNotDelivered)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x201u, 0u, 4u, 20u), ExactId(0x200u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();

  hw.Can1().InjectClassic(0x201u, LibXR::CAN::Type::STANDARD, PAYLOAD, 4u);

  EXPECT_EQ(device.rx_records.size(), 0u);
}

TEST(CanManagerReceive, MultipleDevicesReceiveTheSameFrame)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x201u, 0u, 4u, 20u), ExactId(0x200u));
  TestDevice device2(MakeTxSpec(0x202u, 0u, 4u, 20u), ExactId(0x200u));
  auto manager =
      MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});
  manager.RegisterCallbacks();

  hw.Can1().InjectClassic(0x200u, LibXR::CAN::Type::STANDARD, PAYLOAD, 2u);

  ASSERT_EQ(device1.rx_records.size(), 1u);
  ASSERT_EQ(device2.rx_records.size(), 1u);
  EXPECT_EQ(device1.rx_records[0].id, 0x200u);
  EXPECT_EQ(device2.rx_records[0].id, 0x200u);
}

TEST(CanManagerReceive, DeviceWithoutFilterIsNeverCalled)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device1(MakeTxSpec(0x201u, 0u, 4u, 20u), ExactId(0x200u));
  TestDevice device2(MakeTxSpec(0x202u, 0u, 4u, 20u), std::nullopt);
  auto manager =
      MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device1, &device2}, "can1")});
  manager.RegisterCallbacks();

  hw.Can1().InjectClassic(0x200u, LibXR::CAN::Type::STANDARD, PAYLOAD, 1u);

  EXPECT_EQ(device1.rx_records.size(), 1u);
  EXPECT_EQ(device2.rx_records.size(), 0u);
}

TEST(CanManagerReceive, MaskModeFilteringWorks)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  FilterConfig filter{};
  filter.mode = LibXR::CAN::FilterMode::ID_MASK;
  filter.type = LibXR::CAN::Type::STANDARD;
  // ID_MASK 模式的判定是 (id & start_id_mask) == end_id_mask：
  // start_id_mask 是掩码，end_id_mask 才是期望值，命名容易读反
  filter.start_id_mask = 0x7F0u;  // 掩码：低 4 位任意
  filter.end_id_mask = 0x200u;    // 期望值
  TestDevice device(MakeTxSpec(0x201u, 0u, 4u, 20u), filter);
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();

  hw.Can1().InjectClassic(0x205u, LibXR::CAN::Type::STANDARD, PAYLOAD, 1u);
  hw.Can1().InjectClassic(0x215u, LibXR::CAN::Type::STANDARD, PAYLOAD, 1u);  // 掩码外

  ASSERT_EQ(device.rx_records.size(), 1u);
  EXPECT_EQ(device.rx_records[0].id, 0x205u);
}

TEST(CanManagerReceive, RangeModeFilteringWorks)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  FilterConfig filter{};
  filter.mode = LibXR::CAN::FilterMode::ID_RANGE;
  filter.type = LibXR::CAN::Type::STANDARD;
  filter.start_id_mask = 0x200u;
  filter.end_id_mask = 0x2FFu;
  TestDevice device(MakeTxSpec(0x201u, 0u, 4u, 20u), filter);
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  manager.RegisterCallbacks();

  hw.Can1().InjectClassic(0x250u, LibXR::CAN::Type::STANDARD, PAYLOAD, 1u);
  hw.Can1().InjectClassic(0x300u, LibXR::CAN::Type::STANDARD, PAYLOAD, 1u);  // 区间外

  ASSERT_EQ(device.rx_records.size(), 1u);
  EXPECT_EQ(device.rx_records[0].id, 0x250u);
}

TEST(CanManagerReceive, NothingIsDeliveredBeforeRegisterCallbacks)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x201u, 0u, 4u, 20u), ExactId(0x200u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});
  (void)manager;  // 刻意不注册

  hw.Can1().InjectClassic(0x200u, LibXR::CAN::Type::STANDARD, PAYLOAD, 1u);

  EXPECT_EQ(device.rx_records.size(), 0u);
}

TEST(CanManagerReceive, RegisterCallbacksIsIdempotent)
{
  // 重复注册会让同一帧回调跑多遍，设备被重复喂数据
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x201u, 0u, 4u, 20u), ExactId(0x200u));
  auto manager = MakeManager({CanManager::CANBus::Classic(hw.Can1(), {&device}, "can1")});

  manager.RegisterCallbacks();
  manager.RegisterCallbacks();
  manager.RegisterCallbacks();

  hw.Can1().InjectClassic(0x200u, LibXR::CAN::Type::STANDARD, PAYLOAD, 1u);

  EXPECT_EQ(device.rx_records.size(), 1u);
}

TEST(CanManagerReceive, FdBusDeliversFdFrames)
{
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice device(MakeTxSpec(0x201u, 0u, 16u, 20u), ExactId(0x200u));
  auto manager = MakeManager({CanManager::CANBus::FD(hw.CanFd(), {&device}, "canfd")});
  manager.RegisterCallbacks();

  std::byte payload[16]{};
  payload[15] = std::byte{0x5A};
  hw.CanFd().InjectFd(0x200u, LibXR::CAN::Type::STANDARD, payload, 16u);

  ASSERT_EQ(device.rx_records.size(), 1u);
  EXPECT_EQ(device.rx_records[0].data.size(), 16u);
  EXPECT_EQ(device.rx_records[0].ByteAt(15), 0x5Au);
}

TEST(CanManagerReceive, ExtendedFramesRouteOnTheirOwnChain)
{
  // 标准与扩展是两条独立的订阅链，标识相同也不应互相串扰
  TestClock::Set(1000u);

  FakeHardware hw;
  TestDevice standard_device(MakeTxSpec(0x201u, 0u, 4u, 20u), ExactId(0x200u));
  TestDevice extended_device(MakeTxSpec(0x202u, 0u, 4u, 20u),
                             ExactId(0x200u, LibXR::CAN::Type::EXTENDED));
  auto manager = MakeManager(
      {CanManager::CANBus::Classic(hw.Can1(), {&standard_device, &extended_device}, "can1")});
  manager.RegisterCallbacks();

  hw.Can1().InjectClassic(0x200u, LibXR::CAN::Type::EXTENDED, PAYLOAD, 4u);

  EXPECT_EQ(standard_device.rx_records.size(), 0u);
  EXPECT_EQ(extended_device.rx_records.size(), 1u);
}

}  // namespace
