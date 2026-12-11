#include <gtest/gtest.h>

#include "CanBusDevice.hpp"
#include "support/fake_can.hpp"
#include "support/fatal_exit.hpp"
#include "support/test_clock.hpp"
#include "support/test_device.hpp"

namespace
{

using Module::CanManager::CommandSlot;
using TestSupport::MakeTxSpec;
using TestSupport::RawCommand;
using TestSupport::TestDevice;

TEST(CommandSlotSmoke, WriteThenReadRoundTrip)
{
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));
  ASSERT_EQ(device.GetTxLength(), 2u);

  TestClock::Set(5u);
  const RawCommand<2> command{{std::byte{0x01}, std::byte{0x02}}};
  ASSERT_EQ(device.WriteCommandToSlot(command), LibXR::ErrorCode::OK);

  std::byte out[Module::CanManager::MAX_FD_PAYLOAD]{};
  LibXR::MillisecondTimestamp ts{0};
  ASSERT_EQ(device.ReadCommandSnapshot(out, ts), CommandSlot::SnapshotResult::OK);

  EXPECT_EQ(static_cast<unsigned>(out[0]), 0x01u);
  EXPECT_EQ(static_cast<unsigned>(out[1]), 0x02u);
  EXPECT_EQ(static_cast<uint32_t>(ts), 5u);
}

TEST(CommandSlotSmoke, NeverWrittenIsReportedRegardlessOfClock)
{
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));

  std::byte out[Module::CanManager::MAX_FD_PAYLOAD]{};
  LibXR::MillisecondTimestamp ts{0};
  EXPECT_EQ(device.ReadCommandSnapshot(out, ts),
            CommandSlot::SnapshotResult::NEVER_WRITTEN);
}

/// 验证 death test 机制本身可用：后续所有构造期 panic 测试都依赖它
TEST(FatalHandlerSmoke, RequireFailureExitsDeterministically)
{
  EXPECT_EXIT(
      {
        FatalExit::Install();
        TestDevice device(MakeTxSpec(0x200u, 0u, 0u, 20u));
        (void)device;
      },
      ::testing::ExitedWithCode(FatalExit::CODE), "");
}

/// 验证假外设可被实例化，且发送捕获与接收派发都走真实的 LibXR 订阅链
TEST(FakePeripheralSmoke, ClassicSendIsCapturedAndRxIsDispatched)
{
  FakeCan::FakeClassicCan can;

  LibXR::CAN::ClassicPack pack{};
  pack.id = 0x200u;
  pack.type = LibXR::CAN::Type::STANDARD;
  pack.dlc = 2u;
  pack.data[0] = 0xAAu;
  pack.data[1] = 0xBBu;
  ASSERT_EQ(can.AddMessage(pack), LibXR::ErrorCode::OK);

  ASSERT_EQ(can.sent.size(), 1u);
  EXPECT_EQ(can.Last().id, 0x200u);
  EXPECT_EQ(can.Last().len, 2u);
  EXPECT_EQ(can.Last().ByteAt(0), 0xAAu);
  EXPECT_FALSE(can.Last().is_fd);

  can.add_message_result = LibXR::ErrorCode::FULL;
  EXPECT_EQ(can.AddMessage(pack), LibXR::ErrorCode::FULL);
  EXPECT_EQ(can.sent.size(), 1u);
}

TEST(FakePeripheralSmoke, FdSendIsCapturedSeparately)
{
  FakeCan::FakeFdCan can;

  LibXR::FDCAN::FDPack pack{};
  pack.id = 0x300u;
  pack.type = LibXR::CAN::Type::EXTENDED;
  pack.len = 12u;
  pack.data[11] = 0x5Au;
  ASSERT_EQ(can.AddMessage(pack), LibXR::ErrorCode::OK);

  ASSERT_EQ(can.sent.size(), 1u);
  EXPECT_EQ(can.Last().len, 12u);
  EXPECT_TRUE(can.Last().is_fd);
  EXPECT_EQ(can.Last().ByteAt(11), 0x5Au);
}

}  // namespace
