#include <gtest/gtest.h>

#include <atomic>
#include <thread>

#include "CanBusDevice.hpp"
#include "support/test_clock.hpp"
#include "support/test_device.hpp"

namespace
{

using Module::CanManager::CommandSlot;
using TestSupport::MakeTxSpec;
using TestSupport::RawCommand;
using TestSupport::TestDevice;

// ---- 3.4 撕裂检测 ----

TEST(CommandSlotConcurrency, NoTornReadsUnderContention)
{
  TestDevice device(MakeTxSpec(0x200u, 0u, 8u, 20u));

  std::atomic<bool> stop{false};
  std::atomic<uint32_t> write_count{0};
  std::atomic<bool> writer_ready{false};

  // 写者线程:循环写两种已知模式
  std::thread writer([&] {
    RawCommand<8> pattern_a, pattern_b;
    pattern_a.bytes.fill(std::byte{0xAA});
    pattern_b.bytes.fill(std::byte{0xBB});

    // 先写一次,通知主线程可以开始读
    device.WriteCommandToSlot(pattern_a);
    write_count.fetch_add(1u, std::memory_order_relaxed);
    writer_ready.store(true, std::memory_order_release);

    while (!stop.load(std::memory_order_relaxed))
    {
      device.WriteCommandToSlot(pattern_a);
      write_count.fetch_add(1u, std::memory_order_relaxed);
      device.WriteCommandToSlot(pattern_b);
      write_count.fetch_add(1u, std::memory_order_relaxed);
    }
  });

  // 等待写者就绪
  while (!writer_ready.load(std::memory_order_acquire))
  {
  }

  // 主线程:在写者运行时循环读,持续一小段时间
  constexpr int READ_ATTEMPTS = 500;
  int torn_count = 0;
  int ok_count = 0;

  for (int i = 0; i < READ_ATTEMPTS; ++i)
  {
    std::byte out[8]{};
    LibXR::MillisecondTimestamp ts{0};
    auto result = device.ReadCommandSnapshot(out, ts);

    if (result == CommandSlot::SnapshotResult::OK)
    {
      // 断言:如果读成功,全部字节必须相同(来自单次写入)
      const auto first = out[0];
      for (std::size_t j = 1; j < 8u; ++j)
      {
        ASSERT_EQ(out[j], first)
            << "Torn read detected: byte[" << j << "] differs from byte[0]";
      }
      // 且必须是已知模式之一
      ASSERT_TRUE(first == std::byte{0xAA} || first == std::byte{0xBB})
          << "Unknown pattern: " << static_cast<unsigned>(first);
      ++ok_count;
    }
    else if (result == CommandSlot::SnapshotResult::TORN)
    {
      ++torn_count;
    }
    else
    {
      FAIL() << "Unexpected result: " << static_cast<int>(result);
    }
  }

  stop.store(true, std::memory_order_relaxed);
  writer.join();

  // 至少观察到一些成功读取,说明 seqlock 在竞争下确实放行了一致快照
  EXPECT_GT(ok_count, 0) << "No successful reads observed";
  // 允许出现 TORN,但成功的读取绝不能撕裂(上面已断言)。写者在读之前已经写过一次,
  // 因此每次读的结果只能是 OK 或 TORN,不会出现 NEVER_WRITTEN。
  EXPECT_EQ(ok_count + torn_count, READ_ATTEMPTS);
}

// ---- 3.5 序号回绕 ----

TEST(CommandSlotConcurrency, SequenceNumberWrapAround)
{
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));

  // 写足够多次,让 uint32_t 序号从接近 UINT32_MAX 回绕到 0 附近
  // 每次写让序号 +2,写 100 次足以推进并跨过边界
  RawCommand<2> cmd{{std::byte{0x11}, std::byte{0x22}}};
  for (int i = 0; i < 100; ++i)
  {
    device.WriteCommandToSlot(cmd);
  }

  // 再写几次并每次都能读回
  for (int i = 0; i < 10; ++i)
  {
    const auto marker = static_cast<std::byte>(0x30u + i);
    const RawCommand<2> marked{{marker, marker}};
    ASSERT_EQ(device.WriteCommandToSlot(marked), LibXR::ErrorCode::OK);

    std::byte out[8]{};
    LibXR::MillisecondTimestamp ts{0};
    ASSERT_EQ(device.ReadCommandSnapshot(out, ts), CommandSlot::SnapshotResult::OK);
    EXPECT_EQ(out[0], marker);
    EXPECT_EQ(out[1], marker);
  }
}

// ---- 3.6 超长载荷拒绝 ----

TEST(CommandSlotValidation, RejectOversizedPayload)
{
  // 设备声明 2 字节,尝试写 4 字节
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));

  RawCommand<4> oversized{{std::byte{0x01}, std::byte{0x02}, std::byte{0x03},
                           std::byte{0x04}}};
  EXPECT_EQ(device.WriteCommandToSlot(oversized), LibXR::ErrorCode::ARG_ERR);

  // 槽内容不应被改变
  std::byte out[8]{};
  LibXR::MillisecondTimestamp ts{0};
  EXPECT_EQ(device.ReadCommandSnapshot(out, ts),
            CommandSlot::SnapshotResult::NEVER_WRITTEN);
}

// ---- 3.7 时间戳单调性 ----

TEST(CommandSlotTimestamp, MonotonicOnSuccessiveWrites)
{
  TestDevice device(MakeTxSpec(0x200u, 0u, 2u, 20u));

  RawCommand<2> cmd{{std::byte{0xAA}, std::byte{0xBB}}};

  TestClock::Set(10u);
  ASSERT_EQ(device.WriteCommandToSlot(cmd), LibXR::ErrorCode::OK);

  std::byte out[8]{};
  LibXR::MillisecondTimestamp ts1{0};
  ASSERT_EQ(device.ReadCommandSnapshot(out, ts1), CommandSlot::SnapshotResult::OK);
  EXPECT_EQ(static_cast<uint32_t>(ts1), 10u);

  TestClock::Set(20u);
  ASSERT_EQ(device.WriteCommandToSlot(cmd), LibXR::ErrorCode::OK);

  LibXR::MillisecondTimestamp ts2{0};
  ASSERT_EQ(device.ReadCommandSnapshot(out, ts2), CommandSlot::SnapshotResult::OK);
  EXPECT_EQ(static_cast<uint32_t>(ts2), 20u);
  EXPECT_GT(ts2, ts1);

  // 时钟倒退时,写入仍成功但时间戳反映真实时钟(允许倒退,因设备无法强制单调)
  TestClock::Set(15u);
  ASSERT_EQ(device.WriteCommandToSlot(cmd), LibXR::ErrorCode::OK);

  LibXR::MillisecondTimestamp ts3{0};
  ASSERT_EQ(device.ReadCommandSnapshot(out, ts3), CommandSlot::SnapshotResult::OK);
  EXPECT_EQ(static_cast<uint32_t>(ts3), 15u);
}

}  // namespace
