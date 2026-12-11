#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <thread>
#include <vector>

#include "Details/DT7/DT7.hpp"
#include "RemoteControl.hpp"
#include "libxr_assert.hpp"

namespace
{
thread_local bool feeding_uart = false;

struct Decoder
{
  static constexpr std::size_t FrameSize = 4;
  static inline std::atomic<bool> paused{false};
  static inline std::atomic<bool> entered{false};
  static inline std::atomic<bool> pause_after_pop{false};
  struct ProcessedType
  {
    std::size_t frames = 0;
    std::array<std::byte, FrameSize> last{};
  };

  ProcessedType SBUSToRC(LibXR::SPSCQueue<std::byte>& queue)
  {
    REQUIRE(!feeding_uart);
    if (!pause_after_pop.load())
    {
      Pause();
    }
    std::byte head{};
    REQUIRE(queue.Peek(head) == LibXR::ErrorCode::OK);
    if (head != std::byte{0x0f})
    {
      REQUIRE(queue.Pop(head) == LibXR::ErrorCode::OK);
      return data;
    }
    REQUIRE(queue.PopBatch(data.last.data(), FrameSize) == LibXR::ErrorCode::OK);
    if (pause_after_pop.load())
    {
      Pause();
    }
    ++data.frames;
    return data;
  }

  ProcessedType GetProcessedData() { return data; }
  static void Pause()
  {
    entered = true;
    while (paused.load())
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  ProcessedType data{};
};

class FakeReadPort : public LibXR::ReadPort
{
 public:
  FakeReadPort() : LibXR::ReadPort(256) {}
  std::atomic<bool> complete_while_dequeuing{false};

 protected:
  void OnReadQueueSpaceAvailable(bool) override
  {
    if (complete_while_dequeuing.exchange(false))
    {
      std::thread producer(
          [&]
          {
            const uint8_t bytes[] = {1, 2, 3};
            auto queue = GetReadQueue(true);
            const auto result = queue.PushBatch(bytes, sizeof(bytes));
            queue.Publish();
            REQUIRE(result == LibXR::ErrorCode::OK);
          });
      producer.join();
    }
  }
};

struct FakeUART : LibXR::UART
{
  FakeUART() : UART(&port, static_cast<LibXR::WritePort*>(nullptr)) {}
  LibXR::ErrorCode SetConfig(Configuration, bool = false) override { return LibXR::ErrorCode::OK; }

  void Feed(const std::vector<uint8_t>& bytes, bool in_isr = true)
  {
    feeding_uart = true;
    auto queue = port.GetReadQueue(in_isr);
    const auto result = queue.PushBatch(bytes.data(), bytes.size());
    queue.Publish();
    REQUIRE(result == LibXR::ErrorCode::OK);
    feeding_uart = false;
  }

  FakeReadPort port;
};

template <typename Predicate>
void WaitUntil(Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!predicate())
  {
    REQUIRE(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

void InstallFatalExit()
{
  LibXR::Assert::RegisterFatalErrorCallback(LibXR::Assert::FatalCallback::Create(
      [](bool, void*, const char*, uint32_t) { std::_Exit(42); },
      static_cast<void*>(nullptr)));
}

// 模块线程是常驻线程。每个场景在独立子进程运行，退出进程结束线程，
// 不为测试引入产品侧的停机接口，也不在活跃回调期间析构模块。
struct Rig
{
  FakeUART uart;
  RemoteControl<Decoder>* module = nullptr;

  void Start()
  {
    module = new RemoteControl<Decoder>(uart, "/remote_test", 1024,
                                        LibXR::Thread::Priority::MEDIUM);
  }
  void WaitPending()
  {
    WaitUntil([&] { return uart.port.Size() == 0; });
  }
  void WaitFrames(std::size_t count)
  {
    WaitUntil([&] { return module->GetProcessedData().frames == count; });
  }
};

TEST(RemoteControlReceive, PartialThenExactFrameWakesDecoderOutsideCallback)
{
  EXPECT_EXIT(
      {
        InstallFatalExit();
        auto* rig = new Rig;
        rig->Start();
        rig->WaitPending();
        rig->uart.Feed({0x0f, 1});
        REQUIRE(rig->module->GetProcessedData().frames == 0);
        REQUIRE(rig->uart.port.Size() == 0);
        rig->uart.Feed({2, 3});
        rig->WaitFrames(1);
        REQUIRE(rig->module->GetProcessedData().last[3] == std::byte{3});
        rig->WaitPending();
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(RemoteControlReceive, BufferedFramesCompleteSynchronouslyWithoutRecursiveRearm)
{
  EXPECT_EXIT(
      {
        InstallFatalExit();
        Decoder::paused = true;
        auto* rig = new Rig;
        std::vector<uint8_t> bytes;
        for (uint8_t i = 0; i < 60; ++i)
        {
          bytes.insert(bytes.end(), {0x0f, i, 2, 3});
        }
        rig->uart.Feed(bytes, false);
        rig->Start();
        REQUIRE(rig->module->DroppedByteCount() == 56 * Decoder::FrameSize);
        Decoder::paused = false;
        rig->WaitFrames(4);
        REQUIRE(rig->module->GetProcessedData().last[1] == std::byte{3});
        rig->WaitPending();
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(RemoteControlReceive, ResynchronizationReadsOnlyMissingTailBytes)
{
  EXPECT_EXIT(
      {
        InstallFatalExit();
        auto* rig = new Rig;
        rig->Start();
        rig->WaitPending();
        rig->uart.Feed({0xff, 0x0f, 1, 2});
        rig->WaitPending();
        rig->uart.Feed({3});
        rig->WaitFrames(1);
        REQUIRE(rig->module->GetProcessedData().last[3] == std::byte{3});
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(RemoteControlReceive, MonitorWhileWaitingDoesNotDuplicateRead)
{
  EXPECT_EXIT(
      {
        InstallFatalExit();
        auto* rig = new Rig;
        rig->Start();
        for (int i = 0; i < 10; ++i)
        {
          rig->module->OnMonitor();
        }
        REQUIRE(rig->module->GetProcessedData().frames == 0);
        rig->uart.Feed({0x0f, 4, 5, 6});
        rig->WaitFrames(1);
        REQUIRE(rig->module->GetProcessedData().last[3] == std::byte{6});
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(RemoteControlReceive, SlowDecoderDoesNotStopReceiveAndFullQueueDropsNewBytes)
{
  EXPECT_EXIT(
      {
        InstallFatalExit();
        Decoder::paused = true;
        auto* rig = new Rig;
        rig->Start();
        rig->uart.Feed({0x0f, 0, 2, 3});
        WaitUntil([] { return Decoder::entered.load(); });
        for (uint8_t i = 1; i < 6; ++i)
        {
          rig->uart.Feed({0x0f, i, 2, 3});
          REQUIRE(rig->uart.port.Size() == 0);
        }
        REQUIRE(rig->module->DroppedByteCount() == 8);
        Decoder::paused = false;
        rig->WaitFrames(4);
        REQUIRE(rig->module->GetProcessedData().last[1] == std::byte{3});
        rig->uart.Feed({0x0f, 6, 2, 3});
        rig->WaitFrames(5);
        REQUIRE(rig->module->GetProcessedData().last[1] == std::byte{6});
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(RemoteControlReceive, NewBytesCanArriveWhileDecoderProcessesPoppedFrame)
{
  EXPECT_EXIT(
      {
        InstallFatalExit();
        Decoder::paused = true;
        Decoder::pause_after_pop = true;
        auto* rig = new Rig;
        rig->Start();
        rig->uart.Feed({0x0f, 1, 2, 3});
        WaitUntil([] { return Decoder::entered.load(); });
        rig->uart.Feed({0x0f, 4, 5, 6, 0x0f, 7, 8, 9});
        REQUIRE(rig->module->DroppedByteCount() == 0);
        Decoder::paused = false;
        rig->WaitFrames(3);
        REQUIRE(rig->module->GetProcessedData().last[3] == std::byte{9});
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(RemoteControlReceive, ConcurrentCompletionDuringSubmissionIsHandedBackToSubmitter)
{
  EXPECT_EXIT(
      {
        InstallFatalExit();
        auto* rig = new Rig;
        rig->uart.Feed({0x0f}, false);
        rig->uart.port.complete_while_dequeuing = true;
        rig->Start();
        rig->WaitFrames(1);
        REQUIRE(rig->module->DroppedByteCount() == 0);
        REQUIRE(rig->module->GetProcessedData().last[3] == std::byte{3});
        rig->WaitPending();
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}
TEST(RemoteControlReceive, DT7DecodesThroughUartCallbackAndWorker)
{
  EXPECT_EXIT(
      {
        InstallFatalExit();
        auto* rig = new Rig;
        auto* module = new RemoteControl<Module::Remote::DT7::Remote>(
            rig->uart, "/remote_test", 1024,
            LibXR::Thread::Priority::MEDIUM);
        rig->uart.Feed({0x00, 0x04, 0x20, 0x00, 0x01, 0xd8, 0, 0, 0});
        REQUIRE(module->GetProcessedData().rc.s[0] == Module::Remote::DT7::UNKNOW);
        rig->uart.Feed({0, 0, 0, 0, 0, 0, 0, 0x00, 0x04});
        WaitUntil(
            [&]
            { return module->GetProcessedData().rc.s[0] == Module::Remote::DT7::UP; });
        REQUIRE(module->GetProcessedData().rc.s[1] == Module::Remote::DT7::MID);
        REQUIRE(module->GetProcessedData().rc.ch[4] == 0);
        REQUIRE(module->DroppedByteCount() == 0);
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}
}  // namespace
