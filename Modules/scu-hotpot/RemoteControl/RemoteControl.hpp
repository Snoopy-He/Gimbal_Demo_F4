#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: UART 批量接收与异步遥控器解码
depends: []
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <array>
#include <atomic>

#include "Details/DT7/DT7.hpp"
#include "Details/ET08A/ET08A.hpp"
#include "Details/remote.hpp"
#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "mutex.hpp"
#include "operation.hpp"
#include "semaphore.hpp"
#include "spsc_queue.hpp"
#include "thread.hpp"
#include "topic.hpp"
#include "uart.hpp"

template <Module::Remote::Remote T>
class RemoteControl
{
  static_assert(T::FrameSize > 0, "Remote frame size must be positive");

 public:
  RemoteControl(LibXR::UART& sbus_uart, const char* topic_name = "/remote",
                std::size_t thread_stack = 1024,
                LibXR::Thread::Priority priority = LibXR::Thread::Priority::MEDIUM)
      : sbus_handler_(&sbus_uart),
        read_callback_(LibXR::ReadOperation::Callback::Create(OnRead, this)),
        read_op_(read_callback_),
        queue_(4 * T::FrameSize),
        remote_topic_(CreateFeedbackTopic(topic_name))
  {
    REQUIRE(sbus_handler_->read_port_ != nullptr);
    REQUIRE(sbus_handler_->read_port_->Readable());
    REQUIRE(sbus_handler_->read_port_->Capacity() >= T::FrameSize);
    thread_.Create(this, ThreadEntry, "remote_control", thread_stack, priority);
    OnRead(false, this, LibXR::ErrorCode::PENDING);
  }

  void OnMonitor()
  {
    auto expected = ReceiveState::RETRY;
    if (receive_state_.compare_exchange_strong(expected, ReceiveState::IDLE))
    {
      OnRead(false, this, LibXR::ErrorCode::PENDING);
    }
  }

  uint32_t DroppedByteCount() const { return dropped_bytes_.load(); }

  // 仅供线程调用；返回副本，避免与解码线程并发访问 remote_。
  auto GetProcessedData()
  {
    LibXR::Mutex::LockGuard lock(remote_mutex_);
    return remote_.GetProcessedData();
  }

 private:
  enum class ReceiveState : uint32_t
  {
    IDLE,       // 没有回调执行，允许下一次完成回调接管。
    ACTIVE,     // 正在处理回调或提交读取。
    COMPLETED,  // 提交期间已完成，交给当前回调循环处理。
    RETRY       // 读取失败，等待 OnMonitor 重试。
  };

  static void OnRead(bool in_isr, RemoteControl* self, LibXR::ErrorCode result)
  {
    // PENDING 仅作为首次启动/监控重试的入口标记，不代表收到数据。
    self->read_result_ = result;
    if (self->receive_state_.exchange(ReceiveState::COMPLETED) != ReceiveState::IDLE)
    {
      // 同步完成或 ISR 抢占提交者时，只登记完成，由当前执行者继续处理。
      return;
    }

    while (true)
    {
      if (self->read_result_ == LibXR::ErrorCode::OK)
      {
        if (self->queue_.PushBatch(self->read_buffer_.data(), self->read_size_) !=
            LibXR::ErrorCode::OK)
        {
          // ISR 仅作为生产者，队列满时丢新批次，不 Pop/Reset 消费者的数据。
          self->dropped_bytes_.fetch_add(static_cast<uint32_t>(self->read_size_));
        }
        if (self->queue_.Size() >= T::FrameSize)
        {
          self->read_ready_.PostFromCallback(in_isr);
        }
      }
      else if (self->read_result_ != LibXR::ErrorCode::PENDING)
      {
        // 失败时停止回调链，避免在 ISR 中无限重试不可用的后端。
        self->receive_state_.store(ReceiveState::RETRY);
        return;
      }

      // 无积压时等一个字节，有数据时批量搬运；不依赖解码线程的队列进度。
      self->read_size_ = std::clamp(self->sbus_handler_->read_port_->Size(),
                                    std::size_t{1}, T::FrameSize);
      self->receive_state_.store(ReceiveState::ACTIVE);
      const auto read_result = self->sbus_handler_->Read(
          {self->read_buffer_.data(), self->read_size_}, self->read_op_, in_isr);
      auto expected = ReceiveState::ACTIVE;
      const auto next =
          read_result == LibXR::ErrorCode::OK ? ReceiveState::IDLE : ReceiveState::RETRY;
      if (self->receive_state_.compare_exchange_strong(expected, next))
      {
        return;
      }
      // 完成回调已登记结果；原地处理，避免缓冲数据导致递归栈增长。
    }
  }

  static void ThreadEntry(RemoteControl* self)
  {
    while (true)
    {
      REQUIRE(self->read_ready_.Wait() == LibXR::ErrorCode::OK);
      while (self->queue_.Size() >= T::FrameSize)
      {
        LibXR::Mutex::LockGuard lock(self->remote_mutex_);
        (void)self->remote_.SBUSToRC(self->queue_);
      }
      auto remote_data = self->GetProcessedData();
      self->remote_topic_.Publish(remote_data);
    }
  }

  static LibXR::Topic CreateFeedbackTopic(const char* name)
  {
    REQUIRE(name != nullptr);
    return LibXR::Topic::CreateTopic<typename T::ProcessedType>(name);
  }

  T remote_{};
  LibXR::UART* sbus_handler_;
  LibXR::ReadOperation::Callback read_callback_;
  LibXR::ReadOperation read_op_;
  LibXR::SPSCQueue<std::byte> queue_;
  std::array<std::byte, T::FrameSize> read_buffer_{};
  std::size_t read_size_ = 0;
  LibXR::ErrorCode read_result_ = LibXR::ErrorCode::OK;
  std::atomic<ReceiveState> receive_state_{ReceiveState::IDLE};
  std::atomic<uint32_t> dropped_bytes_{0};
  LibXR::Semaphore read_ready_{0};
  LibXR::Mutex remote_mutex_;
  LibXR::Thread thread_;
  LibXR::Topic remote_topic_;
};
