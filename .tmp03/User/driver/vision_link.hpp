// 视觉传输驱动：负责 UART 收发、线程和重连状态，不解释业务控制。
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include "driver/vision_protocol.hpp"
#include "libxr.hpp"
#include "uart.hpp"

namespace drv
{
// 应用层显式初始化，独立线程收发；无需注册为框架模块。
class VisionLink
{
 public:
  struct Snapshot
  {
    vision::Received received{};
    vision::Received active_received{}; // 最近一帧 mode == 1 的有效视觉命令，防止同周期被 mode == 0 覆盖。
    uint32_t rx_rejected = 0, tx_accepted = 0, tx_errors = 0;
    uint32_t tx_full = 0, tx_busy = 0;
    bool bound = false, connected = false;
  };
  VisionLink(LibXR::HardwareContainer& hw,
             const char* uart_alias, bool command_timeout_enabled,
             uint32_t timeout_ms, uint32_t state_period_ms,
             uint32_t tx_completion_timeout_ms, uint32_t reconnect_delay_ms,
             uint32_t recovery_backoff_ms, uint32_t link_activity_timeout_ms,
             bool auto_recovery_enabled = false);
  void SetState(const vision::State& state, uint32_t sampled_ms);
  // 视觉模式重新开启时丢弃旧命令并重新检查当前 USB 会话。
  void RequestSessionReset()
  {
    reset_requested_.store(true, std::memory_order_release);
  }
  Snapshot ReadSnapshot();
  static VisionLink* Instance() { return instance_.load(std::memory_order_acquire); }
 private:
  static void ThreadEntry(VisionLink* self);
  void Pump(uint32_t now);
  LibXR::UART* uart_ = nullptr;
  LibXR::Mutex mutex_;
  LibXR::Thread thread_;
  LibXR::Semaphore read_sem_;
  LibXR::ReadOperation read_op_{read_sem_, 0};
  // 姿态是连续流数据；同一时刻只保留一笔发送，完成后才提交下一帧。
  LibXR::WriteOperation write_op_{};
  std::atomic<bool> connected_{false};
  std::atomic<bool> reset_requested_{false};
  std::atomic<uint32_t> transport_generation_{0};
  uint32_t pump_generation_ = 0, received_generation_ = 0, active_generation_ = 0;
  vision::Parser parser_;
  vision::State state_{};
  Snapshot snapshot_{};
  uint32_t sampled_ms_ = 0, last_tx_ms_ = 0, last_tx_attempt_ms_ = 0;
  uint32_t tx_submitted_ms_ = 0, tx_completion_marker_ = 0;
  uint32_t tx_failure_started_ms_ = 0, last_recovery_request_ms_ = 0;
  uint32_t timeout_ms_, state_period_ms_, tx_completion_timeout_ms_;
  uint32_t reconnect_delay_ms_, recovery_backoff_ms_, link_activity_timeout_ms_;
  bool command_timeout_enabled_, auto_recovery_enabled_;
  bool have_state_ = false, was_bound_ = false, tx_pending_ = false;
  static inline std::atomic<VisionLink*> instance_{nullptr};
};
} // 驱动命名空间结束。
