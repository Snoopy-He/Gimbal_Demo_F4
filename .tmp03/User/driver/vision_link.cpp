// 视觉传输实现：保持原超时、重连和单笔发送语义。
#include "driver/vision_link.hpp"

#include <algorithm>
#include <cmath>

#include "config/vision_config.hpp"
#include "driver/usb_cdc.hpp"

namespace drv
{
VisionLink::VisionLink(LibXR::HardwareContainer& hw,
                       const char* alias, bool command_timeout_enabled,
                       uint32_t timeout_ms, uint32_t state_period_ms,
                       uint32_t tx_completion_timeout_ms, uint32_t reconnect_delay_ms,
                       uint32_t recovery_backoff_ms, uint32_t link_activity_timeout_ms,
                       bool auto_recovery_enabled)
    : uart_(hw.Find<LibXR::UART>(alias)), timeout_ms_(timeout_ms),
      state_period_ms_(state_period_ms),
      tx_completion_timeout_ms_(tx_completion_timeout_ms),
      reconnect_delay_ms_(reconnect_delay_ms),
      recovery_backoff_ms_(recovery_backoff_ms),
      link_activity_timeout_ms_(link_activity_timeout_ms),
      command_timeout_enabled_(command_timeout_enabled),
      auto_recovery_enabled_(auto_recovery_enabled)
{
  REQUIRE(timeout_ms > 0 && timeout_ms < 0x80000000u && state_period_ms > 0 &&
          tx_completion_timeout_ms > state_period_ms && reconnect_delay_ms > 0 &&
          recovery_backoff_ms >= tx_completion_timeout_ms &&
          link_activity_timeout_ms >= tx_completion_timeout_ms);
  REQUIRE(instance_.load() == nullptr);
  snapshot_.bound = uart_ && uart_->read_port_ && uart_->write_port_ &&
                    uart_->read_port_->Readable() && uart_->write_port_->Writable();
  instance_.store(this, std::memory_order_release);
  if (snapshot_.bound)
    thread_.Create(this, ThreadEntry, "vision_link", 2048, LibXR::Thread::Priority::MEDIUM);
  else
    XR_LOG_WARN("VisionLink: vision_uart unavailable; configure USB OTG FS Device first");
}
void VisionLink::SetState(const vision::State& state, uint32_t sampled_ms)
{
  LibXR::Mutex::LockGuard lock(mutex_);
  state_ = state; sampled_ms_ = sampled_ms; have_state_ = true;
}
VisionLink::Snapshot VisionLink::ReadSnapshot()
{
  LibXR::Mutex::LockGuard lock(mutex_);
  auto copy = snapshot_;
  const uint32_t current_generation =
      transport_generation_.load(std::memory_order_acquire);
  if (received_generation_ != current_generation) copy.received.seen = false;
  if (active_generation_ != current_generation) copy.active_received.seen = false;
  copy.connected = connected_.load(std::memory_order_acquire) && copy.bound;
  const uint32_t now = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
  if (!copy.connected ||
      (command_timeout_enabled_ && !copy.received.Fresh(now, timeout_ms_)))
  {
    copy.received.command.mode = 0;
    copy.received.command.fire = 0;
    copy.received.command.shoot_count = 0;
  }
  if (!copy.connected ||
      (command_timeout_enabled_ && !copy.active_received.Fresh(now, timeout_ms_)))
  {
    copy.active_received.seen = false;
  }
  return copy;
}
void VisionLink::ThreadEntry(VisionLink* self)
{
  while (true)
  {
    self->Pump(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));
    LibXR::Thread::Sleep(2);
  }
}
void VisionLink::Pump(uint32_t now)
{
  ServiceUsbCdc(now, reconnect_delay_ms_);
  const auto usb_state = UsbCdcGetState();
  const bool bound = UsbCdcBound();
  const bool host_ready = UsbCdcHostReady();
  const bool connected = UsbCdcConnected(now, link_activity_timeout_ms_);
  const uint32_t generation = UsbCdcGeneration();
  const uint32_t completed_packets = UsbCdcTransmittedPackets();
  connected_.store(connected, std::memory_order_release);
  transport_generation_.store(generation, std::memory_order_release);

  if (tx_pending_ && completed_packets != tx_completion_marker_)
  {
    tx_pending_ = false;
    tx_failure_started_ms_ = 0;
  }

  const bool reset_requested =
      reset_requested_.exchange(false, std::memory_order_acq_rel);
  if (generation != pump_generation_)
  {
    pump_generation_ = generation;
    parser_.Reset();
    (void)uart_->read_port_->ClearQueuedData();
    tx_pending_ = false;
    tx_failure_started_ms_ = 0;
    LibXR::Mutex::LockGuard lock(mutex_);
    snapshot_.received.seen = false;
    snapshot_.active_received.seen = false;
    last_tx_ms_ = 0;
    last_tx_attempt_ms_ = 0;
  }
  else if (reset_requested)
  {
    // 本地切入视觉模式只重置逻辑会话，不清空在途 USB 发送状态或正在接收的字节流。
    LibXR::Mutex::LockGuard lock(mutex_);
    snapshot_.received.seen = false;
    snapshot_.active_received.seen = false;
  }

  if (!bound || usb_state == UsbCdcState::RECOVERING)
  {
    parser_.Reset();
    if (was_bound_)
    {
      LibXR::Mutex::LockGuard lock(mutex_);
      snapshot_.received.seen = false;
      snapshot_.active_received.seen = false;
    }
    (void)uart_->read_port_->ClearQueuedData();
    was_bound_ = false;
    tx_pending_ = false;
    return;
  }
  was_bound_ = true;

  const bool recovery_eligible = auto_recovery_enabled_ &&
                                 (UsbCdcUnbindCount() != 0U ||
                                  UsbCdcReceivedBytes() != 0U ||
                                  completed_packets != 0U);
  auto request_recovery = [&]
  {
    if (!recovery_eligible) return;
    if (last_recovery_request_ms_ != 0U &&
        uint32_t(now - last_recovery_request_ms_) < recovery_backoff_ms_) return;
    last_recovery_request_ms_ = now;
    RequestUsbCdcRecovery();
    connected_.store(false, std::memory_order_release);
    tx_pending_ = false;
  };

  if (auto_recovery_enabled_ && tx_pending_ &&
      uint32_t(now - tx_submitted_ms_) >= tx_completion_timeout_ms_)
  {
    request_recovery();
    return;
  }

  parser_.Expire(now, 50);
  std::array<uint8_t, 128> buffer;
  const size_t count = std::min(buffer.size(), uart_->read_port_->Size());
  if (count && uart_->Read({buffer.data(), count}, read_op_) == LibXR::ErrorCode::OK)
  {
    for (size_t i = 0; i < count; ++i)
    {
      vision::Command command;
      if (!parser_.Push(buffer[i], now, command)) continue;
      LibXR::Mutex::LockGuard lock(mutex_);
      snapshot_.received.command = command;
      snapshot_.received.received_ms = now;
      ++snapshot_.received.sequence;
      snapshot_.received.seen = true;
      received_generation_ = generation;
      if (command.mode == 1u &&
          std::abs(command.pitch) <= vision_config::kMaxPitchRad &&
          std::abs(command.yaw_vel) <= vision_config::kMaxRateRadS &&
          std::abs(command.pitch_vel) <= vision_config::kMaxRateRadS &&
          std::abs(command.yaw_acc) <= vision_config::kMaxAccRadS2 &&
          std::abs(command.pitch_acc) <= vision_config::kMaxAccRadS2)
      {
        snapshot_.active_received.command = command;
        snapshot_.active_received.received_ms = now;
        ++snapshot_.active_received.sequence;
        snapshot_.active_received.seen = true;
        active_generation_ = generation;
      }
    }
  }
  vision::State state;
  bool send;
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    snapshot_.rx_rejected = parser_.Rejected();
    state = state_;
    send = have_state_ && uint32_t(now - sampled_ms_) < timeout_ms_;
  }
  if (!host_ready || !send || uint32_t(now - last_tx_ms_) < state_period_ms_) return;
  if (tx_pending_ || uint32_t(now - last_tx_attempt_ms_) < state_period_ms_) return;

  std::array<uint8_t, vision::kStateSize> bytes;
  if (!vision::Encode(state, bytes)) return;
  last_tx_attempt_ms_ = now;
  const uint32_t completion_marker = UsbCdcTransmittedPackets();
  const auto result = uart_->Write({bytes.data(), bytes.size()}, write_op_);
  LibXR::Mutex::LockGuard lock(mutex_);
  if (result == LibXR::ErrorCode::OK)
  {
    ++snapshot_.tx_accepted;
    last_tx_ms_ = now;
    tx_submitted_ms_ = now;
    tx_completion_marker_ = completion_marker;
    tx_pending_ = UsbCdcTransmittedPackets() == completion_marker;
    tx_failure_started_ms_ = 0;
  }
  else
  {
    ++snapshot_.tx_errors;
    if (result == LibXR::ErrorCode::FULL) ++snapshot_.tx_full;
    if (result == LibXR::ErrorCode::BUSY) ++snapshot_.tx_busy;
    if (tx_failure_started_ms_ == 0U) tx_failure_started_ms_ = now;
    if (uint32_t(now - tx_failure_started_ms_) >= tx_completion_timeout_ms_)
      request_recovery();
  }
}
} // 驱动命名空间结束。
