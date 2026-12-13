// 视觉协议：只负责报文数据、编解码、流解析和发射计数会话。
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace vision
{
inline constexpr size_t kStateSize = 45;
inline constexpr size_t kCommandSize = 31;

enum class Mode : uint8_t { IDLE, AUTO_AIM, SMALL_BUFF, BIG_BUFF };

struct State
{
  uint8_t mode = 0, enemy_color = 0;
  std::array<float, 4> q{1, 0, 0, 0}; // 机体系到参考系，wxyz。
  float yaw = 0, yaw_vel = 0, pitch = 0, pitch_vel = 0;
  float bullet_speed = 0; // 未测量时为 0，不伪装成测量值。
  uint16_t bullet_count = 0;
  uint8_t already_shoot_count = 0;
};

struct Command
{
  uint8_t mode = 0, fire = 0;
  float yaw = 0, yaw_vel = 0, yaw_acc = 0;
  float pitch = 0, pitch_vel = 0, pitch_acc = 0;
  uint8_t shoot_count = 0;
};

struct Received
{
  Command command{};
  uint32_t received_ms = 0, sequence = 0;
  bool seen = false;

  bool Fresh(uint32_t now, uint32_t timeout) const
  {
    const int32_t age_ms = static_cast<int32_t>(now - received_ms);
    return seen && age_ms >= -50 && age_ms < static_cast<int32_t>(timeout);
  }
};

uint16_t Crc16(const uint8_t* data, size_t size);
bool Encode(const State& state, std::array<uint8_t, kStateSize>& bytes);
bool Decode(const uint8_t* data, size_t size, Command& command);

// 固定容量流解析，不将 USB 包边界视为协议边界；失败后逐字节重同步。
class Parser
{
 public:
  bool Push(uint8_t byte, uint32_t now, Command& command);
  void Expire(uint32_t now, uint32_t fragment_timeout_ms);
  void Reset() { used_ = 0; }
  uint32_t Rejected() const { return rejected_; }

 private:
  std::array<uint8_t, kCommandSize> data_{};
  size_t used_ = 0;
  uint32_t started_ms_ = 0, rejected_ = 0;
};

// 只接受 ack+1；切换模式时取消未完成请求，不清零已完成计数。
class ShotSession
{
 public:
  void SetMode(uint8_t mode);
  bool Begin(const Command& command);
  void Complete();
  void ResetCount() { acknowledged_ = 0; pending_ = false; }
  void Cancel() { pending_ = false; }
  uint8_t Acknowledged() const { return acknowledged_; }
  bool Pending() const { return pending_; }

 private:
  uint8_t mode_ = 0, acknowledged_ = 0, pending_count_ = 0;
  bool pending_ = false;
};
}  // namespace vision
