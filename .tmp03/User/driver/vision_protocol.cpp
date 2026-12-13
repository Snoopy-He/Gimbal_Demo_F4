// 视觉协议实现：保持原报文格式、软件校验和流重同步规则。
#include "driver/vision_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

#include "crc/crc.hpp"

namespace vision
{
namespace
{
constexpr uint8_t kCheck[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
static_assert(crc::Crc16Mcrf4xx::Software(std::span<const uint8_t>(kCheck)) == 0x6F91);

constexpr uint16_t Reference(const uint8_t* data, size_t size)
{
  uint16_t value = 0xffff;
  for (size_t i = 0; i < size; ++i)
  {
    value ^= data[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      value = uint16_t((value >> 1) ^ ((value & 1) ? 0x8408 : 0));
  }
  return value;
}

constexpr bool ValidateCrc()
{
  std::array<uint8_t, 128> data{};
  uint32_t seed = 20261019;
  for (size_t size = 0; size < data.size(); ++size)
  {
    seed = seed * 1664525u + 1013904223u;
    data[size] = uint8_t(seed >> 24);
    if (crc::Crc16Mcrf4xx::Software(std::span<const uint8_t>(data.data(), size)) !=
        Reference(data.data(), size))
      return false;
  }
  return true;
}

static_assert(ValidateCrc());
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);

void PutFloat(uint8_t* output, float value)
{
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  for (unsigned i = 0; i < sizeof(bits); ++i)
    output[i] = static_cast<uint8_t>(bits >> (8 * i));
}

float GetFloat(const uint8_t* input)
{
  uint32_t bits = 0;
  for (unsigned i = 0; i < sizeof(bits); ++i)
    bits |= uint32_t(input[i]) << (8 * i);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}
}  // namespace

uint16_t Crc16(const uint8_t* data, size_t size)
{
  return crc::Crc16Mcrf4xx::Software(std::span<const uint8_t>(data, size));
}

bool Encode(const State& state, std::array<uint8_t, kStateSize>& output)
{
  if (state.mode > 3 || state.enemy_color > 2) return false;
  float norm = 0;
  for (float value : state.q)
  {
    if (!std::isfinite(value)) return false;
    norm += value * value;
  }
  if (!std::isfinite(norm) || norm < 1e-8f) return false;
  const float values[] = {
      state.yaw, state.yaw_vel, state.pitch, state.pitch_vel, state.bullet_speed};
  for (float value : values)
    if (!std::isfinite(value)) return false;

  output.fill(0);
  output[0] = 'S';
  output[1] = 'P';
  output[2] = state.mode;
  output[3] = state.enemy_color;
  const float scale = 1.0f / std::sqrt(norm);
  for (unsigned i = 0; i < 4; ++i)
    PutFloat(output.data() + 4 + 4 * i, state.q[i] * scale);
  for (unsigned i = 0; i < 5; ++i)
    PutFloat(output.data() + 20 + 4 * i, values[i]);
  output[40] = static_cast<uint8_t>(state.bullet_count);
  output[41] = static_cast<uint8_t>(state.bullet_count >> 8);
  output[42] = state.already_shoot_count;
  const auto crc = Crc16(output.data(), 43);
  output[43] = static_cast<uint8_t>(crc);
  output[44] = static_cast<uint8_t>(crc >> 8);
  return true;
}

bool Decode(const uint8_t* data, size_t size, Command& command)
{
  if (size != kCommandSize || data == nullptr || data[0] != 'S' || data[1] != 'P')
    return false;
  if (Crc16(data, 29) != (uint16_t(data[29]) | (uint16_t(data[30]) << 8)))
    return false;
  if (data[2] > 1 || data[3] > 2) return false;

  float values[6];
  for (unsigned i = 0; i < 6; ++i)
  {
    values[i] = GetFloat(data + 4 + 4 * i);
    if (!std::isfinite(values[i])) return false;
  }
  Command next{data[2], data[3], values[0], values[1], values[2],
               values[3], values[4], values[5], data[28]};
  if (next.mode == 0)
  {
    next.fire = 0;
    next.shoot_count = 0;
  }
  command = next;
  return true;
}

void Parser::Expire(uint32_t now, uint32_t timeout)
{
  if (used_ && static_cast<uint32_t>(now - started_ms_) >= timeout) Reset();
}

bool Parser::Push(uint8_t byte, uint32_t now, Command& command)
{
  if (used_ == 0) started_ms_ = now;
  data_[used_++] = byte;
  while (used_ && (data_[0] != 'S' || (used_ > 1 && data_[1] != 'P')))
  {
    std::memmove(data_.data(), data_.data() + 1, --used_);
    started_ms_ = now;
  }
  if (used_ < kCommandSize) return false;
  if (Decode(data_.data(), used_, command))
  {
    Reset();
    return true;
  }
  ++rejected_;
  std::memmove(data_.data(), data_.data() + 1, --used_);
  return false;
}

void ShotSession::SetMode(uint8_t mode)
{
  if (mode != mode_)
  {
    mode_ = mode;
    pending_ = false;
  }
}

bool ShotSession::Begin(const Command& command)
{
  if (pending_ || (mode_ != 2 && mode_ != 3) || command.mode != 1 ||
      command.fire != 2 || acknowledged_ == 255 ||
      command.shoot_count != unsigned(acknowledged_) + 1)
    return false;
  pending_count_ = command.shoot_count;
  pending_ = true;
  return true;
}

void ShotSession::Complete()
{
  if (pending_) acknowledged_ = pending_count_;
  pending_ = false;
}
}  // namespace vision
