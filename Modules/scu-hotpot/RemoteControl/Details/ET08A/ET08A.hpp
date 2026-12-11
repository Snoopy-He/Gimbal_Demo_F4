#pragma once

#include <cstddef>
#include <cstdint>

#include "../remote.hpp"

namespace Module::Remote::ET08A
{
enum SW_STATE : int16_t
{
  UP = 1,
  MID = 3,
  DOWN = 2,
};

#pragma pack(push, 1)
struct sRemoteInfo
{
  struct
  {
    int16_t ch[4];
    SW_STATE s[4];
  } rc;
  struct
  {
    int16_t ch[4];
    int16_t s[4];
  } rc_temp;
};
#pragma pack(pop)

class Remote
{
 public:
  using ProcessedType = sRemoteInfo;

  constexpr static uint8_t RC_FRAME_LENGTH = 25u;
  static constexpr std::size_t FrameSize = RC_FRAME_LENGTH;

  ProcessedType SBUSToRC(LibXR::SPSCQueue<std::byte>& queue);
  ProcessedType GetProcessedData() const { return rc_ctrl_; }

 private:
  constexpr static int16_t CH_MID_VALUE = 1024;
  constexpr static int16_t CH_UP_VALUE = 353;
  constexpr static int16_t CH_DOWN_VALUE = 1694;

  constexpr static uint8_t SBUS_HEADER = 0x0F;
  constexpr static uint8_t SBUS_END = 0x00;
  constexpr static uint8_t ET08A_CONNECTED = 0x03;
  constexpr static uint8_t ET08A_CONNECTED_WARNING = 0x07;

  ProcessedType rc_ctrl_{};  // 遥控器控制变量
};

static_assert(Module::Remote::Remote<Remote>);
}  // namespace Module::Remote::ET08A
