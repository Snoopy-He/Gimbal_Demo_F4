#include "DT7.hpp"

#include <array>
#include "../Wire.hpp"
#include <cstdlib>

namespace Module::Remote::DT7
{
Remote::ProcessedType Remote::SBUSToRC(LibXR::SPSCQueue<std::byte>& queue)
{
  std::array<std::byte, FrameSize> frame{};
  if (queue.PeekBatch(frame.data(), frame.size()) != LibXR::ErrorCode::OK)
  {
    return rc_ctrl_;
  }

  Wire::DT7Frame raw{};
  if (!wire::Decode(frame, raw)) return rc_ctrl_;
  ProcessedType candidate{};
  for (std::size_t i = 0; i < 4; ++i) candidate.rc.ch[i] = raw.channels[i];
  for (std::size_t i = 0; i < 2; ++i) candidate.rc.s[i] = static_cast<SW_STATE>(raw.switches[i]);
  candidate.mouse.x = raw.tail.mouse[0];
  candidate.mouse.y = raw.tail.mouse[1];
  candidate.mouse.z = raw.tail.mouse[2];
  candidate.mouse.press_l = raw.tail.buttons[0];
  candidate.mouse.press_r = raw.tail.buttons[1];
  candidate.key.v = raw.tail.keyboard;
  // The wheel is a reserved field and retains its existing business mapping.
  const auto wheel = raw.tail.wheel;

  bool valid = candidate.rc.s[0] != UNKNOW && candidate.rc.s[1] != UNKNOW &&
               candidate.mouse.press_l <= 1 && candidate.mouse.press_r <= 1;
  for (std::size_t i = 0; i < 4; ++i)
  {
    valid = valid && candidate.rc.ch[i] >= RC_CH_VALUE_MIN &&
            candidate.rc.ch[i] <= RC_CH_VALUE_MAX;
  }
  if (!valid)
  {
    // DBUS 无帧头/CRC，只能逐字节滑动并检查字段范围，不覆盖上次有效结果。
    std::byte discarded{};
    (void)queue.Pop(discarded);
    return rc_ctrl_;
  }

  candidate.rc.ch[4] = static_cast<int16_t>(wheel);
  for (std::size_t i = 0; i < 5; ++i)
  {
    candidate.rc.ch[i] -= RC_CH_VALUE_OFFSET;
    if (std::abs(candidate.rc.ch[i]) < 5)
    {
      candidate.rc.ch[i] = 0;
    }
  }
  (void)queue.PopBatch(frame.data(), frame.size());
  rc_ctrl_ = candidate;
  return rc_ctrl_;
}
}  // namespace Module::Remote::DT7
