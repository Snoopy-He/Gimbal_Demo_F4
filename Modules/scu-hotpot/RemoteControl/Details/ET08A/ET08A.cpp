#include "ET08A.hpp"

#include <array>
#include "../Wire.hpp"

namespace Module::Remote::ET08A
{
Remote::ProcessedType Remote::SBUSToRC(LibXR::SPSCQueue<std::byte>& queue)
{
  std::array<std::byte, FrameSize> frame{};
  if (queue.PeekBatch(frame.data(), frame.size()) != LibXR::ErrorCode::OK)
  {
    return rc_ctrl_;
  }

  Wire::ET08AFrame raw{};
  if (!wire::Decode(frame, raw)) return rc_ctrl_;

  if (raw.header != SBUS_HEADER || raw.end != SBUS_END)
  {
    // 帧头或帧尾错误时逐字节滑动，保留后续可能完整的帧。
    std::byte discarded{};
    (void)queue.Pop(discarded);
    return rc_ctrl_;
  }

  const auto status = raw.status;
  if (status != ET08A_CONNECTED && status != ET08A_CONNECTED_WARNING)
  {
    // 结构完整但遥控器未连接的帧不更新结果。
    (void)queue.PopBatch(frame.data(), frame.size());
    return rc_ctrl_;
  }

  ProcessedType candidate{};
  for (std::size_t i = 0; i < 4; ++i)
  {
    candidate.rc_temp.ch[i] = static_cast<std::int16_t>(raw.channels[i]);
    candidate.rc_temp.s[i] = static_cast<std::int16_t>(raw.channels[i + 4]);
  }

  for (std::size_t i = 0; i < 4; ++i)
  {
    candidate.rc.ch[i] = static_cast<int16_t>(candidate.rc_temp.ch[i] - CH_MID_VALUE);
    if (candidate.rc_temp.s[i] == CH_UP_VALUE)
    {
      candidate.rc.s[i] = UP;
    }
    else if (candidate.rc_temp.s[i] == CH_MID_VALUE)
    {
      candidate.rc.s[i] = MID;
    }
    else
    {
      candidate.rc.s[i] = DOWN;
    }
  }

  (void)queue.PopBatch(frame.data(), frame.size());
  rc_ctrl_ = candidate;
  return rc_ctrl_;
}
}  // namespace Module::Remote::ET08A
