#include "test_clock.hpp"

#include <utility>

#include "timebase.hpp"

namespace
{
uint32_t g_now_ms = 0;
uint32_t g_auto_advance_ms = 0;
std::function<void()> g_after_read_hook;
}  // namespace

namespace TestClock
{
void Set(uint32_t ms)
{
  g_now_ms = ms;
  g_auto_advance_ms = 0;
  g_after_read_hook = nullptr;
}

void Advance(uint32_t ms) { g_now_ms += ms; }

uint32_t Now() { return g_now_ms; }

void SetAutoAdvance(uint32_t step_ms) { g_auto_advance_ms = step_ms; }

void RunAfterNextRead(std::function<void()> hook)
{
  g_after_read_hook = std::move(hook);
}
}  // namespace TestClock

// LibXR 在核心与 `none` 端口中均不定义这两个函数，由平台驱动提供。
// 宿主测试在此提供可控实现。
LibXR::MicrosecondTimestamp LibXR::Timebase::GetMicroseconds()
{
  return MicrosecondTimestamp(static_cast<uint64_t>(g_now_ms) * 1000u);
}

LibXR::MillisecondTimestamp LibXR::Timebase::GetMilliseconds()
{
  const uint32_t sampled = g_now_ms;
  g_now_ms += g_auto_advance_ms;

  // 钩子先卸载再执行：它内部往往还会再读一次时钟（写命令槽就会），必须避免自激
  if (g_after_read_hook)
  {
    auto hook = std::move(g_after_read_hook);
    g_after_read_hook = nullptr;
    hook();
  }

  return MillisecondTimestamp(sampled);
}
