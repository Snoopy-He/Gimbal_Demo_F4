#pragma once

#include <cstdint>
#include <functional>

/// 宿主测试的可控时钟 / Controllable clock for host tests
///
/// LibXR 的 `Timebase::GetMilliseconds()` 由各平台驱动提供实现，核心与 `none` 端口
/// 都不定义它。宿主测试因此自行提供一份，使超时判定完全确定，无需真实等待。
/// 定义位于 test_clock.cpp，保证多个测试 TU 共享同一个时钟。
namespace TestClock
{
/// 重置时钟：设定时刻，并清掉自动步进与读取钩子
/// Reset the clock: set the time and clear auto-advance and the read hook
///
/// 时钟是跨 TU 的全局状态，所以"设定时刻"一并承担复位职责——每个用例开头调用
/// 一次即可，不会继承上一个用例遗留的步进或钩子。
void Set(uint32_t ms);

/// 推进指定毫秒数 / Advance by the given milliseconds
void Advance(uint32_t ms);

/// 读取当前毫秒时刻 / Read current millisecond time
uint32_t Now();

/// 每次读取毫秒时钟后自动前进的步长，0 表示时钟静止
/// Milliseconds the clock advances after each millisecond read; 0 keeps it still
///
/// 用于模拟"发送周期执行期间真实时间在流动"。
void SetAutoAdvance(uint32_t step_ms);

/// 在下一次读取毫秒时钟之后执行一次回调，随即自动卸载
/// Run a callback once, right after the next millisecond read, then disarm
///
/// 用于确定性地模拟"中断在发送周期中途写入命令"：回调在管理器取到时刻之后才动手，
/// 于是写入的时间戳必然晚于那个时刻。
void RunAfterNextRead(std::function<void()> hook);
}  // namespace TestClock
