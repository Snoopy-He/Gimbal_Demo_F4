// 健康保护与任务周期工具；阈值、周期和优先级仍由配置文件维护。
#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include "libxr.hpp"
#include "watchdog.hpp"
#include "driver/rc.hpp"
namespace drv
{
// 总停机锁存由健康模块统一持有；视觉、云台和发射只读取该状态。
void StopControl();
bool ControlStopped();
void InitWatchdog(LibXR::Watchdog& watchdog); // 绑定硬件看门狗，不创建运动任务。
void StartHealth(std::atomic<uint32_t>& heartbeat, Rc& remote,
                 std::atomic<bool>* feedback_seen, size_t axis_count); // 周期检查心跳和反馈。
}

// 任务周期工具：按配置唤醒线程，提供实测周期和调度偏差统计。
namespace task
{
struct TaskDef
{
  size_t idx;                         // 周期统计槽位。
  const char* name;                    // 线程名称。
  uint32_t period_ms;                  // 运行周期，毫秒；具体入口决定是否使用。
  uint32_t stack_bytes;                // 线程栈容量，字节。
  LibXR::Thread::Priority prio;        // 线程优先级。
  void (*entry)(const TaskDef&);        // 线程执行入口。
};

// 保留原统计槽位与变量名，避免改变已有观测接口。
inline constexpr size_t kLoopNum = 4;
inline std::atomic<uint32_t> g_loop_overrun[kLoopNum] = {};
inline std::atomic<uint32_t> g_loop_period[kLoopNum] = {};

// 周期执行器：只在当前线程循环，不创建线程；回调接收以秒计的实测周期。
struct Loop
{
  size_t index;
  uint32_t period_ms;

  Loop(size_t idx, uint32_t period) : index(idx), period_ms(period) {}

  template <typename Body>
  [[noreturn]] void Run(Body&& body)
  {
    if (index < kLoopNum)
    {
      g_loop_period[index].store(period_ms, std::memory_order_relaxed);
    }

    LibXR::MillisecondTimestamp last = LibXR::Timebase::GetMilliseconds();
    LibXR::MillisecondTimestamp prev = last;

    for (;;)
    {
      LibXR::Thread::SleepUntil(last, period_ms);

      const LibXR::MillisecondTimestamp now = LibXR::Timebase::GetMilliseconds();
      const uint32_t dt_ms = (now - prev).ToMillisecond();
      prev = now;

      if (dt_ms != period_ms && index < kLoopNum)
      {
        // 统计所有周期偏差，既包括提前唤醒，也包括延迟唤醒。
        g_loop_overrun[index].fetch_add(1u, std::memory_order_relaxed);
      }

      // 实测周期为零或超过一秒时，使用配置周期，避免异常步长进入控制器。
      float dt = static_cast<float>(dt_ms) * 0.001f;
      if (dt <= 0.0f || dt > 1.0f) dt = static_cast<float>(period_ms) * 0.001f;

      body(dt);
    }
  }
};

}  // task 命名空间结束。
