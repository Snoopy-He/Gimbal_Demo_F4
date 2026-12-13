// 运行健康检测：检查控制心跳及初始反馈，异常时停机并控制看门狗喂狗。
#include "driver/health.hpp"
#include "config/runtime_config.hpp"
namespace drv
{
namespace
{
using namespace runtime_config;
LibXR::Watchdog* g_watchdog = nullptr;
bool g_watchdog_gate = false;
std::atomic<uint32_t>* ctrl_alive = nullptr;
Rc* remote = nullptr;
std::atomic<bool>* motor_feedback_seen = nullptr;
size_t motor_count = 0;
bool g_fb_checked = false;
bool g_rc_checked = false;
std::atomic<bool> g_control_stopped{false};
void SetWatchdogGate(bool allow) { g_watchdog_gate = allow; }
void FeedWatchdog()
{
  if (g_watchdog == nullptr || !g_watchdog_gate) return;
  (void)g_watchdog->Feed();
}
void HealthTick(void*  )
{
  // 先读取心跳，再读取当前时间。若反过来，控制线程可能在两次读取之间
  // 抢占并写入更新的心跳，使“旧当前时间 - 新心跳”被误判为计时器回绕。
  const uint32_t ctrl_alive_ms = ctrl_alive->load(std::memory_order_acquire);
  const LibXR::MillisecondTimestamp now = LibXR::Timebase::GetMilliseconds();
  const bool ctrl_started = (ctrl_alive_ms != 0u);
  const bool ctrl_alive =
      ctrl_started && ((now - LibXR::MillisecondTimestamp(ctrl_alive_ms)).ToMillisecond() <=
                       kCtrlAliveTimeoutMs);
  SetWatchdogGate(!ctrl_started || ctrl_alive);

  if (!g_fb_checked && static_cast<uint32_t>(now) >= kFbSelfCheckMs)
  {
    g_fb_checked = true;
    for (size_t i = 0; i < motor_count; ++i)
    {
      if (motor_feedback_seen[i].load(std::memory_order_relaxed)) continue;
      XR_LOG_ERROR(XR_PRINTF("axis %u: no motor feedback"), static_cast<unsigned>(i + 1));
    }
  }

  if (!g_rc_checked && static_cast<uint32_t>(now) >= kFbSelfCheckMs)
  {
    g_rc_checked = true;
    if (!remote->Seen())
    {
      XR_LOG_ERROR(
          "no RC frame (usart3 100000 8E1 / DBUS inverter / topic name?)");
    }
  }

  if (ctrl_started && !ctrl_alive)
  {
    StopControl();
     
    XR_LOG_ERROR("CTRL HANG -> stop control");
  }

  FeedWatchdog();
}
}
void StopControl() { g_control_stopped.store(true, std::memory_order_release); }
bool ControlStopped() { return g_control_stopped.load(std::memory_order_acquire); }
void InitWatchdog(LibXR::Watchdog& watchdog)
{
  g_watchdog = &watchdog;
  (void)watchdog.Stop();
  (void)watchdog.Feed();
}
void StartHealth(std::atomic<uint32_t>& heartbeat, Rc& rc,
                 std::atomic<bool>* feedback_seen, size_t axis_count)
{
  ctrl_alive = &heartbeat;
  remote = &rc;
  motor_feedback_seen = feedback_seen;
  motor_count = axis_count;
  auto health = LibXR::Timer::CreateTask(HealthTick, static_cast<void*>(nullptr), kHealthPeriodMs);
  LibXR::Timer::Add(health);
  LibXR::Timer::Start(health);
}
}
