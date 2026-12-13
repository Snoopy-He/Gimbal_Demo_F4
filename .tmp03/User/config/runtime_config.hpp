#pragma once
#include <cstdint>
#include "libxr.hpp"

namespace runtime_config
{
// 只存运行参数，线程仍由任务入口创建。
inline constexpr uint32_t kMotorCommandTimeoutMs = 100u; // 电机 CAN 命令超时，ms。
inline constexpr uint32_t kMotorEnableTimeoutMs = 1500u; // 等待已启用轴反馈的超时，ms。
static_assert(kMotorCommandTimeoutMs >= 2u && kMotorEnableTimeoutMs > kMotorCommandTimeoutMs);
inline constexpr uint32_t kCtrlAliveTimeoutMs = 100u; // 控制心跳超时，ms；超时锁存停机。
inline constexpr uint32_t kFbSelfCheckMs = 2000u;     // 上电反馈/遥控首次检查时刻，ms。
inline constexpr unsigned kControlPeriodMs = 1u;     // 云台闭环周期，ms。
inline constexpr unsigned kControlStackBytes = 4096u; // 云台控制线程栈，字节。
inline constexpr unsigned kModuleStackBytes = 4096u;  // XRobot 初始化/监控线程栈，字节。
inline constexpr auto kControlPriority = LibXR::Thread::Priority::HIGH; // 控制线程优先级。
inline constexpr auto kModulePriority = LibXR::Thread::Priority::MEDIUM; // 模块线程优先级。
inline constexpr unsigned kHealthPeriodMs = 20u; // 健康检测周期，ms。
// XRobot 模块监控周期由 User/xrobot.yaml 的 monitor_sleep_ms 配置。
}
