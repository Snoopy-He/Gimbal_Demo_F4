#pragma once
#include <cstddef>
#include <cstdint>
#include "libxr.hpp"
namespace shot_config
{
inline constexpr uint16_t kFeederMotorId = 4u; // 参考工程 C610 电机 ID；反馈 ID 为 0x204。
inline constexpr float kFeedDirection = 1.0f; // 进弹的编码器方向；先沿用现值，须实车核对。
static_assert(kFeederMotorId >= 1u && kFeederMotorId <= 4u);
static_assert(kFeedDirection == 1.0f || kFeedDirection == -1.0f);
inline constexpr float kRadToDeg = 57.2957795f; // 拨弹输出轴弧度转角度倍率。
inline constexpr float kRadToRpm = 9.5492966f;  // 电机 rad/s 转 rpm 倍率。
inline constexpr float kFeedTotalRatio = 36.0f; // M2006 拨弹轮实际总减速比。
inline constexpr float kSingleAngleDeg = 40.0f; // 九槽拨弹盘单发转角，输出轴 deg。
inline constexpr float kReverseAngleDeg = 20.0f; // 堵转反退角度，输出轴 deg；不超过机械允许范围。
inline constexpr float kFeedJ = 0.3f;          // 旧 EISMC 输出倍率，不代表实测转动惯量。
inline constexpr float kFeedK = 2000.0f;      // 拨弹滑模面反馈增益。
inline constexpr float kFeedPositionWeight = 2.0f; // 滑模面位置误差权重；沿用 deg/rpm 算法。
inline constexpr float kFeedIntegralWeight = 10.0f; // 滑模面积分权重。
inline constexpr float kFeedEpsilon = 1.1f;       // 原到达项及边界层缩放参数。
inline constexpr float kFeedSatThreshold = 0.5f;  // 缩放滑模量的饱和函数分界。
inline constexpr float kFeedIntegralLimit = 2000.0f; // 位置误差积分限幅，deg·s。
inline constexpr float kFeedRawLimit = 9600.0f;      // 拨弹输出原始电流计数限幅，非转速。
inline constexpr float kFeedStallRaw = 7500.0f;      // 堵转判断电流计数，运行时换算为 Nm。
inline constexpr float kFeedStallSpeedRpm = 5.0f; // 输出轴低于此速度并同时大力矩、未到位时判堵转。
inline constexpr uint8_t kMaxConsecutiveJams = 3u; // 连续堵转达到次数后锁定，停火档复位。
inline constexpr float kFeedArrivalToleranceDeg = 0.5f; // 单发及反退到位容差，deg。
inline constexpr int kTriggerRawThreshold = 100; // 拨轮触发阈值；原始值 < -100 手动拨弹。
inline constexpr uint16_t kShotIntervalTicks = 70; // 最小推进周期数，当前 140 ms。
inline constexpr uint16_t kPauseTicks = 10;        // 到位确认周期数，当前 20 ms。
inline constexpr uint16_t kStallTicks = 100;       // 连续堵转确认周期数，当前 200 ms。
inline constexpr uint16_t kReverseTimeoutTicks = 400; // 手动堵转反退超时，当前 800 ms。
inline constexpr uint32_t kMotorOfflineMs = 100;  // 发射电机反馈超时，ms。
inline constexpr size_t kFeedbackQueueDepth = 8; // 每台发射电机反馈队列容量，帧。
inline constexpr unsigned kPeriodMs = 2u;        // 发射控制周期，ms；改变后需核对所有按周期计数的时间参数。
inline constexpr unsigned kStackBytes = 2048u;   // 发射线程栈，字节。
inline constexpr auto kPriority = LibXR::Thread::Priority::MEDIUM; // 发射线程优先级。
}
