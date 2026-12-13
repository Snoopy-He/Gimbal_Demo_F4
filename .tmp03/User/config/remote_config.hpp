#pragma once
#include <cstddef>
#include <cstdint>
namespace drv
{
inline constexpr bool kUseEt08a = true; // true：天地飞 W.BUS；false：DT7 DBUS，修改后重新编译。
inline constexpr float kRcFull = 660.0f; // DR16 去中点后的摇杆满量程，用于归一化。
inline constexpr uint32_t kRcOfflineMs = kUseEt08a ? 100u : 700u; // 有效帧超时，ms。
inline constexpr size_t kRcQueueDepth = 8u; // 遥控反馈队列容量，帧。
inline constexpr int kEt08aRightX = 1, kEt08aRightY = 2; // 天地飞右摇杆：CH1/CH2。
inline constexpr int kEt08aLeftX = 4, kEt08aLeftY = 3; // 天地飞左摇杆：CH4/CH3。
inline constexpr int kEt08aArmChannel = 8; // SD 拨杆 CH8：上档使能。
inline constexpr int kEt08aVisionChannel = 6; // CH6 上档请求视觉模式。
inline constexpr int kEt08aFireChannel = 2; // 右摇杆上下：负方向拨弹，回中停止请求。
inline constexpr int kEt08aFireModeChannel = 7; // 下档停火，中档单发，上档连发。
inline constexpr int kEt08aAdrcChannel = 5; // CH5 拨杆：上档（W.BUS 原始约 353、归一化约 -100）开 ADRC。
inline constexpr int kEt08aFirePressRaw = -200; // CH2 去中点后触发阈值，约负三成行程。
inline constexpr int kEt08aFireReleaseRaw = -120; // 回中释放阈值，需大于触发值。
static_assert(kEt08aArmChannel >= 5 && kEt08aArmChannel <= 8);
static_assert(kEt08aVisionChannel >= 5 && kEt08aVisionChannel <= 8 &&
              kEt08aVisionChannel != kEt08aArmChannel &&
              kEt08aVisionChannel != kEt08aFireModeChannel &&
              kEt08aVisionChannel != kEt08aFireChannel);
static_assert(kEt08aFireChannel >= 1 && kEt08aFireChannel <= 8 &&
              kEt08aFireModeChannel >= 1 && kEt08aFireModeChannel <= 8 &&
              kEt08aFireChannel != kEt08aFireModeChannel &&
              kEt08aFireChannel != kEt08aArmChannel &&
              kEt08aFireModeChannel != kEt08aArmChannel);
static_assert(kEt08aFirePressRaw < kEt08aFireReleaseRaw && kEt08aFireReleaseRaw < 0);
static_assert(kEt08aAdrcChannel >= 1 && kEt08aAdrcChannel <= 8 &&
              kEt08aAdrcChannel != kEt08aArmChannel &&
              kEt08aAdrcChannel != kEt08aVisionChannel &&
              kEt08aAdrcChannel != kEt08aFireModeChannel &&
              kEt08aAdrcChannel != kEt08aFireChannel &&
              kEt08aAdrcChannel != kEt08aRightX && kEt08aAdrcChannel != kEt08aLeftX &&
              kEt08aAdrcChannel != kEt08aLeftY);
}
