#pragma once
#include <cstdint>

namespace friction_config
{
// 左右摩擦轮共用参考工程的速度环参数，保留本车旋向。
inline constexpr uint16_t kLeftMotorId = 2u;   // 参考工程左轮 ID，实车须核对。
inline constexpr uint16_t kRightMotorId = 1u;  // 参考工程右轮 ID，实车须核对。
inline constexpr float kFricTotalRatio = 1.0f;    // 无减速箱 M3508 的实际总减速比。
inline constexpr float kFricTargetRpm = 5800.0f;  // 参考工程工作转速幅值，rpm。
inline constexpr float kFricRampRpmPerSec = 2500.0f; // 目标斜坡 2500 rpm/s，约 2.32 s 升至 5800 rpm。
inline constexpr float kFricReadyMinRpm = 4000.0f; // 参考工程就绪下限，rpm；需实测确认。
inline constexpr float kFricReadyMaxRpm = 6300.0f; // 发射就绪转速上限，rpm。
inline constexpr float kSpeedKp = 0.0031f; // 参考 PD 比例系数，输入为 rpm 误差。
inline constexpr float kSpeedKd = 0.000010f; // 参考 PD 微分系数，输入为每周期反馈转速差。
inline constexpr float kFeedbackFilterAlpha = 0.05f; // 每帧速度反馈低通，沿用参考工程。
inline constexpr float kDerivativeFilterAlpha = 0.2f; // 每周期转速差低通，沿用参考工程。
inline constexpr float kPidOutputLimit = 100.0f; // 参考 PD 输出限幅，后续仍受电流编码限幅。
inline constexpr float kPidOutputToRawCurrent = 819.2f / 0.3f; // 参考工程 PD 输出到电流计数的换算。
inline constexpr float kLeftDirection = 1.0f;  // 参考工程左轮正转，实车须核对。
inline constexpr float kRightDirection = -1.0f; // 参考工程右轮负转，实车须核对。
static_assert(kLeftMotorId >= 1u && kLeftMotorId <= 4u && kRightMotorId >= 1u &&
              kRightMotorId <= 4u && kLeftMotorId != kRightMotorId);
static_assert(kFricTargetRpm > 0.0f && kFricRampRpmPerSec > 0.0f);
inline constexpr uint16_t kReadyTicks = 20u;    // 连续就绪周期数；shot 周期 2 ms 时为 40 ms。
inline constexpr uint8_t kMaximumTemperatureC = 70u; // 有效温度反馈的允许上限，℃。
}
