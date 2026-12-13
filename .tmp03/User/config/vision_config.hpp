#pragma once
#include <cstdint>
#include "config/imu_config.hpp"
namespace vision_config
{
inline constexpr uint8_t kRequestedMode = 1u; // 视觉拨杆上档选择的模式：0空闲、1自瞄、2小符、3大符。
inline constexpr uint8_t kEnemyColor = 2u; // 上报敌方蓝色；编码含义按视觉协议。
inline constexpr bool kCommandTimeoutEnabled = false; // 是否因视觉命令超时撤销云台前馈/跟踪刷新；调试阶段关闭。
inline constexpr uint32_t kCommandTimeoutMs = 100; // 视觉跟踪命令与线程快照有效期，ms；初值需双方实测确认。
inline constexpr uint32_t kFireCommandTimeoutMs = 150; // 视觉开火许可强制有效期，ms（不可关闭；低于单发最短周期 160 ms，防上位机卡死连发）。
inline constexpr uint32_t kImuTimeoutMs = 100; // 视觉姿态数据有效期，ms。
inline constexpr uint32_t kStatePeriodMs = 4; // 向视觉上报状态周期，ms（250 Hz，与 VisionLink 2 ms 周期对齐）。
inline constexpr uint32_t kUsbTxCompletionTimeoutMs = 500; // 单帧提交后等待真实 USB IN 完成的最长时间，ms。
inline constexpr uint32_t kUsbLinkActivityTimeoutMs = 1000; // 最近一次真实收发超过此时间后 connected 置零，ms。
inline constexpr bool kUsbAutoRecoveryEnabled = true; // 视觉端已支持 ttyACM* 漂移重连，启用发送超时触发软重枚举兜底。
inline constexpr uint32_t kUsbReconnectDelayMs = 100; // 软断开到重新启动之间的时间，确保主机重新枚举，ms。
inline constexpr uint32_t kUsbRecoveryBackoffMs = 1000; // 两次软重枚举之间的最短间隔，ms。
inline constexpr float kVisionGyroLpfHz = 45.0f; // 仅用于上报视觉的角速度低通，Hz；不改变电机速度环滤波。
inline constexpr float kVisionQuatLpfHz = 0.0f; // 仅用于视觉姿态的四元数低通，Hz；0 表示关闭（四元数本身已由 1 kHz 积分平滑）。
inline constexpr float kVisionTargetLpfHz = 50.0f; // 视觉下发目标角度（yaw/pitch）一阶低通，Hz；0 表示关闭。
inline constexpr float kRadToDeg = 57.295779513f; // 弧度转角度倍率。
inline constexpr float kDegToRad = 0.01745329252f; // 角度转弧度倍率。
// 物理角度 = 本比例 × 编码器角度；使用编码器位置环的轴（如 pitch1）转换视觉物理参考时除以本比例。
inline constexpr float kPhysicalAnglePerEncoderAngle[2] = {
    drv::kImuCalibration.encoder_yaw_physical_scale,
    drv::kImuCalibration.encoder_pitch_physical_scale}; // yaw、pitch；当 yaw 使用 IMU 世界系位置环时不再除以 yaw 比例。
// 枪管->IMU 安装四元数不再在此手工维护，统一由 imu_config.hpp::kImuCalibration.imu_to_gimbal 自动派生缓存。
inline constexpr float kMaximumSpeedDps[2] = {150.0f, 120.0f}; // yaw、pitch 的视觉参考轨迹最大速度，deg/s（与遥控满杆速度一致）。
inline constexpr float kMaximumAccelerationDps2[2] = {900.0f, 750.0f}; // yaw、pitch 的视觉参考轨迹最大加速度，deg/s²；约 0.16 s 加速到限速。
inline constexpr float kTargetDeadbandDeg[2] = {0.3f, 0.3f}; // yaw、pitch 的视觉位置误差死区，deg；沿用旧工程有效阈值。
inline constexpr float kMaxTargetStepDeg = 1.0f; // 每控制周期视觉目标最大步幅，deg。
inline constexpr float kMaxPitchRad = 1.5f; // 接受视觉命令 pitch 角的幅值上限，rad（约 86°，过滤异常角度）。
inline constexpr float kMaxRateRadS = 20.0f; // 接受视觉命令角速度的幅值上限，rad/s（覆盖上位机 10~14.66 rad/s 规划上限）。
inline constexpr float kMaxAccRadS2 = 100.0f; // 接受视觉命令角加速度的幅值上限，rad/s²。
inline constexpr float kAimToleranceYawRad = 0.035f; // 允许视觉发射的 yaw 瞄准误差上限，rad（约 2.0°）。
inline constexpr float kAimTolerancePitchRad = 0.030f; // 允许视觉发射的 pitch 瞄准误差上限，rad（约 1.7°）。
inline constexpr float kFireLeadTimeS = 0.0f; // 发射门控云台角速度预测提前量，s（初值 0，可按拨弹延迟微调）。
// 自瞄前馈参数顺序为 yaw、pitch；初值为 0，实测辨识后再启用。
inline constexpr float kVelocityFeedforwardGain[2] = {0.0f, 0.0f}; // 视觉目标速度到位置环输出的倍率。
inline constexpr float kAccelerationFeedforwardNmPerRadS2[2] = {0.0f, 0.0f}; // 视觉目标加速度到力矩的倍率，Nm/(rad/s²)。
inline constexpr float kBulletSpeedMps = 0.0f; // 尚无真实测速来源，按协议上报未知，由视觉使用兜底值。
inline constexpr uint32_t kVisionFeedTimeoutMs = 1000; // 一次视觉拨弹完成超时，ms。
static_assert(kMaximumSpeedDps[0] > 0.0f && kMaximumSpeedDps[1] > 0.0f &&
              kMaximumAccelerationDps2[0] > 0.0f && kMaximumAccelerationDps2[1] > 0.0f &&
              kTargetDeadbandDeg[0] >= 0.0f && kTargetDeadbandDeg[1] >= 0.0f &&
              kVisionGyroLpfHz > 0.0f &&
              kVisionQuatLpfHz >= 0.0f &&
              kVisionTargetLpfHz >= 0.0f &&
              kFireCommandTimeoutMs > 0u &&
              kAimToleranceYawRad > 0.0f && kAimTolerancePitchRad > 0.0f &&
              kFireLeadTimeS >= 0.0f && kFireLeadTimeS <= 0.1f &&
              kUsbTxCompletionTimeoutMs > kStatePeriodMs &&
              kUsbLinkActivityTimeoutMs >= kUsbTxCompletionTimeoutMs &&
              kUsbReconnectDelayMs > 0u &&
              kUsbRecoveryBackoffMs >= kUsbTxCompletionTimeoutMs &&
              kPhysicalAnglePerEncoderAngle[0] > 0.0f &&
              kPhysicalAnglePerEncoderAngle[1] > 0.0f);
}
