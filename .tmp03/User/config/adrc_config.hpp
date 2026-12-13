#pragma once
#include <cstdint>

// 摩擦轮 ADRC 参数：一阶线性自抗扰，输入 rpm、输出与旧 PD 同为原始电流计数。
// 标定顺序见 docs/2026-11-18_friction-adrc.md；改这里必须重新编译。
namespace adrc_config
{
// 闭环带宽 ωc，rad/s：决定跟随快慢，约等于闭环一阶时间常数的倒数。
inline constexpr float kSpeedBandwidth = 30.0f;
// ESO 带宽 ωo，rad/s：一般取 ωc 的 3～8 倍；发射周期 2 ms 时需满足 ωo·dt < 1。
inline constexpr float kObserverBandwidth = 150.0f;
// 输入增益 b0，(rpm/s)/原始电流计数：满量程 16384 计数约 0.31 Nm 转子力矩，
// 转子加摩擦轮折算惯量约 2e-4 kg·m² 时约 1.5e4 rpm/s，故取 1.0。
// 实测转速上升比预期快就调大、慢就调小；偏差由 ESO 的 z2 补偿，不必精确。
inline constexpr float kInputGain = 1.0f;
// 跟踪微分器目标变化率上限，rpm/s；应大于 friction_config 的 2500 rpm/s 斜坡。
inline constexpr float kTargetRateRpmPerSec = 6000.0f;
// 参考加速度前馈系数，0 关闭、1 完全前馈；斜坡阶段可明显减小跟踪滞后。
inline constexpr float kReferenceFeedForward = 1.0f;
// 输出限幅，原始电流计数；16384 约 20 A，12000 约 14.6 A，兼顾起转与堵转保护。
inline constexpr float kOutputLimitRaw = 12000.0f;

static_assert(kSpeedBandwidth > 0.0f);
static_assert(kObserverBandwidth >= 3.0f * kSpeedBandwidth);
static_assert(kInputGain > 0.0f);
static_assert(kTargetRateRpmPerSec > 0.0f);
static_assert(kReferenceFeedForward >= 0.0f && kReferenceFeedForward <= 1.0f);
static_assert(kOutputLimitRaw > 0.0f && kOutputLimitRaw <= 16384.0f);
}  // namespace adrc_config
