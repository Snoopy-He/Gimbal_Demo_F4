// 一阶线性自抗扰（LADRC）转速控制器：跟踪微分器 + 线性扩张状态观测器 + 误差反馈。
// 只做标量数学，控制量单位由调用者决定；摩擦轮使用 rpm 与原始电流计数。
#pragma once

#include <algorithm>
#include <cmath>

namespace drv
{

// ωc、ωo、b0 按带宽整定；输出限幅和目标变化率用于约束电流冲击。
struct AdrcParams
{
  float controller_bandwidth;   // ωc，rad/s：期望闭环带宽，越大跟得越快。
  float observer_bandwidth;     // ωo，rad/s：ESO 带宽，一般取 ωc 的 3～8 倍。
  float input_gain;             // b0：单位控制量对应的加速度，单位 1/s²。
  float output_limit;           // 输出限幅，与控制量同单位。
  float target_rate;            // 目标变化率上限，目标单位/s；<=0 表示不限制。
  float reference_feed_forward; // 参考加速度前馈系数，0～1。
};

// 一阶对象 y' = -a·y + b0·u + d(t)：二阶 LESO 估计 y 与总扰动 d，控制量再做扰动补偿。
class AdrcSpeed
{
 public:
  AdrcSpeed() = default;
  explicit AdrcSpeed(const AdrcParams& params) { (void)SetParams(params); }

  // 参数非法时清空状态并返回 false，调用者应退回原控制器。
  bool SetParams(const AdrcParams& params)
  {
    params_ = params;
    valid_ = std::isfinite(params.controller_bandwidth) && params.controller_bandwidth > 0.0f &&
             std::isfinite(params.observer_bandwidth) && params.observer_bandwidth > 0.0f &&
             std::isfinite(params.input_gain) && params.input_gain > 0.0f &&
             std::isfinite(params.output_limit) && params.output_limit > 0.0f &&
             std::isfinite(params.target_rate) &&
             std::isfinite(params.reference_feed_forward) &&
             params.reference_feed_forward >= 0.0f && params.reference_feed_forward <= 1.0f;
    Reset(0.0f, 0.0f);
    return valid_;
  }

  // 用当前被控量和上一拍控制量播种 ESO：稳态 0 = z2 + b0·u，切换瞬间输出不跳变。
  void Reset(float measured, float last_output)
  {
    const float y = std::isfinite(measured) ? measured : 0.0f;
    const float u = std::isfinite(last_output) ? last_output : 0.0f;
    z1_ = y;
    z2_ = valid_ ? -params_.input_gain * u : 0.0f;
    tracked_target_ = y;
    tracked_rate_ = 0.0f;
    last_output_ = u;
  }

  // 返回本拍控制量；参数或输入非法时保持上一拍输出，不产生新的冲击。
  float Update(float target, float measured, float dt)
  {
    if (!valid_ || !std::isfinite(target) || !std::isfinite(measured) ||
        !std::isfinite(dt) || dt <= 0.0f)
      return last_output_;

    // 跟踪微分器：限制目标变化率，并给出参考加速度前馈。
    float step = target - tracked_target_;
    if (params_.target_rate > 0.0f)
      step = std::clamp(step, -params_.target_rate * dt, params_.target_rate * dt);
    tracked_target_ += step;
    tracked_rate_ = step / dt;

    // 线性扩张状态观测器：z1 跟踪被控量，z2 估计摩擦、负载和模型偏差。
    const float error = z1_ - measured;
    const float beta1 = 2.0f * params_.observer_bandwidth;
    const float beta2 = params_.observer_bandwidth * params_.observer_bandwidth;
    z1_ += (z2_ + params_.input_gain * last_output_ - beta1 * error) * dt;
    z2_ += (-beta2 * error) * dt;

    // u0 是期望加速度；减去 z2 后除以 b0 得到控制量，限幅后的值回写供下一拍观测器使用。
    const float u0 = params_.controller_bandwidth * (tracked_target_ - z1_) +
                     params_.reference_feed_forward * tracked_rate_;
    const float u = std::clamp((u0 - z2_) / params_.input_gain,
                               -params_.output_limit, params_.output_limit);
    last_output_ = u;
    return u;
  }

  bool Valid() const { return valid_; }
  float EstimatedValue() const { return z1_; }        // 观测转速。
  float EstimatedDisturbance() const { return z2_; }  // 观测总扰动，用于整定。
  float TrackedTarget() const { return tracked_target_; }
  float Output() const { return last_output_; }

 private:
  AdrcParams params_{};
  float z1_ = 0.0f;             // 观测转速。
  float z2_ = 0.0f;             // 观测总扰动。
  float tracked_target_ = 0.0f; // 跟踪微分器输出。
  float tracked_rate_ = 0.0f;   // 跟踪微分器变化率。
  float last_output_ = 0.0f;    // 上一拍实际控制量。
  bool valid_ = false;
};

}  // drv 命名空间结束。
