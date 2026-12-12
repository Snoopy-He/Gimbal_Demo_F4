#include "fric.hpp"

#include <algorithm>

namespace fric {

Fric_C::Fric_C(const Config_t& config)
    : config_(config),
      left_(config.motor_left),
      right_(config.motor_right) {
    ASSERT(config_.Max_Target_Speed_ > 0.0f);
    ASSERT(config_.Ramp_Rate_ > 0.0f);
    ASSERT(config_.Left_Polarity_ != 0.0f && config_.Right_Polarity_ != 0.0f);
    // 两轮必须反向，否则子弹不会被夹住
    ASSERT(config_.Left_Dir_ * config_.Right_Dir_ < 0.0f);
}

bool Fric_C::Init(uint32_t now_ms) {
    if (!left_.RefreshFeedback(now_ms)) return false;
    if (!right_.RefreshFeedback(now_ms)) return false;

    if (!initialized_) {
        last_update_ms_ = now_ms;
        enabled_ = true;
        initialized_ = true;
    }

    left_.Enable(true);
    right_.Enable(true);
    return true;
}

void Fric_C::SetSpeed(float speed) {
    Desired_Speed_ = std::clamp(speed, 0.0f, config_.Max_Target_Speed_);
}

void Fric_C::Enable(bool enabled) {
    enabled_ = enabled;
    if (!enabled) {
        Desired_Speed_ = 0.0f;
        Ramp_Target_ = 0.0f;
        if (initialized_) {
            left_.Enable(false);
            right_.Enable(false);
        }
        return;
    }
    fault_latched_ = false;
    if (initialized_) {
        left_.Enable(true);
        right_.Enable(true);
    }
}

void Fric_C::ClearFault() {
    fault_latched_ = false;
    left_.ClearFault();
    right_.ClearFault();
}

void Fric_C::ON(){
    Desired_Speed_ = config_.Max_Target_Speed_;
}

void Fric_C::Close(){
    Desired_Speed_ = 0.0f;
}

void Fric_C::Loop(uint32_t now_ms) {
    if (!initialized_) return;

    const bool healthy = left_.IsReady() && right_.IsReady();
    if (!healthy) fault_latched_ = true;

    if (!enabled_ || fault_latched_) {
        ramp_target_ = 0.0f;
        left_.Motor_Loop(0.0f, now_ms);
        right_.Motor_Loop(0.0f, now_ms);
        return;
    }

    // 2) 斜坡：摩擦轮启动电流很大，直接给阶跃会拉低母线
    UpdateRamp(now_ms);

    left_.Motor_Loop(Ramp_Target_ * config_.Left_Polarity_, now_ms);
    right_.Motor_Loop(Ramp_Target_ * config_.Right_Polarity_, now_ms);
}

void Fric_C::UpdateRamp(uint32_t now_ms) {
    const uint32_t dt_ms = std::min<uint32_t>(now_ms - last_update_ms_, 10U);
    last_update_ms_ = now_ms;

    const float max_step = config_.Ramp_Rate_ * static_cast<float>(dt_ms) * 0.001f;
    Ramp_Target_ += std::clamp(Desired_Speed_ - Ramp_Target_, -max_step, max_step);
}

bool Fric_C::IsReady() const {
    return initialized_ && !fault_latched_ && left_.IsReady() && right_.IsReady();
}

}  // namespace fric
