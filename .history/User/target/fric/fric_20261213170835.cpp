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
    ASSERT(config_.Left_Polarity_ * config_.Right_Polarity_ < 0.0f);
}

bool Fric_C::Init(uint32_t now_ms) {
    if (!left_.RefreshFeedback(now_ms)) return false;
    if (!right_.RefreshFeedback(now_ms)) return false;

    if (!initialized_) {
        last_update_ms_ = now_ms;
        enabled_ = true;
        initialized_ = true;
    }

    left_.Enable();
    right_.Enable();
    return true;
}

void Fric_C::SetSpeed(float speed) {
    Desired_Speed_ = std::clamp(speed, 0.0f, config_.Max_Target_Speed_);
}

void Fric_C::Enable() {
    fault_latched_ = false;
    if (initialized_) {
        left_.Enable();
        right_.Enable();
    }
}

void Fric_C::ClearFault() {
    fault_latched_ = false;
    Ramp_Target_ = std::max(std::abs(left_.GetFeedback().Speed),std::abs(right_.GetFeedback().Speed));
    left_.ClearFault();
    right_.ClearFault();
}

void Fric_C::ON(){
    if (Desired_Speed_ <= 0.0f) {        // 只在 0 → 非0 的沿接一次转速
        Ramp_Target_ = std::max(std::abs(left_.GetFeedback().Speed),
                                std::abs(right_.GetFeedback().Speed));
    }
    Desired_Speed_ = config_.Max_Target_Speed_;
}

void Fric_C::Close(){
    Desired_Speed_ = 0.0f;
}

void Fric_C::Loop(uint32_t now_ms) {
    const bool healthy = left_.IsReady() && right_.IsReady();
    if (!healthy) fault_latched_ = true;

    if (fault_latched_) {
        Ramp_Target_ = std::max(std::abs(left_.GetFeedback().Speed),std::abs(right_.GetFeedback().Speed));
        left_.Motor_Loop(0.0f, now_ms);
        right_.Motor_Loop(0.0f, now_ms);
        return;
    }

    if (Desired_Speed_ <= 0.0f){
        Ramp_Target_ = 0.0f;
        MotorClear(uint32_t now_ms);
        left_.RefreshFeedback(now_ms);
        right_.RefreshFeedback(now_ms);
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

State Fric_C::DetectState() const {
    if (fault_latched_) return State::Fault;   // 锁存只由 Loop 置位，这里只读
    if (Desired_Speed_ <= 0.0f) return State::OFF;  // 目标为 0 即视为关断，哪怕还在惰转

    // 斜坡还没走到目标，属于起转
    if (Ramp_Target_ + 1.0e-3f < Desired_Speed_) return State::Ramp;

    // 斜坡到位后看实测：两轮都达到斜坡目标的 90% 才算达速。
    // 速度环没有积分项，带载稳态一定有静差，按 100% 判会永远停在 Ramp。
    constexpr float kOnSpeedRatio = 0.9f;
    const float threshold = Ramp_Target_ * kOnSpeedRatio;
    const float left_speed = left_.GetFeedback().Speed;
    const float right_speed = right_.GetFeedback().Speed;
    const float left_mag = left_speed < 0.0f ? -left_speed : left_speed;
    const float right_mag = right_speed < 0.0f ? -right_speed : right_speed;
    if (left_mag < threshold || right_mag < threshold) return State::Ramp;

    return State::ON;
}

void Fric_C::MotorClear(uint32_t now_ms){
    left_.Clear(now_ms);
    right_.Clear(now_ms);
}

}  // namespace fric
