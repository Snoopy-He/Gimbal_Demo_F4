#include "fric.hpp"

#include <algorithm>

namespace fric {

Fric_C::Fric_C(const Config_t& config)
    : Config_(config),
      Left_(config.motor_left),
      Right_(config.motor_right) {
    ASSERT(Config_.Max_Target_Speed_ > 0.0f);
    ASSERT(Config_.Ramp_Rate_ > 0.0f);
    ASSERT(Config_.Left_Polarity_ != 0.0f && Config_.Right_Polarity_ != 0.0f);
    // 两轮必须反向，否则子弹不会被夹住
    ASSERT(Config_.Left_Polarity_ * Config_.Right_Polarity_ < 0.0f);
}

bool Fric_C::Init(uint32_t now_ms) {
    if (!Left_.RefreshFeedback(now_ms)) return false;
    if (!Right_.RefreshFeedback(now_ms)) return false;

    if (!Initialized_) {
        Last_Update_Ms_ = now_ms;
        Enabled_ = true;
        Initialized_ = true;
    }

    Left_.Enable();
    Right_.Enable();
    return true;
}

void Fric_C::SetSpeed(float speed) {
    Desired_Speed_ = std::clamp(speed, 0.0f, Config_.Max_Target_Speed_);
}

void Fric_C::Enable() {
    Fault_Latched_ = false;
    if (Initialized_) {
        Left_.Enable();
        Right_.Enable();
    }
}

void Fric_C::ClearFault() {
    Fault_Latched_ = false;
    Ramp_Target_ = std::max(std::abs(Left_.GetFeedback().Speed),std::abs(Right_.GetFeedback().Speed));
    Left_.ClearFault();
    Right_.ClearFault();
}

void Fric_C::ON(){
    if (Desired_Speed_ <= 0.0f) {        // 只在 0 → 非0 的沿接一次转速
        Ramp_Target_ = std::max(std::abs(Left_.GetFeedback().Speed),
                                std::abs(Right_.GetFeedback().Speed));
    }
    Desired_Speed_ = Config_.Max_Target_Speed_;
}

void Fric_C::Close(){
    Desired_Speed_ = 0.0f;
}

void Fric_C::Loop(uint32_t now_ms) {
    const bool healthy = Left_.IsReady() && Right_.IsReady();
    if (!healthy) Fault_Latched_ = true;

    if (Fault_Latched_) {
        Ramp_Target_ = std::max(std::abs(Left_.GetFeedback().Speed),std::abs(Right_.GetFeedback().Speed));
        Left_.Motor_Loop(0.0f, now_ms);
        Right_.Motor_Loop(0.0f, now_ms);
        return;
    }

    if (Desired_Speed_ <= 0.0f){
        Ramp_Target_ = 0.0f;
        MotorClear(now_ms);
        Left_.RefreshFeedback(now_ms);
        Right_.RefreshFeedback(now_ms);
        return;
    }
    // 2) 斜坡：摩擦轮启动电流很大，直接给阶跃会拉低母线
    UpdateRamp(now_ms);

    Left_.Motor_Loop(Ramp_Target_ * Config_.Left_Polarity_, now_ms);
    Right_.Motor_Loop(Ramp_Target_ * Config_.Right_Polarity_, now_ms);
}

void Fric_C::UpdateRamp(uint32_t now_ms) {
    const uint32_t dt_ms = std::min<uint32_t>(now_ms - Last_Update_Ms_, 10U);
    Last_Update_Ms_ = now_ms;

    const float max_step = Config_.Ramp_Rate_ * static_cast<float>(dt_ms) * 0.001f;
    Ramp_Target_ += std::clamp(Desired_Speed_ - Ramp_Target_, -max_step, max_step);
}

bool Fric_C::IsReady() const {
    return Initialized_ && !Fault_Latched_ && Left_.IsReady() && Right_.IsReady();
}

State_t Fric_C::DetectState() const {
    if (Fault_Latched_) return State_t::Fault;   // 锁存只由 Loop 置位，这里只读
    if (Desired_Speed_ <= 0.0f) return State_t::OFF;  // 目标为 0 即视为关断，哪怕还在惰转

    // 斜坡还没走到目标，属于起转
    if (Ramp_Target_ + 1.0e-3f < Desired_Speed_) return State_t::Ramp;

    // 斜坡到位后看实测：两轮都达到斜坡目标的 90% 才算达速。
    // 速度环没有积分项，带载稳态一定有静差，按 100% 判会永远停在 Ramp。
    constexpr float kOnSpeedRatio = 0.9f;
    const float threshold = Ramp_Target_ * kOnSpeedRatio;
    const float left_speed = Left_.GetFeedback().Speed;
    const float right_speed = Right_.GetFeedback().Speed;
    const float left_mag = left_speed < 0.0f ? -left_speed : left_speed;
    const float right_mag = right_speed < 0.0f ? -right_speed : right_speed;
    if (left_mag < threshold || right_mag < threshold) return State_t::Ramp;

    return State_t::ON;
}

void Fric_C::MotorClear(uint32_t now_ms){
    Left_.Clear(now_ms);
    Right_.Clear(now_ms);
}

}  // namespace fric
