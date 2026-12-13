#include "axis.hpp"

#include <algorithm>
#include <cmath>

namespace axis {
namespace {

motor::Config_t AxisConfigSet(const Config_t& config) {
    motor::Config_t motor_config = config.motor_config;
    return motor_config;
}

}  // namespace

// 把角度归一化到 (-pi, pi]
float Axis_C::Wrap2Pi(float angle) {
    return std::remainder(angle, static_cast<float>(LibXR::TWO_PI));
}

// 把角度归一化到 [0, 2*pi)，只用于区间判断
float Axis_C::WrapPositive(float angle) {
    float wrapped = std::fmod(angle, static_cast<float>(LibXR::TWO_PI));
    if (wrapped < 0.0f) {wrapped += static_cast<float>(LibXR::TWO_PI);}
    return wrapped;
}

Axis_C::Axis_C(const Config_t& config)
    : Motor_(AxisConfigSet(config)),config_(config) {
    ASSERT(config_.Max_Target_Speed_ > 0.0f);

    config_.Min_Angle_ = Wrap2Pi(config_.Min_Angle_);
    config_.Max_Angle_ = Wrap2Pi(config_.Max_Angle_);

    const float raw_width = config_.Max_Angle_ - config_.Min_Angle_;
    Unlimited_ = (raw_width >= static_cast<float>(LibXR::TWO_PI));
    Width_ = Unlimited_ ? static_cast<float>(LibXR::TWO_PI)
                        : WrapPositive(raw_width);
}

bool Axis_C::Axis_Init(uint32_t now_ms, const IMU_Data* imu_data) {
    const bool ready = Motor_.RefreshFeedback(now_ms);
    const bool is_dm = motor::Motor_C::ManufacturerTypeSet(
        config_.motor_config.motor_type) == motor::ManufacturerType_t::DM;
    const bool one_to_four = Motor_.IsDmOneToFour();
    if (one_to_four) {
        const auto fault = Motor_.GetFault();
        if (fault == motor::Fault::OVERTEMP) {
            return false;
        }
        // Keep the current command fresh while either axis is initializing.
        // A zero-current frame can start feedback without requesting motion.
        if (!enabled_requested_ || now_ms - last_enable_request_ms_ >= 10U) {
            Motor_.Enable();
            enabled_requested_ = true;
            last_enable_request_ms_ = now_ms;
        }
    } else if (is_dm && !initialized_) {
        // A disabled DM motor may not send feedback until it receives ENABLE.
        // Do not run the position loop until fresh feedback confirms enable.
        const auto fault = Motor_.GetFault();
        if (fault == motor::Fault::OVERTEMP) {
            return false;
        }
        if (!ready || !Motor_.IsFeedbackEnabled()) {
            if (!enabled_requested_ || now_ms - last_enable_request_ms_ >= 500U) {
                Motor_.Enable();
                enabled_requested_ = true;
                last_enable_request_ms_ = now_ms;
            }
            return false;
        }
    }
    if (!ready) return false;

    if (imu_data != nullptr) {
        ReceiveIMUFeedback(imu_data);
        Motor_.SetExternalAngle(IMU_Data_.Angle);
        Motor_.SetExternalSpeed(IMU_Data_.Speed);
    }

    if (!initialized_) {
        Target_Angle_ = Motor_.SetCurrentAngle();   // ← 现在拿到的才是真实角
        if (!is_dm || !enabled_requested_) Motor_.Enable();
        initialized_ = true;
    }
    last_update_ms_ = now_ms;
    return true;
}

bool Axis_C::InRange(float angle_rad) const {                       //判断是否在范围内
    if (Unlimited_) return true;
    return WrapPositive(angle_rad - config_.Min_Angle_) <= Width_;
}

float Axis_C::ClampToRing(float angle_rad){    //越界就近吸附
    if (Unlimited_) return Wrap2Pi(angle_rad);

    constexpr float kHysteresis = 0.02f;   // ~1.1°，退出回差
    constexpr float kEncSign    = -1.0f;   // 编码器增量方向 / 闭环角增量方向

    const float enc = Motor_.GetFeedback().Angle;

    switch (Limit_State_) {
        case LimitState::Normal:
            if (enc >= config_.Max_Angle_)      limit_state_ = LimitState::OverMax;
            else if (enc <= config_.Min_Angle_) limit_state_ = LimitState::UnderMin;
            break;
        case LimitState::OverMax:
            if (enc < config_.Max_Angle_ - kHysteresis) limit_state_ = LimitState::Normal;
            break;
        case LimitState::UnderMin:
            if (enc > config_.Min_Angle_ + kHysteresis) limit_state_ = LimitState::Normal;
            break;
    }

    if (Limit_State_ == LimitState::Normal) return angle_rad;

    // 限位态：把目标增量限制在编码器剩余行程内，只放行往内走
    const float delta_enc = (angle_rad - IMU_Data_.Angle) * kEncSign;
    float target_enc = enc + delta_enc;
    if (Limit_State_ == LimitState::OverMax) {
        target_enc = std::min(target_enc, config_.Max_Angle_);
    } else {
        target_enc = std::max(target_enc, config_.Min_Angle_);
    }
    return IMU_Data_.Angle + (target_enc - enc) * kEncSign;
}

void Axis_C::Axis_Loop(float normalized_input, uint32_t now_ms, IMU_Data* imu_data) {
    if (!initialized_) {return;}
    ReceiveIMUFeedback(imu_data);
    
    const uint32_t elapsed_ms = std::min<uint32_t>(now_ms - last_update_ms_,10U);
    last_update_ms_ = now_ms;

    if (Protect){
        MotorClear(now_ms);
        Target_Angle_ = ClampToRing(IMU_Data_.Angle);
        return;
    }

    normalized_input = std::clamp(normalized_input, -1.0f, 1.0f);
    Target_Angle_ += normalized_input * config_.Max_Target_Speed_ * static_cast<float>(elapsed_ms) * config_.Control_Sensity * config_.Remote_Polarity;
    Target_Angle_ = ClampToRing(Target_Angle_);

    Motor_.SetExternalAngle(IMU_Data_.Angle);
    Motor_.SetExternalSpeed(IMU_Data_.Speed);
    Motor_.SetSpeedFeedforward(SpeedForward);
    Motor_.SetTorqueFeedforward(TorqueForward);

    Motor_.Motor_Loop(Target_Angle_, now_ms);
}

void Axis_C::MotorClear(uint32_t now_ms){
    Motor_.Clear(now_ms);
}

bool Axis_C::IsReady() const {
    return Motor_.IsReady();
}

void Axis_C::SetSpeedFeedforward(float speed){
    SpeedForward = speed;
}

void Axis_C::SetTorqueFeedforward(float torque){
    TorqueForward = torque;
}

const motor::Feedback& Axis_C::GetFeedback() const {
    return Motor_.GetFeedback();
}

float Axis_C::GetTorqueCommand() const {
    return Motor_.GetTorqueCommand();
}

}  // namespace Axis
